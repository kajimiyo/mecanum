#include "mecanum.h"

#include <math.h>
#include <stdio.h>

#include "INS_Task.h"
#include "OLED.h"
#include "Xbox.h"
#include "motor.h"
#include "old_pid.h"

#define CONTROL_PERIOD_MS 5U
#define STICK_DEADBAND    5
#define SPIN_COMMAND      100.0f
#define YAW_GEOMETRY      0.111f
#define MAX_WHEEL_RPM     2000.0f

typedef struct {
    TIM_HandleTypeDef *timer;
    uint32_t channel;
} MotorPwm;

/* Match the motor module's order: front right, rear right, rear left, front left. */
static const MotorPwm motor_pwm[4] = {
    {&htim16, TIM_CHANNEL_1}, {&htim15, TIM_CHANNEL_1},
    {&htim14, TIM_CHANNEL_1}, {&htim15, TIM_CHANNEL_2}
};
static const float pid_gains[3] = {0.8f, 0.00f, 0.0f};
static PidTypeDef wheel_pid[4];

mecannum_t mecanum_data;

static float vx;
static float vy;
static float omega;
static float spin_reference_yaw;
static uint32_t last_control_tick;
static bool previous_a;
static bool previous_lb;

static void stop_motion(bool brake)
{
    mecanum_data.vx = mecanum_data.vy = mecanum_data.omega = mecanum_data.speed = 0.0f;
    for (uint8_t i = 0U; i < 4U; ++i) {
        old_PID_clear(&wheel_pid[i]);
        Motor_Control(i + 1U, brake ? MOTOR_BRAKE : MOTOR_STOP);
        __HAL_TIM_SET_COMPARE(motor_pwm[i].timer, motor_pwm[i].channel,
                              brake ? PWM_PERIOD : 0U);
    }
}

void mecanum_init(void)
{
    Motor_Init();
    Motor_Encoder_Init();
    for (uint8_t i = 0U; i < 4U; ++i) {
        old_PID_Init(&wheel_pid[i], PID_POSITION, pid_gains, PWM_PERIOD, 750.0f);
    }
    mecanum_Brake();

    // Xbox_Init();
    previous_a = previous_lb = true;
    last_control_tick = HAL_GetTick() - CONTROL_PERIOD_MS;
}

void mecanum_drive(float vx_goal, float vy_goal, float yaw_rate)
{
    if (mecanum_data.state == mecanum_brake) {
        return;
    }
    // 本工程暂不使用小陀螺模式，直接使用正常模式即可
    mecanum_data.state = mecanum_normal;

    float body_x = vx_goal;
    float body_y = vy_goal;
    if (mecanum_data.state == mecanum_gyro) {
        if (!INS_IsReady()) {
            mecanum_Brake();
            return;
        }
        const float yaw = INS_Info.yaw_angle - spin_reference_yaw;
        const float c = cosf(yaw), s = sinf(yaw);
        body_x = vx_goal * c + vy_goal * s;
        body_y = vy_goal * c - vx_goal * s;
        yaw_rate = SPIN_COMMAND;
    }

    const float turn = yaw_rate * YAW_GEOMETRY;
    float wheel_rpm[4] = {
        (-body_x + body_y - turn) * 1.5f,
        ( body_x + body_y - turn) * 1.5f,
        ( body_x + body_y + turn) * 1.5f,
        (-body_x + body_y + turn) * 1.5f
    };
    float max_rpm = MAX_WHEEL_RPM;
    for (uint8_t i = 0U; i < 4U; ++i) {
        max_rpm = fmaxf(max_rpm, fabsf(wheel_rpm[i]));
    }

    for (uint8_t i = 0U; i < 4U; ++i) {
        Motor_GetSpeed(i + 1U);
        const float target = wheel_rpm[i];
        const float measured = Motor_data[i].speed;
        const float error = fabsf(target - measured);
        const float duty = error >= 5.0f && error <= 1200.0f
            ? old_PID_Calc(&wheel_pid[i], measured, target) : 0.0f;
        // Motor_SetSpeed(i + 1U, (int16_t)duty);
        Motor_SetSpeed(i + 1U, (int16_t)target);

    }
    mecanum_data.vx = vx_goal;
    mecanum_data.vy = vy_goal;
    mecanum_data.omega = yaw_rate;
    mecanum_data.speed = sqrtf(vx_goal * vx_goal + vy_goal * vy_goal);
}

void mecanum_Brake(void)
{
    stop_motion(true);
    mecanum_data.state = mecanum_brake;
}

void mecanum_Brake_Off(void)
{
    for (uint8_t i = 0U; i < 4U; ++i) {
        Motor_BRAKE_OFF(i + 1U);
        __HAL_TIM_SET_COMPARE(motor_pwm[i].timer, motor_pwm[i].channel, 0U);
    }
    mecanum_data.state = mecanum_normal;
}

static float joystick(uint8_t axis)
{
    const int16_t value = xbox_ctrl.rc.ch[axis];
    if (value >= -STICK_DEADBAND && value <= STICK_DEADBAND) {
        return 0.0f;
    }
    return fmaxf((float)value / 127.0f, -1.0f);
}

void mecanum_Button_Control(void)
{
    const uint8_t *button = xbox_ctrl.rc.Button;
    const bool a_pressed = button[Xbox_A] && !previous_a;
    const bool lb_pressed = button[Xbox_LB] && !previous_lb;
    previous_a = button[Xbox_A] != 0U;
    previous_lb = button[Xbox_LB] != 0U;

    if (button[Xbox_Start]) {
        mecanum_Brake();
        return;
    }

    if (mecanum_data.state == mecanum_brake) {
        const bool neutral = joystick(Xbox_LX) == 0.0f &&
            joystick(Xbox_LY) == 0.0f && joystick(Xbox_RX) == 0.0f &&
            !button[Xbox_DUP] && !button[Xbox_DDOWN] &&
            !button[Xbox_DLEFT] && !button[Xbox_DRIGHT];
        if (lb_pressed && neutral) {
            mecanum_Brake_Off();
        }
        return;
    }

    if (a_pressed) {
        if (mecanum_data.state == mecanum_gyro) {
            mecanum_data.state = mecanum_normal;
        } else if (INS_IsReady()) {
            spin_reference_yaw = INS_Info.yaw_angle;
            mecanum_data.state = mecanum_gyro;
        }
    }

    if (button[Xbox_DUP] || button[Xbox_DDOWN]) {
        vx = 50.0f * (button[Xbox_DUP] - button[Xbox_DDOWN]);
    }
    if (button[Xbox_DRIGHT] || button[Xbox_DLEFT]) {
        vy = 50.0f * (button[Xbox_DRIGHT] - button[Xbox_DLEFT]);
    }
}

/* Call from the main loop after mecanum_init. The two update rates are paced
 * internally so the caller can service this function without a blocking delay. */
void mecanum_control(void)
{
    Xbox_Read();
    if (xbox_ctrl.rc_lost) {
        if (mecanum_data.state != mecanum_brake) {
            mecanum_Brake();
        }
        previous_a = previous_lb = true;
        return;
    }

    const float brake = fmaxf(0.0f, (200.0f - xbox_ctrl.rc.tigger[Xbox_LT]) / 200.0f);
    const float accelerator = 1.0f + xbox_ctrl.rc.tigger[Xbox_RT] * (5.0f / 255.0f);
    const float gain = brake * accelerator;
    vx = joystick(Xbox_LX) * 300.0f * gain;
    vy = joystick(Xbox_LY) * 300.0f * gain;
    omega = joystick(Xbox_RX) * 450.0f * gain;

    mecanum_Button_Control();
    if (mecanum_data.state == mecanum_brake) {
        return;
    }
    if (xbox_ctrl.rc.Button[Xbox_LStick] || brake == 0.0f) {
        stop_motion(false);
        return;
    }
    mecanum_drive(vx, vy, omega);
}
