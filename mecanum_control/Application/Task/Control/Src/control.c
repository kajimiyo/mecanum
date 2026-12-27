#include "control.h"
#include "control_config.h"
#include "vision_link.h"
#include "INS_Task.h"
#include "mecanum.h"
#include "motor.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

#define RAD_TO_DEG 57.295779513f

_Static_assert(CONTROL_TEST_MODE == 0 || CONTROL_TEST_MODE == 1, "Invalid CONTROL_TEST_MODE");

/* 两个线程分别发布指令和执行结果，临界区内只交换快照和事件。 */
typedef struct {
    ControlCommand_t command;
    bool online, fault, updated, inhibit;
} ControlInput;

typedef struct {
    float rpm[4];
    uint32_t tick;
    bool ready, braked, fault;
} MotorReport;

static ControlInput input;
static MotorReport motor_report;
static bool feedback_pending;
static uint32_t feedback_tick;

#if !CONTROL_TEST_MODE
/* 只允许从已收到禁能帧的 READY 状态进入运行。 */
static enum { DRIVE_LOCKED, DRIVE_READY, DRIVE_RUNNING } drive_state;
static bool frame_seen, frame_stale;
static uint16_t frame_id;
static uint32_t frame_tick;

/* 图像和串口分别计时。停车期间仍跟踪图像，避免旧画面在使能时被当成新帧。 */
static bool frame_fresh(const ControlCommand_t *command, uint32_t now)
{
    const uint16_t delta = (uint16_t)(command->frame_id - frame_id);
    if (!frame_seen || (delta && (delta < 0x8000U || !command->enable))) {
        frame_seen = true;
        frame_id = command->frame_id;
        frame_tick = command->last_rx_tick;
        frame_stale = false;
    }
    if (now - frame_tick >= CONTROL_FRAME_TIMEOUT_MS) frame_stale = true;
    return frame_id == command->frame_id && !frame_stale;
}
#endif

static void enter_brake(void)
{
    /* mecanum_init 已经执行过首次刹车，保持期间不重复清 PID。 */
    if (mecanum_data.state != mecanum_brake) mecanum_Brake();
}

void Control_Init(void)
{
    /* 线程启动顺序不限。底盘的初始化和刹车始终由电机线程负责。 */
    taskENTER_CRITICAL();
    input = (ControlInput){.command.brake = true};
    taskEXIT_CRITICAL();
    feedback_pending = false;
    feedback_tick = HAL_GetTick();
    VisionLink_Init();
}

void Control_GetCommand(ControlCommand_t *result)
{
    if (!result) return;
    taskENTER_CRITICAL();
    *result = input.command;
    taskEXIT_CRITICAL();
}

bool Control_IsOnline(void)
{
    taskENTER_CRITICAL();
    bool active = input.online && HAL_GetTick() - input.command.last_rx_tick < CONTROL_TIMEOUT_MS;
    taskEXIT_CRITICAL();
    return active;
}

bool Control_IsTimeout(void)
{
    return !Control_IsOnline();
}

static ControlCommand_t decode(const VisionRx_t *rx)
{
    return (ControlCommand_t){
        .vx = rx->vx / CONTROL_COMMAND_SCALE,
        .vy = rx->vy / CONTROL_COMMAND_SCALE,
        .omega = rx->omega / CONTROL_COMMAND_SCALE,
        .seq = rx->seq,
        .enable = (rx->flags & VISION_ENABLE) != 0U,
        .brake = (rx->flags & VISION_BRAKE) != 0U,
        .vision_valid = (rx->flags & VISION_VALID) != 0U,
        .line_found = (rx->flags & VISION_LINE) != 0U,
        .heading_valid = (rx->flags & VISION_HEADING) != 0U,
        .curve_valid = (rx->flags & VISION_CURVE) != 0U,
        .frame_id = rx->frame_id, .last_rx_tick = rx->last_rx_tick
    };
}

void Control_Update(void)
{
    VisionRx_t rx;
    VisionLink_Poll(&rx);
    ControlCommand_t next;
    if (rx.updated) next = decode(&rx);

    taskENTER_CRITICAL();
    if (rx.updated) {
        input.command = next;
        input.updated = true;
        input.online = true;
        feedback_pending = true;
    }
    if (input.online && HAL_GetTick() - input.command.last_rx_tick >= CONTROL_TIMEOUT_MS) {
        input.online = false;
        input.inhibit = true;
        feedback_pending = true;
    }
    input.fault = rx.fault;
    /* 速度只保留最新值，停车事件必须保留到电机线程消费。 */
    input.inhibit |= rx.inhibit || rx.fault;
    taskEXIT_CRITICAL();
}

#if !CONTROL_TEST_MODE
/* 只有电机线程可以改变运行状态。即使通信线程停顿，也独立检查接收时间。 */
static void apply_command(const ControlInput *request, bool fault)
{
    const ControlCommand_t *command = &request->command;
    uint32_t now = HAL_GetTick();
    bool online = request->online && now - command->last_rx_tick < CONTROL_TIMEOUT_MS;
    bool fresh = online && frame_fresh(command, now);
    if (!online || fault || request->inhibit || !command->enable || command->brake ||
        !command->vision_valid || !command->line_found || !fresh) {
        /* 上电、超时、故障或丢线后，必须先观察到新的合法禁能帧，再允许使能。 */
        if (!online || fault || command->enable) drive_state = DRIVE_LOCKED;
        else if (request->updated) drive_state = DRIVE_READY;
        enter_brake();
        return;
    }
    if (drive_state == DRIVE_LOCKED) {
        enter_brake();
        return;
    }
    if (drive_state == DRIVE_READY) {
        mecanum_Brake_Off();
        drive_state = DRIVE_RUNNING;
    }
    float vy = fminf(command->vy, CONTROL_FORWARD_MAX);
    mecanum_drive(command->vx, vy, command->omega);
}
#endif

void Control_MotorUpdate(void)
{
    taskENTER_CRITICAL();
    ControlInput request = input;
#if !CONTROL_TEST_MODE
    uint32_t last_motor_tick = motor_report.tick;
#endif
    input.updated = false;
    input.inhibit = false;
    taskEXIT_CRITICAL();

    bool fault = request.fault || !isfinite(request.command.vx) ||
                 !isfinite(request.command.vy) || !isfinite(request.command.omega);
    for (unsigned i = 0; i < 4; ++i) {
        if (!isfinite(Motor_data[i].speed)) fault = true;
    }
#if CONTROL_TEST_MODE
    enter_brake();
#else
    /* 执行线程长时间停顿或麦轮自行刹车后，先停车，等待重新使能。 */
    if (drive_state == DRIVE_RUNNING &&
        (mecanum_data.state == mecanum_brake || HAL_GetTick() - last_motor_tick >= CONTROL_TIMEOUT_MS)) {
        fault = true;
    }
    apply_command(&request, fault);
#endif

    /* 只发布完整的四轮测量，避免串口线程读到更新了一半的数据。 */
    MotorReport report = {
        .tick = HAL_GetTick(), .ready = true,
        .braked = mecanum_data.state == mecanum_brake, .fault = fault
    };
    for (unsigned i = 0; i < 4; ++i) {
        report.rpm[i] = Motor_data[i].speed;
    }
    taskENTER_CRITICAL();
    motor_report = report;
    taskEXIT_CRITICAL();
}

static int16_t encode_i16(float value)
{
    if (!isfinite(value)) return 0;
    if (value >= INT16_MAX) return INT16_MAX;
    if (value <= INT16_MIN) return INT16_MIN;
    return (int16_t)lroundf(value);
}

static void read_imu(VisionFeedback_t *feedback)
{
    /* yaw_angle 来自 atan2，已经在 [-π, π] 内。不要取累计角 yaw_tolangle。 */
    taskENTER_CRITICAL();
    bool ready = INS_IsReady() && INS_Info.imu_init_status == ICM42688_OK &&
                 INS_Info.imu_read_status == ICM42688_OK;
    float yaw = INS_Info.yaw_angle;
    float wz = INS_Info.yaw_gyro;
    taskEXIT_CRITICAL();
    if (!ready || !isfinite(yaw) || !isfinite(wz)) return;

    float angle = yaw * (RAD_TO_DEG * 100.0f);
    float rate = wz * (RAD_TO_DEG * 10.0f);
    if (!isfinite(angle) || !isfinite(rate)) return;
    feedback->yaw_cdeg = encode_i16(angle);
    feedback->wz_dps10 = encode_i16(rate);
    feedback->status |= STATUS_IMU;
}

void Control_FeedbackUpdate(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - feedback_tick;
    if (elapsed < CONTROL_FEEDBACK_MS) return;
    feedback_tick += elapsed - elapsed % CONTROL_FEEDBACK_MS;

    /* H743 要求 ACK 前进。失联时仅补报一次超时，避免旧 ACK 回绕后被误认。 */
    if (!feedback_pending) return;
    taskENTER_CRITICAL();
    MotorReport report = motor_report;
    uint32_t age = HAL_GetTick() - report.tick;
    taskEXIT_CRITICAL();
    /* 电机线程尚未启动或不再更新时，不用陈旧的底盘状态确认新指令。 */
    if (!report.ready || age >= CONTROL_TIMEOUT_MS) return;
    VisionFeedback_t feedback = {.ack = input.command.seq};
    feedback.status = report.braked ? STATUS_BRAKE : STATUS_ENABLED;
    if (!input.online) feedback.status |= STATUS_TIMEOUT;
    if (input.fault || report.fault) feedback.status |= STATUS_FAULT;
    /* 仅取现有编码器测量。刹车时 mecanum_drive 不运行，speed 可能未刷新。 */
    for (unsigned i = 0; i < 4; ++i) {
        feedback.rpm[i] = encode_i16(report.rpm[i]);
    }
    read_imu(&feedback);
    if (VisionLink_SendFeedback(&feedback)) feedback_pending = false;
}
