//
//

#include "motor.h"

// 电机引脚定义
const MotorPins motorPins[4] = {
    {MOTOR1_IN1_GPIO_Port, MOTOR1_IN1_Pin, MOTOR1_IN2_GPIO_Port, MOTOR1_IN2_Pin}, // 电机1
    {MOTOR2_IN1_GPIO_Port, MOTOR2_IN1_Pin, MOTOR2_IN2_GPIO_Port, MOTOR2_IN2_Pin}, // 电机2
    {MOTOR3_IN1_GPIO_Port, MOTOR3_IN1_Pin, MOTOR3_IN2_GPIO_Port, MOTOR3_IN2_Pin}, // 电机3
    {MOTOR4_IN1_GPIO_Port, MOTOR4_IN1_Pin, MOTOR4_IN2_GPIO_Port, MOTOR4_IN2_Pin}  // 电机4
};

/**
 * @brief  电机模块初始化
 * @retval 无
 */
void Motor_Init(void) {
    // 停止所有电机
    for (uint8_t i = 1; i <= 4; i++) {
        Motor_Control(i, MOTOR_STOP);
        Motor_SetSpeed(i, 0); // 初始速度为0
    }

    // 启动TIM PWM输出（如果尚未启动）
    HAL_TIM_PWM_Start(&htim16, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim15, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim14, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim15, TIM_CHANNEL_2);
}

/**
 * @brief  控制电机方向
 * @param  motor_id: 电机编号 (1-4)
 * @param  direction: 电机方向 (MOTOR_FORWARD, MOTOR_BACKWARD, MOTOR_BRAKE, MOTOR_STOP)
 * @retval 无
 */
void Motor_Control(uint8_t motor_id, uint8_t direction) {
    if (motor_id < 1 || motor_id > 4) {
        return; // 无效的电机编号
    }

    const MotorPins* pins = &motorPins[motor_id - 1];

    switch (direction) {
        case MOTOR_FORWARD:
            HAL_GPIO_WritePin(pins->PORT_LN1, pins->PIN_LN1, GPIO_PIN_SET);
            HAL_GPIO_WritePin(pins->PORT_LN2, pins->PIN_LN2, GPIO_PIN_RESET);
            break;
        case MOTOR_BACKWARD:
            HAL_GPIO_WritePin(pins->PORT_LN1, pins->PIN_LN1, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(pins->PORT_LN2, pins->PIN_LN2, GPIO_PIN_SET);
            break;
        case MOTOR_BRAKE:
            HAL_GPIO_WritePin(pins->PORT_LN1, pins->PIN_LN1, GPIO_PIN_SET);
            HAL_GPIO_WritePin(pins->PORT_LN2, pins->PIN_LN2, GPIO_PIN_SET);
            break;
        case MOTOR_STOP:
        default: //为了安全，数据出错时也应停止
            HAL_GPIO_WritePin(pins->PORT_LN1, pins->PIN_LN1, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(pins->PORT_LN2, pins->PIN_LN2, GPIO_PIN_RESET);
            break;
    }

    Motor_data[motor_id - 1].motor_state = direction; // 更新电机状态
}

/**
 * @brief  解除电机刹车状态
 * @param  motor_id: 电机编号 (1-4)
 * @retval 无
 */
void Motor_BRAKE_OFF(uint8_t motor_id) {
    if (motor_id < 1 || motor_id > 4) {
        return; // 无效的电机编号
    }
    // 解除刹车状态
    Motor_Control(motor_id, MOTOR_STOP);
}

/**
 * @brief  设置电机速度
 * @param  motor_id: 电机编号 (1-4)
 * @param  Speed: 电机速度 (0 to PWM_PERIOD)
 * @retval 无
 */
void Motor_SetSpeed(uint8_t motor_id, int16_t Speed) {
    if (motor_id < 1 || motor_id > 4) {
        return; // 无效的电机编号
    }

    // 如果电机处于刹车状态，直接返回
    if (Motor_data[motor_id - 1].motor_state == MOTOR_BRAKE) {
        return;
    }

    // 限制速度在有效范围内
    if (Speed > PWM_PERIOD) {
        Speed = PWM_PERIOD;
    } else if (Speed < -PWM_PERIOD) {
        Speed = -PWM_PERIOD;
    }

    if (Speed > 0) {
        Motor_Control(motor_id, MOTOR_FORWARD); // 正转
    }
    else if (Speed < 0) {
        Motor_Control(motor_id, MOTOR_BACKWARD); // 反转
        Speed = -Speed; // 转为正数
    } else {
        Motor_Control(motor_id, MOTOR_STOP); // 停止
        // return; // 如果速度为0，直接返回
    }


    // 根据电机ID设置对应TIM通道的PWM占空比
    switch (motor_id) {
        case 1:
            __HAL_TIM_SET_COMPARE(&htim16, TIM_CHANNEL_1, Speed);
            break;
        case 2:
            __HAL_TIM_SET_COMPARE(&htim15, TIM_CHANNEL_1, Speed);
            break;
        case 3:
            __HAL_TIM_SET_COMPARE(&htim14, TIM_CHANNEL_1, Speed);
            break;
        case 4:
            __HAL_TIM_SET_COMPARE(&htim15, TIM_CHANNEL_2, Speed);
            break;
        default:
            break;
    }
}

/**
 * @brief  初始化电机编码器
 * @retval 无
 */
void Motor_Encoder_Init(void) {
    // 初始化电机编码器
    HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
}

MotorData Motor_data[4] = {{0}};
/**
 * @brief  获取电机速度
 * @param  motor_id: 电机编号 (1-4)
 * @retval
 */
void Motor_GetSpeed(uint8_t motor_id) {
    int16_t sign = 1;
    if (motor_id < 1 || motor_id > 4) {
        return; // 无效的电机编号
    } else if (motor_id < 3) {
        sign = 1;
    } else {
        sign = -1;
    }

    //  选择对应的定时器句柄
    TIM_HandleTypeDef *htim = NULL;
    switch (motor_id) {
        case 1: htim = &htim4; break;
        case 2: htim = &htim2; break;
        case 3: htim = &htim1; break;
        case 4: htim = &htim3; break;
        default: return;
    }

    //  获取当前时间和计数值
    uint32_t current_time = HAL_GetTick();
    uint16_t current_count = __HAL_TIM_GET_COUNTER(htim);
    MotorData *data = &Motor_data[motor_id - 1];

    //  如果是第一次读取，初始化数据
    if (data->last_time == 0) {
        data->last_count = current_count;
        data->last_time = current_time;
        data->speed = 0.0f;
        return;
    }

    // 计算时间差（毫秒）
    uint32_t time_diff = current_time - data->last_time;
    if (time_diff < 5) return;  // 时间差太小不计算

    // 计算计数差值（处理16位溢出）
    int16_t count_diff = (int16_t)(current_count - data->last_count) * sign;
    data->total_count += count_diff;

    // 计算速度（RPM）
    // RPM = (Δcount × 60,000) / (每圈计数 × Δt_ms)
    data->speed = (count_diff * 60000.0f) / (ENCODER_COUNTS_PER_REV * time_diff);

    // 更新上次值
    data->last_count = current_count;
    data->last_time = current_time;

}








