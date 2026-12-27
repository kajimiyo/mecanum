//
//

#ifndef MOTOR_H
#define MOTOR_H

#include "main.h"

#define MOTOR_STOP      0       // 自由停止 (INx=LOW, INy=LOW)
#define MOTOR_FORWARD   1       // 正转
#define MOTOR_BACKWARD  2       // 反转
#define MOTOR_BRAKE     3       // 动态刹车 (INx=HIGH, INy=HIGH)

#define PWM_PERIOD 2000
#define ENCODER_COUNTS_PER_REV 180

typedef struct {
    GPIO_TypeDef* PORT_LN1;  // 电机驱动引脚1
    uint16_t PIN_LN1;        // 电机驱动引脚1对应的GPIO引脚
    GPIO_TypeDef* PORT_LN2;  // 电机驱动引脚2
    uint16_t PIN_LN2;        // 电机驱动引脚2对应的GPIO引脚
} MotorPins;

typedef struct {
    int32_t total_count;     // 32位累计计数（处理溢出）
    uint16_t last_count;     // 上次的16位计数值
    uint32_t last_time;      // 上次采样时间
    float speed;             // 计算出的速度

    uint8_t motor_state; // 电机状态 (0:停止, 1:正转, 2:反转, 3:刹车)
} MotorData;

// 函数声明
void Motor_Init(void);                                   // 电机模块初始化
void Motor_Control(uint8_t motor_id, uint8_t direction); // 控制电机方向
void Motor_BRAKE_OFF(uint8_t motor_id);                  // 解除电机刹车 (INx=LOW, INy=LOW)
void Motor_SetSpeed(uint8_t motor_id, int16_t Speed);    // 设置电机速度 (0 to PWM_PERIOD) (该函数只能在非刹车模式下使用！！！)
void Motor_Encoder_Init(void);                           // 初始化电机编码器
void Motor_GetSpeed(uint8_t motor_id);                   // 获取电机速度

extern MotorData Motor_data[4];  // 电机数据数组

#endif //MOTOR_H
