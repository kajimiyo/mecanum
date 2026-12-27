//
//

#ifndef MECANUM_H
#define MECANUM_H

#include <stdbool.h>

#include "main.h"

enum {
    mecanum_normal = 0,  // 正常模式
    mecanum_gyro   = 1,  // 小陀螺模式
    mecanum_brake  = 2   // 刹车
};

typedef struct {
    float vx;            // x轴速度
    float vy;            // y轴速度
    float omega;         // 角速度

    float speed;         // 速度

    uint8_t state;
}mecannum_t;

void mecanum_init(void);
void mecanum_drive(float vx, float vy, float yaw_rate);
void mecanum_Brake(void);
void mecanum_Brake_Off(void);
void mecanum_control(void);
void mecanum_Button_Control(void);

extern mecannum_t mecanum_data; // 麦轮小车数据结构

#endif //MECANUM_H
