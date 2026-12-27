#ifndef CONTROL_H
#define CONTROL_H

#include <stdint.h>
#include <stdbool.h>

/* 最近一次合法请求（包括已超时的目标），不代表底盘已使能。 */
typedef struct {
    float vx, vy, omega;
    uint8_t seq;
    bool enable, brake;
    bool vision_valid, line_found, heading_valid, curve_valid;
    uint16_t frame_id;
    uint32_t last_rx_tick;
} ControlCommand_t;

/* StartControlTask 独占串口链路，初始化一次，随后周期更新并调度反馈。 */
void Control_Init(void);
void Control_Update(void);
void Control_FeedbackUpdate(void);

/* 仅 StartMotorTask 在 mecanum_init 后每 5 ms 调用，含保护判断和底盘执行。 */
void Control_MotorUpdate(void);

/* 其他任务只读诊断接口。原始请求不能直接作为电机运行许可。 */
void Control_GetCommand(ControlCommand_t *command);
bool Control_IsOnline(void);
bool Control_IsTimeout(void);

#endif
