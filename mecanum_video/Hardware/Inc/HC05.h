//
//

#ifndef HC05_H
#define HC05_H

#include "main.h"
#include "usart.h"
#include "stdbool.h"

// 宏定义
#define HC05_FRAME_LEN      12   // HC05数据帧长度
#define HC05_RC_CH_OFFSET   128  // 通道偏移量
#define HC05_FRAME_SOF1     0x11 // 帧起始标志
#define HC05_FRAME_SOF2     0x18 // 帧起始标志
#define HC05_FRAME_OFF1     0x20 // 帧结束标志
#define HC05_FRAME_OFF2     0x05 // 帧结束标志

#define HUART               huart3

typedef enum {
    Xbox_LX = 0,
    Xbox_LY = 1,
    Xbox_RX = 2,
    Xbox_RY = 3,
    Xbox_LT = 0,
    Xbox_RT = 1,
    Xbox_A = 0,
    Xbox_B = 1,
    Xbox_X = 2,
    Xbox_Y = 3,
    Xbox_LStick = 4,
    Xbox_RStick = 5,
    Xbox_LB = 6,
    Xbox_RB = 7,
    Xbox_DUP = 8,
    Xbox_DDOWN = 9,
    Xbox_DLEFT = 10,
    Xbox_DRIGHT = 11,
    Xbox_Back = 12,
    Xbox_Start = 13
} Xbox_Index;

// Xbox数据结构体
typedef struct {
    struct {
        int16_t ch[4];  // 4个摇杆通道
        uint8_t tigger[2]; // 2个扳机
        uint8_t Button[14];   // 14个按键
    } rc;  // Xbox控制器数据
    bool rc_lost;       // 连接丢失标志
} Xbox_Info_Typedef;

// 全局变量声明
extern Xbox_Info_Typedef xbox_ctrl;
extern uint8_t HC05_rx_buffer[2][HC05_FRAME_LEN];  // HC05接收缓冲区，双缓冲机制

// 函数声明
void HC05_Init(void);




#endif //HC05_H
