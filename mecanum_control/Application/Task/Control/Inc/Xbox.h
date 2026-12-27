#ifndef XBOX_H
#define XBOX_H

#include "HC05.h"

#define Xbox_Frame_Len      HC05_FRAME_LEN
#define Xbox_RC_CH_OFFSET   128
#define Xbox_Frame_SOF1     HC05_FRAME_SOF1
#define Xbox_Frame_SOF2     HC05_FRAME_SOF2
#define Xbox_Frame_OFF1     HC05_FRAME_OFF1
#define Xbox_Frame_OFF2     HC05_FRAME_OFF2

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

typedef struct {
    struct {
        int16_t ch[4];     /* Centered at zero, range -128 to 127. */
        uint8_t tigger[2];
        uint8_t Button[14];
    } rc;
    bool rc_lost;
} Xbox_Info_Typedef;

extern Xbox_Info_Typedef xbox_ctrl;

void Xbox_Init(void);
void Xbox_Read(void);

#endif /* XBOX_H */
