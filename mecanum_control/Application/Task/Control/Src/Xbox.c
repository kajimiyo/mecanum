#include "Xbox.h"

Xbox_Info_Typedef xbox_ctrl = {.rc_lost = true};

void Xbox_Init(void)
{
    xbox_ctrl = (Xbox_Info_Typedef){.rc_lost = true};
    HC05_Init();
}

void Xbox_Read(void)
{
    uint8_t frame[Xbox_Frame_Len];
    if (!HC05_ReadFrame(frame)) {
        xbox_ctrl = (Xbox_Info_Typedef){.rc_lost = true};
        return;
    }

    for (uint8_t i = 0U; i < 4U; ++i) {
        xbox_ctrl.rc.ch[i] = (int16_t)frame[2U + i] - Xbox_RC_CH_OFFSET;
    }
    xbox_ctrl.rc.tigger[Xbox_LT] = frame[6];
    xbox_ctrl.rc.tigger[Xbox_RT] = frame[7];

    const uint16_t buttons = (uint16_t)frame[8] | ((uint16_t)frame[9] << 8);
    for (uint8_t i = 0U; i < 14U; ++i) {
        xbox_ctrl.rc.Button[i] = (buttons >> i) & 1U;
    }
    xbox_ctrl.rc_lost = false;
}
