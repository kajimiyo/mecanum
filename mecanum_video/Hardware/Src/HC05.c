//
//

#include "HC05.h"
#include "chassis_link.h"

#include <stdio.h>

Xbox_Info_Typedef xbox_ctrl;
uint8_t HC05_rx_buffer[2][HC05_FRAME_LEN];
uint8_t Buffer_Index = 0;

void HC05_Init(void)
{
    xbox_ctrl.rc_lost = true;
    Buffer_Index = 0;
    HAL_UART_Receive_DMA(&HUART, HC05_rx_buffer[Buffer_Index], HC05_FRAME_LEN);
}

static void HC05_TO_Xbox(const uint8_t *HC05_buf)
{
    if ((HC05_buf[0] == HC05_FRAME_SOF1) &&
        (HC05_buf[1] == HC05_FRAME_SOF2) &&
        (HC05_buf[HC05_FRAME_LEN - 2] == HC05_FRAME_OFF1) &&
        (HC05_buf[HC05_FRAME_LEN - 1] == HC05_FRAME_OFF2))
    {
        int i;

        xbox_ctrl.rc.ch[Xbox_LX] = HC05_buf[2];
        xbox_ctrl.rc.ch[Xbox_LY] = HC05_buf[3];
        xbox_ctrl.rc.ch[Xbox_RX] = HC05_buf[4];
        xbox_ctrl.rc.ch[Xbox_RY] = HC05_buf[5];
        xbox_ctrl.rc.tigger[Xbox_LT] = HC05_buf[6];
        xbox_ctrl.rc.tigger[Xbox_RT] = HC05_buf[7];

        for (i = 0; i < 8; i++)
        {
            xbox_ctrl.rc.Button[i] = (HC05_buf[8] >> i) & 0x01;
        }

        for (i = 0; i < 6; i++)
        {
            xbox_ctrl.rc.Button[i + 8] = (HC05_buf[9] >> i) & 0x01;
        }

        for (i = 0; i < 4; i++)
        {
            xbox_ctrl.rc.ch[i] -= HC05_RC_CH_OFFSET;
        }

        xbox_ctrl.rc_lost = false;
    }
    else
    {
        xbox_ctrl.rc_lost = true;
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        Chassis_RxComplete();
        return;
    }
    if (huart->Instance != USART3)
    {
        return;
    }

    if (huart->RxXferSize == HC05_FRAME_LEN)
    {
        HC05_TO_Xbox(HC05_rx_buffer[Buffer_Index]);
    }

    Buffer_Index ^= 1U;
    xbox_ctrl.rc_lost = false;
    HAL_UART_Receive_DMA(&HUART, HC05_rx_buffer[Buffer_Index], HC05_FRAME_LEN);
}
