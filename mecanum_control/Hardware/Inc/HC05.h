#ifndef HC05_H
#define HC05_H

#include <stdbool.h>
#include <stdint.h>

#define HC05_FRAME_LEN  12U
#define HC05_FRAME_SOF1 0x11U
#define HC05_FRAME_SOF2 0x18U
#define HC05_FRAME_OFF1 0x20U
#define HC05_FRAME_OFF2 0x05U

/* Call after MX_USART5_UART_Init(). The module uses the configured baud rate. */
void HC05_Init(void);

/* Copy the latest complete frame to the caller. Returns false on link timeout. */
bool HC05_ReadFrame(uint8_t frame[HC05_FRAME_LEN]);

#endif /* HC05_H */
