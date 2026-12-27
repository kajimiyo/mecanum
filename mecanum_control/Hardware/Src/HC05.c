#include "HC05.h"

#include <string.h>

#include "main.h"

#define HC05_TIMEOUT_MS 150U
#define UART_RX_ERRORS  (UART_FLAG_PE | UART_FLAG_FE | UART_FLAG_NE | UART_FLAG_ORE)
#define UART_CLEAR_RX_ERRORS (UART_CLEAR_PEF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_OREF)

static uint8_t rx[HC05_FRAME_LEN];
static uint8_t rx_length;
static uint32_t last_byte_tick;
static volatile uint8_t latest_frame[HC05_FRAME_LEN];
static volatile uint32_t last_frame_tick;
static volatile bool have_frame;

void HC05_Init(void)
{
    HAL_NVIC_DisableIRQ(USART3_4_5_6_LPUART1_IRQn);
    rx_length = 0U;
    have_frame = false;
    last_byte_tick = last_frame_tick = HAL_GetTick();
    __HAL_UART_SEND_REQ(&huart5, UART_RXDATA_FLUSH_REQUEST);
    __HAL_UART_CLEAR_FLAG(&huart5, UART_CLEAR_RX_ERRORS);
    __HAL_UART_ENABLE_IT(&huart5, UART_IT_ERR);
    __HAL_UART_ENABLE_IT(&huart5, UART_IT_RXNE);
    HAL_NVIC_ClearPendingIRQ(USART3_4_5_6_LPUART1_IRQn);
    HAL_NVIC_SetPriority(USART3_4_5_6_LPUART1_IRQn, 1U, 0U);
    HAL_NVIC_EnableIRQ(USART3_4_5_6_LPUART1_IRQn);
}

static void receive_byte(uint8_t byte)
{
    const uint32_t now = HAL_GetTick();
    if (now - last_byte_tick >= HC05_TIMEOUT_MS) {
        rx_length = 0U;
    }
    last_byte_tick = now;

    if (rx_length == 0U && byte != HC05_FRAME_SOF1) {
        return;
    }
    if (rx_length == 1U && byte != HC05_FRAME_SOF2) {
        rx_length = (byte == HC05_FRAME_SOF1) ? 1U : 0U;
        return;
    }

    rx[rx_length++] = byte;
    if (rx_length < HC05_FRAME_LEN) {
        return;
    }

    if (rx[HC05_FRAME_LEN - 2U] == HC05_FRAME_OFF1 &&
        rx[HC05_FRAME_LEN - 1U] == HC05_FRAME_OFF2) {
        for (uint8_t i = 0U; i < HC05_FRAME_LEN; ++i) {
            latest_frame[i] = rx[i];
        }
        last_frame_tick = now;
        have_frame = true;
        rx_length = 0U;
        return;
    }

    /* A dropped byte may leave the next frame's header inside this buffer. */
    for (uint8_t i = 1U; i + 1U < HC05_FRAME_LEN; ++i) {
        if (rx[i] == HC05_FRAME_SOF1 && rx[i + 1U] == HC05_FRAME_SOF2) {
            rx_length = HC05_FRAME_LEN - i;
            memmove(rx, &rx[i], rx_length);
            return;
        }
    }
    rx_length = (rx[HC05_FRAME_LEN - 1U] == HC05_FRAME_SOF1) ? 1U : 0U;
    rx[0] = HC05_FRAME_SOF1;
}

/* USART5 owns the receive interrupt. USART4 logging uses polling. */
void USART3_4_5_6_LPUART1_IRQHandler(void)
{
    const uint32_t flags = huart5.Instance->ISR;
    if ((flags & UART_RX_ERRORS) != 0U) {
        __HAL_UART_SEND_REQ(&huart5, UART_RXDATA_FLUSH_REQUEST);
        __HAL_UART_CLEAR_FLAG(&huart5, UART_CLEAR_RX_ERRORS);
        rx_length = 0U;
    } else if ((flags & UART_FLAG_RXNE) != 0U) {
        receive_byte((uint8_t)huart5.Instance->RDR);
    }
}

bool HC05_ReadFrame(uint8_t frame[HC05_FRAME_LEN])
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool fresh = have_frame && HAL_GetTick() - last_frame_tick < HC05_TIMEOUT_MS;
    if (fresh) {
        for (uint8_t i = 0U; i < HC05_FRAME_LEN; ++i) {
            frame[i] = latest_frame[i];
        }
    } else {
        have_frame = false;
    }
    __set_PRIMASK(primask);
    return fresh;
}
