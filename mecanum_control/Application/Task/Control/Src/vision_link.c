#include "vision_link.h"
#include "control_config.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

/* 帧头 16'h2005 按 20 05 发送，后续 16 位数值及 CRC 仍为小端。 */
enum { HEAD1 = 0x20, HEAD2 = 0x05, RX_LEN = 15, TX_LEN = 22 };
static const uint8_t header[] = {HEAD1, HEAD2, 0x01};
static uint8_t byte, rx[RX_LEN], used;
static uint32_t byte_tick;
static uint8_t tx[TX_LEN], tx_seq;
static uint32_t tx_tick;

/* USART1 中断写入，任务只在短临界区内访问共享状态。 */
static volatile VisionRx_t latest;
static volatile uint16_t errors;
static volatile bool received;

static void count_error(void)
{
    if (errors != UINT16_MAX) ++errors;
}

static void link_fault(void)
{
    count_error();
    latest.fault = true;
    latest.inhibit = true;
}

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static void put16(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

/* CRC-16/MODBUS：反射多项式 0xA001，每次查 4 位，缩短末字节中断时间。 */
static uint16_t crc16(const uint8_t *p, unsigned len)
{
    static const uint16_t table[16] = {
        0x0000, 0xcc01, 0xd801, 0x1400, 0xf001, 0x3c00, 0x2800, 0xe401,
        0xa001, 0x6c00, 0x7800, 0xb401, 0x5000, 0x9c01, 0x8801, 0x4400
    };
    uint16_t crc = 0xffffU;
    while (len--) {
        crc ^= *p++;
        crc = (crc >> 4) ^ table[crc & 0x0fU];
        crc = (crc >> 4) ^ table[crc & 0x0fU];
    }
    return crc;
}

static void accept_command(uint32_t now)
{
    const uint8_t flags = rx[4];
    if (flags & VISION_RESERVED) {
        link_fault();
        return;
    }

    /* 即使重复/乱序的停车请求也只能收紧保护，不能续期或重新授权。 */
    const uint8_t required = VISION_ENABLE | VISION_VALID | VISION_LINE;
    if ((flags & VISION_BRAKE) || (flags & required) != required) {
        latest.inhibit = true;
    }
    if (received) {
        const uint8_t delta = (uint8_t)(rx[3] - latest.seq);
        const bool gap = now - latest.last_rx_tick >= CONTROL_TIMEOUT_MS;
        if (!delta || (!gap && delta >= 128U)) {
            count_error();
            return;
        }
        /* 上位机重启后允许重新同步。即使任务错过超时点，也必须停车。 */
        if (gap) latest.inhibit = true;
    }

    latest.seq = rx[3];
    latest.flags = flags;
    latest.vx = (int16_t)get16(rx + 5);
    latest.vy = (int16_t)get16(rx + 7);
    latest.omega = (int16_t)get16(rx + 9);
    latest.frame_id = get16(rx + 11);
    latest.last_rx_tick = now;
    latest.updated = true;
    latest.fault = false;
    received = true;
}

/* 固定长度帧，坏帧中可能已经包含下一帧的完整或部分帧头。 */
static void parse_byte(uint8_t value)
{
    uint32_t now = HAL_GetTick();
    if (used && now - byte_tick >= CONTROL_RX_GAP_MS) {
        used = 0;
        count_error();
    }
    byte_tick = now;
    if (used < sizeof header && value != header[used]) {
        used = (value == header[0]) ? 1U : 0U;
        rx[0] = header[0];
        return;
    }
    rx[used++] = value;
    if (used < RX_LEN) return;
    used = 0;
    if (crc16(rx, RX_LEN - 2) == get16(rx + RX_LEN - 2)) {
        accept_command(now);
        return;
    }
    count_error();
    for (unsigned i = 1; i < RX_LEN; ++i) {
        unsigned left = RX_LEN - i;
        if (!memcmp(rx + i, header, left < sizeof header ? left : sizeof header)) {
            memmove(rx, rx + i, left);
            used = (uint8_t)left;
            break;
        }
    }
}

static void arm_rx(void)
{
    if (huart1.RxState == HAL_UART_STATE_READY &&
        HAL_UART_Receive_IT(&huart1, &byte, 1U) != HAL_OK) {
        used = 0;
        link_fault();
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    /* G0 HAL 在错误路径也可能先调用接收完成。不要消费坏字节或清除错误码。 */
    if (uart != &huart1 || uart->ErrorCode != HAL_UART_ERROR_NONE) return;
    uint8_t value = byte;
    arm_rx();
    parse_byte(value);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart != &huart1) return;
    used = 0;
    link_fault();
    arm_rx();
}

void VisionLink_Init(void)
{
    taskENTER_CRITICAL();
    latest = (VisionRx_t){0};
    received = false;
    used = tx_seq = 0;
    errors = 0;
    /* 对端可能先上电，丢弃本机尚未接管时遗留的字节和溢出标志。 */
    __HAL_UART_SEND_REQ(&huart1, UART_RXDATA_FLUSH_REQUEST);
    __HAL_UART_CLEAR_FLAG(&huart1, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF);
    arm_rx();
    taskEXIT_CRITICAL();
}

void VisionLink_Poll(VisionRx_t *result)
{
    taskENTER_CRITICAL();
    arm_rx();
    /* USART1 仅使用 IT。HAL 在 TC 中断后释放 gState，不依赖额外发送回调。 */
    if (huart1.gState != HAL_UART_STATE_READY && HAL_GetTick() - tx_tick >= CONTROL_TX_TIMEOUT_MS) {
        HAL_UART_AbortTransmit(&huart1);
        link_fault();
    }
    *result = latest;
    latest.updated = false;
    latest.inhibit = false;
    taskEXIT_CRITICAL();
}

bool VisionLink_SendFeedback(const VisionFeedback_t *feedback)
{
    /* 仅 Control 任务发送。上次发送完成前不能复用静态缓冲区。 */
    if (huart1.gState != HAL_UART_STATE_READY) return false;
    tx[0] = HEAD1;
    tx[1] = HEAD2;
    tx[2] = 0x02;
    tx[3] = (uint8_t)(tx_seq + 1U);
    tx[4] = feedback->ack;
    tx[5] = feedback->status;
    for (unsigned i = 0; i < 4; ++i) {
        put16(tx + 6 + i * 2, (uint16_t)feedback->rpm[i]);
    }
    put16(tx + 14, (uint16_t)feedback->yaw_cdeg);
    put16(tx + 16, (uint16_t)feedback->wz_dps10);
    put16(tx + 18, errors);
    put16(tx + 20, crc16(tx, 20));

    taskENTER_CRITICAL();
    bool sent = HAL_UART_Transmit_IT(&huart1, tx, TX_LEN) == HAL_OK;
    if (sent) {
        tx_seq = tx[3];
        tx_tick = HAL_GetTick();
    } else {
        link_fault();
    }
    taskEXIT_CRITICAL();
    return sent;
}
