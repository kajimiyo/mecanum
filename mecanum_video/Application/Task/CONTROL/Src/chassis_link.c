    #include "chassis_link.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

/* USART2 IRQ priority 5 is masked by the task critical sections. */
static ChassisStatus status;
static uint8_t tx[CHASSIS_TX_LEN], rx[CHASSIS_RX_LEN], byte, used, reply_seq;
static uint32_t last_rx, rate_start, rate_count, last_ack_tx;
static volatile bool waiting_tx;
static uint32_t tx_start;
/* 固定帧头 16'h2005，线上依次为 20 05。 */
enum { HISTORY = 16, HEAD1 = 0x20, HEAD2 = 0x05 };
static const uint8_t header[] = {HEAD1, HEAD2, 2};
static struct { uint32_t tick, id; } recent[HISTORY];

static uint16_t crc16(const uint8_t *data, unsigned len)
{
    uint16_t crc = 0xffff;
    while (len--) {
        crc ^= *data++;
        for (unsigned i=0; i<8; ++i)
            crc = (crc >> 1) ^ ((crc & 1) ? 0xa001 : 0);
    }
    return crc;
}

static void put16(uint8_t *p, uint16_t n)
{
    p[0] = (uint8_t)n;
    p[1] = (uint8_t)(n >> 8);
}

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static void arm_rx(void)
{
    if (huart2.RxState == HAL_UART_STATE_READY &&
        HAL_UART_Receive_IT(&huart2, &byte, 1) != HAL_OK)
        ++status.errors;
}

void Chassis_SendStop(uint16_t vision_id)
{
    Chassis_SendCommand(vision_id, CMD_BRAKE, 0, 0, 0);
}

void Chassis_SendCommand(uint16_t vision_id, uint8_t flags, int16_t vx, int16_t vy, int16_t omega)
{
    taskENTER_CRITICAL();
    uint32_t now = HAL_GetTick();
    arm_rx();
    if (waiting_tx && now - tx_start >= CHASSIS_TIMEOUT_MS) {
        HAL_UART_AbortTransmit(&huart2);
        waiting_tx = false;
        flags = CMD_BRAKE;
        ++status.errors;
    }
    if (!waiting_tx && huart2.gState == HAL_UART_STATE_READY) {
        const uint8_t required = CMD_ENABLE | CMD_VALID | CMD_LINE;
        if ((flags & required) != required || (flags & CMD_BRAKE)) {
            flags = CMD_BRAKE;
            vx = vy = omega = 0;
        }
        uint32_t id = status.tx + 1U;
        tx[0] = HEAD1; tx[1] = HEAD2; tx[2] = 1; tx[3] = (uint8_t)id; tx[4] = flags;
        put16(tx+5, (uint16_t)vx);
        put16(tx+7, (uint16_t)vy);
        put16(tx+9, (uint16_t)omega);
        put16(tx+11, vision_id);
        put16(tx+13, crc16(tx,13));
        if (HAL_UART_Transmit_IT(&huart2, tx, sizeof tx) == HAL_OK) {
            status.tx = id;
            status.tx_enabled = (flags & CMD_ENABLE) != 0U;
            recent[id % HISTORY].tick = tx_start = now;
            recent[id % HISTORY].id = id;
            waiting_tx = true;
        } else ++status.errors;
    }
    if (now - rate_start >= 1000U) {
        status.rx_hz = (rate_count * 1000U) / (now - rate_start);
        rate_count = 0;
        rate_start = now;
    }
    if (status.state == CH_OK && now - last_rx >= CHASSIS_TIMEOUT_MS)
        status.state = CH_STALE;
    taskEXIT_CRITICAL();
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *u)
{
    if (u == &huart2) waiting_tx = false;
}

static void accept_reply(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t ack = rx[4], delta = (uint8_t)(rx[3] - reply_seq);
    unsigned slot = ack % HISTORY;
    uint32_t id = recent[slot].id;
    /* Both the peer sequence and the echoed command must advance. */
    if ((uint8_t)id != ack || !id || now - recent[slot].tick >= CHASSIS_TIMEOUT_MS ||
        id == last_ack_tx || status.tx - id >= HISTORY ||
        (status.state == CH_OK && now - last_rx < CHASSIS_TIMEOUT_MS &&
         (delta == 0 || delta >= 128 || id - last_ack_tx >= 0x80000000U))) {
        ++status.errors;
        return;
    }
    last_ack_tx = id;
    last_rx = now;
    reply_seq = rx[3];
    status.ack = ack;
    status.flags = rx[5];
    for (unsigned i=0; i<4; ++i) status.rpm[i] = (int16_t)get16(rx+6+2*i);
    status.yaw_cdeg = (int16_t)get16(rx+14);
    status.rate_dps10 = (int16_t)get16(rx+16);
    status.remote_errors = get16(rx+18);
    ++status.rx;
    ++rate_count;
    status.state = CH_OK;
}

void Chassis_RxComplete(void)
{
    uint8_t b = byte;
    arm_rx();
    if (used < sizeof header && b != header[used]) {
        used = b == header[0];
        rx[0] = header[0];
        return;
    }
    rx[used++] = b;
    if (used < sizeof rx) return;
    if (get16(rx+20) == crc16(rx,20)) {
        accept_reply();
        used = 0;
        return;
    }
    ++status.errors;
    /* A lost byte may have consumed the next header. Keep its longest prefix. */
    for (unsigned i=1; i<sizeof rx; ++i) {
        unsigned left = sizeof rx - i;
        if (!memcmp(rx+i,header,left < sizeof header ? left : sizeof header)) {
            memmove(rx,rx+i,left);
            used = (uint8_t)left;
            return;
        }
    }
    used = 0;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *u)
{
    if (u != &huart2) return;
    ++status.errors;
    used = 0;
    arm_rx();
}

ChassisStatus Chassis_Status(void)
{
    taskENTER_CRITICAL();
    ChassisStatus copy = status;
    copy.age_ms = HAL_GetTick() - last_rx;
    taskEXIT_CRITICAL();
    if (copy.state == CH_OK && copy.age_ms >= CHASSIS_TIMEOUT_MS) copy.state = CH_STALE;
    if (copy.state != CH_OK) {
        memset(copy.rpm, 0, sizeof copy.rpm);
        copy.flags = copy.ack = 0;
        copy.yaw_cdeg = copy.rate_dps10 = 0;
        copy.rx_hz = 0;
    }
    return copy;
}
