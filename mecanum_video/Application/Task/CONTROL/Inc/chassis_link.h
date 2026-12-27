#ifndef CHASSIS_LINK_H
#define CHASSIS_LINK_H
#include <stdint.h>
#include <stdbool.h>

enum { CHASSIS_TIMEOUT_MS = 100, CHASSIS_TX_LEN = 15, CHASSIS_RX_LEN = 22 };
enum { CMD_ENABLE = 1, CMD_BRAKE = 2, CMD_VALID = 4, CMD_LINE = 8,
       CMD_HEADING = 16, CMD_CURVE = 32 };
enum { CH_BRAKE = 1, CH_ENABLED = 2, CH_TIMEOUT = 4, CH_FAULT = 8, CH_IMU = 16 };
typedef enum { CH_WAIT, CH_OK, CH_STALE } ChassisState;
typedef struct {
    ChassisState state;
    uint32_t tx, rx, errors, age_ms, rx_hz;
    uint8_t ack, flags;
    bool tx_enabled;
    int16_t rpm[4], yaw_cdeg, rate_dps10;
    uint16_t remote_errors;
} ChassisStatus;

/* 仅控制线程发送。三轴参数为已放大 10 倍的有符号定点值。 */
void Chassis_SendCommand(uint16_t vision_id, uint8_t flags, int16_t vx, int16_t vy, int16_t omega);
void Chassis_SendStop(uint16_t vision_id);
ChassisStatus Chassis_Status(void);
void Chassis_RxComplete(void);
#endif
