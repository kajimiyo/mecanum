#ifndef VISION_LINK_H
#define VISION_LINK_H

#include <stdint.h>
#include <stdbool.h>

enum {
    VISION_ENABLE = 1U, VISION_BRAKE = 2U, VISION_VALID = 4U,
    VISION_LINE = 8U, VISION_HEADING = 16U, VISION_CURVE = 32U,
    VISION_RESERVED = 0xc0U
};
enum {
    STATUS_BRAKE = 1U, STATUS_ENABLED = 2U, STATUS_TIMEOUT = 4U,
    STATUS_FAULT = 8U, STATUS_IMU = 16U
};

/* 接收端只发布通过验证的定点数据。覆盖旧目标时保留停车和故障事件。 */
typedef struct {
    uint32_t last_rx_tick;
    int16_t vx, vy, omega;
    uint16_t frame_id;
    uint8_t seq, flags;
    bool updated, inhibit, fault;
} VisionRx_t;

typedef struct {
    int16_t rpm[4], yaw_cdeg, wz_dps10;
    uint8_t ack, status;
} VisionFeedback_t;

void VisionLink_Init(void);
void VisionLink_Poll(VisionRx_t *rx);
bool VisionLink_SendFeedback(const VisionFeedback_t *feedback);

#endif
