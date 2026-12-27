#ifndef CONTROL_CONFIG_H
#define CONTROL_CONFIG_H

/* 联调固件编译时移除解除刹车和驱动调用。 */
#define CONTROL_TEST_MODE          0
#define CONTROL_PERIOD_MS          5U
#define CONTROL_FEEDBACK_MS        20U
#define CONTROL_TIMEOUT_MS         100U
#define CONTROL_FRAME_TIMEOUT_MS   100U
#define CONTROL_TX_TIMEOUT_MS      100U
#define CONTROL_RX_GAP_MS          10U    /* 帧内字节间隔超限，丢弃残帧 */

/* 三轴定点比例。巡航下限由 H743 规划，底盘只限制前进上限，避免放大微调。 */
#define CONTROL_COMMAND_SCALE      10.0f
#define CONTROL_FORWARD_MAX        1400.0f

#endif
