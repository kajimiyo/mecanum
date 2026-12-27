#ifndef VIDEO_CONTROL_H
#define VIDEO_CONTROL_H
#include "vision.h"
#include "chassis_link.h"

/* 车身前进指令范围，单位与 mecanum_drive 的 vy 一致。 */
#define VIDEO_CRUISE_MIN 550.0f  /* 弯道最低前进指令，发送时也使用该下限 */
#define VIDEO_CRUISE_MAX 1500.0f
#define VIDEO_COMMAND_SCALE 10.0f

/* 首次联调初值，单位为底盘指令量。横向按像素，航向和弯道按度，微分按秒。 */
#define TRACK_START_VY    660.0f  /* 起步和远端不可见时的速度上限 */
#define TRACK_STRAIGHT_VY 935.0f
#define TRACK_SLOW_OMEGA  1100.0f /* 达到此转向量即降至最低速度 */
#define TRACK_ACCEL       550.0f
/* 自动循迹只前进和转向。横偏与航向增益均输出到底盘 OMEGA。 */
#define TRACK_LAT_KP      36.0f
#define TRACK_LAT_KI      12.0f   /* OMEGA / (px·s) */
#define TRACK_LAT_I_MAX   200.0f  /* 积分对转向指令的最大贡献 */
#define TRACK_LAT_KD      0.52f
#define TRACK_LAT_DEAD    2.0f
#define TRACK_HEAD_KP     33.0f
#define TRACK_HEAD_KD     0.36f
#define TRACK_HEAD_DEAD   1.5f
#define TRACK_CURVE_K     22.0f
#define TRACK_OMEGA_MAX   2000.0f
#define TRACK_D_TAU_MS    60.0f
#define TRACK_START_FRAMES 3U
#define TRACK_START_SCORE 0.70f
#define TRACK_BOOT_DELAY_MS 5000U
#define TRACK_RECOVER_MS 100U   /* 从首个无效图像起，包含重新确认的时间 */

typedef struct {
    float vx, vy, omega;
    bool enable;
    uint8_t vision_flags;
    uint32_t frame_id, timestamp_ms;
} VideoControlCommand_t;

typedef struct {
    bool received, new_frame, expired, line_found, valid, heading_valid, curve_valid;
    uint32_t age_ms;
    VideoControlCommand_t command;
    unsigned good_frames;
    bool ready, confirmed, locked;
    bool obstacle_wait, clearing, paused_run;
    bool recovering, line_loss_test;
    uint32_t clear_since_ms, recover_since_ms;
    const char *stop_reason;  /* 锁定后保留首次停车原因 */
    uint32_t start_ms, last_update_ms;
    float lateral, heading, lateral_rate, heading_rate;
    float lateral_i;  /* 已乘 KI，单位与 OMEGA 相同 */
} VideoControlState;

/* 由控制线程持有并零初始化。result == NULL 表示尚未收到任何帧。 */
/* now 来自 HAL_GetTick()，上电满 5 秒后允许启动。短暂视觉中断及清障后重新确认，硬故障锁定至复位。 */
void VideoControl_Update(VideoControlState *state, const VisionResult_t *result, uint32_t now,
                         const ChassisStatus *link);
void VideoControl_Send(const VideoControlCommand_t *command);
#endif
