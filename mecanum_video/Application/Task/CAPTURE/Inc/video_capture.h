#ifndef VIDEO_CAPTURE_H
#define VIDEO_CAPTURE_H
#include <stdbool.h>
#include "MT9V034.h"

#define VIDEO_CAPTURE_TIMEOUT_MS 100U
typedef struct {
    uint32_t frames, errors, timeouts, busy, wait_ms, discarded;
} CaptureStats;

MT9V034_Status video_capture_init(uint16_t *chip_id);
/* 仅采集任务调用。BUSY 表示等待空闲槽，PENDING 表示 DMA 正在工作。 */
MT9V034_Status video_capture_start(void);
MT9V034_Status video_capture_finish(void);
/* 唯一消费者为视觉任务。成功释放后帧描述符清零，不可保留像素指针。 */
bool video_capture_acquire(MT9V034_Frame *frame);
bool video_capture_release(MT9V034_Frame *frame);
bool video_capture_waiting(void);
CaptureStats video_capture_stats(void);
#endif
