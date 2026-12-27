#ifndef DEBUG_LOG_H
#define DEBUG_LOG_H

#include <stdbool.h>

#include "MT9V034.h"
#include "video_vit.h"
#include "video_control.h"

/* Create the queue before starting the scheduler. Run from the log task only. */
bool debug_log_init(void);
void debug_log_run(void);
void debug_log_vision(const VisionResult_t *result, const VisionDebug *debug);
void debug_log_control(const VideoControlState *control);

/* Task-context producers. Events are copied to the queue without waiting. */
void debug_log_capture_init_failed(MT9V034_Status status, uint16_t chip_id);
void debug_log_vit_start(void);
void debug_log_vit_init_result(VideoVitInitStage stage, WifiSpiStatus status,
                               const WifiSpiVersion *version);
void debug_log_vit_frame_result(VideoVitStatus status, WifiSpiStatus cause);

#endif
