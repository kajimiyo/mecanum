#ifndef VISION_H
#define VISION_H
#include <stdint.h>
#include <stdbool.h>
#include "line_detect.h"

typedef enum { VISION_LOST, VISION_UNKNOWN, VISION_STRAIGHT,
               VISION_LEFT_CURVE, VISION_RIGHT_CURVE } VisionRoadType_t;

typedef struct {
    bool line_found, on_line, heading_valid, curve_valid;
    float lateral_error, heading_error, curve_angle, confidence;
    VisionRoadType_t road_type;
    uint32_t frame_id, timestamp_ms;
    uint8_t obstacle_pct;  /* 前方最大连续矩形占比，0～100 */
    bool forward_line;     /* 障碍移除后，确认前方重新看到黑线 */
    bool floor_band;       /* 本帧有通过黑线连续性检查的地面横带 */
} VisionResult_t;

typedef struct {
    LinePoint_t points[SCAN_COUNT];
    ImagePCA fit[ZONE_COUNT];
    float heading[ZONE_COUNT], near_x;
    unsigned counts[ZONE_COUNT];
    unsigned rows, recovered_rows;
    float mean_width, mean_contrast;
    uint32_t elapsed_us;
} VisionDebug;

/* 单实例，仅视觉线程调用。图像只读，返回图像平面量，向右为正。 */
void Vision_Init(void);
void Vision_Reset(void);
VisionResult_t Vision_Process(ImageView image, uint32_t frame_id, uint32_t timestamp_ms,
                              VisionDebug *debug);
#endif
