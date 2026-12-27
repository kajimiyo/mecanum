#ifndef LINE_DETECT_H
#define LINE_DETECT_H
#include "image_proc.h"
#include "vision_config.h"

enum { NEAR_ZONE, MID_ZONE, FAR_ZONE, ZONE_COUNT };
typedef struct {
    uint16_t y, left, right, width;
    float center, contrast, gray, width_score;
    bool valid, predicted, recovered;
} LinePoint_t;

static inline int LineDetect_Zone(int y)
{
    return y >= SCAN_NEAR ? NEAR_ZONE : y >= SCAN_MIDDLE ? MID_ZONE : FAR_ZONE;
}
static inline int Vision_X(int width, int x) { return VISION_FLIP_X ? width - 1 - x : x; }
static inline int Vision_Y(int height, int y) { return VISION_FLIP_Y ? height - 1 - y : y; }

void LineDetect_Process(ImageView image, const LinePoint_t *history, LinePoint_t *rows);
/* 仅在参考边缘附近寻找真实的左右边缘，失败不修改输出。 */
bool LineDetect_Follow(ImageView image, int y, const LinePoint_t *ref, LinePoint_t *out);
#endif
