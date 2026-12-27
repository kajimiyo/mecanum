#ifndef OBSTACLE_H
#define OBSTACLE_H

#include "line_detect.h"

/* 单帧纯视觉测量，不缓存原图。 */
uint8_t Obstacle_Measure(ImageView image, const LinePoint_t *track,
                         bool *forward_line, bool *floor_band);

#endif
