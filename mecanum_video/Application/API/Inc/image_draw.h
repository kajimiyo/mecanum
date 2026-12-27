#ifndef IMAGE_DRAW_H
#define IMAGE_DRAW_H
#include <stdint.h>
typedef struct {
    uint8_t *pixels;
    uint16_t width, height, stride;
} ImageCanvas;
void Image_DrawPixel(ImageCanvas img, int x, int y, uint8_t value);
void Image_DrawCross(ImageCanvas img, int cx, int cy, int radius, uint8_t value);
void Image_DrawLine(ImageCanvas img, int x0, int y0, int x1, int y1, uint8_t value);
#endif
