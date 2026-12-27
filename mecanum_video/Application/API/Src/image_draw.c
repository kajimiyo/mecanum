/* kajimiyo/smart_car_2026 App/Src/host_video.c，保留整数 Bresenham 画线。 */
#include "image_draw.h"
#include <stdlib.h>

void Image_DrawPixel(ImageCanvas img, int x, int y, uint8_t value)
{
    if (img.pixels && img.stride >= img.width && x >= 0 && x < img.width && y >= 0 && y < img.height)
        img.pixels[(size_t)y * img.stride + x] = value;
}

/* 限制极端越界坐标，保护有符号增量和误差项。 */
static int drawable(int x, int y)
{
    return x >= -UINT16_MAX && x <= 2 * UINT16_MAX && y >= -UINT16_MAX && y <= 2 * UINT16_MAX;
}

void Image_DrawCross(ImageCanvas img, int cx, int cy, int radius, uint8_t value)
{
    if (!drawable(cx, cy) || radius < 0 || radius > UINT16_MAX) return;
    for (int d = -radius; d <= radius; d++) {
        Image_DrawPixel(img, cx + d, cy, value);
        Image_DrawPixel(img, cx, cy + d, value);
    }
}

void Image_DrawLine(ImageCanvas img, int x0, int y0, int x1, int y1, uint8_t value)
{
    if (!drawable(x0, y0) || !drawable(x1, y1)) return;
    int dx = abs(x1 - x0);
    int sx = (x0 < x1) ? 1 : -1;
    int dy = -abs(y1 - y0);
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx + dy;

    for (;;) {
        Image_DrawPixel(img, x0, y0, value);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            x0 += sx;
        }
        if (e2 <= dx) {
            err += dx;
            y0 += sy;
        }
    }
}
