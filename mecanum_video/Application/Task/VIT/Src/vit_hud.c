#include "vit_hud.h"
#include "chassis_link.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

_Static_assert(VIT_CALIB_SAMPLES >= 2 && VIT_CALIB_MIN_ROWS <= SCAN_COUNT, "Calibration limits");

static void push(HudStat *s, unsigned n, float x)
{
    float diff = x - s->mean;
    s->mean += diff / n;
    s->m2 += diff * (x - s->mean);
}

void VitHud_Update(VitHud *h, VitMode_t mode, const VisionDebug *d,
                   const VisionResult_t *r, uint32_t now, bool restart)
{
    if (h->initialized && h->last_id == r->frame_id && !restart &&
        h->calibrating == (mode == VIT_MODE_CALIB)) return;
    if (!h->initialized) h->start = now;
    uint32_t dt = now - h->start;
    if (dt >= 1000) {
        h->fps = (1000U * h->frames + dt / 2) / dt;
        h->frames = 0;
        h->start = now;
    }
    ++h->frames;
    h->initialized = true;
    h->last_id = r->frame_id;
    bool entering = !h->calibrating;
    h->calibrating = mode == VIT_MODE_CALIB;
    if (!h->calibrating) return;

    h->eligible = r->line_found && r->heading_valid && r->curve_valid &&
                  r->road_type == VISION_STRAIGHT && d->rows >= VIT_CALIB_MIN_ROWS &&
                  r->confidence >= VIT_CALIB_MIN_CONF &&
                  isfinite(d->near_x) && isfinite(d->heading[NEAR_ZONE]);
    if (entering || restart || (h->samples < VIT_CALIB_SAMPLES &&
        (!h->eligible || now - h->last_ms >= VISION_RESET_MS))) {
        h->samples = 0;
        h->lat = h->head = (HudStat){0};
    }
    h->last_ms = now;
    if (!h->eligible || h->samples >= VIT_CALIB_SAMPLES) return;

    /* Absolute zeroes from raw geometry, independent of previously applied offsets. */
    ++h->samples;
    push(&h->lat, h->samples, d->near_x - (MT9V034_WIDTH - 1) * 0.5f);
    push(&h->head, h->samples, d->heading[NEAR_ZONE]);
}

/* 三页共用 3×5 字模。每个八进制位对应一行，从上到下。 */
static const char alphabet[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ+-./";
static const uint16_t glyphs[] = {
    075557,026227,071747,071717,055711,074717,074757,071222,075757,075717,
    025755,065656,034443,065556,074647,074644,034553,055755,072227,
    011152,055655,044447,057755,057775,025552,065644,025573,065655,
    034217,072222,055557,055552,055775,055255,055222,071247,
    002720,000700,000002,011244
};
_Static_assert(sizeof glyphs / sizeof glyphs[0] == sizeof alphabet - 1, "Font length");

static void label(ImageCanvas img, int x, const char *s)
{
    for (; *s; ++s) {
        const char *p = strchr(alphabet, *s);
        if (!p) { x += 4; continue; }
        unsigned bits = glyphs[p - alphabet];
        int w = 3;
        /* M、N、W 加宽，避免中间笔画粘连。 */
        if (*s == 'M') { w = 5; bits = 0x11DD631U; }
        if (*s == 'N') { w = 5; bits = 0x11CD671U; }
        if (*s == 'W') { w = 5; bits = 0x118D6AAU; }
        if (x + w > img.width) break;
        for (int y = 0; y < 5; ++y)
            for (int i = 0; i < w; ++i)
                if (bits & (1U << ((5 - y) * w - 1 - i)))
                    Image_DrawPixel(img, x + i, y + 2, 255);
        x += w + 1;
    }
}

/* 标定值保留两位小数，避免在视觉线程使用浮点 printf。 */
static void value(ImageCanvas img, int x, const char *name, float v)
{
    if (!isfinite(v)) return;
    unsigned n = (unsigned)lroundf(fabsf(v) * 100);
    char buf[24];
    snprintf(buf, sizeof buf, "%s %c%u.%02u", name, v < 0 && n ? '-' : '+', n / 100, n % 100);
    label(img, x, buf);
}

static void calibration_page(ImageCanvas img, const VitHud *h)
{
    if (!h->samples) {
        label(img, 4, "CALIB WAIT");
    } else if (h->samples < VIT_CALIB_SAMPLES) {
        char buf[28];
        snprintf(buf, sizeof buf, "CALIB %u/%u", h->samples, VIT_CALIB_SAMPLES);
        label(img, 4, buf);
    } else {
        float sx = sqrtf(h->lat.m2 / (h->samples - 1));
        float sa = sqrtf(h->head.m2 / (h->samples - 1));
        if (!(sx <= VIT_CALIB_MAX_LAT_STD && sa <= VIT_CALIB_MAX_HEAD_STD)) {
            label(img, 4, "CALIB UNSTABLE");
            return;
        }
        label(img, 4, "CALIB READY");
        value(img, 68, "LAT", h->lat.mean);
        value(img, 132, "HEAD", h->head.mean);
    }
}

static void chassis_page(ImageCanvas img)
{
    ChassisStatus s = Chassis_Status();
    label(img, 4, s.state == CH_OK ? "LINK OK" : s.state == CH_WAIT ? "LINK WAIT" : "LINK TIMEOUT");
    label(img, 68, s.tx_enabled ? "TX RUN" : "TX STOP");
    if (s.state != CH_OK) return;
    const char *state = (s.flags & CH_FAULT) ? "FAULT" :
                        (s.flags & CH_TIMEOUT) ? "TIMEOUT" :
                        (s.flags & CH_BRAKE) ? "BRAKE" :
                        (s.flags & CH_ENABLED) ? "ENABLED" : "IDLE";
    label(img, 132, state);
}

void VitHud_Draw(const VitHud *h, ImageCanvas img, VitMode_t mode,
                 const VisionDebug *d, const VisionResult_t *r)
{
    (void)d;
    if (!img.pixels || img.width != 188 || img.height != 120 || img.stride < img.width) return;
    if (mode != VIT_MODE_RESULT && mode != VIT_MODE_CALIB && mode != VIT_MODE_CHASSIS) return;
    for (int y = 0; y < 9; ++y) memset(img.pixels + y * img.stride, 32, img.width);

    if (mode == VIT_MODE_CALIB) {
        calibration_page(img, h);
    } else if (mode == VIT_MODE_CHASSIS) {
        chassis_page(img);
    } else if (r->obstacle_pct >= OBSTACLE_STOP_PCT) {
        label(img, 4, "OBSTACLE");
    } else if (!r->line_found) {
        label(img, 4, "LINE LOST");
#if TRACK_LINE_LOSS_TEST
        label(img, 68, "TEST");
#endif
    } else {
        /* 与 LAT 共用滤波后的横偏和居中滞回。弯道方向仍通过 ROAD 输出。 */
        label(img, 4, r->on_line ? "CENTER" :
                      r->lateral_error > 0 ? "LINE RIGHT" : "LINE LEFT");
        value(img, 68, "LAT", r->lateral_error);
        if (r->heading_valid) value(img, 132, "HEAD", r->heading_error);
    }
}
