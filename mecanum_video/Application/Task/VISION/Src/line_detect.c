#include "line_detect.h"
#include <math.h>

_Static_assert(SCAN_BOTTOM >= SCAN_NEAR && SCAN_NEAR > SCAN_MIDDLE &&
               SCAN_MIDDLE > SCAN_TOP && SCAN_TOP >= 0 && SCAN_STEP > 0, "Invalid ROI");
_Static_assert(SCAN_MARGIN >= 1 && LINE_BACKGROUND > 0, "Need background on both sides");

typedef struct { int min, typical, max; } WidthRange;
static const WidthRange widths[ZONE_COUNT] = LINE_WIDTHS;

typedef struct {
    const LinePoint_t *last, *old;
    float prediction;
    int steps;
} Search;

static float mean_gray(const uint8_t *row, int width, int first, int end)
{
    unsigned sum = 0;
    for (int i = first; i < end; ++i) sum += row[Vision_X(width, i)];
    return (float)sum / (end - first);
}

/* 胶带至少要有两条反向边缘。较暗一侧的背景决定可用对比度。 */
static float candidate_score(const LinePoint_t *p, const Search *search, float reference)
{
    float score = p->width_score + fminf(1, p->contrast / LINE_CONTRAST_GOOD);
    if (search->last) {
        float distance = fabsf(p->center - search->last->center);
        float radius = LINE_MAX_STEP * search->steps;
        if (distance > radius) return -INFINITY;
        score -= (distance + 2 * fabsf(p->center - search->prediction)) / radius;
        score -= fabsf((float)p->width - search->last->width) / search->last->width;
    }
    if (search->old) {
        score -= fabsf(p->center - search->old->center) / LINE_MAX_DRIFT;
    } else if (!search->last) {
        score -= fabsf(p->center - reference) / LINE_MAX_DRIFT;
    }
    return score;
}

/* 搜索区间限制左边缘；右边缘和背景采样始终受真实图像边界限制。 */
static bool scan_row(const uint8_t *row, int w, int begin, int end,
                     const Search *search, LinePoint_t *best)
{
    const WidthRange range = widths[LineDetect_Zone(best->y)];
    if (range.min < 1 || range.typical < range.min || range.max < range.typical) return false;
    float best_score = -INFINITY;
    for (int l = begin; l < end; ++l) {
        int fall = row[Vision_X(w, l - 1)] - row[Vision_X(w, l)];
        if (fall < LINE_EDGE_MIN) continue;
        for (int r = l + range.min - 1; r < l + range.max && r < w - SCAN_MARGIN; ++r) {
            int rise = row[Vision_X(w, r + 1)] - row[Vision_X(w, r)];
            if (rise < LINE_EDGE_MIN) continue;
            float gray = mean_gray(row, w, l, r + 1);
            if (gray > LINE_GRAY_MAX) continue;
            int first = l > LINE_BACKGROUND ? l - LINE_BACKGROUND : 0;
            int after = r + 1 + LINE_BACKGROUND;
            float left = mean_gray(row, w, first, l);
            float right = mean_gray(row, w, r + 1, after < w ? after : w);
            float contrast = fminf(left, right) - gray;
            if (contrast < LINE_CONTRAST_MIN) continue;

            int width = r - l + 1;
            LinePoint_t candidate = {
                .y = best->y, .left = l, .right = r, .width = width,
                .center = (l + r) * 0.5f, .gray = gray, .contrast = contrast,
                .width_score = fminf((float)width / range.typical, (float)range.typical / width),
                .valid = true
            };
            float score = candidate_score(&candidate, search, VISION_REF_X(w));
            if (score > best_score) {
                best_score = score;
                *best = candidate;
            }
        }
    }
    return best->valid;
}

/* 每条边独立取胶带内外的均值，避免斜穿横带时把亮侧当成暗侧的背景。 */
static int follow_edge(const uint8_t *row, int w, int expected, int dir, int n, float *diff)
{
    int best = -1;
    float score = -INFINITY;
    for (int x = expected - LINE_WEAK_RADIUS; x <= expected + LINE_WEAK_RADIUS; ++x) {
        int split = dir > 0 ? x : x + 1;
        if (split < n || split + n > w) continue;
        int jump = row[Vision_X(w, x-dir)] - row[Vision_X(w, x)];
        if (jump < LINE_DARK_EDGE && jump < LINE_WEAK_EDGE) continue;
        float a = mean_gray(row, w, split-n, split);
        float b = mean_gray(row, w, split, split+n);
        float bg = dir > 0 ? a : b, fg = dir > 0 ? b : a;
        bool dark = bg <= LINE_DARK_BG_MAX;
        if (jump < (dark ? LINE_DARK_EDGE : LINE_WEAK_EDGE)) continue;
        float threshold = dark ? fmaxf(LINE_DARK_CONTRAST, bg * LINE_DARK_RATIO) :
                                fminf(LINE_CONTRAST_MIN, fmaxf(LINE_WEAK_CONTRAST, bg * LINE_WEAK_RATIO));
        if (fg > LINE_GRAY_MAX || bg - fg < threshold) continue;
        float quality = jump - 1.5f * fabsf((float)(x - expected));
        if (quality > score) {
            best = x;
            score = quality;
            *diff = bg - fg;
        }
    }
    return best;
}

bool LineDetect_Follow(ImageView image, int y, const LinePoint_t *ref, LinePoint_t *out)
{
    if (!ref || !ref->valid || !out || !image.pixels || image.stride < image.width ||
        y < 0 || y >= image.height || ref->width < 3) return false;
    int w = image.width, n = ref->width < LINE_BACKGROUND ? ref->width : LINE_BACKGROUND;
    const uint8_t *row = image.pixels + (size_t)Vision_Y(image.height, y) * image.stride;
    float dl = 0, dr = 0;
    int l = follow_edge(row, w, ref->left, 1, n, &dl);
    if (l < 0) return false;
    int r = follow_edge(row, w, ref->right, -1, n, &dr);
    int width = r-l+1;
    WidthRange range = widths[LineDetect_Zone(y)];
    if (width < range.min || width > range.max ||
        fabsf((float)width - ref->width) > LINE_WEAK_RADIUS) return false;
    float gray = mean_gray(row, w, l, r+1);
    /* 两道互不相连的细暗边不能拼成一条实心胶带。 */
    float bg = fminf(mean_gray(row, w, l-n, l), mean_gray(row, w, r+1, r+1+n));
    float middle = mean_gray(row, w, l+width/3, r+1-width/3);
    float min_contrast = bg <= LINE_DARK_BG_MAX ? LINE_DARK_CONTRAST : LINE_WEAK_CONTRAST;
    if (gray > LINE_GRAY_MAX || bg - gray < min_contrast * 0.75f ||
        bg - middle < min_contrast * 0.5f) return false;
    *out = (LinePoint_t){
        .y=y, .left=l, .right=r, .width=width, .center=(l+r)*0.5f,
        .gray=gray, .contrast=fminf(dl,dr), .valid=true, .recovered=true,
        .width_score=fminf((float)width / range.typical, (float)range.typical / width)
    };
    return true;
}

void LineDetect_Process(ImageView image, const LinePoint_t *history, LinePoint_t *rows)
{
    if (!rows) return;
    int last = -1, previous = -1;
    int w = image.width;
    for (int i = 0; i < SCAN_COUNT; ++i) {
        int y = SCAN_BOTTOM - i * SCAN_STEP;
        LinePoint_t *p = &rows[i];
        *p = (LinePoint_t){.y = y};
        if (!image.pixels || image.stride < w || y >= image.height || w <= 2 * SCAN_MARGIN)
            continue;
        const uint8_t *row = image.pixels + (size_t)Vision_Y(image.height, y) * image.stride;
        Search s = {.steps = i - last};
        if (history && history[i].valid) s.old = &history[i];
        if (last >= 0 && s.steps <= LINE_MAX_GAP + 1) {
            s.last = &rows[last];
            s.prediction = s.last->center;
            if (previous >= 0 && last - previous <= LINE_MAX_GAP + 1) {
                float slope = (s.last->center - rows[previous].center) / (last - previous);
                s.prediction += slope * s.steps;
            }
        }
        int begin = SCAN_MARGIN, end = w - SCAN_MARGIN;
        if (s.old || s.last) {
            int x = (int)(s.last ? s.prediction : s.old->center);
            if (x < begin) x = begin;
            if (x >= end) x = end - 1;
            if (x - LINE_LOCAL_RADIUS > begin) begin = x - LINE_LOCAL_RADIUS;
            if (x + LINE_LOCAL_RADIUS < end) end = x + LINE_LOCAL_RADIUS;
        }
        if (!scan_row(row, w, begin, end, &s, p)) {
            /* 优先跟随本帧连续实测点。帧底没有起点时借用上一帧同一行。 */
            const LinePoint_t *ref = s.last && s.steps == 1 ? s.last : s.old;
            if (ref && LineDetect_Follow(image, y, ref, p) && s.last &&
                fabsf(p->center - s.last->center) > LINE_MAX_STEP * s.steps)
                *p = (LinePoint_t){.y=y};
            /* 局部失败才扩展，仅扫描尚未查过的左边缘。 */
            if (!p->valid && (begin > SCAN_MARGIN || end < w - SCAN_MARGIN)) {
                LinePoint_t right = {.y = y};
                scan_row(row, w, SCAN_MARGIN, begin, &s, p);
                if (scan_row(row, w, end, w - SCAN_MARGIN, &s, &right) &&
                    (!p->valid || candidate_score(&right, &s, VISION_REF_X(w)) >
                                  candidate_score(p, &s, VISION_REF_X(w)))) *p = right;
            }
        }
        if (p->valid) {
            previous = last;
            last = i;
        } else if (s.last && s.steps <= LINE_MAX_GAP && s.prediction >= 0 && s.prediction < w) {
            p->center = s.prediction;
            p->predicted = true; /* 仅供显示，不进入拟合和有效行计数 */
        }
    }
    /* 近段整片变暗时，从上方连续两行反向补搜。无实测边缘即停止传播。 */
    for (int i = SCAN_COUNT - 3; i >= 0; --i) {
        const LinePoint_t *a = &rows[i+1], *b = &rows[i+2];
        if (!rows[i].valid && a->valid && b->valid &&
            fabsf(a->center - b->center) <= LINE_MAX_STEP)
            LineDetect_Follow(image, rows[i].y, a, &rows[i]);
    }
}
