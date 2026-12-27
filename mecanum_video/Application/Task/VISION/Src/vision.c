#include "vision.h"
#include "lpf.h"
#include "obstacle.h"

typedef struct {
    LowPassFilter1p_Info_TypeDef lpf;
    uint32_t tick;
} Channel;

static struct {
    bool tracking, centered;
    uint32_t last_valid;
    LinePoint_t history[SCAN_COUNT];
    ImagePoint direction[ZONE_COUNT];
    Channel lateral, heading, curve;
} state;

void Vision_Reset(void)
{
    memset(&state, 0, sizeof state);
}

void Vision_Init(void)
{
    Vision_Reset();
}

/* 每路按自身最近一次有效观测计时，丢失太久时首个样本直接置位。 */
static float filter(Channel *ch, float input, float tau, uint32_t now)
{
    uint32_t dt = now - ch->tick;
    if (!ch->lpf.Initialized || dt >= VISION_RESET_MS)
        LowPassFilter1p_Init(&ch->lpf, tau, 1);
    else
        ch->lpf.frame_period = dt ? (float)dt : 1;
    ch->tick = now;
    return LowPassFilter1p_Update(&ch->lpf, input);
}

static float wrap_deg(float angle)
{
    if (angle > 180) angle -= 360;
    if (angle < -180) angle += 360;
    return angle;
}

static void fit_zone(VisionDebug *d, int zone, int height)
{
    ImagePoint points[SCAN_COUNT];
    unsigned n = 0;
    for (int i = 0; i < SCAN_COUNT; ++i) {
        const LinePoint_t *p = &d->points[i];
        if (p->valid && LineDetect_Zone(p->y) == zone)
            points[n++] = (ImagePoint){p->center, height - 1 - p->y};
    }
    d->counts[zone] = n;
    ImagePCA *fit = &d->fit[zone];
    if (!Image_PCA(points, n, &state.direction[zone], fit)) return;
    fit->valid = n >= PCA_MIN_POINTS && fit->confidence >= PCA_MIN_CONFIDENCE;
    if (!fit->valid) return;
    /* 主轴先按历史定向，再用近到远的正 U 方向消除正负二义性。 */
    if (fit->major.y < 0 || (fit->major.y == 0 &&
        fit->major.x * (points[n - 1].x - points[0].x) < 0)) {
        fit->major.x *= -1;
        fit->major.y *= -1;
        fit->minor = (ImagePoint){-fit->major.y, fit->major.x};
    }
    d->heading[zone] = atan2f(fit->major.x, fit->major.y) * RadiansToDegrees;
}

/* 长断口之外即使另有可拟合的暗条，也不能把它当作当前路径的弯道。 */
static bool connected_to_far(const VisionDebug *d)
{
    unsigned gap = 0;
    bool started = false;
    for (int i = 0; i < SCAN_COUNT; ++i) {
        const LinePoint_t *p = &d->points[i];
        if (p->valid) {
            if (gap > LINE_MAX_GAP) return false;
            started = true;
            gap = 0;
        } else if (started) {
            ++gap;
        }
    }
    return true;
}

static void measure(VisionDebug *d, VisionResult_t *r, int height)
{
    float weights = 0, width_score = 0, history_score = 0;
    unsigned adjacent = 0, matches = 0, near_rows = 0;
    for (int i = 0; i < SCAN_COUNT; ++i) {
        const LinePoint_t *p = &d->points[i];
        if (p->y >= SCAN_NEAR) ++near_rows;
        if (!p->valid) continue;
        ++d->rows;
        if (p->recovered) ++d->recovered_rows;
        if (i && d->points[i - 1].valid) ++adjacent;
        d->mean_width += p->width;
        d->mean_contrast += p->contrast;
        width_score += p->width_score;
        if (p->y >= SCAN_NEAR) {
            float weight = 1 + (p->y - SCAN_NEAR) / (float)SCAN_STEP;
            weights += weight;
            d->near_x += weight * p->center;
        }
        if (state.tracking && state.history[i].valid) {
            ++matches;
            history_score += fmaxf(0, 1 - fabsf(p->center - state.history[i].center) / LINE_MAX_DRIFT);
        }
    }
    if (!d->rows) return;
    if (weights > 0) d->near_x /= weights;
    d->mean_width /= d->rows;
    d->mean_contrast /= d->rows;
    for (int z = 0; z < ZONE_COUNT; ++z) fit_zone(d, z, height);

    /* 七项归一化等权评价，近端行数和总行数另设硬门限。 */
    float coverage = (float)d->rows / SCAN_COUNT;
    float near = (float)d->counts[NEAR_ZONE] / near_rows;
    float continuity = d->rows > 1 ? (float)adjacent / (d->rows - 1) : 0;
    float contrast = fminf(1, d->mean_contrast / LINE_CONTRAST_GOOD);
    float history = matches ? history_score / matches : 1;
    float direction = d->fit[NEAR_ZONE].valid ? d->fit[NEAR_ZONE].confidence : 0;
    r->confidence = (coverage + near + continuity + width_score / d->rows +
                     contrast + history + direction) / 7;
    r->line_found = d->rows >= LINE_MIN_ROWS && d->counts[NEAR_ZONE] >= LINE_MIN_NEAR &&
                    r->confidence >= LINE_MIN_SCORE;
}

VisionResult_t Vision_Process(ImageView image, uint32_t frame_id, uint32_t timestamp_ms,
                              VisionDebug *d)
{
    VisionResult_t r = {.frame_id = frame_id, .timestamp_ms = timestamp_ms};
    if (!d) return r;
    memset(d, 0, sizeof *d);
    if (state.tracking && timestamp_ms - state.last_valid >= VISION_RESET_MS) Vision_Reset();
    if (!image.pixels || image.height <= SCAN_BOTTOM || image.stride < image.width) return r;
    LineDetect_Process(image, state.tracking ? state.history : NULL, d->points);
    measure(d, &r, image.height);
    /* 丢线时仍检测障碍。只有本帧近段有效时才允许核验地面横带。 */
    const LinePoint_t *track = r.line_found && d->fit[NEAR_ZONE].valid ? d->points : NULL;
    r.obstacle_pct = Obstacle_Measure(image, track, &r.forward_line, &r.floor_band);
    if (!r.line_found) {
        state.centered = false;
        return r;
    }

    r.lateral_error = filter(&state.lateral, d->near_x - VISION_REF_X(image.width),
                             LAT_TAU_MS, timestamp_ms);
    float distance = fabsf(r.lateral_error);
    state.centered = state.centered ? distance <= CENTER_LEAVE_PX : distance < CENTER_ENTER_PX;
    r.on_line = state.centered;
    r.road_type = VISION_UNKNOWN;
    r.heading_valid = d->fit[NEAR_ZONE].valid;
    if (r.heading_valid)
        r.heading_error = filter(&state.heading, d->heading[NEAR_ZONE] - VISION_HEADING_OFFSET_DEG, HEADING_TAU_MS, timestamp_ms);
    r.curve_valid = r.heading_valid && d->fit[FAR_ZONE].valid && connected_to_far(d);
    if (r.curve_valid) {
        float angle = wrap_deg(d->heading[FAR_ZONE] - d->heading[NEAR_ZONE]);
        r.curve_angle = filter(&state.curve, angle, CURVE_TAU_MS, timestamp_ms);
        r.road_type = r.curve_angle > CURVE_THRESHOLD_DEG ? VISION_RIGHT_CURVE :
                      r.curve_angle < -CURVE_THRESHOLD_DEG ? VISION_LEFT_CURVE : VISION_STRAIGHT;
    }
    state.tracking = true;
    state.last_valid = timestamp_ms;
    memcpy(state.history, d->points, sizeof state.history);
    for (int z = 0; z < ZONE_COUNT; ++z)
        if (d->fit[z].valid) state.direction[z] = d->fit[z].major;
    return r;
}
