#include "obstacle.h"
#include "line_detect.h"
#include <stdlib.h>

/* 4×4 块均值，逐行处理。188×120 下只需保留 30 个灰度值。 */
enum { CELL = 4, COLS = OBSTACLE_WIDTH / CELL, ROWS = OBSTACLE_HEIGHT / CELL };
/* 两个检测器只读原图，允许远段和障碍区重叠。预留底部一行块采样地面。 */
_Static_assert(OBSTACLE_WIDTH % 8 == 0 && OBSTACLE_HEIGHT % CELL == 0 &&
               OBSTACLE_TOP >= 0 && OBSTACLE_TOP + OBSTACLE_HEIGHT + CELL <= SCAN_BOTTOM + 1,
               "Invalid obstacle or ground sampling bounds");
_Static_assert(OBSTACLE_CLEAR_PCT < OBSTACLE_STOP_PCT && OBSTACLE_STOP_PCT <= 100,
               "Invalid obstacle thresholds");

static int mean(ImageView img, int x, int y, int width)
{
    unsigned sum = 0;
    for (int j = 0; j < CELL; ++j) {
        const uint8_t *row = img.pixels + (size_t)Vision_Y(img.height, y+j) * img.stride;
        for (int i = 0; i < width; ++i) sum += row[Vision_X(img.width, x+i)];
    }
    return (int)(sum / (CELL * width));
}

/* 清障需要重新看到窄暗带及两侧亮地面，防止满屏遮挡被当成空路。 */
static bool tape_visible(const uint8_t *row)
{
    for (int i = 1; i < COLS-1; ++i) {
        if (row[i] > LINE_GRAY_MAX || row[i-1] - row[i] < LINE_EDGE_MIN) continue;
        for (int j = i; j < COLS-1 && j-i < 7; ++j) {
            if (row[j] > LINE_GRAY_MAX) break;
            if (row[j+1] - row[j] >= LINE_EDGE_MIN) return true;
        }
    }
    return false;
}

/* 分块检测需要 4 个块行，循迹区与障碍区却只重叠 10 个像素行。
   复核从近段连续延伸到障碍区内的双边缘。仅看见车头前的一小段线不够。 */
static bool track_enters_roi(const LinePoint_t *track, int x0)
{
    if (!track) return false;
    unsigned inside = 0, near = 0, gap = 0;
    for (int i = 0; i < SCAN_COUNT; ++i) {
        const LinePoint_t *p = &track[i];
        if (!p->valid) {
            if (near && ++gap > LINE_MAX_GAP) break;
            continue;
        }
        gap = 0;
        if (p->y >= SCAN_NEAR) ++near;
        if (p->y >= OBSTACLE_TOP && p->y < OBSTACLE_TOP + OBSTACLE_HEIGHT &&
            p->left >= x0 && p->right < x0 + OBSTACLE_WIDTH)
            ++inside;
    }
    return near >= LINE_MIN_NEAR && inside >= OBSTACLE_PATH_ROWS;
}

typedef struct {
    int top, bottom;    /* [top, bottom) */
    unsigned area;
    bool full_width;
} DarkBlock;

/* 超宽暗块必须上下都有亮地面，且胶带能从近侧逐行穿到远侧。
   直接读取原图，不能用预测点或仅在暗块下方看到线的 PATH 代替。 */
static bool crosses_band(ImageView img, const LinePoint_t *track, DarkBlock block)
{
    if (!track || !block.full_width || block.bottom - block.top > FLOOR_BAND_MAX_HEIGHT ||
        block.top < 2*CELL || block.bottom + 2*CELL > img.height) return false;
    int above = block.top - 2*CELL, below = block.bottom + CELL;
    int middle = (block.top + block.bottom - CELL) / 2;
    int left = mean(img, 4, middle, 12) + OBSTACLE_CONTRAST;
    int right = mean(img, img.width-16, middle, 12) + OBSTACLE_CONTRAST;
    if (mean(img, 4, below, 12) < left || mean(img, img.width-16, below, 12) < right)
        return false;
    /* 横带刚进入检测区时，远侧亮地面可能还在 ROI 上方。向上追到边界为止。 */
    while (mean(img, 4, above, 12) < left || mean(img, img.width-16, above, 12) < right) {
        if (block.top != OBSTACLE_TOP || above < CELL ||
            block.bottom - above > FLOOR_BAND_MAX_HEIGHT) return false;
        above -= CELL;
    }
    /* 起点须在横带近侧的正常地面上，不能用暗块内部新出现的暗纹起步。 */
    const LinePoint_t *start = NULL;
    for (int i = SCAN_COUNT-1; i >= 0; --i) {
        if (track[i].y >= below && track[i].valid && !track[i].recovered) {
            start = &track[i];
            break;
        }
    }
    if (!start) return false;
    LinePoint_t ref = *start;
    for (int y = start->y-1; y >= above; --y) {
        LinePoint_t p;
        if (!LineDetect_Follow(img, y, &ref, &p) ||
            abs((int)p.width - ref.width) > 2 || p.gray > start->gray + OBSTACLE_CONTRAST)
            return false;
        ref = p;
    }
    return ref.contrast >= LINE_CONTRAST_MIN;
}

/* 按完整暗块判别，剔除横带时保留其他独立障碍物的面积。 */
static void finish_block(ImageView img, const LinePoint_t *track, DarkBlock block,
                         unsigned *best, bool *floor_band)
{
    if (block.bottom - block.top < OBSTACLE_MIN_HEIGHT) return;
    if (crosses_band(img, track, block)) {
        *floor_band = true;
    } else if (block.area > *best) {
        *best = block.area;
    }
}

uint8_t Obstacle_Measure(ImageView img, const LinePoint_t *track,
                         bool *forward_line, bool *floor_band)
{
    if (!forward_line || !floor_band) return 0;
    *forward_line = false;
    *floor_band = false;
    if (!img.pixels || img.stride < img.width || img.width < OBSTACLE_WIDTH + 32 ||
        img.height < OBSTACLE_TOP + OBSTACLE_HEIGHT + CELL) return 0;

    int x0 = (img.width - OBSTACLE_WIDTH) / 2;
    int prev_l = 0, prev_r = 0;
    unsigned best = 0, tape_rows = 0;
    DarkBlock block = {0};
    /* 从近向远扫描。过宽的箱体会遮住两侧，用底边下方的亮地面补充参考。 */
    int below_y = OBSTACLE_TOP + OBSTACLE_HEIGHT;
    int below_l = mean(img, 4, below_y, 12), below_r = mean(img, img.width-16, below_y, 12);
    int near_floor = below_l < below_r ? below_l : below_r;
    int floor_ref = 0;
    for (int k = ROWS-1; k >= 0; --k) {
        int y = OBSTACLE_TOP + k * CELL;
        uint8_t row[COLS];
        for (int i = 0; i < COLS; ++i)
            row[i] = (uint8_t)mean(img, x0 + i*CELL, y, CELL);
        if (k >= ROWS/2 && tape_visible(row)) ++tape_rows;

        /* 灰度相机只判断棕色矩形比浅色路面暗，不把反光白块作为障碍。 */
        int a = mean(img, 4, y, 12), b = mean(img, img.width-16, y, 12);
        if (below_l-a >= OBSTACLE_CONTRAST && below_r-b >= OBSTACLE_CONTRAST)
            floor_ref = near_floor;
        if (a > floor_ref-OBSTACLE_CONTRAST || b > floor_ref-OBSTACLE_CONTRAST) floor_ref = 0;
        below_l = a;
        below_r = b;
        int dark = (floor_ref ? floor_ref : (a < b ? a : b)) - OBSTACLE_CONTRAST;
        int mid = COLS / 2;
        int l = mid, r = mid;
        while (l > 0 && row[l-1] <= dark) --l;
        while (r < COLS && row[r] <= dark) ++r;
        /* 中线两边均需覆盖至少 16 px，避免侧边物体与中央黑线粘连。 */
        bool wide = (r-l)*CELL >= OBSTACLE_MIN_WIDTH && l <= mid-4 && r >= mid+4;
        if (block.area && (!wide || abs(l-prev_l) > 2 || abs(r-prev_r) > 2)) {
            finish_block(img, track, block, &best, floor_band);
            block = (DarkBlock){0};
        }
        if (!wide) continue;
        if (!block.area) {
            block.bottom = y + CELL;
            block.full_width = true;
        }
        block.top = y;
        block.full_width = block.full_width && floor_ref && l == 0 && r == COLS;
        block.area += r-l;
        prev_l = l;
        prev_r = r;
    }
    finish_block(img, track, block, &best, floor_band);
    /* 补充判据只在没有残余矩形时使用，不能抵消任何障碍物面积。 */
    *forward_line = tape_rows >= 4 || (!best && track_enters_roi(track, x0));
    return (uint8_t)(100U * best / (COLS * ROWS));
}
