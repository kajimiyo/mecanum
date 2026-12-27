#ifndef VISION_CONFIG_H
#define VISION_CONFIG_H

/* 坐标使用校正后的图像，左上为原点。翻转同时作用于采样和叠图映射。 */
#define VISION_FLIP_X 0
#define VISION_FLIP_Y 0
#define VISION_CENTER_OFFSET 0.0f
#ifndef VISION_HEADING_OFFSET_DEG
#define VISION_HEADING_OFFSET_DEG 0.0f
#endif
#define VIT_CALIB_SAMPLES 100U
#define VIT_CALIB_MIN_ROWS 26U
#define VIT_CALIB_MIN_CONF 0.80f
#define VIT_CALIB_MAX_LAT_STD 1.5f
#define VIT_CALIB_MAX_HEAD_STD 2.0f
#define VIT_BUTTONS_ENABLED 1
#define VISION_REF_X(w) (((w) - 1) * 0.5f + VISION_CENTER_OFFSET)
#define SCAN_BOTTOM 114
/* 向上扩到可见地面，近段多取 3 行，减少底部反光对航向的影响。 */
#define SCAN_NEAR 102
#define SCAN_MIDDLE 93
#define SCAN_TOP 76
#define SCAN_STEP 1
#define SCAN_COUNT ((SCAN_BOTTOM - SCAN_TOP) / SCAN_STEP + 1)
#define SCAN_MARGIN 1

/* 前方矩形检测区。百分比以该区域为分母，不是整幅画面。 */
#define OBSTACLE_WIDTH       120
#define OBSTACLE_HEIGHT       64
#define OBSTACLE_TOP          22
#define OBSTACLE_CONTRAST     12   /* 相对同一行左右背景的最小灰度差 */
#define OBSTACLE_MIN_WIDTH    48
#define OBSTACLE_MIN_HEIGHT   16
#define OBSTACLE_STOP_PCT     30U
#define OBSTACLE_CLEAR_PCT    15U
#define OBSTACLE_CLEAR_MS   1000U
#define OBSTACLE_PATH_ROWS     8U  /* 循迹线进入障碍区的最少实测行数，默认重叠 10 行 */
#define FLOOR_BAND_MAX_HEIGHT 40  /* 过高或看不全上下地面的暗块仍按障碍处理 */

/* 近、中、远三段的最小、典型、最大胶带宽度，单位 px。 */
/* 固定机位样图各段最宽约 42、30、22 px，上限留约 20% 余量。 */
#define LINE_WIDTHS {{5,36,50}, {4,27,36}, {3,20,27}}
#define LINE_BACKGROUND 4
#define LINE_EDGE_MIN 12
#define LINE_CONTRAST_MIN 22.0f
/* 仅限已知胶带边缘附近的二次搜索，正常扫描仍用上方固定阈值。 */
#define LINE_WEAK_RADIUS 4
#define LINE_WEAK_EDGE 3
#define LINE_WEAK_CONTRAST 8.0f
#define LINE_WEAK_RATIO 0.30f
/* 紫色横带在灰度图中接近胶带。仅在该侧背景很暗时使用。 */
#define LINE_DARK_BG_MAX 36.0f
#define LINE_DARK_EDGE 2
#define LINE_DARK_CONTRAST 5.0f
#define LINE_DARK_RATIO 0.22f
#define LINE_CONTRAST_GOOD 55.0f
#define LINE_GRAY_MAX 76.0f
#define LINE_LOCAL_RADIUS 24
#define LINE_MAX_STEP 9.0f
#define LINE_MAX_GAP 3
#define LINE_MAX_DRIFT 24.0f
#define LINE_MIN_ROWS 8
#define LINE_MIN_NEAR 4
#define LINE_MIN_SCORE 0.55f
#define PCA_MIN_POINTS 4
#define PCA_MIN_CONFIDENCE 0.62f
#define CURVE_THRESHOLD_DEG 10.0f
#define CENTER_ENTER_PX 4.0f
#define CENTER_LEAVE_PX 7.0f
#define VISION_RESET_MS 160U
#define LAT_TAU_MS 35.0f
#define HEADING_TAU_MS 45.0f
#define CURVE_TAU_MS 60.0f

#define CONTROL_PERIOD_MS 10U
#define VISION_TIMEOUT_MS 100U
#define VIT_MAX_FPS 15U
#define VIT_DEFAULT_MODE VIT_MODE_RESULT
#define VIT_BINARY_MAX 65
#define VISION_LOG_DETAIL 1
#endif
