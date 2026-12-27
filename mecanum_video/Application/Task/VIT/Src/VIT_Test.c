//
//

#include "VIT_Test.h"

#include <stdbool.h>

#include "MT9V034.h"
#include "cmsis_os.h"
#include "debug_log.h"

enum {
    CHECKER_SIZE = 16,
    SQUARE_SIZE = 12,
    FRAME_DELAY_TICKS = 100
};

/* 发布版已移除所有 Wi-Fi 名称、密码和电脑 IP。
 * 需要图传时在本目录新建 vit_wifi_local.h（已被 Git 忽略），详见 README。
 * 不要上传本地配置或含凭据的固件。 */
#if __has_include("vit_wifi_local.h")
#include "vit_wifi_local.h"
#else
#define VIT_WIFI_SSID     ""
#define VIT_WIFI_PASSWORD ""
#define VIT_TARGET_IP     ""
#endif

static const VideoVitConfig test_config = {
    .ssid = VIT_WIFI_SSID,
    .password = VIT_WIFI_PASSWORD,
    .target_ip = VIT_TARGET_IP,
    .target_port = 8086,
    .local_port = 6666,
};

static uint8_t frame_pixels[MT9V034_FRAME_BYTES];
static bool initialized;
static uint32_t frame_number;

static uint16_t square_position(uint32_t frame, uint16_t limit)
{
    /* Match the reference's extra frame at each edge before reversing. */
    const uint16_t period = (uint16_t)(2U * (limit + 1U));
    const uint16_t phase = (uint16_t)(frame % period);
    return phase <= limit ? phase : (uint16_t)(period - 1U - phase);
}

static void draw_row(uint8_t *pixels, uint16_t row, uint16_t square_x, uint16_t square_y)
{
    const uint16_t last_col = MT9V034_WIDTH - 1U;
    const uint16_t last_row = MT9V034_HEIGHT - 1U;
    const uint16_t diagonal = (uint16_t)((uint32_t)row * last_col / last_row);
    const bool square_row = row >= square_y && row < square_y + SQUARE_SIZE;

    for (uint16_t col = 0; col < MT9V034_WIDTH; ++col) {
        if (square_row && col >= square_x && col < square_x + SQUARE_SIZE) {
            pixels[col] = 0x10;
        } else if (row == 0U || row == last_row || col == 0U || col == last_col) {
            pixels[col] = 0xFF;
        } else if (row == MT9V034_HEIGHT / 2U || col == MT9V034_WIDTH / 2U) {
            pixels[col] = 0x80;
        } else if (col == diagonal || col == last_col - diagonal) {
            pixels[col] = 0x00;
        } else {
            pixels[col] = ((row / CHECKER_SIZE + col / CHECKER_SIZE) & 1U) ? 0x40 : 0xB0;
        }
    }
}

WifiSpiStatus VIT_Test_Init(void)
{
    initialized = false;
    frame_number = 0U;
    debug_log_vit_start();
    if (test_config.ssid[0] == '\0' || test_config.target_ip[0] == '\0') {
        debug_log_vit_init_result(VIDEO_VIT_INIT_CONFIG, WIFI_SPI_INVALID_ARGUMENT, NULL);
        return WIFI_SPI_INVALID_ARGUMENT;
    }

    WifiSpiVersion version = {0};
    VideoVitInitStage stage;
    const WifiSpiStatus status = video_vit_init_report(&test_config, &version, &stage);
    debug_log_vit_init_result(stage, status, &version);
    initialized = status == WIFI_SPI_OK;
    return status;
}

VideoVitStatus VIT_Test(void)
{
    osDelay(FRAME_DELAY_TICKS);
    if (!initialized) {
        return VIDEO_VIT_NOT_INITIALIZED;
    }

    const uint16_t square_x = square_position(frame_number, MT9V034_WIDTH - SQUARE_SIZE);
    const uint16_t square_y = square_position(frame_number, MT9V034_HEIGHT - SQUARE_SIZE);
    for (uint16_t row = 0; row < MT9V034_HEIGHT; ++row) {
        draw_row(frame_pixels + (size_t)row * MT9V034_WIDTH, row, square_x, square_y);
    }

    const VideoVitStatus status = video_vit_send_gray8(frame_pixels, MT9V034_WIDTH, MT9V034_HEIGHT, NULL);
    if (status == VIDEO_VIT_OK) {
        ++frame_number;
    }
    return status;
}
