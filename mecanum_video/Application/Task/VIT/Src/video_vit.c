#include "video_vit.h"

#include <stdatomic.h>
#include <string.h>

#include "main.h"
#include "image_draw.h"
#include "vit_hud.h"
#include <math.h>

enum { VIT_FREE, VIT_WRITING, VIT_READY, VIT_SENDING };
static atomic_uint buffer_state, sent, skipped, failed;
static atomic_bool online, restart;
static VitHud hud;
static _Atomic VitMode_t mode = VIT_DEFAULT_MODE;
_Static_assert(VIT_MAX_FPS > 0 && VIT_MAX_FPS <= 1000, "Invalid VIT frame rate");

/* Pack all rows into this AXI SRAM buffer before sending. */
static uint8_t send_pixels[MT9V034_FRAME_BYTES]
    __attribute__((section(".image_buffers"), aligned(32)));
static atomic_flag vit_lock = ATOMIC_FLAG_INIT;
static enum {
    STREAM_UNINITIALIZED,
    STREAM_OPEN,
    STREAM_NEEDS_CLOSE,
    STREAM_NEEDS_OPEN
} stream_state;
static struct {
    char target_ip[sizeof("255.255.255.255")];
    uint16_t target_port;
    uint16_t local_port;
} endpoint;

WifiSpiStatus video_vit_init(const VideoVitConfig *config, WifiSpiVersion *version)
{
    return video_vit_init_report(config, version, NULL);
}

WifiSpiStatus video_vit_init_report(const VideoVitConfig *config, WifiSpiVersion *version,
                                    VideoVitInitStage *stage)
{
    VideoVitInitStage unreported_stage;
    if (stage == NULL) {
        stage = &unreported_stage;
    }
    *stage = VIDEO_VIT_INIT_CONFIG;
    if (config == NULL) {
        return WIFI_SPI_INVALID_ARGUMENT;
    }
    if (__get_IPSR() != 0U) {
        return WIFI_SPI_INVALID_CONTEXT;
    }
    if (atomic_flag_test_and_set_explicit(&vit_lock, memory_order_acquire)) {
        return WIFI_SPI_BUSY;
    }

    online = false;
    *stage = VIDEO_VIT_INIT_RESET;
    WifiSpiStatus status = wifi_spi_reset();
    if (status == WIFI_SPI_OK) {
        *stage = VIDEO_VIT_INIT_VERSION;
        status = wifi_spi_probe_version(version);
    }
    if (status == WIFI_SPI_OK) {
        *stage = VIDEO_VIT_INIT_JOIN;
        status = wifi_spi_join(config->ssid, config->password);
    }
    if (status == WIFI_SPI_OK) {
        *stage = VIDEO_VIT_INIT_TCP;
        status = wifi_spi_open_tcp(config->target_ip, config->target_port, config->local_port);
    }
    stream_state = STREAM_UNINITIALIZED;
    if (status == WIFI_SPI_OK) {
        strcpy(endpoint.target_ip, config->target_ip);
        endpoint.target_port = config->target_port;
        endpoint.local_port = config->local_port;
        stream_state = STREAM_OPEN;
        *stage = VIDEO_VIT_INIT_COMPLETE;
        online = true;
    }
    atomic_flag_clear_explicit(&vit_lock, memory_order_release);
    return status;
}

static VideoVitStatus ensure_stream(WifiSpiStatus *transport_status)
{
    if (stream_state == STREAM_UNINITIALIZED) {
        return VIDEO_VIT_NOT_INITIALIZED;
    }
    if (stream_state == STREAM_OPEN) {
        return VIDEO_VIT_OK;
    }

    /* A partial frame leaves the receiver expecting pixels on the old stream. */
    WifiSpiStatus status = WIFI_SPI_OK;
    if (stream_state == STREAM_NEEDS_CLOSE) {
        status = wifi_spi_close_socket();
        if (status == WIFI_SPI_OK) {
            stream_state = STREAM_NEEDS_OPEN;
        }
    }
    if (status == WIFI_SPI_OK) {
        status = wifi_spi_open_tcp(endpoint.target_ip, endpoint.target_port, endpoint.local_port);
    }
    if (status == WIFI_SPI_OK) {
        stream_state = STREAM_OPEN;
        return VIDEO_VIT_OK;
    }
    if (transport_status != NULL) {
        *transport_status = status;
    }
    return VIDEO_VIT_CONNECTION_FAILED;
}

static VideoVitStatus send_gray8(const uint8_t *pixels, uint16_t width, uint16_t height,
                                WifiSpiStatus *transport_status)
{
    /* Seekfree Assistant camera packet. 0x40 is MT9V03X with pixels and zero boundaries. */
    const uint8_t header[] = {
        0xAA, 0x02, 0x40, 0x08,
        (uint8_t)width, (uint8_t)(width >> 8),
        (uint8_t)height, (uint8_t)(height >> 8)
    };
    WifiSpiStatus status = wifi_spi_send(header, sizeof(header));
    if (status != WIFI_SPI_OK) {
        stream_state = STREAM_NEEDS_CLOSE;
        if (transport_status != NULL) {
            *transport_status = status;
        }
        return VIDEO_VIT_HEADER_FAILED;
    }

    status = wifi_spi_send(pixels, (size_t)width * height);
    if (status != WIFI_SPI_OK) {
        stream_state = STREAM_NEEDS_CLOSE;
        if (transport_status != NULL) {
            *transport_status = status;
        }
        return VIDEO_VIT_PIXELS_FAILED;
    }
    return VIDEO_VIT_OK;
}

void video_vit_set_mode(VitMode_t value)
{
    if ((unsigned)value > VIT_MODE_CHASSIS) return;
    if (value == VIT_MODE_CALIB) restart = true;
    mode = value;
}

/* Poll at 10 ms. Learn idle polarity on boot, debounce both transitions. */
void video_vit_buttons(bool key1, bool key2)
{
    static unsigned idle, candidate, stable, ticks;
    static bool initialized;
    unsigned pins = (unsigned)key1 | ((unsigned)key2 << 1);
    if (pins != candidate) { candidate = pins; ticks = 0; }
    if (ticks >= 4 || ++ticks < 4) return;
    if (!initialized) {
        idle = stable = pins;
        initialized = true;
        return;
    }
    unsigned pressed = (pins ^ idle) & (pins ^ stable);
    stable = pins;
    if (pressed & 1U)
        video_vit_set_mode(mode == VIT_MODE_CALIB ? VIT_MODE_RESULT : VIT_MODE_CALIB);
    else if (pressed & 2U) {
        if (mode == VIT_MODE_CALIB) restart = true;
        else video_vit_set_mode(mode == VIT_MODE_CHASSIS ? VIT_MODE_RESULT : VIT_MODE_CHASSIS);
    }
}

VitMode_t video_vit_get_mode(void)
{
    return mode;
}

VitStats video_vit_stats(void)
{
    return (VitStats){sent, skipped, failed, online};
}

/* 将校正坐标映射回 RAW 的实际像素，所有绘制只写 send_pixels。 */
static void overlay(ImageCanvas img, VitMode_t selected, const VisionDebug *d)
{
    bool all = selected == VIT_MODE_RESULT || selected == VIT_MODE_CALIB || selected == VIT_MODE_CHASSIS;
    if (all) {
        int x = Vision_X(img.width, (int)lroundf(VISION_REF_X(img.width)));
        Image_DrawLine(img, x, 0, x, img.height - 1, 128);
        const int marks[] = {SCAN_BOTTOM, SCAN_NEAR, SCAN_MIDDLE, SCAN_TOP};
        for (unsigned i = 0; i < sizeof marks / sizeof marks[0]; ++i) {
            int y = Vision_Y(img.height, marks[i]);
            Image_DrawLine(img, 0, y, 9, y, 0);
            Image_DrawLine(img, img.width - 10, y, img.width - 1, y, 255);
        }
    }
    if (all || selected == VIT_MODE_PCA) {
        for (int z = 0; z < ZONE_COUNT; ++z) {
            const ImagePCA *f = &d->fit[z];
            if (!f->valid) continue;
            int x = lroundf(f->center.x), y = img.height - 1 - lroundf(f->center.y);
            int dx = lroundf(13 * f->major.x), dy = lroundf(13 * f->major.y);
            Image_DrawLine(img, Vision_X(img.width, x - dx), Vision_Y(img.height, y + dy),
                           Vision_X(img.width, x + dx), Vision_Y(img.height, y - dy), 185);
        }
    }
    for (int i = 0; i < SCAN_COUNT; ++i) {
        const LinePoint_t *p = &d->points[i];
        int y = Vision_Y(img.height, p->y);
        if ((all || selected == VIT_MODE_EDGE) && p->valid) {
            Image_DrawPixel(img, Vision_X(img.width, p->left), y, 255);
            Image_DrawPixel(img, Vision_X(img.width, p->right), y, 255);
        }
        if ((all || selected == VIT_MODE_CENTER) && (p->valid || p->predicted))
            Image_DrawCross(img, Vision_X(img.width, lroundf(p->center)), y,
                            p->valid ? 1 : 0, p->valid ? 255 : 96);
    }
    if (all && d->counts[NEAR_ZONE])
        Image_DrawCross(img, Vision_X(img.width, lroundf(d->near_x)),
                        Vision_Y(img.height, SCAN_BOTTOM), 4, 255);
}

/* 只有视觉线程提交。原子状态发布同时保证像素写入对发送任务可见。 */
bool video_vit_submit(const MT9V034_Frame *frame, const VisionDebug *debug, const VisionResult_t *result)
{
    static uint32_t last;
    static bool submitted;
    const uint32_t now = HAL_GetTick();
    const VitMode_t selected = mode;
    /* Sample once per processed frame, independently of the WiFi rate limit. */
    if (frame && debug && result && frame->frame_id == result->frame_id)
        VitHud_Update(&hud, selected, debug, result, now, atomic_exchange(&restart, false));
    unsigned expected = VIT_FREE;
    if (selected == VIT_MODE_OFF || !online || !frame || !frame->pixels ||
        frame->width != MT9V034_WIDTH || frame->height != MT9V034_HEIGHT ||
        frame->stride < frame->width ||
        (submitted && now - last < (1000U + VIT_MAX_FPS - 1U) / VIT_MAX_FPS) ||
        !atomic_compare_exchange_strong(&buffer_state, &expected, VIT_WRITING)) {
        ++skipped;
        return false;
    }
    if (selected == VIT_MODE_BINARY) {
        ImageView src = {frame->pixels, frame->width, frame->height, frame->stride};
        Image_Threshold(src, send_pixels, frame->width, NULL, 0, VIT_BINARY_MAX, 255, 0);
    } else {
        for (size_t y = 0; y < frame->height; ++y)
            memcpy(send_pixels + y * frame->width, frame->pixels + y * frame->stride, frame->width);
        if (selected != VIT_MODE_RAW && debug)
            overlay((ImageCanvas){send_pixels, frame->width, frame->height, frame->width}, selected, debug);
    }
    if ((selected == VIT_MODE_RESULT || selected == VIT_MODE_CALIB || selected == VIT_MODE_CHASSIS) && debug && result)
        VitHud_Draw(&hud, (ImageCanvas){send_pixels, frame->width, frame->height, frame->width},
                    selected, debug, result);
    last = now;
    submitted = true;
    buffer_state = VIT_READY;
    return true;
}

VideoVitStatus video_vit_send_frame(WifiSpiStatus *transport_status)
{
    unsigned expected = VIT_READY;
    if (!atomic_compare_exchange_strong(&buffer_state, &expected, VIT_SENDING))
        return VIDEO_VIT_NO_FRAME;
    VideoVitStatus status = VIDEO_VIT_NO_FRAME;
    if (mode != VIT_MODE_OFF) {
        status = video_vit_send_gray8(send_pixels, MT9V034_WIDTH, MT9V034_HEIGHT, transport_status);
        if (status == VIDEO_VIT_OK) {
            ++sent;
        } else {
            online = false;
            ++failed;
        }
    } else {
        ++skipped;
    }
    /* SPI 同步调用已返回，DMA 尾段使用驱动自有缓冲区。 */
    buffer_state = VIT_FREE;
    return status;
}

VideoVitStatus video_vit_send_gray8(const uint8_t *pixels, uint16_t width, uint16_t height,
                                   WifiSpiStatus *transport_status)
{
    if (__get_IPSR() != 0U) {
        return VIDEO_VIT_INVALID_CONTEXT;
    }
    const size_t pixel_count = (size_t)width * height;
    if (pixels == NULL || pixel_count == 0U || pixel_count > sizeof(send_pixels)) {
        return VIDEO_VIT_INVALID_FRAME;
    }
    if (atomic_flag_test_and_set_explicit(&vit_lock, memory_order_acquire)) {
        return VIDEO_VIT_BUSY;
    }
    VideoVitStatus status = ensure_stream(transport_status);
    if (status == VIDEO_VIT_OK) {
        status = send_gray8(pixels, width, height, transport_status);
    }
    atomic_flag_clear_explicit(&vit_lock, memory_order_release);
    return status;
}
