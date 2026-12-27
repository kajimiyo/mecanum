#ifndef VIDEO_VIT_H
#define VIDEO_VIT_H

#include "wifi_spi.h"
#include "MT9V034.h"
#include "vision.h"

typedef enum { VIT_MODE_OFF, VIT_MODE_RAW, VIT_MODE_BINARY, VIT_MODE_EDGE,
               VIT_MODE_CENTER, VIT_MODE_PCA, VIT_MODE_RESULT, VIT_MODE_CALIB, VIT_MODE_CHASSIS } VitMode_t;
typedef struct {
    unsigned sent, skipped, failed;
    bool online;
} VitStats;
void video_vit_set_mode(VitMode_t mode);
void video_vit_buttons(bool key1, bool key2);
VitMode_t video_vit_get_mode(void);
VitStats video_vit_stats(void);
bool video_vit_submit(const MT9V034_Frame *frame, const VisionDebug *debug, const VisionResult_t *result);

typedef struct {
    const char *ssid;
    const char *password;   /* NULL for an open network. */
    const char *target_ip;  /* Computer IPv4 address, in dotted decimal. */
    uint16_t target_port;
    uint16_t local_port;    /* Zero for automatic, or 2048 through 65535. */
} VideoVitConfig;

typedef enum {
    VIDEO_VIT_OK = 0,
    VIDEO_VIT_NO_FRAME,
    VIDEO_VIT_NOT_INITIALIZED,
    VIDEO_VIT_BUSY,
    VIDEO_VIT_INVALID_CONTEXT,
    VIDEO_VIT_INVALID_FRAME,
    VIDEO_VIT_HEADER_FAILED,
    VIDEO_VIT_PIXELS_FAILED,
    VIDEO_VIT_CONNECTION_FAILED
} VideoVitStatus;

typedef enum {
    VIDEO_VIT_INIT_CONFIG,
    VIDEO_VIT_INIT_RESET,
    VIDEO_VIT_INIT_VERSION,
    VIDEO_VIT_INIT_JOIN,
    VIDEO_VIT_INIT_TCP,
    VIDEO_VIT_INIT_COMPLETE
} VideoVitInitStage;

/* Call after MX_GPIO_Init and MX_SPI4_Init from main or a task. Opens a TCP
 * connection to the computer. Config strings are needed only during this call.
 * The optional version receives the version query result. */
WifiSpiStatus video_vit_init(const VideoVitConfig *config, WifiSpiVersion *version);

/* Also report the init stage reached, including the stage of any failure. */
WifiSpiStatus video_vit_init_report(const VideoVitConfig *config, WifiSpiVersion *version,
                                    VideoVitInitStage *stage);

/* Send the pending independent VIT copy. On HEADER_FAILED, PIXELS_FAILED or
 * CONNECTION_FAILED, transport_status (if supplied) receives the cause.
 * A failed send requires a fresh TCP connection before sending another frame.
 * SPI4 belongs to this video path while it is in use. Both calls are blocking
 * and require a running HAL tick. */
VideoVitStatus video_vit_send_frame(WifiSpiStatus *transport_status);

/* Send a caller-owned packed grayscale image. Keep pixels readable until this
 * call returns. The image must fit within the MT9V034 frame capacity. */
VideoVitStatus video_vit_send_gray8(const uint8_t *pixels, uint16_t width, uint16_t height,
                                   WifiSpiStatus *transport_status);

#endif
