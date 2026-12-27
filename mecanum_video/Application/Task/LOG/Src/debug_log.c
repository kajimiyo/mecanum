#include "debug_log.h"

#include <stdatomic.h>
#include <stdio.h>

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "main.h"
#include "queue.h"
#include "task.h"
#include "video_capture.h"

enum { LOG_QUEUE_DEPTH = 8, STATUS_INTERVAL_MS = 1000 };

typedef struct {
    enum { LOG_CAPTURE_INIT_FAILED, LOG_VIT_START, LOG_VIT_INIT, LOG_VIT_FRAME } kind;
    union {
        struct { MT9V034_Status status; uint16_t chip_id; } capture;
        struct { VideoVitInitStage stage; WifiSpiStatus status; WifiSpiVersion version; } init;
        struct { VideoVitStatus status; WifiSpiStatus cause; } frame;
    } data;
} LogMessage;

static StaticQueue_t queue_control;
static LogMessage queue_storage[LOG_QUEUE_DEPTH];
static osMessageQueueId_t queue;
static atomic_uint dropped_logs;

static bool idle_running;
static uint32_t idle_started_at;
static volatile uint32_t idle_cycles;

typedef struct {
    uint32_t tick;
    uint32_t cycles;
    uint32_t idle_cycles;
} CpuSample;

bool debug_log_init(void)
{
    const osMessageQueueAttr_t attr = {
        .name = "debug_log",
        .cb_mem = &queue_control,
        .cb_size = sizeof(queue_control),
        .mq_mem = queue_storage,
        .mq_size = sizeof(queue_storage),
    };
    queue = osMessageQueueNew(LOG_QUEUE_DEPTH, sizeof(LogMessage), &attr);
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55U; /* Unlock DWT registers. */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    return queue != NULL;
}

void debug_log_task_switched_in(int is_idle)
{
    if ((is_idle != 0) == idle_running) {
        return;
    }

    const uint32_t now = DWT->CYCCNT;
    if (idle_running) {
        idle_cycles += now - idle_started_at;
    } else {
        idle_started_at = now;
    }
    idle_running = is_idle != 0;
}

static CpuSample sample_cpu(void)
{
    /* Read both counters together without a task switch. */
    taskENTER_CRITICAL();
    const CpuSample sample = {
        .tick = xTaskGetTickCount(),
        .cycles = DWT->CYCCNT,
        .idle_cycles = idle_cycles,
    };
    taskEXIT_CRITICAL();
    return sample;
}

static void print_mcu_status(CpuSample previous, CpuSample current)
{
    const uint32_t elapsed_cycles = current.cycles - previous.cycles;
    const uint32_t elapsed_idle = current.idle_cycles - previous.idle_cycles;
    const uint32_t elapsed_ticks = current.tick - previous.tick;
    /* A long scheduling delay can make a 32-bit cycle delta ambiguous. */
    const bool within_counter_range = (uint64_t)elapsed_ticks * SystemCoreClock <
                                      (UINT64_C(1) << 32) * configTICK_RATE_HZ;
    if (within_counter_range && elapsed_cycles != 0U && elapsed_idle <= elapsed_cycles) {
        const uint32_t active = elapsed_cycles - elapsed_idle;
        const unsigned int cpu_tenths = (unsigned int)((UINT64_C(1000) * active + elapsed_cycles / 2U) /
                                                      elapsed_cycles);
        printf("[MCU] CPU=%u.%u%% ", cpu_tenths / 10U, cpu_tenths % 10U);
    } else {
        printf("[MCU] CPU=n/a ");
    }

    extern osThreadId_t myCaptureTaskHandle, myProgressTaskHandle, myControlTaskHandle,
                        myVITTaskHandle, myLogTaskHandle;
    printf("heap_free=%uB heap_min=%uB stack_min(C/P/K/V/L)=%u/%u/%u/%u/%uB dropped=%u\r\n",
           (unsigned)xPortGetFreeHeapSize(), (unsigned)xPortGetMinimumEverFreeHeapSize(),
           (unsigned)osThreadGetStackSpace(myCaptureTaskHandle),
           (unsigned)osThreadGetStackSpace(myProgressTaskHandle),
           (unsigned)osThreadGetStackSpace(myControlTaskHandle),
           (unsigned)osThreadGetStackSpace(myVITTaskHandle),
           (unsigned)osThreadGetStackSpace(myLogTaskHandle), atomic_exchange(&dropped_logs, 0));
}

typedef struct {
    VisionResult_t result;
    unsigned processed, lost, rows, max_us, recovered_rows, band_frames;
    uint64_t total_us;
    float width, contrast;
    unsigned controls, frame, age, timeouts, pauses;
    bool received, expired, recovering;
    const char *motion, *reason;
    float vx, vy, omega, lateral_i;
} Runtime;
static Runtime runtime;

void debug_log_vision(const VisionResult_t *result, const VisionDebug *debug)
{
    taskENTER_CRITICAL();
    runtime.result = *result;
    ++runtime.processed;
    if (!result->line_found) ++runtime.lost;
    runtime.rows = debug->rows;
    if (debug->recovered_rows > runtime.recovered_rows)
        runtime.recovered_rows = debug->recovered_rows;
    if (result->floor_band) ++runtime.band_frames;
    runtime.width = debug->mean_width;
    runtime.contrast = debug->mean_contrast;
    runtime.total_us += debug->elapsed_us;
    if (debug->elapsed_us > runtime.max_us) runtime.max_us = debug->elapsed_us;
    taskEXIT_CRITICAL();
}

void debug_log_control(const VideoControlState *control)
{
    const VideoControlCommand_t *cmd = &control->command;
    taskENTER_CRITICAL();
    ++runtime.controls;
    if (control->expired && (!runtime.expired || runtime.frame != cmd->frame_id)) ++runtime.timeouts;
    runtime.expired = control->expired;
    runtime.frame = cmd->frame_id;
    runtime.received = control->received;
    runtime.age = control->age_ms;
    if (control->recovering && !runtime.recovering) ++runtime.pauses;
    runtime.recovering = control->recovering;
    runtime.reason = control->stop_reason;
    runtime.motion = control->line_loss_test ? "LOSS_TEST" :
                     control->recovering ? "RECOVER" :
                     control->obstacle_wait ? (control->clearing ? "CLEARING" : "OBSTACLE") :
                     cmd->enable ? (control->confirmed ? "RUN" : "START") :
                                   (control->locked ? "LOCKED" : control->ready ? "READY" : "WAIT");
    runtime.vx = cmd->vx;
    runtime.vy = cmd->vy;
    runtime.omega = cmd->omega;
    runtime.lateral_i = control->lateral_i;
    taskEXIT_CRITICAL();
}

static void print_pipeline(uint32_t ticks)
{
    static uint32_t last_frames, last_sent;
    taskENTER_CRITICAL();
    Runtime r = runtime;
    runtime.processed = runtime.controls = runtime.max_us = runtime.band_frames = 0;
    runtime.recovered_rows = 0;
    runtime.total_us = 0;
    taskEXIT_CRITICAL();
    CaptureStats c = video_capture_stats();
    VitStats v = video_vit_stats();
    const float hz = (float)configTICK_RATE_HZ / ticks;
    printf("[CAPTURE] FPS=%.1f OK=%u ERR=%u TIMEOUT=%u BUSY=%u WAIT=%ums DROP=%u\r\n",
           (c.frames - last_frames) * hz, (unsigned)c.frames, (unsigned)c.errors,
           (unsigned)c.timeouts, (unsigned)c.busy, (unsigned)c.wait_ms, (unsigned)c.discarded);
    printf("[VISION] FPS=%.1f AVG=%.3fms MAX=%.3fms ID=%u LOST=%u\r\n", r.processed * hz,
           r.processed ? r.total_us / (1000.0f * r.processed) : 0.0f, r.max_us / 1000.0f,
           (unsigned)r.result.frame_id, r.lost);
#if VISION_LOG_DETAIL
    VisionResult_t line = r.result;
    printf("[LINE] FOUND=%d ON=%d ROWS=%u WIDTH=%.1f CONTRAST=%.1f LAT=%.1f "
           "HEAD=%.1f(%d) CURVE=%.1f(%d) CONF=%.2f ROAD=%d OBS=%u%% PATH=%d "
           "WEAK=%u BAND=%u\r\n",
           line.line_found, line.on_line, r.rows, r.width, r.contrast, line.lateral_error,
           line.heading_error, line.heading_valid, line.curve_angle, line.curve_valid,
           line.confidence, line.road_type, (unsigned)line.obstacle_pct, line.forward_line,
           r.recovered_rows, r.band_frames);
#endif
    printf("[VIT] FPS=%.1f OK=%u SKIP=%u ERR=%u NET=%d\r\n",
           (v.sent - last_sent) * hz, v.sent, v.skipped, v.failed, v.online);
    printf("[CONTROL] FREQ=%.1fHz RX=%d ID=%u AGE=%ums STALE=%d TIMEOUT=%u "
           "STATE=%s WHY=%s PAUSE=%u VX=%.1f VY=%.1f OMEGA=%.1f LAT_I=%.1f\r\n",
           r.controls * hz, r.received, r.frame, r.age, r.expired, r.timeouts,
           r.motion ? r.motion : "WAIT", r.reason ? r.reason : "-", r.pauses, r.vx, r.vy, r.omega, r.lateral_i);
    last_frames = c.frames;
    last_sent = v.sent;
}

static void post_log(const LogMessage *message)
{
    if (queue != NULL && osMessageQueuePut(queue, message, 0U, 0U) != osOK) {
        atomic_fetch_add_explicit(&dropped_logs, 1U, memory_order_relaxed);
    }
}

void debug_log_capture_init_failed(MT9V034_Status status, uint16_t chip_id)
{
    const LogMessage message = { .kind = LOG_CAPTURE_INIT_FAILED, .data.capture = {status, chip_id} };
    post_log(&message);
}

void debug_log_vit_start(void)
{
    const LogMessage message = { .kind = LOG_VIT_START };
    post_log(&message);
}

void debug_log_vit_init_result(VideoVitInitStage stage, WifiSpiStatus status,
                               const WifiSpiVersion *version)
{
    LogMessage message = { .kind = LOG_VIT_INIT, .data.init = {.stage = stage, .status = status} };
    if (version != NULL) {
        message.data.init.version = *version;
    }
    post_log(&message);
}

void debug_log_vit_frame_result(VideoVitStatus status, WifiSpiStatus cause)
{
    const LogMessage message = { .kind = LOG_VIT_FRAME, .data.frame = {status, cause} };
    post_log(&message);
}

static void print_log(const LogMessage *message)
{
    static const char *const stages[] = {
        [VIDEO_VIT_INIT_CONFIG] = "config",
        [VIDEO_VIT_INIT_RESET] = "module_reset",
        [VIDEO_VIT_INIT_VERSION] = "module_version",
        [VIDEO_VIT_INIT_JOIN] = "wifi_join",
        [VIDEO_VIT_INIT_TCP] = "tcp_socket",
        [VIDEO_VIT_INIT_COMPLETE] = "ready",
    };
    static const char *const results[] = {
        [WIFI_SPI_OK] = "ok",
        [WIFI_SPI_BUSY] = "busy",
        [WIFI_SPI_TIMEOUT] = "timeout",
        [WIFI_SPI_HAL_ERROR] = "hal_error",
        [WIFI_SPI_REJECTED] = "module_rejected",
        [WIFI_SPI_PROTOCOL_ERROR] = "protocol_error",
        [WIFI_SPI_INVALID_ARGUMENT] = "invalid_argument",
        [WIFI_SPI_INVALID_CONTEXT] = "invalid_context",
        [WIFI_SPI_NOT_INITIALIZED] = "spi_not_initialized",
    };
    static const char *const frame_results[] = {
        [VIDEO_VIT_OK] = "ok",
        [VIDEO_VIT_NO_FRAME] = "no_frame",
        [VIDEO_VIT_NOT_INITIALIZED] = "not_initialized",
        [VIDEO_VIT_BUSY] = "busy",
        [VIDEO_VIT_INVALID_CONTEXT] = "invalid_context",
        [VIDEO_VIT_INVALID_FRAME] = "invalid_frame",
        [VIDEO_VIT_HEADER_FAILED] = "header_failed",
        [VIDEO_VIT_PIXELS_FAILED] = "pixels_failed",
        [VIDEO_VIT_CONNECTION_FAILED] = "connection_failed",
    };

    switch (message->kind) {
        case LOG_CAPTURE_INIT_FAILED:
            printf("[CAPTURE] MT9V034 init failed, status=%u, chip=0x%04X\r\n",
                   (unsigned int)message->data.capture.status, (unsigned int)message->data.capture.chip_id);
            break;
        case LOG_VIT_START:
            printf("[VIT] TCP init start\r\n");
            break;
        case LOG_VIT_INIT: {
            const WifiSpiVersion *version = &message->data.init.version;
            if (version->text[0] != '\0') {
                printf("[VIT] module version: %.32s (SPI Mode %u)\r\n",
                       version->text, (unsigned int)version->spi_mode);
            }
            printf("[VIT] %s: %s\r\n", stages[message->data.init.stage], results[message->data.init.status]);
            break;
        }
        case LOG_VIT_FRAME:
            if (message->data.frame.status == VIDEO_VIT_OK) {
                printf("[VIT] stream recovered\r\n");
            } else {
                printf("[VIT] frame status=%s, SPI=%s\r\n", frame_results[message->data.frame.status],
                       results[message->data.frame.cause]);
            }
            break;
    }
}

void debug_log_run(void)
{
    if (queue == NULL) {
        return;
    }

    const uint32_t interval = pdMS_TO_TICKS(STATUS_INTERVAL_MS);
    CpuSample previous = sample_cpu();
    for (;;) {
        const uint32_t elapsed = osKernelGetTickCount() - previous.tick;
        if (elapsed >= interval) {
            const CpuSample current = sample_cpu();
            print_pipeline(current.tick - previous.tick);
            print_mcu_status(previous, current);
            previous = current;
            continue;
        }

        LogMessage message;
        if (osMessageQueueGet(queue, &message, NULL, interval - elapsed) == osOK) {
            print_log(&message);
        }
    }
}
