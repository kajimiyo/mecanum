#include "video_capture.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"

typedef enum { FREE, CAPTURING, READY, PROCESSING } CameraBufferState;
static uint8_t pixels[2][MT9V034_FRAME_BYTES]
    __attribute__((section(".camera_dma"), aligned(MT9V034_DMA_ALIGNMENT)));
static struct {
    CameraBufferState state;
    MT9V034_Frame frame;
} slots[2];
static CaptureStats stats;
static bool waiting;
static uint32_t wait_start;
/* 仅由采集线程访问。所有共享描述符和计数器受短临界区保护。 */
static int active = -1;
static int next_slot;

MT9V034_Status video_capture_init(uint16_t *chip_id)
{
    MT9V034_Status status = MT9V034_Init(chip_id);
    if (status != MT9V034_OK) {
        taskENTER_CRITICAL();
        ++stats.errors;
        taskEXIT_CRITICAL();
    }
    return status;
}

MT9V034_Status video_capture_start(void)
{
    if (active >= 0) return MT9V034_PENDING;
    taskENTER_CRITICAL();
    int i = next_slot;
    if (slots[i].state != FREE) i ^= 1;
    if (slots[i].state != FREE) {
        if (!waiting) {
            waiting = true;
            wait_start = HAL_GetTick();
            ++stats.busy;
        }
        taskEXIT_CRITICAL();
        return MT9V034_BUSY;
    }
    if (waiting) {
        stats.wait_ms += HAL_GetTick() - wait_start;
        waiting = false;
    }
    slots[i].state = CAPTURING;
    taskEXIT_CRITICAL();

    MT9V034_Status status = MT9V034_Start(pixels[i], VIDEO_CAPTURE_TIMEOUT_MS);
    if (status != MT9V034_OK) {
        taskENTER_CRITICAL();
        slots[i].state = FREE;
        ++stats.errors;
        taskEXIT_CRITICAL();
        return status == MT9V034_BUSY ? MT9V034_CAPTURE_ERROR : status;
    }
    active = i;
    next_slot = i ^ 1;
    return MT9V034_PENDING;
}

MT9V034_Status video_capture_finish(void)
{
    if (active < 0) return MT9V034_NO_FRAME;
    MT9V034_Frame frame;
    MT9V034_Status status = MT9V034_Poll(&frame);
    if (status == MT9V034_PENDING) return status;
    if (status == MT9V034_OK) status = MT9V034_Release();

    taskENTER_CRITICAL();
    if (status == MT9V034_OK) {
        frame.frame_id = ++stats.frames;
        frame.buffer_index = (uint8_t)active;
        slots[active].frame = frame;
        slots[active].state = READY;
    } else {
        slots[active].state = FREE;
        ++stats.errors;
        if (status == MT9V034_TIMEOUT) ++stats.timeouts;
    }
    active = -1;
    taskEXIT_CRITICAL();
    return status;
}

bool video_capture_acquire(MT9V034_Frame *frame)
{
    if (!frame) return false;
    taskENTER_CRITICAL();
    int i = slots[0].state == READY ? 0 : 1;
    bool found = slots[i].state == READY && slots[i ^ 1].state != PROCESSING;
    if (found) {
        /* 同时 READY 时最新帧号必为 stats.frames，跨回绕也可比较。 */
        if (slots[i ^ 1].state == READY) {
            if (slots[i].frame.frame_id != stats.frames) i ^= 1;
            slots[i ^ 1].state = FREE;
            ++stats.discarded;
        }
        slots[i].state = PROCESSING;
        *frame = slots[i].frame;
    }
    taskEXIT_CRITICAL();
    return found;
}

bool video_capture_release(MT9V034_Frame *frame)
{
    if (!frame || frame->buffer_index >= 2) return false;
    unsigned i = frame->buffer_index;
    taskENTER_CRITICAL();
    bool owned = slots[i].state == PROCESSING && frame->pixels == pixels[i] &&
                 frame->frame_id == slots[i].frame.frame_id &&
                 frame->timestamp_ms == slots[i].frame.timestamp_ms;
    if (owned) {
        slots[i].state = FREE;
        *frame = (MT9V034_Frame){0};
    }
    taskEXIT_CRITICAL();
    return owned;
}

bool video_capture_waiting(void)
{
    taskENTER_CRITICAL();
    bool wake = waiting && (slots[0].state == FREE || slots[1].state == FREE);
    taskEXIT_CRITICAL();
    return wake;
}

CaptureStats video_capture_stats(void)
{
    taskENTER_CRITICAL();
    CaptureStats sample = stats;
    if (waiting) sample.wait_ms += HAL_GetTick() - wait_start;
    taskEXIT_CRITICAL();
    return sample;
}
