#ifndef MT9V034_H
#define MT9V034_H

#include <stdint.h>

#define MT9V034_WIDTH       188U
#define MT9V034_HEIGHT      120U
#define MT9V034_FRAME_BYTES (MT9V034_WIDTH * MT9V034_HEIGHT)
#define MT9V034_DMA_ALIGNMENT 32U

typedef enum {
    MT9V034_OK = 0,
    MT9V034_NOT_INITIALIZED,
    MT9V034_BUSY,
    MT9V034_PENDING,
    MT9V034_NO_FRAME,
    MT9V034_TIMEOUT,
    MT9V034_DEVICE_NOT_READY,
    MT9V034_I2C_ERROR,
    MT9V034_WRONG_ID,
    MT9V034_CONFIG_MISMATCH,
    MT9V034_CAPTURE_ERROR,
    MT9V034_INVALID_ARGUMENT
} MT9V034_Status;

typedef struct {
    const uint8_t *pixels;
    uint16_t width;
    uint16_t height;
    uint16_t stride;  /* Bytes per row of packed grayscale pixels. */
    uint32_t frame_id;
    uint32_t timestamp_ms; /* 帧完成中断时的 HAL 毫秒计数 */
    uint8_t buffer_index;
} MT9V034_Frame;

typedef struct {
    uint32_t elapsed_ms;
    uint32_t remaining_words;
    uint32_t dcmi_error;
    uint32_t dma_error;
    uint32_t dcmi_flags;
    uint32_t dcmi_status;
    uint32_t dcmi_control;
    uint16_t sensor_pclk;
    uint8_t vsync_levels; /* Bit 0: sampled low, bit 1: sampled high. */
    uint8_t pclk_during_vsync_low;
    uint8_t pclk_during_vsync_high;
    uint8_t dcmi_recovery_status;
    uint8_t dma_recovery_status;
} MT9V034_CaptureDiagnostics;

/*
 * Call from one task or the main loop after MX_DMA_Init, MX_DCMI_Init and
 * MX_I2C4_Init. CubeMX provides the DCMI/DMA handles and IRQ handlers.
 * Reserve MT9V034_FRAME_BYTES bytes in D2 SRAM1, aligned to MT9V034_DMA_ALIGNMENT,
 * and pass the selected address to each Start. The driver uses DCMI and DMA1 Stream 0.
 * chip_id is optional and receives the value read from the sensor.
 */
MT9V034_Status MT9V034_Init(uint16_t *chip_id);

/* timeout_ms is measured from the start of this capture. Poll to service it. */
MT9V034_Status MT9V034_Start(uint8_t *dma_buffer, uint32_t timeout_ms);

/* PENDING means capture is in progress. OK transfers ownership until Release. */
MT9V034_Status MT9V034_Poll(MT9V034_Frame *frame);

/* Read from the capture task after Start or Poll ends a capture attempt. */
MT9V034_CaptureDiagnostics MT9V034_GetCaptureDiagnostics(void);

/* Optional hook called from the DCMI frame or error interrupt. */
void MT9V034_OnCaptureEvent(void);

/* 仅释放驱动快照状态，像素所有权由采集层管理。 */
MT9V034_Status MT9V034_Release(void);

#endif
