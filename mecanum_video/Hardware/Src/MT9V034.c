#include "MT9V034.h"

#include <stdbool.h>
#include <stdatomic.h>
#include <stddef.h>

#include "cmsis_os.h"
#include "dcmi.h"
#include "i2c.h"

/* Legacy CYT4 library uses 0x5C, one of the onsemi Table 6 strap addresses. */
#define SENSOR_ADDRESS_HAL (0x5CU << 1)
#define SENSOR_ID          0x1324U
#define I2C_TIMEOUT_MS     20U
#define BYTEWISE_REGISTER  0xF0U
#define PIXEL_CLOCK_REGISTER 0x72U
#define SENSOR_SETTLE_MS   80U
#define FRAME_WORDS        (MT9V034_FRAME_BYTES / sizeof(uint32_t))
#define D2_SRAM1_START     0x30000000UL
#define D2_SRAM1_END       0x30020000UL
#define DCMI_ERROR_FLAGS   (DCMI_FLAG_OVRRI | DCMI_FLAG_ERRRI)
#define DCMI_ALL_FLAGS     (DCMI_ERROR_FLAGS | DCMI_FLAG_FRAMERI | DCMI_FLAG_VSYNCRI | DCMI_FLAG_LINERI)

static uint8_t *frame_buffer;

_Static_assert(MT9V034_FRAME_BYTES % MT9V034_DMA_ALIGNMENT == 0, "Frame must occupy whole cache lines");
_Static_assert(FRAME_WORDS <= UINT16_MAX, "Frame must fit one DMA transfer");

static enum {
    CAMERA_UNINITIALIZED,
    CAMERA_IDLE,
    CAMERA_CAPTURING,
    CAMERA_FRAME_HELD,
    CAMERA_RECOVERY
} camera_state;

static atomic_bool frame_complete;
static atomic_bool capture_error;
static atomic_uint frame_tick;
static uint32_t capture_started;
static uint32_t capture_timeout;
static struct {
    uint8_t vsync;
    uint8_t pclk[2]; /* Indexed by the sampled VSYNC level. */
} sampled_pins;
static MT9V034_CaptureDiagnostics capture_diagnostics;

/* Try each sampling edge and VSYNC blanking polarity before giving up on either sensor clock phase. */
static const struct {
    uint16_t sensor_pclk;
    uint32_t sample_edge;
    uint32_t vsync_blanking;
} capture_timings[] = {
    {0x0000, DCMI_PCKPOLARITY_RISING,  DCMI_VSPOLARITY_LOW},
    {0x0000, DCMI_PCKPOLARITY_FALLING, DCMI_VSPOLARITY_LOW},
    {0x0000, DCMI_PCKPOLARITY_RISING,  DCMI_VSPOLARITY_HIGH},
    {0x0000, DCMI_PCKPOLARITY_FALLING, DCMI_VSPOLARITY_HIGH},
    {0x0010, DCMI_PCKPOLARITY_RISING,  DCMI_VSPOLARITY_LOW},
    {0x0010, DCMI_PCKPOLARITY_FALLING, DCMI_VSPOLARITY_LOW},
    {0x0010, DCMI_PCKPOLARITY_RISING,  DCMI_VSPOLARITY_HIGH},
    {0x0010, DCMI_PCKPOLARITY_FALLING, DCMI_VSPOLARITY_HIGH},
};
static size_t timing_index;
static bool timing_confirmed;
static bool try_next_timing;

/* onsemi MT9V034 context A registers. Set orientation before DMA and vision. */
static const struct {
    uint8_t address;
    uint16_t value;
} sensor_config[] = {
    {0x07, 0x0388},                /* Context A, simultaneous master, parallel output enabled. */
    {0x01, 1U},                    /* Column start. */
    {0x02, 4U},                    /* Row start. */
    {0x03, MT9V034_HEIGHT * 4U},   /* Sensor window before binning. */
    {0x04, MT9V034_WIDTH * 4U},
    {0x05, 94U},                   /* Horizontal blanking, meets the 4x column minimum of 91. */
    {0x06, 152U},                  /* About 50 fps at 26.66 MHz with this window and blanking. */
    {0x0D, 0x030A},                /* 4x4 binning. Add 0x10 for Y flip, 0x20 for X flip. */
    {0x0F, 0U},                    /* Monochrome, linear response. */
    {PIXEL_CLOCK_REGISTER, 0x0000}, /* Initial pixel-clock phase and active-high FV/LV. */
    {0xAF, 0U},                    /* Manual exposure and analog gain. */
    {0x0B, 600U},                  /* Coarse shutter width, in rows. */
    {0xD5, 0U},                    /* Fine shutter width, in master-clock cycles. */
    {0x35, 32U},                   /* Analog gain, 2x. */
};

static void settle_sensor(void)
{
    if (osKernelGetState() == osKernelRunning) {
        osDelay((SENSOR_SETTLE_MS * osKernelGetTickFreq() + 999U) / 1000U + 1U);
    } else {
        HAL_Delay(SENSOR_SETTLE_MS);
    }
}

static HAL_StatusTypeDef read_byte(uint8_t address, uint8_t *value)
{
    /* The legacy CYT4 SCCB read ends the address write with a STOP. */
    HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(&hi2c4, SENSOR_ADDRESS_HAL,
                                                      &address, 1U, I2C_TIMEOUT_MS);
    if (status != HAL_OK) {
        return status;
    }
    return HAL_I2C_Master_Receive(&hi2c4, SENSOR_ADDRESS_HAL, value, 1U, I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef read_register(uint8_t address, uint16_t *value)
{
    uint8_t high;
    uint8_t low;
    HAL_StatusTypeDef status = read_byte(address, &high);
    if (status != HAL_OK) {
        return status;
    }
    status = read_byte(BYTEWISE_REGISTER, &low);
    if (status == HAL_OK) {
        *value = ((uint16_t)high << 8) | low;
    }
    return status;
}

static HAL_StatusTypeDef write_register(uint8_t address, uint16_t value)
{
    uint8_t data[] = {address, (uint8_t)(value >> 8)};
    HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(&hi2c4, SENSOR_ADDRESS_HAL,
                                                      data, sizeof(data), I2C_TIMEOUT_MS);
    if (status != HAL_OK) {
        return status;
    }
    data[0] = BYTEWISE_REGISTER;
    data[1] = (uint8_t)value;
    return HAL_I2C_Master_Transmit(&hi2c4, SENSOR_ADDRESS_HAL, data, sizeof(data), I2C_TIMEOUT_MS);
}

MT9V034_Status MT9V034_Init(uint16_t *chip_id)
{
    if (chip_id != NULL) {
        *chip_id = 0;
    }
    if (camera_state != CAMERA_UNINITIALIZED) {
        return MT9V034_BUSY;
    }
    if (hi2c4.Instance != I2C4 || hdcmi.Instance != DCMI ||
        HAL_DCMI_GetState(&hdcmi) != HAL_DCMI_STATE_READY ||
        hdcmi.DMA_Handle == NULL || hdcmi.DMA_Handle->Instance != DMA1_Stream0 ||
        HAL_DMA_GetState(hdcmi.DMA_Handle) != HAL_DMA_STATE_READY) {
        return MT9V034_NOT_INITIALIZED;
    }

    uint16_t value;
    HAL_StatusTypeDef status = read_register(0x00, &value);
    if (status != HAL_OK) {
        if (status == HAL_ERROR && HAL_I2C_GetError(&hi2c4) == HAL_I2C_ERROR_AF) {
            return MT9V034_DEVICE_NOT_READY;
        }
        return MT9V034_I2C_ERROR;
    }
    if (chip_id != NULL) {
        *chip_id = value;
    }
    if (value != SENSOR_ID) {
        return MT9V034_WRONG_ID;
    }

    for (size_t i = 0; i < sizeof(sensor_config) / sizeof(sensor_config[0]); ++i) {
        if (write_register(sensor_config[i].address, sensor_config[i].value) != HAL_OK ||
            read_register(sensor_config[i].address, &value) != HAL_OK) {
            return MT9V034_I2C_ERROR;
        }
        if (value != sensor_config[i].value) {
            return MT9V034_CONFIG_MISMATCH;
        }
    }

    /* Allow the sensor's frame-boundary updates and shutter changes to settle. */
    settle_sensor();

    __HAL_RCC_D2SRAM1_CLK_ENABLE();
    hdcmi.Instance->IER = 0;
    __HAL_DCMI_CLEAR_FLAG(&hdcmi, DCMI_ALL_FLAGS);

    camera_state = CAMERA_IDLE;
    return MT9V034_OK;
}

static MT9V034_Status finish_capture(MT9V034_Status result)
{
    DMA_HandleTypeDef *dma = hdcmi.DMA_Handle;

    /* Save the failure before either peripheral is reset. */
    HAL_NVIC_DisableIRQ(DCMI_IRQn);
    HAL_NVIC_DisableIRQ(DMA1_Stream0_IRQn);
    hdcmi.Instance->IER = 0;

    if (camera_state != CAMERA_RECOVERY) {
        capture_diagnostics = (MT9V034_CaptureDiagnostics){
            .elapsed_ms = HAL_GetTick() - capture_started,
            .remaining_words = __HAL_DMA_GET_COUNTER(dma),
            .dcmi_error = HAL_DCMI_GetError(&hdcmi),
            .dma_error = HAL_DMA_GetError(dma),
            .dcmi_flags = hdcmi.Instance->RISR,
            .dcmi_status = hdcmi.Instance->SR,
            .dcmi_control = hdcmi.Instance->CR,
            .sensor_pclk = capture_timings[timing_index].sensor_pclk,
            .vsync_levels = sampled_pins.vsync,
            .pclk_during_vsync_low = sampled_pins.pclk[0],
            .pclk_during_vsync_high = sampled_pins.pclk[1],
        };
        if (result == MT9V034_OK && (capture_diagnostics.remaining_words != 0U ||
                                     (capture_diagnostics.dcmi_status & DCMI_SR_FNE) != 0U ||
                                     (capture_diagnostics.dcmi_control & DCMI_CR_CAPTURE) != 0U ||
                                     HAL_DMA_GetState(dma) != HAL_DMA_STATE_READY)) {
            result = MT9V034_CAPTURE_ERROR;
        }
        if (capture_error || capture_diagnostics.dma_error != HAL_DMA_ERROR_NONE ||
            capture_diagnostics.dcmi_error != HAL_DCMI_ERROR_NONE ||
            (capture_diagnostics.dcmi_flags & DCMI_ERROR_FLAGS) != 0U) {
            result = MT9V034_CAPTURE_ERROR;
        }
    }

    HAL_StatusTypeDef dcmi_status = HAL_OK;
    HAL_StatusTypeDef dma_status = HAL_OK;
    if (result == MT9V034_OK) {
        /* A completed snapshot and a normal DMA transfer stop in hardware. */
        __HAL_DCMI_DISABLE(&hdcmi);
        timing_confirmed = true;
    } else {
        if (camera_state == CAMERA_CAPTURING && !timing_confirmed) {
            try_next_timing = true;
        }
        /* A failed snapshot may never see a frame end. Reset just DCMI and rearm its DMA stream. */
        __HAL_DMA_DISABLE(dma);
        __HAL_RCC_DCMI_FORCE_RESET();
        __HAL_RCC_DCMI_RELEASE_RESET();
        dcmi_status = HAL_DCMI_Init(&hdcmi);
        hdcmi.Instance->IER = 0;
        dma_status = HAL_DMA_Init(dma);
        capture_diagnostics.dcmi_recovery_status = (uint8_t)dcmi_status;
        capture_diagnostics.dma_recovery_status = (uint8_t)dma_status;
    }

    __HAL_DCMI_CLEAR_FLAG(&hdcmi, DCMI_ALL_FLAGS);
    HAL_NVIC_ClearPendingIRQ(DCMI_IRQn);
    HAL_NVIC_ClearPendingIRQ(DMA1_Stream0_IRQn);
    HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
    HAL_NVIC_EnableIRQ(DCMI_IRQn);

    camera_state = CAMERA_IDLE;
    if (dcmi_status != HAL_OK || dma_status != HAL_OK) {
        camera_state = CAMERA_RECOVERY;
        return MT9V034_CAPTURE_ERROR;
    }
    return result;
}

MT9V034_CaptureDiagnostics MT9V034_GetCaptureDiagnostics(void)
{
    return capture_diagnostics;
}

static MT9V034_Status advance_capture_timing(void)
{
    size_t next = timing_index + 1U;
    if (!try_next_timing || next >= sizeof(capture_timings) / sizeof(capture_timings[0])) {
        return MT9V034_OK;
    }

    uint16_t sensor_pclk = capture_timings[next].sensor_pclk;
    if (sensor_pclk != capture_timings[timing_index].sensor_pclk) {
        uint16_t value;
        if (write_register(PIXEL_CLOCK_REGISTER, sensor_pclk) != HAL_OK ||
            read_register(PIXEL_CLOCK_REGISTER, &value) != HAL_OK) {
            return MT9V034_I2C_ERROR;
        }
        if (value != sensor_pclk) {
            return MT9V034_CONFIG_MISMATCH;
        }
        settle_sensor();
    }

    hdcmi.Init.PCKPolarity = capture_timings[next].sample_edge;
    hdcmi.Init.VSPolarity = capture_timings[next].vsync_blanking;
    MODIFY_REG(hdcmi.Instance->CR, DCMI_CR_PCKPOL | DCMI_CR_VSPOL,
               hdcmi.Init.PCKPolarity | hdcmi.Init.VSPolarity);
    timing_index = next;
    try_next_timing = false;
    return MT9V034_OK;
}

static void sample_capture_pins(void)
{
    /* Read GPIO inputs in short bursts, independently of the DCMI clock logic. */
    for (unsigned int i = 0; i < 32U; ++i) {
        unsigned int vsync = (GPIOB->IDR & GPIO_PIN_7) != 0U;
        unsigned int pclk = (GPIOA->IDR & GPIO_PIN_6) != 0U;
        sampled_pins.vsync |= 1U << vsync;
        sampled_pins.pclk[vsync] |= 1U << pclk;
        if (sampled_pins.pclk[0] == 3U && sampled_pins.pclk[1] == 3U) {
            break;
        }
    }
}

MT9V034_Status MT9V034_Start(uint8_t *dma_buffer, uint32_t timeout_ms)
{
    if (camera_state == CAMERA_UNINITIALIZED) {
        return MT9V034_NOT_INITIALIZED;
    }
    if (camera_state == CAMERA_CAPTURING || camera_state == CAMERA_FRAME_HELD) {
        return MT9V034_BUSY;
    }
    uintptr_t buffer_address = (uintptr_t)dma_buffer;
    if (buffer_address < D2_SRAM1_START || buffer_address > D2_SRAM1_END - MT9V034_FRAME_BYTES ||
        buffer_address % MT9V034_DMA_ALIGNMENT != 0U) {
        return MT9V034_INVALID_ARGUMENT;
    }
    if (timeout_ms == 0U) {
        return MT9V034_INVALID_ARGUMENT;
    }
    if (camera_state == CAMERA_RECOVERY) {
        finish_capture(MT9V034_CAPTURE_ERROR);
        if (camera_state == CAMERA_RECOVERY) {
            return MT9V034_CAPTURE_ERROR;
        }
    }

    frame_buffer = dma_buffer;
    MT9V034_Status timing_status = advance_capture_timing();
    if (timing_status != MT9V034_OK) {
        return timing_status;
    }

    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U) {
        SCB_InvalidateDCache_by_Addr((uint32_t *)frame_buffer, MT9V034_FRAME_BYTES);
    }
    __DSB();

    frame_complete = false;
    capture_error = false;
    sampled_pins.vsync = 0U;
    sampled_pins.pclk[0] = 0U;
    sampled_pins.pclk[1] = 0U;
    hdcmi.ErrorCode = HAL_DCMI_ERROR_NONE;
    __HAL_DCMI_CLEAR_FLAG(&hdcmi, DCMI_ALL_FLAGS);
    /* HAL enables FRAME only after the DMA completion callback has run. */
    hdcmi.Instance->IER = DCMI_IT_ERR | DCMI_IT_OVR;
    capture_started = HAL_GetTick();
    capture_timeout = timeout_ms;

    if (HAL_DCMI_Start_DMA(&hdcmi, DCMI_MODE_SNAPSHOT, (uint32_t)(uintptr_t)frame_buffer,
                           FRAME_WORDS) != HAL_OK) {
        return finish_capture(MT9V034_CAPTURE_ERROR);
    }
    camera_state = CAMERA_CAPTURING;
    return MT9V034_OK;
}

MT9V034_Status MT9V034_Poll(MT9V034_Frame *frame)
{
    if (frame == NULL) {
        return MT9V034_INVALID_ARGUMENT;
    }
    switch (camera_state) {
        case CAMERA_UNINITIALIZED: return MT9V034_NOT_INITIALIZED;
        case CAMERA_IDLE:          return MT9V034_NO_FRAME;
        case CAMERA_FRAME_HELD:    return MT9V034_BUSY;
        case CAMERA_RECOVERY:      return MT9V034_CAPTURE_ERROR;
        case CAMERA_CAPTURING:     break;
    }

    if (capture_error || hdcmi.ErrorCode != HAL_DCMI_ERROR_NONE) {
        return finish_capture(MT9V034_CAPTURE_ERROR);
    }
    if (!frame_complete) {
        sample_capture_pins();
        if ((uint32_t)(HAL_GetTick() - capture_started) >= capture_timeout) {
            return finish_capture(MT9V034_TIMEOUT);
        }
        return MT9V034_PENDING;
    }

    MT9V034_Status result = finish_capture(MT9V034_OK);
    if (result != MT9V034_OK) {
        return result;
    }
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U) {
        SCB_InvalidateDCache_by_Addr((uint32_t *)frame_buffer, MT9V034_FRAME_BYTES);
    }
    *frame = (MT9V034_Frame){
        .pixels = frame_buffer, .width = MT9V034_WIDTH, .height = MT9V034_HEIGHT,
        .stride = MT9V034_WIDTH, .timestamp_ms = frame_tick
    };
    camera_state = CAMERA_FRAME_HELD;
    return MT9V034_OK;
}

MT9V034_Status MT9V034_Release(void)
{
    if (camera_state != CAMERA_FRAME_HELD) {
        return camera_state == CAMERA_UNINITIALIZED ? MT9V034_NOT_INITIALIZED : MT9V034_NO_FRAME;
    }
    camera_state = CAMERA_IDLE;
    return MT9V034_OK;
}

__weak void MT9V034_OnCaptureEvent(void)
{
}

void HAL_DCMI_FrameEventCallback(DCMI_HandleTypeDef *handle)
{
    if (handle == &hdcmi) {
        frame_tick = HAL_GetTick();
        frame_complete = true;
        MT9V034_OnCaptureEvent();
    }
}

void HAL_DCMI_ErrorCallback(DCMI_HandleTypeDef *handle)
{
    if (handle == &hdcmi) {
        capture_error = true;
        MT9V034_OnCaptureEvent();
    }
}
