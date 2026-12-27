#include "ist8310.h"

#include <float.h>
#include <stdbool.h>
#include <string.h>

#include "main.h"
#include "i2c.h"
#include "bsp_dma_transfer.h"
#include "bsp_gpio.h"
#include "bsp_i2c.h"
#include "OLED.h"

#define IST8310_WHO_AM_I      0x00U
#define IST8310_DEVICE_ID     0x10U
#define IST8310_STAT1         0x02U
#define IST8310_DATAXL        0x03U
#define IST8310_CNTL1         0x0AU
#define IST8310_AVGCNTL       0x41U
#define IST8310_PDCNTL        0x42U
#define IST8310_DRDY          0x01U
#define IST8310_SINGLE        0x01U
#define IST8310_UT_PER_LSB    0.3f
#define IST8310_I2C_TIMEOUT   2U
#define IST8310_SAMPLE_MS     8U
#define IST8310_CONVERSION_TIMEOUT_MS 20U
#define MAG_READY_MASK        (1U << IST8310_DATA_READY_BIT)

/* Start without calibration. Collect extrema on the assembled car. */
ist8310_real_data_t ist8310_Info = {
    .mag_max = {-FLT_MAX, -FLT_MAX, -FLT_MAX},
    .mag_min = {FLT_MAX, FLT_MAX, FLT_MAX},
    .mag_scale = {1.0f, 1.0f, 1.0f}
};

static bool initialized;
static bool conversion_pending;
static uint32_t conversion_tick;
static BspDmaTransfer sample_transfer;
static uint8_t sample[7];

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *i2c)
{
    if (i2c == &hi2c2) {
        BSP_DmaCompleteFromISR(&sample_transfer, HAL_OK);
    }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *i2c)
{
    if (i2c == &hi2c2) {
        BSP_DmaCompleteFromISR(&sample_transfer, HAL_ERROR);
    }
}

static HAL_StatusTypeDef read_sample_dma(void)
{
    BSP_DmaPrepare(&sample_transfer);
    HAL_StatusTypeDef result = HAL_I2C_Mem_Read_DMA(&hi2c2, IST8310_IIC_ADDRESS << 1,
                                                    IST8310_DATAXL, I2C_MEMADD_SIZE_8BIT,
                                                    &sample[1], sizeof(sample) - 1U);
    if (result == HAL_OK) {
        result = BSP_DmaWait(&sample_transfer, IST8310_I2C_TIMEOUT);
    }
    if (result != HAL_OK && result != HAL_BUSY) {
        /* This HAL's Master_Abort_IT does not handle memory-mode transfers. */
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        (void)HAL_I2C_DeInit(&hi2c2);
        __HAL_RCC_I2C2_FORCE_RESET();
        __HAL_RCC_I2C2_RELEASE_RESET();
        __set_PRIMASK(primask);
        MX_I2C2_Init();
    }
    return result;
}

static HAL_StatusTypeDef read_registers(uint8_t reg, uint8_t *data, uint16_t len)
{
    return HAL_I2C_Mem_Read(&hi2c2, IST8310_IIC_ADDRESS << 1, reg,
                           I2C_MEMADD_SIZE_8BIT, data, len, IST8310_I2C_TIMEOUT);
}

static HAL_StatusTypeDef write_register(uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(&hi2c2, IST8310_IIC_ADDRESS << 1, reg,
                            I2C_MEMADD_SIZE_8BIT, &value, 1U, IST8310_I2C_TIMEOUT);
}

static void start_conversion(void)
{
    conversion_pending = (write_register(IST8310_CNTL1, IST8310_SINGLE) == HAL_OK);
    conversion_tick = HAL_GetTick();
}

uint8_t ist8310_init(void)
{
    initialized = false;
    conversion_pending = false;
    ist8310_Info.status = 0U;

    ist8310_RST_L();
    HAL_Delay(2U);
    ist8310_RST_H();
    HAL_Delay(10U);

    uint8_t value;
    if (read_registers(IST8310_WHO_AM_I, &value, 1U) != HAL_OK ||
        value != IST8310_DEVICE_ID) {
        return IST8310_NO_SENSOR;
    }

    /* iSentek datasheet: PDCNTL=0xC0, 16x averaging, single-shot sampling. */
    if (write_register(IST8310_PDCNTL, 0xC0U) != HAL_OK ||
        write_register(IST8310_AVGCNTL, 0x24U) != HAL_OK) {
        return IST8310_IO_ERROR;
    }
    start_conversion();
    initialized = conversion_pending;
    return initialized ? IST8310_NO_ERROR : IST8310_IO_ERROR;
}

void mag_calibration(ist8310_real_data_t *info)
{
    for (uint8_t axis = 0U; axis < 3U; ++axis) {
        info->calibrated_mag[axis] =
            (info->raw_mag[axis] - info->mag_bias[axis]) * info->mag_scale[axis];
    }
}

void ist8310_read_over(uint8_t *status_buf, ist8310_real_data_t *info)
{
    info->status &= ~MAG_READY_MASK;
    if ((status_buf[0] & IST8310_DRDY) == 0U) {
        return;
    }

    for (uint8_t axis = 0U; axis < 3U; ++axis) {
        const uint8_t offset = 1U + 2U * axis;
        const int16_t raw = (int16_t)((uint16_t)status_buf[offset] |
                                      ((uint16_t)status_buf[offset + 1U] << 8));
        info->raw_mag[axis] = raw * IST8310_UT_PER_LSB;
    }
    mag_calibration(info);
    info->status |= MAG_READY_MASK;
}

void IST8310_Info_Update(ist8310_real_data_t *info)
{
    info->status &= ~MAG_READY_MASK;
    const uint32_t elapsed = HAL_GetTick() - conversion_tick;
    if (!initialized || elapsed < IST8310_SAMPLE_MS) {
        return;
    }
    if (!conversion_pending) {
        start_conversion();
        return;
    }

    if (read_registers(IST8310_STAT1, sample, 1U) == HAL_OK &&
        (sample[0] & IST8310_DRDY) != 0U) {
        if (read_sample_dma() == HAL_OK) {
            ist8310_read_over(sample, info);
        }
        start_conversion();
    } else if (elapsed >= IST8310_CONVERSION_TIMEOUT_MS) {
        start_conversion();
    }
}

void ist8310_read_mag(float mag[3])
{
    IST8310_Info_Update(&ist8310_Info);
    memcpy(mag, ist8310_Info.raw_mag, sizeof(ist8310_Info.raw_mag));
}

void simple_mag_calibration_messure(ist8310_real_data_t *info)
{
    if ((info->status & MAG_READY_MASK) == 0U) {
        return;
    }

    float span[3];
    for (uint8_t axis = 0U; axis < 3U; ++axis) {
        if (info->raw_mag[axis] > info->mag_max[axis]) {
            info->mag_max[axis] = info->raw_mag[axis];
        }
        if (info->raw_mag[axis] < info->mag_min[axis]) {
            info->mag_min[axis] = info->raw_mag[axis];
        }
        span[axis] = info->mag_max[axis] - info->mag_min[axis];
    }

    /* A flat rotation is insufficient for estimating a gain on all three axes. */
    if (span[0] < 10.0f || span[1] < 10.0f || span[2] < 10.0f) {
        return;
    }
    const float mean_span = (span[0] + span[1] + span[2]) / 3.0f;
    for (uint8_t axis = 0U; axis < 3U; ++axis) {
        info->mag_bias[axis] = (info->mag_max[axis] + info->mag_min[axis]) * 0.5f;
        info->mag_scale[axis] = mean_span / span[axis];
    }
    mag_calibration(info);
}
