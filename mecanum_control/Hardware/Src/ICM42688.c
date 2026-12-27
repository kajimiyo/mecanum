#include "ICM42688.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "main.h"
#include "bsp_dma_transfer.h"
#include "bsp_gpio.h"
#include "OLED.h"

/* HXY register map. Startup settings follow the Betaflight HXY branch. */
#define HXY_REG_WHO_AM_I      0x01U
#define HXY_REG_COM_CFG       0x05U
#define HXY_REG_DATA_STAT     0x0BU
#define HXY_REG_ACCEL_X_H     0x0CU
#define HXY_REG_ACCEL_CONF    0x40U
#define HXY_REG_ACCEL_RANGE   0x41U
#define HXY_REG_GYRO_CONF     0x42U
#define HXY_REG_GYRO_RANGE    0x43U
#define HXY_REG_SOFT_RESET    0x4AU
#define HXY_REG_PWR_CTRL      0x7DU

#define HXY_CHIP_ID          0x6AU
#define HXY_RESET_KEY        0xA5U
#define HXY_SENSOR_ENABLE    0x0EU
#define HXY_BDU_ADDR_AUTO    0x50U
#define HXY_ACCEL_16G        0x03U
#define HXY_ACCEL_800HZ      0xABU
#define HXY_GYRO_2000DPS     0x00U
#define HXY_GYRO_3200HZ      0x8DU
#define HXY_CONFIG_ERRORS    0x30U
#define HXY_BOTH_READY       0x03U

#define HXY_SPI_READ_BIT     0x80U
#define SPI_TIMEOUT_MS       5U
#define STARTUP_TIMEOUT_MS   250U
#define VECTOR_BYTES         6U
#define SAMPLE_BYTES         (2U * VECTOR_BYTES)
#define ACCEL_MPS2_PER_LSB   (16.0f * 9.80665f / 32768.0f)
#define GYRO_RADPS_PER_LSB   (2000.0f * 0.01745329252f / 32768.0f)

static bool initialized;
static BspDmaTransfer sample_transfer;
static uint8_t sample_tx[1U + SAMPLE_BYTES] = {HXY_REG_ACCEL_X_H | HXY_SPI_READ_BIT};
static uint8_t sample_rx[sizeof(sample_tx)];

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *spi)
{
    if (spi == &hspi1) {
        ICM42688_NS_H();
        BSP_DmaCompleteFromISR(&sample_transfer, HAL_OK);
    }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *spi)
{
    if (spi == &hspi1) {
        BSP_DmaCompleteFromISR(&sample_transfer, HAL_ERROR);
    }
}

static ICM42688_Status read_sample_dma(void)
{
    BSP_DmaPrepare(&sample_transfer);
    ICM42688_NS_L();
    HAL_StatusTypeDef result = HAL_SPI_TransmitReceive_DMA(&hspi1, sample_tx, sample_rx,
                                                          sizeof(sample_tx));
    if (result == HAL_OK) {
        result = BSP_DmaWait(&sample_transfer, SPI_TIMEOUT_MS);
    }
    if (result == HAL_OK) {
        return ICM42688_OK;
    }

    if (result != HAL_BUSY) {
        /* Quiesce both DMA channels and clear peripheral flags before retry. */
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        (void)HAL_SPI_DeInit(&hspi1);
        __HAL_RCC_SPI1_FORCE_RESET();
        __HAL_RCC_SPI1_RELEASE_RESET();
        ICM42688_NS_H();
        __set_PRIMASK(primask);

        if (HAL_SPI_Init(&hspi1) == HAL_OK) {
            __HAL_SPI_ENABLE(&hspi1);
        } else {
            initialized = false;
        }
    } else {
        ICM42688_NS_H();
    }

    return result == HAL_TIMEOUT ? ICM42688_TIMEOUT : ICM42688_SPI_ERROR;
}

static ICM42688_Status spi_transfer(uint8_t *tx, uint8_t *rx, uint16_t count)
{
    ICM42688_NS_L();
    const HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi1, tx, rx, count,
                                                            SPI_TIMEOUT_MS);
    ICM42688_NS_H();

    switch (status) {
    case HAL_OK:
        return ICM42688_OK;
    case HAL_TIMEOUT:
        return ICM42688_TIMEOUT;
    default:
        return ICM42688_SPI_ERROR;
    }
}

static ICM42688_Status read_registers(uint8_t address, uint8_t *data, uint16_t count)
{
    uint8_t tx[1U + SAMPLE_BYTES] = {address | HXY_SPI_READ_BIT};
    uint8_t rx[1U + SAMPLE_BYTES];
    const ICM42688_Status status = spi_transfer(tx, rx, 1U + count);
    if (status == ICM42688_OK) {
        memcpy(data, &rx[1], count);
    }
    return status;
}

static ICM42688_Status write_register(uint8_t address, uint8_t value)
{
    uint8_t tx[] = {address, value};
    uint8_t rx[sizeof(tx)];
    return spi_transfer(tx, rx, sizeof(tx));
}

static ICM42688_Status check_chip_id(void)
{
    uint8_t id;
    const ICM42688_Status status = read_registers(HXY_REG_WHO_AM_I, &id, 1U);
    if (status != ICM42688_OK) {
        return status;
    }
    return (id == HXY_CHIP_ID) ? ICM42688_OK : ICM42688_ID_MISMATCH;
}

static ICM42688_Status check_data_ready(void)
{
    uint8_t flags;
    const ICM42688_Status status = read_registers(HXY_REG_DATA_STAT, &flags, 1U);
    if (status != ICM42688_OK) {
        return status;
    }
    if ((flags & HXY_CONFIG_ERRORS) != 0U) {
        return ICM42688_CONFIG_ERROR;
    }
    return ((flags & HXY_BOTH_READY) == HXY_BOTH_READY) ? ICM42688_OK : ICM42688_NOT_READY;
}

static ICM42688_Status configure_sensor(void)
{
    static const struct {
        uint8_t address;
        uint8_t value;
    } settings[] = {
        {HXY_REG_COM_CFG, HXY_BDU_ADDR_AUTO},
        {HXY_REG_ACCEL_RANGE, HXY_ACCEL_16G},
        {HXY_REG_GYRO_RANGE, HXY_GYRO_2000DPS},
        {HXY_REG_ACCEL_CONF, HXY_ACCEL_800HZ},
        {HXY_REG_GYRO_CONF, HXY_GYRO_3200HZ}
    };

    ICM42688_Status status = write_register(HXY_REG_PWR_CTRL, HXY_SENSOR_ENABLE);
    if (status != ICM42688_OK) {
        return status;
    }
    HAL_Delay(10U);

    for (size_t i = 0; i < sizeof(settings) / sizeof(settings[0]); ++i) {
        status = write_register(settings[i].address, settings[i].value);
        if (status != ICM42688_OK) {
            return status;
        }
    }
    HAL_Delay(1U);

    for (size_t i = 0; i < sizeof(settings) / sizeof(settings[0]); ++i) {
        uint8_t value;
        status = read_registers(settings[i].address, &value, 1U);
        if (status != ICM42688_OK) {
            return status;
        }
        if (value != settings[i].value) {
            return ICM42688_CONFIG_ERROR;
        }
    }
    return ICM42688_OK;
}

ICM42688_Status ICM42688_Init(void)
{
    initialized = false;
    ICM42688_NS_H();

    /* The board's 64 MHz SPI1 clock divided by 8 gives 8 MHz (HXY max 10 MHz). */
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
    hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
    hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
    if (HAL_SPI_Init(&hspi1) != HAL_OK) {
        return ICM42688_SPI_ERROR;
    }
    /* Establish the mode 3 idle clock level before the first CS assertion. */
    __HAL_SPI_ENABLE(&hspi1);
    HAL_Delay(1U);

    ICM42688_Status status = check_chip_id();
    if (status != ICM42688_OK) {
        return status;
    }
    status = write_register(HXY_REG_SOFT_RESET, HXY_RESET_KEY);
    if (status != ICM42688_OK) {
        return status;
    }
    HAL_Delay(10U);

    status = check_chip_id();
    if (status != ICM42688_OK) {
        return status;
    }
    status = configure_sensor();
    if (status != ICM42688_OK) {
        return status;
    }

    const uint32_t start = HAL_GetTick();
    do {
        status = check_data_ready();
        if (status != ICM42688_NOT_READY) {
            initialized = (status == ICM42688_OK);
            return status;
        }
        HAL_Delay(1U);
    } while ((HAL_GetTick() - start) < STARTUP_TIMEOUT_MS);

    return ICM42688_TIMEOUT;
}

static int16_t decode_axis(const uint8_t *bytes)
{
    return (int16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
}

ICM42688_Status ICM42688_ReadRaw(ICM42688_RawSample *sample)
{
    if (sample == NULL) {
        return ICM42688_INVALID_ARGUMENT;
    }
    if (!initialized) {
        return ICM42688_NOT_INITIALIZED;
    }

    ICM42688_Status status = check_data_ready();
    if (status != ICM42688_OK) {
        return status;
    }

    /* BDU protects each high/low byte pair during this contiguous read. */
    status = read_sample_dma();
    if (status != ICM42688_OK) {
        return status;
    }

    const uint8_t *data = &sample_rx[1];
    for (size_t axis = 0; axis < 3U; ++axis) {
        sample->accel[axis] = decode_axis(&data[2U * axis]);
        sample->gyro[axis] = decode_axis(&data[VECTOR_BYTES + 2U * axis]);
    }
    return ICM42688_OK;
}

ICM42688_Status ICM42688_Read(ICM42688_Sample *sample)
{
    if (sample == NULL) {
        return ICM42688_INVALID_ARGUMENT;
    }

    ICM42688_RawSample raw;
    const ICM42688_Status status = ICM42688_ReadRaw(&raw);
    if (status != ICM42688_OK) {
        return status;
    }

    for (size_t axis = 0; axis < 3U; ++axis) {
        sample->accel[axis] = raw.accel[axis] * ACCEL_MPS2_PER_LSB;
        sample->gyro[axis] = raw.gyro[axis] * GYRO_RADPS_PER_LSB;
    }
    return ICM42688_OK;
}
