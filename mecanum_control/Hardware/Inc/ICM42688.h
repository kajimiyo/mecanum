#ifndef ICM42688_H
#define ICM42688_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ICM42688_OK = 0,
    ICM42688_NOT_READY,
    ICM42688_INVALID_ARGUMENT,
    ICM42688_NOT_INITIALIZED,
    ICM42688_SPI_ERROR,
    ICM42688_ID_MISMATCH,
    ICM42688_CONFIG_ERROR,
    ICM42688_TIMEOUT
} ICM42688_Status;

typedef struct {
    int16_t accel[3];    /* Sensor X, Y, Z, +/-16 g. */
    int16_t gyro[3];     /* Sensor X, Y, Z, +/-2000 deg/s. */
} ICM42688_RawSample;

typedef struct {
    float accel[3];      /* Sensor X, Y, Z, m/s^2. */
    float gyro[3];       /* Sensor X, Y, Z, rad/s. */
} ICM42688_Sample;

/* Call after CubeMX GPIO, DMA and SPI1 initialization. Configures the HXY
 * sensor for 800 Hz acceleration and 3200 Hz angular velocity. Serialize
 * SPI1 accesses in main/task context.
 */
ICM42688_Status ICM42688_Init(void);

/* Polls both data-ready bits, then receives the six axes using SPI1 DMA.
 * Waits for completion before returning and yields the CPU in a task.
 * Output is written only on ICM42688_OK. Axes use the sensor's orientation.
 */
ICM42688_Status ICM42688_ReadRaw(ICM42688_RawSample *sample);
ICM42688_Status ICM42688_Read(ICM42688_Sample *sample);

#ifdef __cplusplus
}
#endif

#endif /* ICM42688_H */
