#ifndef IST8310_H
#define IST8310_H

#include <stdint.h>

#define IST8310_DATA_READY_BIT 2U
#define IST8310_NO_ERROR       0x00U
#define IST8310_NO_SENSOR      0x40U
#define IST8310_IO_ERROR       0x41U

typedef struct ist8310_real_data_t {
    uint8_t status;
    float raw_mag[3];         /* Sensor X, Y, Z in microteslas. */
    float calibrated_mag[3];  /* Bias and per-axis gain corrected, in microteslas. */
    float mag_max[3];
    float mag_min[3];
    float mag_bias[3];
    float mag_scale[3];
} ist8310_real_data_t;

extern ist8310_real_data_t ist8310_Info;

/* Call after DMA, I2C2 and reset GPIO initialization. Serialize I2C2
 * accesses in main/task context. */
uint8_t ist8310_init(void);
/* Poll the current single measurement, receive the axes over I2C2 DMA,
 * then start the next measurement. The ready bit is set for a fresh sample. */
void IST8310_Info_Update(ist8310_real_data_t *info);
void ist8310_read_over(uint8_t *status_buf, ist8310_real_data_t *info);
void ist8310_read_mag(float mag[3]);
void mag_calibration(ist8310_real_data_t *info);
void simple_mag_calibration_messure(ist8310_real_data_t *info);

#endif /* IST8310_H */
