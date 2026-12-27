#ifndef INS_H
#define INS_H

#include <stdbool.h>
#include <stdint.h>

#include "ICM42688.h"

typedef struct {
    float pit_angle;
    float yaw_angle;
    float yaw_tolangle;   /* Unwrapped yaw in radians. */
    float rol_angle;

    float pit_gyro;
    float yaw_gyro;
    float rol_gyro;

    float angle[3];       /* Pitch, roll, yaw in radians. */
    float gyro[3];        /* Pitch, roll, yaw in rad/s. */
    float accel[3];       /* Body X, Y, Z in m/s^2. */

    float last_yawangle;
    int16_t YawRoundCount;
    bool mag_valid;       /* A recent magnetic sample is correcting yaw. */
    ICM42688_Status imu_init_status;
    ICM42688_Status imu_read_status;
    uint8_t mag_init_status;
} INS_Info_Typedef;

extern INS_Info_Typedef INS_Info;

/* Initialize after CubeMX GPIO, SPI1 and I2C2. Call from main/task context. */
void INS_Init(void);
/* Call frequently in main/task context. Sampling is paced internally. */
void INS_Task(void);
bool INS_IsReady(void);

const float *get_INS_angle_point(void);
const float *get_gyro_data_point(void);
const float *get_accel_data_point(void);
const INS_Info_Typedef *get_ins_info_point(void);

#endif /* INS_H */
