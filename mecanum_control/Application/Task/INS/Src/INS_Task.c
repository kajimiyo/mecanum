#include "INS_Task.h"

#include <math.h>

#include "ist8310.h"
#include "main.h"

#define INS_PERIOD_MS    5U
#define IMU_MAX_AGE_MS   50U
#define MAG_MAX_AGE_MS   30U
#define GRAVITY_MPS2     9.80665f
#define ACCEL_Z_BIAS_MPS2 0.604f
#define ACCEL_Z_GAIN      (GRAVITY_MPS2 / 4.8994f)
#define PI               3.14159265359f
#define GRAVITY_GAIN     3.0f
#define MAG_HEADING_GAIN 1.5f

/* Signed sensor axis number (1=X, 2=Y, 3=Z) for each body X/Y/Z axis.
 * Align both sensors to chassis X right, Y forward, Z up for field-oriented drive. */
static const int8_t imu_axes[3] = {1, 2, 3};
static const int8_t mag_axes[3] = {1, 2, 3};

INS_Info_Typedef INS_Info = {
    .imu_init_status = ICM42688_NOT_INITIALIZED,
    .imu_read_status = ICM42688_NOT_INITIALIZED,
    .mag_init_status = IST8310_NO_SENSOR
};

static float q[4];       /* Unit quaternion, body to world, W/X/Y/Z. */
static float mag_body[3];
static uint32_t last_poll_tick;
static uint32_t last_sample_tick;
static uint32_t last_mag_tick;
static bool attitude_valid;
static bool have_mag;

static void align_axes(const float sample[3], const int8_t axes[3], float body[3])
{
    for (uint8_t i = 0U; i < 3U; ++i) {
        const int8_t axis = axes[i];
        body[i] = (axis > 0) ? sample[axis - 1] : -sample[-axis - 1];
    }
}

static float dot(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static void cross(const float a[3], const float b[3], float result[3])
{
    result[0] = a[1] * b[2] - a[2] * b[1];
    result[1] = a[2] * b[0] - a[0] * b[2];
    result[2] = a[0] * b[1] - a[1] * b[0];
}

void INS_Init(void)
{
    attitude_valid = false;
    have_mag = false;
    INS_Info = (INS_Info_Typedef){
        .imu_init_status = ICM42688_NOT_INITIALIZED,
        .imu_read_status = ICM42688_NOT_INITIALIZED,
        .mag_init_status = IST8310_NO_SENSOR
    };
    INS_Info.imu_init_status = ICM42688_Init();
    INS_Info.mag_init_status = ist8310_init();
    last_poll_tick = HAL_GetTick() - INS_PERIOD_MS;
}

static void update_magnetometer(void)
{
    if (INS_Info.mag_init_status != IST8310_NO_ERROR) {
        return;
    }
    IST8310_Info_Update(&ist8310_Info);
    if ((ist8310_Info.status & (1U << IST8310_DATA_READY_BIT)) == 0U) {
        return;
    }

    const float *mag = ist8310_Info.calibrated_mag;
    const float magnitude_sq = dot(mag, mag);
    /* Reject near-zero readings and fields far above the geomagnetic field. */
    have_mag = magnitude_sq >= 5.0f * 5.0f && magnitude_sq <= 120.0f * 120.0f;
    if (have_mag) {
        align_axes(mag, mag_axes, mag_body);
        last_mag_tick = HAL_GetTick();
    }
}

static void seed_attitude(const float accel[3], uint32_t now)
{
    const float roll = atan2f(accel[1], accel[2]) * 0.5f;
    const float pitch = atan2f(-accel[0], sqrtf(accel[1] * accel[1] +
                                             accel[2] * accel[2])) * 0.5f;
    const float cr = cosf(roll), sr = sinf(roll);
    const float cp = cosf(pitch), sp = sinf(pitch);

    q[0] = cr * cp;
    q[1] = sr * cp;
    q[2] = cr * sp;
    q[3] = -sr * sp;

    /* Establish magnetic yaw immediately when a usable sample is available. */
    if (have_mag && now - last_mag_tick < MAG_MAX_AGE_MS) {
        const float north[3] = {1.0f - 2.0f * sp * sp, 2.0f * q[1] * q[2] - 2.0f * q[0] * q[3],
                                2.0f * q[1] * q[3] + 2.0f * q[0] * q[2]};
        const float east[3] = {0.0f, 1.0f - 2.0f * (q[1] * q[1] + q[3] * q[3]),
                               2.0f * q[2] * q[3] - 2.0f * q[0] * q[1]};
        const float mx = dot(north, mag_body);
        const float my = dot(east, mag_body);
        if (mx * mx + my * my >= 25.0f) {
            const float yaw = -0.5f * atan2f(my, mx);
            const float cy = cosf(yaw), sy = sinf(yaw);
            q[0] = cr * cp * cy + sr * sp * sy;
            q[1] = sr * cp * cy - cr * sp * sy;
            q[2] = cr * sp * cy + sr * cp * sy;
            q[3] = cr * cp * sy - sr * sp * cy;
            INS_Info.mag_valid = true;
        }
    }
}

static void integrate_attitude(const float accel[3], float accel_norm,
                               const float gyro[3], uint32_t now, float dt)
{
    const float w = q[0], x = q[1], y = q[2], z = q[3];
    const float gravity[3] = {2.0f * (x * z - w * y),
                              2.0f * (y * z + w * x),
                              1.0f - 2.0f * (x * x + y * y)};
    float correction[3] = {0.0f, 0.0f, 0.0f};

    /* A varying acceleration magnitude reduces the weight of the tilt correction. */
    const float weight = 1.0f - fabsf(accel_norm - GRAVITY_MPS2) / (0.25f * GRAVITY_MPS2);
    if (weight > 0.0f) {
        cross(accel, gravity, correction);
        for (uint8_t i = 0U; i < 3U; ++i) {
            correction[i] *= GRAVITY_GAIN * weight / accel_norm;
        }
    }

    INS_Info.mag_valid = false;
    if (have_mag && now - last_mag_tick < MAG_MAX_AGE_MS) {
        const float north[3] = {1.0f - 2.0f * (y * y + z * z),
                                2.0f * (x * y - w * z),
                                2.0f * (x * z + w * y)};
        const float vertical = dot(mag_body, gravity);
        const float horizontal[3] = {mag_body[0] - vertical * gravity[0],
                                     mag_body[1] - vertical * gravity[1],
                                     mag_body[2] - vertical * gravity[2]};
        if (dot(horizontal, horizontal) >= 25.0f) {
            float yaw_error[3];
            cross(horizontal, north, yaw_error);
            const float correction_rate = MAG_HEADING_GAIN *
                atan2f(dot(yaw_error, gravity), dot(horizontal, north));
            for (uint8_t i = 0U; i < 3U; ++i) {
                correction[i] += correction_rate * gravity[i];
            }
            INS_Info.mag_valid = true;
        }
    }

    const float dx = (gyro[0] + correction[0]) * 0.5f * dt;
    const float dy = (gyro[1] + correction[1]) * 0.5f * dt;
    const float dz = (gyro[2] + correction[2]) * 0.5f * dt;
    q[0] += -x * dx - y * dy - z * dz;
    q[1] +=  w * dx + y * dz - z * dy;
    q[2] +=  w * dy - x * dz + z * dx;
    q[3] +=  w * dz + x * dy - y * dx;

    const float inv_norm = 1.0f / sqrtf(q[0] * q[0] + q[1] * q[1] +
                                       q[2] * q[2] + q[3] * q[3]);
    for (uint8_t i = 0U; i < 4U; ++i) {
        q[i] *= inv_norm;
    }
}

static void publish_attitude(const float gyro[3])
{
    const float w = q[0], x = q[1], y = q[2], z = q[3];
    const float sin_pitch = 2.0f * (w * y - z * x);
    const float yaw = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));

    if (attitude_valid) {
        const float yaw_step = yaw - INS_Info.last_yawangle;
        if (yaw_step < -PI) {
            ++INS_Info.YawRoundCount;
        } else if (yaw_step > PI) {
            --INS_Info.YawRoundCount;
        }
    }
    INS_Info.last_yawangle = yaw;
    INS_Info.yaw_angle = INS_Info.angle[2] = yaw;
    INS_Info.yaw_tolangle = yaw + INS_Info.YawRoundCount * (2.0f * PI);
    INS_Info.pit_angle = INS_Info.angle[0] = asinf(fminf(1.0f, fmaxf(-1.0f, sin_pitch)));
    INS_Info.rol_angle = INS_Info.angle[1] =
        atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));

    INS_Info.pit_gyro = INS_Info.gyro[0] = gyro[1];
    INS_Info.rol_gyro = INS_Info.gyro[1] = gyro[0];
    INS_Info.yaw_gyro = INS_Info.gyro[2] = gyro[2];
}

void INS_Task(void)
{
    uint32_t now = HAL_GetTick();
    if (INS_Info.imu_init_status != ICM42688_OK || now - last_poll_tick < INS_PERIOD_MS) {
        return;
    }
    last_poll_tick = now;
    update_magnetometer();

    ICM42688_Sample sample;
    INS_Info.imu_read_status = ICM42688_Read(&sample);
    if (INS_Info.imu_read_status != ICM42688_OK) {
        if (HAL_GetTick() - last_sample_tick >= IMU_MAX_AGE_MS ||
            HAL_GetTick() - last_mag_tick >= MAG_MAX_AGE_MS) {
            INS_Info.mag_valid = false;
        }
        return;
    }
    now = HAL_GetTick();

    /* Sensor Z was measured at +5.503 and -4.295 m/s^2 in opposite 1 g poses. */
    sample.accel[2] = (sample.accel[2] - ACCEL_Z_BIAS_MPS2) * ACCEL_Z_GAIN;
    float gyro[3];
    align_axes(sample.gyro, imu_axes, gyro);
    align_axes(sample.accel, imu_axes, INS_Info.accel);
    const float accel_norm = sqrtf(dot(INS_Info.accel, INS_Info.accel));

    if (!attitude_valid) {
        if (fabsf(accel_norm - GRAVITY_MPS2) >= 0.25f * GRAVITY_MPS2) {
            return;
        }
        seed_attitude(INS_Info.accel, now);
    } else {
        const uint32_t elapsed = now - last_sample_tick;
        /* Skip integration over a long outage, then resume from the last attitude. */
        const float dt = (elapsed < IMU_MAX_AGE_MS) ? elapsed * 0.001f : 0.0f;
        integrate_attitude(INS_Info.accel, accel_norm, gyro, now, dt);
    }
    last_sample_tick = now;
    publish_attitude(gyro);
    attitude_valid = true;
}

bool INS_IsReady(void)
{
    return attitude_valid && HAL_GetTick() - last_sample_tick < IMU_MAX_AGE_MS;
}

const float *get_INS_angle_point(void)
{
    return INS_Info.angle;
}

const float *get_gyro_data_point(void)
{
    return INS_Info.gyro;
}

const float *get_accel_data_point(void)
{
    return INS_Info.accel;
}

const INS_Info_Typedef *get_ins_info_point(void)
{
    return &INS_Info;
}
