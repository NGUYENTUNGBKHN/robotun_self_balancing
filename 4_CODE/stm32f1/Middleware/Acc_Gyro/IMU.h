/*
****************************************************************************************************************
 * @file       IMU.h
 * @brief      Complementary and Kalman Filter interface for MPU6050
 * @date       2026/10/29
 * @author     [Gentantun] (nguyenthanhtung8196@gmail.com)
 * @details    Calculates Roll/Pitch angles using Complementary & Kalman filters
 * @copyright  Copyright (c) 2026 RoboTun
****************************************************************************************************************
*/
#ifndef _ACCELERO_GYRO_H_
#define _ACCELERO_GYRO_H_

#ifdef __cplusplus
extern "C"
{
#endif

/***************************************************************************************************************
**                                                   INCLUDES
***************************************************************************************************************/
#include <stdint.h>
#include <stdbool.h>
#include "MPU6050_driver.h"

/***************************************************************************************************************
**                                            MACROS & CONSTANTS
***************************************************************************************************************/
/* Scale factors based on MPU6050 configuration:
 * ACCEL: +/- 2g  -> 16384 LSB/g
 * GYRO : +/- 2000 deg/s -> 16.4 LSB/(deg/s) (required by the DMP)
 */
#define ACCEL_SCALE_FACTOR_2G       (16384.0f)
#define GYRO_SCALE_FACTOR_2000DPS   (16.4f)
#define QUAT_SCALE_Q30              (1073741824.0f)

#define IMU_DMP_RATE_HZ             (200U)

#define RAD_TO_DEG                  (57.29577951308232f)

/***************************************************************************************************************
**                                            TYPE DEFINITIONS
***************************************************************************************************************/

/**
 * @brief 1D Kalman Filter state structure
 */
typedef struct
{
    float Q_angle;      /* Process noise variance for the accelerometer angle */
    float Q_bias;       /* Process noise variance for the gyro bias */
    float R_measure;    /* Measurement noise variance */
    
    float angle;        /* Calculated angle (state x_0) */
    float bias;         /* Calculated gyro bias (state x_1) */
    float rate;         /* Unbiased angular velocity */

    float P[2][2];      /* Error covariance matrix */
} kalman_filter_t;

/**
 * @brief Complementary Filter structure
 */
typedef struct
{
    float alpha;        /* Weighting factor: angle = alpha*(angle + gyro*dt) + (1-alpha)*accel_angle */
    float angle;        /* Filtered angle output */
} complementary_filter_t;

/**
 * @brief IMU attitude estimation container
 */
typedef struct
{
    /* Mounting offsets (deg), measured by IMU_Calibrate */
    float roll_offset;
    float pitch_offset;
    bool    is_calibrated;

    /* Scaled accelerometer (g) & gyro (deg/s) */
    float ax, ay, az;
    float gx, gy, gz;

    /* Accelerometer calculated angles (deg) */
    float accel_roll;
    float accel_pitch;

    /* DMP outputs (deg). Yaw drifts: no magnetometer */
    float dmp_roll;
    float dmp_pitch;
    float dmp_yaw;

    /* Filter outputs for Roll */
    float comp_roll;
    float kalman_roll;

    /* Filter outputs for Pitch */
    float comp_pitch;
    float kalman_pitch;

    /* Internal filter states */
    complementary_filter_t cf_roll;
    complementary_filter_t cf_pitch;
    kalman_filter_t        kf_roll;
    kalman_filter_t        kf_pitch;

    /* Driver handle */
    MPU6050_driver_t *driver;
} imu_sensor_t;

/***************************************************************************************************************
**                                         FUNCTION PROTOTYPES
***************************************************************************************************************/

/* Kalman Filter core routines */
void Kalman_Init(kalman_filter_t *kf, float Q_angle, float Q_bias, float R_measure);
float Kalman_Update(kalman_filter_t *kf, float new_angle, float new_rate, float dt);

/* Complementary Filter core routines */
void Complementary_Init(complementary_filter_t *cf, float alpha);
float Complementary_Update(complementary_filter_t *cf, float new_angle, float new_rate, float dt);

/* IMU High-level Management functions */
code_status_t IMU_Init(imu_sensor_t *imu, MPU6050_driver_t *driver);
void IMU_Calibrate(imu_sensor_t *imu, uint16_t sample_count);
bool IMU_Update(imu_sensor_t *imu);    /* true if new data */

#ifdef __cplusplus
}
#endif

#endif /* _ACCELERO_GYRO_H_ */
