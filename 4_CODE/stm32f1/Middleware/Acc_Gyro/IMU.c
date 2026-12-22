/*
****************************************************************************************************************
 * @file       IMU.c
 * @brief      Complementary and Kalman Filter implementation for MPU6050
 * @date       2026/10/29
 * @author     [Gentantun] (nguyenthanhtung8196@gmail.com)
 * @details    Provides attitude estimation (Roll & Pitch) using both Complementary and Kalman algorithms
 * @copyright  Copyright (c) 2026 RoboTun
****************************************************************************************************************
*/
/***************************************************************************************************************
**                                                   INCLUDES
***************************************************************************************************************/

#include <math.h>
#include "common.h"
#include <string.h>
#include "IMU.h"
#include "stm32f1xx_hal.h"
#include "tx_api.h"
#include "inv_mpu.h"
#include "inv_mpu_dmp_motion_driver.h"
#include "inv_port.h"
/***************************************************************************************************************
**                                         EXTERNAL FUNCTION PROTOTYPES
***************************************************************************************************************/


/***************************************************************************************************************
**                                        EXTERNAL VARIABLE DECLARATIONS
***************************************************************************************************************/


/***************************************************************************************************************
**                                          INTERNAL MACRO DEFINITIONS
***************************************************************************************************************/
/* Default filter parameters:
 * Complementary filter: alpha = 0.98f (98% gyro integration, 2% accel correction)
 * Kalman filter:
 *   Q_angle   = 0.001f  (variance of angle noise)
 *   Q_bias    = 0.003f  (variance of gyro bias noise)
 *   R_measure = 0.03f   (measurement noise variance from accelerometer)
 */
#define COMPLEMENTARY_ALPHA_DEFAULT     (0.98f)
#define KALMAN_Q_ANGLE_DEFAULT          (0.001f)
#define KALMAN_Q_BIAS_DEFAULT           (0.003f)
#define KALMAN_R_MEASURE_DEFAULT        (0.03f)

/***************************************************************************************************************
**                                         COMMON VARIABLE DEFINITIONS
***************************************************************************************************************/


/***************************************************************************************************************
**                                        INTERNAL VARIABLE DEFINITIONS
***************************************************************************************************************/
static MPU6050_driver_t *mpu;

/***************************************************************************************************************
**                                         INTERNAL FUNCTION PROTOTYPES
***************************************************************************************************************/


/***************************************************************************************************************
**                                             FUNCTION DEFINITIONS
***************************************************************************************************************/

/***************************************************************************************************************
**                                        KALMAN FILTER IMPLEMENTATION
***************************************************************************************************************/

/**
 * @brief  Initialize 1D Kalman Filter instance
 * @param  kf: Pointer to kalman_filter_t structure
 * @param  Q_angle: Process noise variance for the accelerometer angle
 * @param  Q_bias: Process noise variance for the gyro bias
 * @param  R_measure: Measurement noise variance
 */
void Kalman_Init(kalman_filter_t *kf, float Q_angle, float Q_bias, float R_measure)
{
    if (kf == NULL)
    {
        return;
    }

    kf->Q_angle   = Q_angle;
    kf->Q_bias    = Q_bias;
    kf->R_measure = R_measure;

    kf->angle = 0.0f;
    kf->bias  = 0.0f;
    kf->rate  = 0.0f;

    kf->P[0][0] = 0.0f;
    kf->P[0][1] = 0.0f;
    kf->P[1][0] = 0.0f;
    kf->P[1][1] = 0.0f;
}

/**
 * @brief  Kalman Filter update routine
 * @param  kf: Pointer to kalman_filter_t structure
 * @param  new_angle: Angle measured by accelerometer (in degrees)
 * @param  new_rate: Angular velocity measured by gyro (in deg/s)
 * @param  dt: Time delta since last update (in seconds)
 * @return Estimated angle in degrees
 */
float Kalman_Update(kalman_filter_t *kf, float new_angle, float new_rate, float dt)
{
    if (kf == NULL || dt <= 0.0f)
    {
        return (kf != NULL) ? kf->angle : 0.0f;
    }

    /* Step 1: Predict state
     * rate = new_rate - bias
     * angle = angle + rate * dt
     */
    kf->rate = new_rate - kf->bias;
    kf->angle += dt * kf->rate;

    /* Step 2: Update estimation error covariance matrix - Project ahead
     * P[0][0] += dt * (dt*P[1][1] - P[0][1] - P[1][0] + Q_angle)
     * P[0][1] -= dt * P[1][1]
     * P[1][0] -= dt * P[1][1]
     * P[1][1] += Q_bias * dt
     */
    kf->P[0][0] += dt * (dt * kf->P[1][1] - kf->P[0][1] - kf->P[1][0] + kf->Q_angle);
    kf->P[0][1] -= dt * kf->P[1][1];
    kf->P[1][0] -= dt * kf->P[1][1];
    kf->P[1][1] += kf->Q_bias * dt;

    /* Step 3: Measurement update - Innovation covariance
     * S = P[0][0] + R_measure
     */
    float S = kf->P[0][0] + kf->R_measure;

    /* Step 4: Calculate Kalman Gain
     * K[0] = P[0][0] / S
     * K[1] = P[1][0] / S
     */
    float K[2];
    K[0] = kf->P[0][0] / S;
    K[1] = kf->P[1][0] / S;

    /* Step 5: Calculate innovation / measurement residual
     * y = new_angle - angle
     */
    float y = new_angle - kf->angle;

    /* Step 6: Update state estimate
     * angle += K[0] * y
     * bias  += K[1] * y
     */
    kf->angle += K[0] * y;
    kf->bias  += K[1] * y;

    /* Step 7: Update error covariance matrix
     * P[0][0] -= K[0] * P[0][0]
     * P[0][1] -= K[0] * P[0][1]
     * P[1][0] -= K[1] * P[0][0]
     * P[1][1] -= K[1] * P[0][1]
     */
    float P00_temp = kf->P[0][0];
    float P01_temp = kf->P[0][1];

    kf->P[0][0] -= K[0] * P00_temp;
    kf->P[0][1] -= K[0] * P01_temp;
    kf->P[1][0] -= K[1] * P00_temp;
    kf->P[1][1] -= K[1] * P01_temp;

    return kf->angle;
}

/***************************************************************************************************************
**                                    COMPLEMENTARY FILTER IMPLEMENTATION
***************************************************************************************************************/

/**
 * @brief  Initialize Complementary Filter
 * @param  cf: Pointer to complementary_filter_t structure
 * @param  alpha: Filter weighting coefficient (typically 0.95 - 0.99)
 */
void Complementary_Init(complementary_filter_t *cf, float alpha)
{
    if (cf == NULL)
    {
        return;
    }

    cf->alpha = alpha;
    cf->angle = 0.0f;
}

/**
 * @brief  Complementary Filter update routine
 * @param  cf: Pointer to complementary_filter_t structure
 * @param  new_angle: Accelerometer measured angle in degrees
 * @param  new_rate: Gyroscope measured rate in deg/s
 * @param  dt: Time step in seconds
 * @return Filtered angle in degrees
 */
float Complementary_Update(complementary_filter_t *cf, float new_angle, float new_rate, float dt)
{
    if (cf == NULL || dt <= 0.0f)
    {
        return (cf != NULL) ? cf->angle : 0.0f;
    }

    /* High-pass filter for gyro integration + low-pass filter for accelerometer */
    cf->angle = cf->alpha * (cf->angle + new_rate * dt) + (1.0f - cf->alpha) * new_angle;

    return cf->angle;
}

/***************************************************************************************************************
**                                        HIGH LEVEL IMU IMPLEMENTATION
***************************************************************************************************************/

/**
 * @brief  Initialize I2C, sensor, DMP and filters
 * @note   Call from a thread. Replaces the separate driver->init() call.
 */
code_status_t IMU_Init(imu_sensor_t *imu)
{
    mpu = MPU6050_driver_create();
    if (mpu == NULL)
    {
        TRACE_INFO("Failed to create MPU6500 driver!\n");
        return ROBO_ERROR;
    }
    if (imu == NULL || mpu == NULL)
    {
        return ROBO_ERROR;
    }

    memset(imu, 0, sizeof(imu_sensor_t));
    imu->driver = mpu;

    Complementary_Init(&imu->cf_roll, COMPLEMENTARY_ALPHA_DEFAULT);
    Complementary_Init(&imu->cf_pitch, COMPLEMENTARY_ALPHA_DEFAULT);

    Kalman_Init(&imu->kf_roll, KALMAN_Q_ANGLE_DEFAULT, KALMAN_Q_BIAS_DEFAULT, KALMAN_R_MEASURE_DEFAULT);
    Kalman_Init(&imu->kf_pitch, KALMAN_Q_ANGLE_DEFAULT, KALMAN_Q_BIAS_DEFAULT, KALMAN_R_MEASURE_DEFAULT);

    return (inv_port_init(mpu, IMU_DMP_RATE_HZ) == 0) ? ROBO_SUCCESS : ROBO_ERROR;
}

/**
 * @brief  Drain the DMP FIFO and update angles and filters
 * @return true if at least one packet was processed
 */
bool IMU_Update(imu_sensor_t *imu)
{
    if (imu == NULL || imu->driver == NULL)
    {
        return false;
    }

    const float dt = 1.0f / (float)IMU_DMP_RATE_HZ;
    short gyro[3], accel[3], sensors;
    long quat[4];
    unsigned long timestamp;
    unsigned char more = 0U;
    bool updated = false;
    uint32_t count = 0U;

    do
    {
        if (dmp_read_fifo(gyro, accel, quat, &timestamp, &sensors, &more) != 0)
        {
            break;    /* FIFO empty, overflow or I2C error */
        }

        float q0 = (float)quat[0] / QUAT_SCALE_Q30;
        float q1 = (float)quat[1] / QUAT_SCALE_Q30;
        float q2 = (float)quat[2] / QUAT_SCALE_Q30;
        float q3 = (float)quat[3] / QUAT_SCALE_Q30;

        float sin_pitch = 2.0f * (q0 * q2 - q3 * q1);
        if (sin_pitch > 1.0f)  { sin_pitch = 1.0f; }
        if (sin_pitch < -1.0f) { sin_pitch = -1.0f; }

        imu->dmp_roll  = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2)) * RAD_TO_DEG
                         - imu->roll_offset;
        imu->dmp_pitch = asinf(sin_pitch) * RAD_TO_DEG - imu->pitch_offset;
        imu->dmp_yaw   = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3)) * RAD_TO_DEG;

        imu->ax = (float)accel[0] / ACCEL_SCALE_FACTOR_2G;
        imu->ay = (float)accel[1] / ACCEL_SCALE_FACTOR_2G;
        imu->az = (float)accel[2] / ACCEL_SCALE_FACTOR_2G;

        imu->gx = (float)gyro[0] / GYRO_SCALE_FACTOR_2000DPS;
        imu->gy = (float)gyro[1] / GYRO_SCALE_FACTOR_2000DPS;
        imu->gz = (float)gyro[2] / GYRO_SCALE_FACTOR_2000DPS;

        /* Own filters, kept for comparison with the DMP */
        imu->accel_roll  = atan2f(imu->ay, imu->az) * RAD_TO_DEG - imu->roll_offset;
        imu->accel_pitch = atan2f(-imu->ax, sqrtf(imu->ay * imu->ay + imu->az * imu->az)) * RAD_TO_DEG
                           - imu->pitch_offset;

        imu->comp_roll  = Complementary_Update(&imu->cf_roll, imu->accel_roll, imu->gx, dt);
        imu->comp_pitch = Complementary_Update(&imu->cf_pitch, imu->accel_pitch, imu->gy, dt);

        imu->kalman_roll  = Kalman_Update(&imu->kf_roll, imu->accel_roll, imu->gx, dt);
        imu->kalman_pitch = Kalman_Update(&imu->kf_pitch, imu->accel_pitch, imu->gy, dt);

        updated = true;
    } while (more > 0U && ++count < 40U);

    return updated;
}

/**
 * @brief  Set the current attitude as zero (roll & pitch)
 * @note   Keep the robot still at its reference position. Takes about 8 s plus sampling.
 *         The DMP calibrates the gyro bias during the still period.
 */
void IMU_Calibrate(imu_sensor_t *imu, uint16_t sample_count)
{
    if (imu == NULL || imu->driver == NULL || sample_count == 0U)
    {
        return;
    }

    tx_thread_sleep(8U * TX_TIMER_TICKS_PER_SECOND);
    (void)mpu_reset_fifo();

    imu->roll_offset  = 0.0f;
    imu->pitch_offset = 0.0f;

    float sum_roll = 0.0f, sum_pitch = 0.0f;
    uint16_t n = 0U;

    for (uint32_t tries = 0U; n < sample_count && tries < 2U * (uint32_t)sample_count; tries++)
    {
        tx_thread_sleep(1U);
        if (IMU_Update(imu))
        {
            sum_roll  += imu->dmp_roll;
            sum_pitch += imu->dmp_pitch;
            n++;
        }
    }

    if (n == 0U)
    {
        return;
    }

    imu->roll_offset  = sum_roll / (float)n;
    imu->pitch_offset = sum_pitch / (float)n;

    /* Restart filters from zero */
    imu->cf_roll.angle = imu->cf_pitch.angle = 0.0f;
    imu->kf_roll.angle = imu->kf_pitch.angle = 0.0f;

    imu->is_calibrated = true;
}

/***************************************************************************************************************
**                                                End of file
***************************************************************************************************************/
