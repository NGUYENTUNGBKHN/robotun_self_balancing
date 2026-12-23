/*
****************************************************************************************************************
 * @file       inv_port.c
 * @brief      
 * @date       2026/12/23
 * @author     [Gentantun] (nguyenthanhtung8196@gmail.com)
 * @details    
 * @ref        
 * @copyright  Copyright (c) 2026 RoboTun
****************************************************************************************************************
*/
/***************************************************************************************************************
**                                                   INCLUDES
***************************************************************************************************************/
#include "inv_port.h"
#include "inv_mpu.h"
#include "inv_mpu_dmp_motion_driver.h"
#include "stm32f1xx_hal.h"
/***************************************************************************************************************
**                                         EXTERNAL FUNCTION PROTOTYPES
***************************************************************************************************************/


/***************************************************************************************************************
**                                        EXTERNAL VARIABLE DECLARATIONS
***************************************************************************************************************/


/***************************************************************************************************************
**                                          INTERNAL MACRO DEFINITIONS
***************************************************************************************************************/


/***************************************************************************************************************
**                                         COMMON VARIABLE DEFINITIONS
***************************************************************************************************************/


/***************************************************************************************************************
**                                        INTERNAL VARIABLE DEFINITIONS
***************************************************************************************************************/
static MPU6050_driver_t *s_drv;

/***************************************************************************************************************
**                                         INTERNAL FUNCTION PROTOTYPES
***************************************************************************************************************/


/***************************************************************************************************************
**                                             FUNCTION DEFINITIONS
***************************************************************************************************************/

int i2cWrite(unsigned char addr, unsigned char reg, unsigned char len, const unsigned char *data)
{
    if (HAL_I2C_Mem_Write(s_drv->handle, (uint16_t)(addr << 1), reg, I2C_MEMADD_SIZE_8BIT,
                          (uint8_t *)data, len, MPU6050_I2C_TIMEOUT_MS) != HAL_OK)
    {
        (void)s_drv->recover(s_drv);
        return -1;
    }
    return 0;
}

int i2cRead(unsigned char addr, unsigned char reg, unsigned char len, unsigned char *data)
{
    if (HAL_I2C_Mem_Read(s_drv->handle, (uint16_t)(addr << 1), reg, I2C_MEMADD_SIZE_8BIT,
                         data, len, MPU6050_I2C_TIMEOUT_MS) != HAL_OK)
    {
        (void)s_drv->recover(s_drv);
        return -1;
    }
    return 0;
}

void delay_ms(unsigned long ms)      { HAL_Delay(ms); }
unsigned long inv_port_get_ms(void)  { return HAL_GetTick(); }

/* Returns 0 on success, otherwise the number of the failed step */
int inv_port_init(MPU6050_driver_t *driver, unsigned short rate_hz)
{
    uint8_t id = 0U;

    s_drv = driver;

    if (driver->init(driver) != ROBO_SUCCESS)                        return 1;
    /* This copy of the library only has the MPU6050 register table */
    if (driver->who_am_i(driver, &id) != ROBO_SUCCESS || 
        (id != MPU6050_WHO_AM_I_VAL && id != MPU6050_WHO_AM_I_VAL_FAKE))
                                                                     return 2;
    if (mpu_init() != 0)                                             return 3;
    if (mpu_set_sensors(INV_XYZ_GYRO | INV_XYZ_ACCEL) != 0)          return 4;
    if (mpu_configure_fifo(INV_XYZ_GYRO | INV_XYZ_ACCEL) != 0)       return 5;
    if (mpu_set_sample_rate(rate_hz) != 0)                           return 6;
    if (dmp_load_motion_driver_firmware() != 0)                      return 7;
    TRACE_INFO("Load firmware DMP \n");
    /* 0x88 = identity matrix: sensor axes equal robot axes */
    if (dmp_set_orientation(0x88) != 0)                              return 8;
    if (dmp_enable_feature(DMP_FEATURE_6X_LP_QUAT | DMP_FEATURE_SEND_RAW_ACCEL |
                           DMP_FEATURE_SEND_CAL_GYRO | DMP_FEATURE_GYRO_CAL) != 0)
                                                                     return 9;
    if (dmp_set_fifo_rate(rate_hz) != 0)                             return 10;
    if (mpu_set_dmp_state(1) != 0)                                   return 11;
    return 0;
}

/************************************************ End of file *************************************************/
