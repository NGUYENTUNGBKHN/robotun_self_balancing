/*
****************************************************************************************************************
 * @file       inv_port.h
 * @brief      Glue between InvenSense eMD and MPU6050_driver (STM32F1 HAL)
 * @date       2026/12/23
 * @author     [Gentantun] (nguyenthanhtung8196@gmail.com)
 * @details    
 * @ref        
 * @copyright  Copyright (c) 2026 RoboTun
****************************************************************************************************************
*/

#ifndef _INV_PORT_H_
#define _INV_PORT_H_
#ifdef __cplusplus
extern "C"
{
#endif

/* CODE */
#include "MPU6050_driver.h"

int  inv_port_init(MPU6050_driver_t *driver, unsigned short rate_hz);    /* 0 = OK */

/* Used by the InvenSense sources */
int  i2cWrite(unsigned char addr, unsigned char reg, unsigned char len, const unsigned char *data);
int  i2cRead(unsigned char addr, unsigned char reg, unsigned char len, unsigned char *data);
void delay_ms(unsigned long ms);
unsigned long inv_port_get_ms(void);


#ifdef __cplusplus
}
#endif
#endif




