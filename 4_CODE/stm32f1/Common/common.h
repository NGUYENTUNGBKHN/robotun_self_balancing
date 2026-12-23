/*
****************************************************************************************************************
 * @file       common.h
 * @brief      
 * @date       2026/10/24
 * @author     [Gentantun] (nguyenthanhtung8196@gmail.com)
 * @details    
 * @ref        
 * @copyright  Copyright (c) 2026 RoboTun
****************************************************************************************************************
*/
#ifndef _COMMON_H_
#define _COMMON_H_
#ifdef __cplusplus
extern "C"
{
#endif

/* CODE */
/* CODE */
#include <stdio.h>
#include "stm32f1xx.h"

typedef enum Code_Status_S
{
    ROBO_SUCCESS = 0,
    ROBO_ERROR
}code_status_t;

#define DEBUG
#if defined(DEBUG)
/* TRACE info : normal log */
#define TRACE_INFO(format, ... )                                                        \
    printf("%s (%d) : " format, __FUNCTION__, __LINE__, ##__VA_ARGS__)                  \
/* TRACE info : normal log */
#define ERROR(format, ... )                                                              \
    printf("%s (%d) : " format, __FUNCTION__, __LINE__, ##__VA_ARGS__)                  \

#else
#define TRACE_INFO(__format__, ...)
#define ERROR(__format__, ...)
#endif //  DEBUG

/* Main task communcation  */
#define MAIN_ID             0x0100
enum DISPLAY
{
    DISPLAY_CALIBRATION = 0x01,
};

#define MAIN_TO_DISPLAY_CALIBRATION        ((MAIN_ID) | (DISPLAY_CALIBRATION))

/* Com task communication */
#define COM_ID              0x0200
enum COM
{
    COM_GET_SENSOR_STATUS = 0x01,
    CON_SET_SENSOR_STATUS,
    COM_READ_DATA_SELF_FILTER,
};


#ifdef __cplusplus
}
#endif
#endif

