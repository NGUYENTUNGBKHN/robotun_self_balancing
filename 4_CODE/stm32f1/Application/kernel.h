/*
****************************************************************************************************************
 * @file       kernel.h
 * @brief      
 * @date       2026/12/14
 * @author     [Gentantun] (nguyenthanhtung8196@gmail.com)
 * @details    
 * @ref        
 * @copyright  Copyright (c) 2026 RoboTun
****************************************************************************************************************
*/
#ifndef _KERNEL_H_
#define _KERNEL_H_
#ifdef __cplusplus
extern "C"
{
#endif

/* CODE */

#include "tx_api.h"
/* ThreadX resource sizing */

/* main task  */
#define MAIN_STACK_SIZE      2048U       /* thread_0 calls Robot_Setup + TRACE_INFO (printf) */
#define COM_STACK_SIZE       2048U
#define DISLAY_STACK_SIZE    1024U  

/*  */
#define TOTAL_BYTE_POOL_SIZE     9120U       /* Total byte pool for all stacks */

#define QUEUE_SIZE      256

#define DISPLAY_CALIBRATION 0x01

extern TX_QUEUE    MAIN_QUEUE;
extern TX_QUEUE    COM_QUEUE;
extern TX_QUEUE    DISPLAY_QUEUE;




#ifdef __cplusplus
}
#endif
#endif

