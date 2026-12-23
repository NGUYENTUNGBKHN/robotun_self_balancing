/*
****************************************************************************************************************
 * @file       main_task.h
 * @brief      
 * @date       2026/12/14
 * @author     [Gentantun] (nguyenthanhtung8196@gmail.com)
 * @details    
 * @ref        
 * @copyright  Copyright (c) 2026 RoboTun
****************************************************************************************************************
*/
#ifndef _MAIN_TASK_H_
#define _MAIN_TASK_H_
#ifdef __cplusplus
extern "C"
{
#endif

#include "stdint.h"
#include "tx_api.h"

/* CODE */
void main_send_mess(TX_QUEUE dest, uint16_t mess_id);

#ifdef __cplusplus
}
#endif
#endif
