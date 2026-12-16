/*
****************************************************************************************************************
 * @file       display_task.c
 * @brief      
 * @date       2026/12/14
 * @author     [Gentantun] (nguyenthanhtung8196@gmail.com)
 * @details    
 * @ref        
 * @copyright  Copyright (c) 2026 RoboTun
****************************************************************************************************************
*/
/***************************************************************************************************************
**                                                   INCLUDES
***************************************************************************************************************/
#include <stdint.h>
#include <stdbool.h>
#include "kernel.h"
#include "tx_api.h"
#include "stm32f1xx_hal_conf.h"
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


/***************************************************************************************************************
**                                         INTERNAL FUNCTION PROTOTYPES
***************************************************************************************************************/
static void display_process(ULONG code);
static bool is_calibrated = true;
/***************************************************************************************************************
**                                             FUNCTION DEFINITIONS
***************************************************************************************************************/


/**
 * @brief  Initialise user LED (PC13 on Blue-Pill board, active-LOW).
 */
void led_init(void)
{
    GPIO_InitTypeDef gpio_init = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();

    gpio_init.Pin   = GPIO_PIN_13;
    gpio_init.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio_init.Pull  = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &gpio_init);

    /* Turn LED off at start (PC13 active-LOW) */
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
}

/**
 * @brief  Toggle user LED.
 */
void toggle_led(void)
{
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
}


void display_task(ULONG thread_input)
{
    UINT    status;
    ULONG   received_message;
    
    led_init();

    while (1)
    {
        /* code */
        status = tx_queue_receive(&DISPLAY_QUEUE, &received_message, 10);

        if (status == TX_SUCCESS)
        {
            display_process(received_message);
        } 

        if (is_calibrated)
        {
            /* During calibration: blink LED, keep motor stationary */
            toggle_led();
            tx_thread_sleep(10U);
        }
        else
        {
            /* Calibration completed: turn off LED */
            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
            tx_thread_sleep(50U);
        }
    }
    
}

static void display_process(ULONG code)
{
    switch (code)
    {
    case DISPLAY_CALIBRATION:
        is_calibrated = false;
        break;
    
    default:
        break;
    }
}

/***************************************************************************************************************
**                                                End of file
***************************************************************************************************************/

