/*
****************************************************************************************************************
 * @file       main.c
 * @brief      Application entry point for STM32F103xB (Cortex-M3) with Azure RTOS ThreadX
 * @date       2026/11/05
 * @author     [Gentantun] (nguyenthanhtung8196@gmail.com)
 * @details    Initialises hardware (72 MHz HSE + PLL), user LED on PC13, debug UART on PA9,
 *             dual DC motor driver (TIM2 CH1-CH4), dual quadrature encoders (PB0/PB1 and PB10/PB11),
 *             MPU6500 IMU, and enters the ThreadX kernel.
 *             Two threads are created:
 *               - thread_0: robot setup, then USB telemetry transmit
 *               - thread_1: background housekeeping tasks (LED indicator)
 *             Balancing loop runs in TIM4 interrupt at 200Hz with 3-stage cascade:
 *               Position Loop -> Velocity Loop -> Balance Loop.
 * @copyright  Copyright (c) 2026 RoboTunP
****************************************************************************************************************
*/
/***************************************************************************************************************
**                                                   INCLUDES
***************************************************************************************************************/
#include "main.h"
#include "tx_api.h"
/***************************************************************************************************************
**                                          INTERNAL MACRO DEFINITIONS
***************************************************************************************************************/

/***************************************************************************************************************
**                                             INTERNAL TYPE DEFINITIONS
***************************************************************************************************************/

/***************************************************************************************************************
**                                        INTERNAL VARIABLE DEFINITIONS
***************************************************************************************************************/

/***************************************************************************************************************
**                                         INTERNAL FUNCTION PROTOTYPES
***************************************************************************************************************/
static void SystemClock_Config(void);

/***************************************************************************************************************
**                                             FUNCTION DEFINITIONS
***************************************************************************************************************/


/**
 * @brief  Saturate a float to int16 range.
 */
static inline int16_t sat_i16(float v)
{
    if (v >  32767.0f) { return  32767; }
    if (v < -32768.0f) { return -32768; }
    return (int16_t)v;
}


/**
 * @brief  Application entry point.
 * @return Never returns (ThreadX scheduler takes over).
 */
int main(void)
{
    /* Initialise HAL */
    HAL_Init();

    /* Configure system clock: HSE 8 MHz -> PLL -> 72 MHz SYSCLK */
    SystemClock_Config();

    /* Peripheral initialisations */
    debug_uart_init();
    TRACE_INFO("STM32F1 Application started\n");

    /* Hand control to the ThreadX kernel - never returns */
    tx_kernel_enter();

    /* Infinite loop fallback */
    while (1)
    {
    }
}


// /**
//  * @brief  Thread 0 body - robot setup, then USB telemetry transmit.
//  *         tx_thread_sleep(1) = 1 tick; check TX_TIMER_TICKS_PER_SECOND
//  *         (100 -> 10 ms, enough for 50Hz telemetry).
//  * @param  thread_input  Thread parameter.
//  */
// static void thread_0_entry(ULONG thread_input)
// {

//     (void)thread_input;

//     /* Initialize IMU, calibrate and start 200Hz balancing timer */
//     Robot_Setup();

//     while (1)
//     {
//         // if (g_telemetry_pending && hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED)
//         // {
//         //     /* Copy snapshot atomically so the ISR cannot overwrite it mid-copy */
//         //     TX_DISABLE
//         //     pkt = robot_data;
//         //     g_telemetry_pending = 0U;
//         //     TX_RESTORE

//         //     (void)CDC_Transmit_FS((uint8_t *)&pkt, (uint16_t)(pkt.length + 3U));
//         // }

//         /* 1. Periodic sensor angle transmission via NRF24L01 (every 100ms = 10Hz) */
//         static uint32_t s_last_nrf_tx = 0U;
//         if ((HAL_GetTick() - s_last_nrf_tx) >= 100U)
//         {
//             s_last_nrf_tx = HAL_GetTick();

//             nrf_telemetry_t telem;
//             telem.pitch  = imu.kalman_pitch;
//             telem.gyro_y = imu.gy;

//             /* Send sensor pitch angle and gyro rate without blocking */
//             if (NRF24L01_WriteNoAck(&telem, sizeof(telem)) == ROBO_SUCCESS)
//             {
//                 // TRACE_INFO("[NRF24 TX] Sent Pitch: %.2f deg | GyroY: %.2f deg/s\r\n", telem.pitch, telem.gyro_y);
//             }
//         }

//         /* 2. Check NRF24L01 for incoming packets and log out */
//         uint8_t pipe = 0;
//         if (NRF24L01_Available(&pipe))
//         {
//             uint8_t rx_buf[32] = {0};
//             uint8_t rx_len = NRF24L01_GetDynamicPayloadSize();
//             if (rx_len == 0U || rx_len > 32U)
//             {
//                 rx_len = sizeof(nrf_remote_cmd_t);
//             }

//             if (NRF24L01_Read(rx_buf, rx_len) == ROBO_SUCCESS)
//             {
//                 if (rx_len == sizeof(nrf_remote_cmd_t))
//                 {
//                     nrf_remote_cmd_t *cmd = (nrf_remote_cmd_t *)rx_buf;
//                     // TRACE_INFO("[NRF24 RX] Pipe %d -> Speed: %d, Steer: %d, Stop: %d\r\n",
//                     //            pipe, cmd->joy_speed, cmd->joy_steer, cmd->btn_stop);
//                 }
//                 else
//                 {
//                     TRACE_INFO("[NRF24 RX] Pipe %d -> Received %d bytes\r\n", pipe, rx_len);
//                 }
//             }
//         }

//         tx_thread_sleep(1U);
//     }
// }

// /**
//  * @brief  Thread 1 body - background housekeeping tasks.
//  * @param  thread_input  Thread parameter.
//  */
// static void thread_1_entry(ULONG thread_input)
// {
//     (void)thread_input;

//     while (1)
//     {
//         if (!imu.is_calibrated)
//         {
//             /* During calibration: blink LED, keep motor stationary */
//             toggle_led();
//             tx_thread_sleep(10U);
//         }
//         else
//         {
//             /* Calibration completed: turn off LED */
//             HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
//             tx_thread_sleep(50U);
//         }
//     }
// }

/**
 * @brief  System clock configuration for STM32F103xB:
 *         SYSCLK = 72 MHz (HSE 8 MHz x 9)
 *         AHB    = 72 MHz (DIV1)
 *         APB1   = 36 MHz (DIV2, max 36 MHz)
 *         APB2   = 72 MHz (DIV1)
 */
static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.HSIState       = RCC_HSI_OFF;
    RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL     = RCC_PLL_MUL9;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        // Error_Handler();
    }

    RCC_ClkInitStruct.ClockType      = (RCC_CLOCKTYPE_SYSCLK |
                                        RCC_CLOCKTYPE_HCLK   |
                                        RCC_CLOCKTYPE_PCLK1  |
                                        RCC_CLOCKTYPE_PCLK2);
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
    {
        // Error_Handler();
    }
}



/***************************************************************************************************************
**                                                End of file
***************************************************************************************************************/