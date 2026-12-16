/*
****************************************************************************************************************
 * @file       nrf24l01.c
 * @brief      NRF24L01+ 2.4GHz Wireless Transceiver driver implementation for STM32F1
 *             - SPI1:
 *                 MOSI1 -> PA7
 *                 MISO1 -> PA6
 *                 SCK1  -> PA5
 *                 NSS1  -> PA4 (Software CSN)
 *             - Control pins:
 *                 CE    -> PB8
 *                 IRQ   -> PB9 (EXTI9_5)
 * @date       2026/11/30
 * @author     [Gentantun] (nguyenthanhtung8196@gmail.com)
 * @details    Provides full control over NRF24L01+ transceiver module on STM32F103.
 * @copyright  Copyright (c) 2026 RoboTun
****************************************************************************************************************
*/
/***************************************************************************************************************
**                                                   INCLUDES
***************************************************************************************************************/
#include <string.h>
#include "nrf24l01.h"

/***************************************************************************************************************
**                                          INTERNAL MACRO DEFINITIONS
***************************************************************************************************************/
#define NRF24_CSN_LOW()     HAL_GPIO_WritePin(NRF24_CSN_PORT, NRF24_CSN_PIN, GPIO_PIN_RESET)
#define NRF24_CSN_HIGH()    HAL_GPIO_WritePin(NRF24_CSN_PORT, NRF24_CSN_PIN, GPIO_PIN_SET)

#define NRF24_CE_LOW()      HAL_GPIO_WritePin(NRF24_CE_PORT, NRF24_CE_PIN, GPIO_PIN_RESET)
#define NRF24_CE_HIGH()     HAL_GPIO_WritePin(NRF24_CE_PORT, NRF24_CE_PIN, GPIO_PIN_SET)

#define NRF24_DEFAULT_CHANNEL           76U     /* 2.476 GHz */
#define NRF24_DEFAULT_PAYLOAD_SIZE      32U    /* 32 bytes */
#define NRF24_TX_TIMEOUT_MS             100U   /* Blocking TX timeout */

/***************************************************************************************************************
**                                        INTERNAL VARIABLE DEFINITIONS
***************************************************************************************************************/
static SPI_HandleTypeDef s_hspi1;
static uint8_t           s_payload_size = NRF24_DEFAULT_PAYLOAD_SIZE;
static bool              s_is_listening = false;
static bool              s_dynamic_payloads_enabled = false;

/* Pre-calculated pipe address registers */
static const uint8_t s_rx_addr_reg[6] = {
    NRF24_REG_RX_ADDR_P0,
    NRF24_REG_RX_ADDR_P1,
    NRF24_REG_RX_ADDR_P2,
    NRF24_REG_RX_ADDR_P3,
    NRF24_REG_RX_ADDR_P4,
    NRF24_REG_RX_ADDR_P5
};

/* Pre-calculated pipe payload width registers */
static const uint8_t s_rx_pw_reg[6] = {
    NRF24_REG_RX_PW_P0,
    NRF24_REG_RX_PW_P1,
    NRF24_REG_RX_PW_P2,
    NRF24_REG_RX_PW_P3,
    NRF24_REG_RX_PW_P4,
    NRF24_REG_RX_PW_P5
};

/***************************************************************************************************************
**                                         INTERNAL FUNCTION PROTOTYPES
***************************************************************************************************************/
static void     NRF24_DelayUs(uint32_t us);
static void     NRF24_GPIO_Init(void);
static uint8_t  NRF24_SPI_TransmitReceive(uint8_t byte);
static void     NRF24_WriteBuffer(uint8_t reg, const uint8_t *buf, uint8_t len);
static void     NRF24_ReadBuffer(uint8_t reg, uint8_t *buf, uint8_t len);
static uint8_t  NRF24_SendCommand(uint8_t cmd);

/***************************************************************************************************************
**                                             FUNCTION DEFINITIONS
***************************************************************************************************************/

/*
****************************************************************************************************************
 *                  NRF24_DelayUs
 * @brief      Microsecond delay using DWT cycle counter with software fallback.
 * @param      us : Microseconds to wait
****************************************************************************************************************
*/
static void NRF24_DelayUs(uint32_t us)
{
    if ((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) && (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk))
    {
        uint32_t start = DWT->CYCCNT;
        uint32_t ticks = us * (SystemCoreClock / 1000000U);
        while ((DWT->CYCCNT - start) < ticks);
    }
    else
    {
        volatile uint32_t count = us * 12U;
        while (count--)
        {
            __NOP();
        }
    }
}

/*
****************************************************************************************************************
 *                  NRF24_GPIO_Init
 * @brief      Configure GPIO pins for SPI1 (PA5, PA6, PA7), CSN (PA4), CE (PB8), and IRQ (PB9).
****************************************************************************************************************
*/
static void NRF24_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio_init = {0};

    /* Enable Clocks */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();

    /* Enable DWT cycle counter for precise delay */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    /* 1. SPI1 SCK (PA5) and MOSI (PA7) - Alternate Function Push-Pull */
    gpio_init.Pin   = NRF24_SCK_PIN | NRF24_MOSI_PIN;
    gpio_init.Mode  = GPIO_MODE_AF_PP;
    gpio_init.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(NRF24_SPI_PORT, &gpio_init);

    /* 2. SPI1 MISO (PA6) - Input Floating / Pull-up */
    gpio_init.Pin   = NRF24_MISO_PIN;
    gpio_init.Mode  = GPIO_MODE_INPUT;
    gpio_init.Pull  = GPIO_PULLUP;
    HAL_GPIO_Init(NRF24_SPI_PORT, &gpio_init);

    /* 3. CSN (PA4) - Output Push-Pull, default HIGH */
    gpio_init.Pin   = NRF24_CSN_PIN;
    gpio_init.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio_init.Pull  = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(NRF24_CSN_PORT, &gpio_init);
    NRF24_CSN_HIGH();

    /* 4. CE (PB8) - Output Push-Pull, default LOW */
    gpio_init.Pin   = NRF24_CE_PIN;
    gpio_init.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio_init.Pull  = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(NRF24_CE_PORT, &gpio_init);
    NRF24_CE_LOW();

    /* 5. IRQ (PB9) - Input Falling Edge Interrupt with Pull-up */
    gpio_init.Pin   = NRF24_IRQ_PIN;
    gpio_init.Mode  = GPIO_MODE_IT_FALLING;
    gpio_init.Pull  = GPIO_PULLUP;
    HAL_GPIO_Init(NRF24_IRQ_PORT, &gpio_init);

    /* Configure NVIC for EXTI9_5 */
    HAL_NVIC_SetPriority(NRF24_EXTI_IRQN, 5, 0);
    HAL_NVIC_EnableIRQ(NRF24_EXTI_IRQN);
}

/*
****************************************************************************************************************
 *                  NRF24_SPI_TransmitReceive
 * @brief      Send and receive one byte synchronously via SPI1.
 * @param      byte : Data byte to send
 * @return     Received byte
****************************************************************************************************************
*/
static uint8_t NRF24_SPI_TransmitReceive(uint8_t byte)
{
    uint8_t rx_data = 0xFFU;
    HAL_SPI_TransmitReceive(&s_hspi1, &byte, &rx_data, 1U, 100U);
    return rx_data;
}

/*
****************************************************************************************************************
 *                  NRF24_SendCommand
 * @brief      Send a single-byte command to NRF24L01+.
 * @param      cmd : Command byte
 * @return     Status byte returned by NRF24L01+
****************************************************************************************************************
*/
static uint8_t NRF24_SendCommand(uint8_t cmd)
{
    NRF24_CSN_LOW();
    uint8_t status = NRF24_SPI_TransmitReceive(cmd);
    NRF24_CSN_HIGH();
    return status;
}

/*
****************************************************************************************************************
 *                  NRF24L01_ReadReg
 * @brief      Read a single register byte.
****************************************************************************************************************
*/
uint8_t NRF24L01_ReadReg(uint8_t reg)
{
    NRF24_CSN_LOW();
    NRF24_SPI_TransmitReceive(NRF24_CMD_R_REGISTER | (reg & NRF24_REG_MASK));
    uint8_t val = NRF24_SPI_TransmitReceive(NRF24_CMD_NOP);
    NRF24_CSN_HIGH();
    return val;
}

/*
****************************************************************************************************************
 *                  NRF24L01_WriteReg
 * @brief      Write a single register byte.
****************************************************************************************************************
*/
void NRF24L01_WriteReg(uint8_t reg, uint8_t val)
{
    NRF24_CSN_LOW();
    NRF24_SPI_TransmitReceive(NRF24_CMD_W_REGISTER | (reg & NRF24_REG_MASK));
    NRF24_SPI_TransmitReceive(val);
    NRF24_CSN_HIGH();
}

/*
****************************************************************************************************************
 *                  NRF24_ReadBuffer
 * @brief      Read multi-byte register or buffer.
****************************************************************************************************************
*/
static void NRF24_ReadBuffer(uint8_t reg, uint8_t *buf, uint8_t len)
{
    NRF24_CSN_LOW();
    NRF24_SPI_TransmitReceive(NRF24_CMD_R_REGISTER | (reg & NRF24_REG_MASK));
    HAL_SPI_Receive(&s_hspi1, buf, len, 100U);
    NRF24_CSN_HIGH();
}

/*
****************************************************************************************************************
 *                  NRF24_WriteBuffer
 * @brief      Write multi-byte register or buffer.
****************************************************************************************************************
*/
static void NRF24_WriteBuffer(uint8_t reg, const uint8_t *buf, uint8_t len)
{
    NRF24_CSN_LOW();
    NRF24_SPI_TransmitReceive(NRF24_CMD_W_REGISTER | (reg & NRF24_REG_MASK));
    HAL_SPI_Transmit(&s_hspi1, (uint8_t *)buf, len, 100U);
    NRF24_CSN_HIGH();
}

/*
****************************************************************************************************************
 *                  NRF24L01_Init
 * @brief      Initialize SPI1 and NRF24L01+ hardware transceiver.
****************************************************************************************************************
*/
code_status_t NRF24L01_Init(void)
{
    /* 1. Initialize GPIO pins (SCK=PA5, MISO=PA6, MOSI=PA7, CSN=PA4, CE=PB8, IRQ=PB9) */
    NRF24_GPIO_Init();

    /* 2. Initialize SPI1 peripheral (Master, Mode 0: CPOL=0, CPHA=0, 8-bit, 9MHz max) */
    __HAL_RCC_SPI1_CLK_ENABLE();
    s_hspi1.Instance               = NRF24_SPI_INSTANCE;
    s_hspi1.Init.Mode              = SPI_MODE_MASTER;
    s_hspi1.Init.Direction         = SPI_DIRECTION_2LINES;
    s_hspi1.Init.DataSize          = SPI_DATASIZE_8BIT;
    s_hspi1.Init.CLKPolarity       = SPI_POLARITY_LOW;
    s_hspi1.Init.CLKPhase          = SPI_PHASE_1EDGE;
    s_hspi1.Init.NSS               = SPI_NSS_SOFT;
    s_hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8; /* 72MHz / 8 = 9MHz (< 10MHz max) */
    s_hspi1.Init.FirstBit          = SPI_FIRSTBIT_MSB;
    s_hspi1.Init.TIMode            = SPI_TIMODE_DISABLE;
    s_hspi1.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
    s_hspi1.Init.CRCPolynomial     = 10U;

    if (HAL_SPI_Init(&s_hspi1) != HAL_OK)
    {
        return ROBO_ERROR;
    }

    /* Wait at least 100ms for Power-on reset (POR) */
    HAL_Delay(10);

    /* 3. Configure Retransmission: 1500us delay, 15 retries */
    NRF24L01_SetAutoRetransmit(0x05U, 15U);

    /* 4. Configure Data Rate: 1Mbps, Output Power: 0dBm */
    NRF24L01_SetDataRate(NRF24_DATARATE_1MBPS);
    NRF24L01_SetTxPower(NRF24_TXPOWER_MAX_0DBM);

    /* 5. Set default RF channel: 76 */
    NRF24L01_SetRFChannel(NRF24_DEFAULT_CHANNEL);

    /* 6. Enable 5-byte address width */
    NRF24L01_SetAddressWidth(NRF24_ADDR_WIDTH_5BYTES);

    /* 7. Enable Auto-ACK on all pipes (0-5) */
    NRF24L01_WriteReg(NRF24_REG_EN_AA, 0x3FU);

    /* 8. Enable RX address on Pipe 0 and Pipe 1 */
    NRF24L01_WriteReg(NRF24_REG_EN_RXADDR, 0x03U);

    /* 9. Set static payload size on all pipes */
    NRF24L01_SetPayloadSize(NRF24_DEFAULT_PAYLOAD_SIZE);

    /* 10. Clear interrupt flags */
    NRF24L01_ClearInterrupts();

    /* 11. Flush FIFOs */
    NRF24L01_FlushRx();
    NRF24L01_FlushTx();

    /* 12. Power Up in Standby-I mode with 16-bit CRC enabled */
    NRF24L01_SetCrc(NRF24_CRC_16BIT);
    NRF24L01_PowerUp();

    /* Wait 5ms for crystal oscillator to stabilize */
    HAL_Delay(5);

    /* 13. Verify hardware connection */
    if (NRF24L01_CheckConnection() != ROBO_SUCCESS)
    {
        return ROBO_ERROR;
    }

    return ROBO_SUCCESS;
}

/*
****************************************************************************************************************
 *                  NRF24L01_CheckConnection
 * @brief      Verify SPI communication by reading and writing test pattern to SETUP_AW register.
****************************************************************************************************************
*/
code_status_t NRF24L01_CheckConnection(void)
{
    /* Read current SETUP_AW */
    uint8_t original = NRF24L01_ReadReg(NRF24_REG_SETUP_AW);

    /* Write test pattern (0x02 = 4 bytes width) */
    NRF24L01_WriteReg(NRF24_REG_SETUP_AW, 0x02U);
    uint8_t readback = NRF24L01_ReadReg(NRF24_REG_SETUP_AW);

    /* Restore original value */
    NRF24L01_WriteReg(NRF24_REG_SETUP_AW, original);

    if (readback == 0x02U)
    {
        return ROBO_SUCCESS;
    }
    return ROBO_ERROR;
}

/*
****************************************************************************************************************
 *                  NRF24L01_SetRFChannel
****************************************************************************************************************
*/
void NRF24L01_SetRFChannel(uint8_t channel)
{
    if (channel > 125U)
    {
        channel = 125U;
    }
    NRF24L01_WriteReg(NRF24_REG_RF_CH, channel);
}

/*
****************************************************************************************************************
 *                  NRF24L01_GetRFChannel
****************************************************************************************************************
*/
uint8_t NRF24L01_GetRFChannel(void)
{
    return NRF24L01_ReadReg(NRF24_REG_RF_CH);
}

/*
****************************************************************************************************************
 *                  NRF24L01_SetDataRate
****************************************************************************************************************
*/
void NRF24L01_SetDataRate(nrf24_datarate_t datarate)
{
    uint8_t setup = NRF24L01_ReadReg(NRF24_REG_RF_SETUP);
    setup &= ~(NRF24_RF_SETUP_RF_DR_LOW | NRF24_RF_SETUP_RF_DR_HIGH);

    switch (datarate)
    {
        case NRF24_DATARATE_250KBPS:
            setup |= NRF24_RF_SETUP_RF_DR_LOW;
            break;
        case NRF24_DATARATE_2MBPS:
            setup |= NRF24_RF_SETUP_RF_DR_HIGH;
            break;
        case NRF24_DATARATE_1MBPS:
        default:
            /* Both bits 0 for 1Mbps */
            break;
    }
    NRF24L01_WriteReg(NRF24_REG_RF_SETUP, setup);
}

/*
****************************************************************************************************************
 *                  NRF24L01_SetTxPower
****************************************************************************************************************
*/
void NRF24L01_SetTxPower(nrf24_power_t power)
{
    uint8_t setup = NRF24L01_ReadReg(NRF24_REG_RF_SETUP);
    setup &= ~NRF24_RF_SETUP_RF_PWR_MASK;

    switch (power)
    {
        case NRF24_TXPOWER_MIN_18DBM:
            /* 00 */
            break;
        case NRF24_TXPOWER_LOW_12DBM:
            setup |= (0x01U << 1);
            break;
        case NRF24_TXPOWER_HIGH_6DBM:
            setup |= (0x02U << 1);
            break;
        case NRF24_TXPOWER_MAX_0DBM:
        default:
            setup |= (0x03U << 1);
            break;
    }
    NRF24L01_WriteReg(NRF24_REG_RF_SETUP, setup);
}

/*
****************************************************************************************************************
 *                  NRF24L01_SetCrc
****************************************************************************************************************
*/
void NRF24L01_SetCrc(nrf24_crc_t crc)
{
    uint8_t config = NRF24L01_ReadReg(NRF24_REG_CONFIG);
    config &= ~(NRF24_CONFIG_EN_CRC | NRF24_CONFIG_CRCO_2BYTE);

    switch (crc)
    {
        case NRF24_CRC_DISABLED:
            break;
        case NRF24_CRC_8BIT:
            config |= NRF24_CONFIG_EN_CRC;
            break;
        case NRF24_CRC_16BIT:
        default:
            config |= (NRF24_CONFIG_EN_CRC | NRF24_CONFIG_CRCO_2BYTE);
            break;
    }
    NRF24L01_WriteReg(NRF24_REG_CONFIG, config);
}

/*
****************************************************************************************************************
 *                  NRF24L01_SetAutoRetransmit
****************************************************************************************************************
*/
void NRF24L01_SetAutoRetransmit(uint8_t delay_250us, uint8_t count)
{
    if (delay_250us > 15U) delay_250us = 15U;
    if (count > 15U) count = 15U;
    NRF24L01_WriteReg(NRF24_REG_SETUP_RETR, (uint8_t)((delay_250us << 4) | count));
}

/*
****************************************************************************************************************
 *                  NRF24L01_SetAddressWidth
****************************************************************************************************************
*/
void NRF24L01_SetAddressWidth(nrf24_addr_width_t width)
{
    NRF24L01_WriteReg(NRF24_REG_SETUP_AW, (uint8_t)width);
}

/*
****************************************************************************************************************
 *                  NRF24L01_OpenWritingPipe
****************************************************************************************************************
*/
void NRF24L01_OpenWritingPipe(const uint8_t *addr)
{
    /* TX_ADDR must match RX_ADDR_P0 for Auto-ACK to work */
    NRF24_WriteBuffer(NRF24_REG_RX_ADDR_P0, addr, 5U);
    NRF24_WriteBuffer(NRF24_REG_TX_ADDR, addr, 5U);
    NRF24L01_WriteReg(NRF24_REG_RX_PW_P0, s_payload_size);
}

/*
****************************************************************************************************************
 *                  NRF24L01_OpenReadingPipe
****************************************************************************************************************
*/
void NRF24L01_OpenReadingPipe(uint8_t pipe, const uint8_t *addr)
{
    if (pipe > 5U) return;

    if (pipe <= 1U)
    {
        /* Pipe 0 and 1 take full 5-byte address */
        NRF24_WriteBuffer(s_rx_addr_reg[pipe], addr, 5U);
    }
    else
    {
        /* Pipes 2 to 5 take only 1 byte (LSB) */
        NRF24L01_WriteReg(s_rx_addr_reg[pipe], *addr);
    }

    /* Set payload width for this pipe */
    NRF24L01_WriteReg(s_rx_pw_reg[pipe], s_payload_size);

    /* Enable RX address for this pipe */
    uint8_t en_rxaddr = NRF24L01_ReadReg(NRF24_REG_EN_RXADDR);
    en_rxaddr |= (uint8_t)(1U << pipe);
    NRF24L01_WriteReg(NRF24_REG_EN_RXADDR, en_rxaddr);
}

/*
****************************************************************************************************************
 *                  NRF24L01_CloseReadingPipe
****************************************************************************************************************
*/
void NRF24L01_CloseReadingPipe(uint8_t pipe)
{
    if (pipe > 5U) return;
    uint8_t en_rxaddr = NRF24L01_ReadReg(NRF24_REG_EN_RXADDR);
    en_rxaddr &= (uint8_t)~(1U << pipe);
    NRF24L01_WriteReg(NRF24_REG_EN_RXADDR, en_rxaddr);
}

/*
****************************************************************************************************************
 *                  NRF24L01_SetPayloadSize
****************************************************************************************************************
*/
void NRF24L01_SetPayloadSize(uint8_t size)
{
    if (size > 32U) size = 32U;
    if (size == 0U) size = 1U;
    s_payload_size = size;

    for (uint8_t i = 0; i < 6U; i++)
    {
        NRF24L01_WriteReg(s_rx_pw_reg[i], s_payload_size);
    }
}

/*
****************************************************************************************************************
 *                  NRF24L01_GetPayloadSize
****************************************************************************************************************
*/
uint8_t NRF24L01_GetPayloadSize(void)
{
    return s_payload_size;
}

/*
****************************************************************************************************************
 *                  NRF24L01_EnableDynamicPayloads
****************************************************************************************************************
*/
void NRF24L01_EnableDynamicPayloads(bool enable)
{
    if (enable)
    {
        /* Enable dynamic payload feature in FEATURE reg */
        uint8_t feature = NRF24L01_ReadReg(NRF24_REG_FEATURE);
        feature |= NRF24_FEATURE_EN_DPL;
        NRF24L01_WriteReg(NRF24_REG_FEATURE, feature);

        /* Enable DPL on all pipes */
        NRF24L01_WriteReg(NRF24_REG_DYNPD, 0x3FU);
        s_dynamic_payloads_enabled = true;
    }
    else
    {
        uint8_t feature = NRF24L01_ReadReg(NRF24_REG_FEATURE);
        feature &= ~NRF24_FEATURE_EN_DPL;
        NRF24L01_WriteReg(NRF24_REG_FEATURE, feature);

        NRF24L01_WriteReg(NRF24_REG_DYNPD, 0x00U);
        s_dynamic_payloads_enabled = false;
    }
}

/*
****************************************************************************************************************
 *                  NRF24L01_EnableAckPayload
****************************************************************************************************************
*/
void NRF24L01_EnableAckPayload(bool enable)
{
    uint8_t feature = NRF24L01_ReadReg(NRF24_REG_FEATURE);
    if (enable)
    {
        feature |= (NRF24_FEATURE_EN_ACK_PAY | NRF24_FEATURE_EN_DPL);
        NRF24L01_WriteReg(NRF24_REG_FEATURE, feature);
        /* Enable dynamic payload on Pipe 0 and Pipe 1 for ACK payloads */
        NRF24L01_WriteReg(NRF24_REG_DYNPD, NRF24L01_ReadReg(NRF24_REG_DYNPD) | 0x03U);
        s_dynamic_payloads_enabled = true;
    }
    else
    {
        feature &= ~NRF24_FEATURE_EN_ACK_PAY;
        NRF24L01_WriteReg(NRF24_REG_FEATURE, feature);
    }
}

/*
****************************************************************************************************************
 *                  NRF24L01_StartListening
****************************************************************************************************************
*/
void NRF24L01_StartListening(void)
{
    uint8_t config = NRF24L01_ReadReg(NRF24_REG_CONFIG);
    config |= (NRF24_CONFIG_PWR_UP | NRF24_CONFIG_PRIM_RX);
    NRF24L01_WriteReg(NRF24_REG_CONFIG, config);

    /* Clear RX interrupt flag */
    NRF24L01_WriteReg(NRF24_REG_STATUS, NRF24_STATUS_RX_DR | NRF24_STATUS_TX_DS | NRF24_STATUS_MAX_RT);

    /* CE HIGH starts listening */
    NRF24_CE_HIGH();
    NRF24_DelayUs(130); /* 130us settling time for RX mode */
    s_is_listening = true;
}

/*
****************************************************************************************************************
 *                  NRF24L01_StopListening
****************************************************************************************************************
*/
void NRF24L01_StopListening(void)
{
    NRF24_CE_LOW();
    NRF24_DelayUs(100);

    /* Set PRIM_RX = 0 (PTX mode) */
    uint8_t config = NRF24L01_ReadReg(NRF24_REG_CONFIG);
    config &= ~NRF24_CONFIG_PRIM_RX;
    NRF24L01_WriteReg(NRF24_REG_CONFIG, config);

    s_is_listening = false;
}

/*
****************************************************************************************************************
 *                  NRF24L01_Available
****************************************************************************************************************
*/
bool NRF24L01_Available(uint8_t *pipe_num)
{
    uint8_t status = NRF24L01_GetStatus();
    uint8_t pipe = (status & NRF24_STATUS_RX_P_NO_MASK) >> 1;

    if (pipe <= 5U)
    {
        if (pipe_num != NULL)
        {
            *pipe_num = pipe;
        }
        return true;
    }

    /* Double-check FIFO_STATUS */
    uint8_t fifo_status = NRF24L01_ReadReg(NRF24_REG_FIFO_STATUS);
    if ((fifo_status & NRF24_FIFO_RX_EMPTY) == 0U)
    {
        if (pipe_num != NULL)
        {
            *pipe_num = pipe;
        }
        return true;
    }

    return false;
}

/*
****************************************************************************************************************
 *                  NRF24L01_GetDynamicPayloadSize
****************************************************************************************************************
*/
uint8_t NRF24L01_GetDynamicPayloadSize(void)
{
    NRF24_CSN_LOW();
    NRF24_SPI_TransmitReceive(NRF24_CMD_R_RX_PL_WID);
    uint8_t size = NRF24_SPI_TransmitReceive(NRF24_CMD_NOP);
    NRF24_CSN_HIGH();

    /* NRF24L01+ spec: if size > 32, payload is corrupted, must flush RX FIFO */
    if (size > 32U)
    {
        NRF24L01_FlushRx();
        return 0U;
    }
    return size;
}

/*
****************************************************************************************************************
 *                  NRF24L01_Read
****************************************************************************************************************
*/
code_status_t NRF24L01_Read(void *buf, uint8_t len)
{
    if (buf == NULL || len == 0U) return ROBO_ERROR;

    /* Read payload command */
    NRF24_CSN_LOW();
    NRF24_SPI_TransmitReceive(NRF24_CMD_R_RX_PAYLOAD);
    HAL_SPI_Receive(&s_hspi1, (uint8_t *)buf, len, 100U);
    NRF24_CSN_HIGH();

    /* Clear RX_DR flag */
    NRF24L01_WriteReg(NRF24_REG_STATUS, NRF24_STATUS_RX_DR);

    return ROBO_SUCCESS;
}

/*
****************************************************************************************************************
 *                  NRF24L01_StartWrite
****************************************************************************************************************
*/
void NRF24L01_StartWrite(const void *buf, uint8_t len)
{
    if (buf == NULL || len == 0U) return;
    if (len > 32U) len = 32U;

    /* Write TX payload command */
    NRF24_CSN_LOW();
    NRF24_SPI_TransmitReceive(NRF24_CMD_W_TX_PAYLOAD);
    HAL_SPI_Transmit(&s_hspi1, (uint8_t *)buf, len, 100U);
    NRF24_CSN_HIGH();

    /* Pulse CE high for at least 10us to trigger transmission */
    NRF24_CE_HIGH();
    NRF24_DelayUs(15);
    NRF24_CE_LOW();
}

/*
****************************************************************************************************************
 *                  NRF24L01_Write
****************************************************************************************************************
*/
code_status_t NRF24L01_Write(const void *buf, uint8_t len)
{
    if (buf == NULL || len == 0U) return ROBO_ERROR;

    bool was_listening = s_is_listening;
    if (was_listening)
    {
        NRF24L01_StopListening();
    }

    /* Clear previous TX interrupt flags */
    NRF24L01_WriteReg(NRF24_REG_STATUS, NRF24_STATUS_TX_DS | NRF24_STATUS_MAX_RT);

    /* Send packet */
    NRF24L01_StartWrite(buf, len);

    /* Wait for completion with timeout */
    uint32_t start_time = HAL_GetTick();
    uint8_t status = 0U;

    while (1)
    {
        status = NRF24L01_GetStatus();

        if (status & (NRF24_STATUS_TX_DS | NRF24_STATUS_MAX_RT))
        {
            break;
        }

        if ((HAL_GetTick() - start_time) > NRF24_TX_TIMEOUT_MS)
        {
            /* TX Timeout */
            NRF24L01_FlushTx();
            if (was_listening) NRF24L01_StartListening();
            return ROBO_ERROR;
        }
    }

    /* Clear TX_DS and MAX_RT flags */
    NRF24L01_WriteReg(NRF24_REG_STATUS, NRF24_STATUS_TX_DS | NRF24_STATUS_MAX_RT);

    if (was_listening)
    {
        NRF24L01_StartListening();
    }

    if (status & NRF24_STATUS_MAX_RT)
    {
        /* Max retries reached, packet lost */
        NRF24L01_FlushTx();
        return ROBO_ERROR;
    }

    return ROBO_SUCCESS;
}

/*
****************************************************************************************************************
 *                  NRF24L01_WriteNoAck
****************************************************************************************************************
*/
code_status_t NRF24L01_WriteNoAck(const void *buf, uint8_t len)
{
    if (buf == NULL || len == 0U) return ROBO_ERROR;
    if (len > 32U) len = 32U;

    bool was_listening = s_is_listening;
    if (was_listening)
    {
        NRF24L01_StopListening();
    }

    /* Ensure EN_DYN_ACK is enabled in FEATURE register */
    uint8_t feature = NRF24L01_ReadReg(NRF24_REG_FEATURE);
    if ((feature & NRF24_FEATURE_EN_DYN_ACK) == 0U)
    {
        NRF24L01_WriteReg(NRF24_REG_FEATURE, feature | NRF24_FEATURE_EN_DYN_ACK);
    }

    /* Clear interrupt flags */
    NRF24L01_WriteReg(NRF24_REG_STATUS, NRF24_STATUS_TX_DS | NRF24_STATUS_MAX_RT);

    /* Write TX payload with NOACK command */
    NRF24_CSN_LOW();
    NRF24_SPI_TransmitReceive(NRF24_CMD_W_TX_PAYLOAD_NOACK);
    HAL_SPI_Transmit(&s_hspi1, (uint8_t *)buf, len, 100U);
    NRF24_CSN_HIGH();

    /* Pulse CE high */
    NRF24_CE_HIGH();
    NRF24_DelayUs(15);
    NRF24_CE_LOW();

    /* Wait for transmission complete */
    uint32_t start_time = HAL_GetTick();
    while ((NRF24L01_GetStatus() & NRF24_STATUS_TX_DS) == 0U)
    {
        if ((HAL_GetTick() - start_time) > NRF24_TX_TIMEOUT_MS)
        {
            NRF24L01_FlushTx();
            if (was_listening) NRF24L01_StartListening();
            return ROBO_ERROR;
        }
    }

    NRF24L01_WriteReg(NRF24_REG_STATUS, NRF24_STATUS_TX_DS);

    if (was_listening)
    {
        NRF24L01_StartListening();
    }

    return ROBO_SUCCESS;
}

/*
****************************************************************************************************************
 *                  NRF24L01_FlushRx
****************************************************************************************************************
*/
void NRF24L01_FlushRx(void)
{
    NRF24_SendCommand(NRF24_CMD_FLUSH_RX);
}

/*
****************************************************************************************************************
 *                  NRF24L01_FlushTx
****************************************************************************************************************
*/
void NRF24L01_FlushTx(void)
{
    NRF24_SendCommand(NRF24_CMD_FLUSH_TX);
}

/*
****************************************************************************************************************
 *                  NRF24L01_GetStatus
****************************************************************************************************************
*/
uint8_t NRF24L01_GetStatus(void)
{
    return NRF24_SendCommand(NRF24_CMD_NOP);
}

/*
****************************************************************************************************************
 *                  NRF24L01_ClearInterrupts
****************************************************************************************************************
*/
void NRF24L01_ClearInterrupts(void)
{
    NRF24L01_WriteReg(NRF24_REG_STATUS, NRF24_STATUS_RX_DR | NRF24_STATUS_TX_DS | NRF24_STATUS_MAX_RT);
}

/*
****************************************************************************************************************
 *                  NRF24L01_PowerUp
****************************************************************************************************************
*/
void NRF24L01_PowerUp(void)
{
    uint8_t config = NRF24L01_ReadReg(NRF24_REG_CONFIG);
    if ((config & NRF24_CONFIG_PWR_UP) == 0U)
    {
        config |= NRF24_CONFIG_PWR_UP;
        NRF24L01_WriteReg(NRF24_REG_CONFIG, config);
        NRF24_DelayUs(1500); /* 1.5ms wake-up time */
    }
}

/*
****************************************************************************************************************
 *                  NRF24L01_PowerDown
****************************************************************************************************************
*/
void NRF24L01_PowerDown(void)
{
    NRF24_CE_LOW();
    uint8_t config = NRF24L01_ReadReg(NRF24_REG_CONFIG);
    config &= ~NRF24_CONFIG_PWR_UP;
    NRF24L01_WriteReg(NRF24_REG_CONFIG, config);
    s_is_listening = false;
}

/*
****************************************************************************************************************
 *                  NRF24L01_IRQ_Handler
 * @brief      NRF24L01+ IRQ line interrupt service routine.
****************************************************************************************************************
*/
void NRF24L01_IRQ_Handler(void)
{
    uint8_t status = NRF24L01_GetStatus();

    /* 1. RX Data Ready Interrupt */
    if (status & NRF24_STATUS_RX_DR)
    {
        uint8_t pipe = (status & NRF24_STATUS_RX_P_NO_MASK) >> 1;
        NRF24L01_OnDataReadyCallback(pipe);
    }

    /* 2. TX Data Sent Interrupt */
    if (status & NRF24_STATUS_TX_DS)
    {
        NRF24L01_OnTxSuccessCallback();
    }

    /* 3. MAX Retries Interrupt */
    if (status & NRF24_STATUS_MAX_RT)
    {
        NRF24L01_FlushTx();
        NRF24L01_OnTxFailedCallback();
    }

    /* Clear all triggered interrupt flags */
    NRF24L01_WriteReg(NRF24_REG_STATUS, status & (NRF24_STATUS_RX_DR | NRF24_STATUS_TX_DS | NRF24_STATUS_MAX_RT));
}

/*
****************************************************************************************************************
 *                  EXTI9_5_IRQHandler
 * @brief      EXTI Line 9 to Line 5 IRQ Handler (captures PB9 IRQ line for NRF24L01).
****************************************************************************************************************
*/
void EXTI9_5_IRQHandler(void)
{
    if (__HAL_GPIO_EXTI_GET_IT(NRF24_IRQ_PIN) != RESET)
    {
        __HAL_GPIO_EXTI_CLEAR_IT(NRF24_IRQ_PIN);
        NRF24L01_IRQ_Handler();
    }
}

/*
****************************************************************************************************************
 *                  Weak Callback implementations
****************************************************************************************************************
*/
__attribute__((weak)) void NRF24L01_OnDataReadyCallback(uint8_t pipe_num)
{
    (void)pipe_num;
}

__attribute__((weak)) void NRF24L01_OnTxSuccessCallback(void)
{
}

__attribute__((weak)) void NRF24L01_OnTxFailedCallback(void)
{
}

/*
****************************************************************************************************************
 *                  Driver Structure Instance
****************************************************************************************************************
*/
static nrf24l01_driver_t s_nrf24_driver = {
    .init              = NRF24L01_Init,
    .checkConnection   = NRF24L01_CheckConnection,
    .setChannel        = NRF24L01_SetRFChannel,
    .getChannel        = NRF24L01_GetRFChannel,
    .setDataRate       = NRF24L01_SetDataRate,
    .setTxPower        = NRF24L01_SetTxPower,
    .setCrc            = NRF24L01_SetCrc,
    .setAutoRetransmit = NRF24L01_SetAutoRetransmit,
    .openWritingPipe   = NRF24L01_OpenWritingPipe,
    .openReadingPipe   = NRF24L01_OpenReadingPipe,
    .closeReadingPipe  = NRF24L01_CloseReadingPipe,
    .startListening    = NRF24L01_StartListening,
    .stopListening     = NRF24L01_StopListening,
    .available         = NRF24L01_Available,
    .read              = NRF24L01_Read,
    .write             = NRF24L01_Write,
    .flushRx           = NRF24L01_FlushRx,
    .flushTx           = NRF24L01_FlushTx,
    .getStatus         = NRF24L01_GetStatus,
    .clearInterrupts   = NRF24L01_ClearInterrupts,
    .powerUp           = NRF24L01_PowerUp,
    .powerDown         = NRF24L01_PowerDown
};

nrf24l01_driver_t *NRF24L01_GetDriver(void)
{
    return &s_nrf24_driver;
}

/***************************************************************************************************************
**                                                End of file
***************************************************************************************************************/
