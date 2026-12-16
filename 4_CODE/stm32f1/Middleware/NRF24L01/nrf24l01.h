/*
****************************************************************************************************************
 * @file       nrf24l01.h
 * @brief      NRF24L01+ 2.4GHz Wireless Transceiver driver header for STM32F1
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
 * @details    Full-featured NRF24L01+ driver supporting TX/RX modes, Auto-ACK,
 *             dynamic payload length, multi-pipe reception, and EXTI interrupt handling.
 * @ref        Nordic Semiconductor nRF24L01+ Product Specification v1.0
 * @copyright  Copyright (c) 2026 RoboTun
****************************************************************************************************************
*/
#ifndef _NRF24L01_H_
#define _NRF24L01_H_

#ifdef __cplusplus
extern "C"
{
#endif

/***************************************************************************************************************
**                                                   INCLUDES
***************************************************************************************************************/
#include <stdint.h>
#include <stdbool.h>
#include "common.h"
#include "stm32f1xx_hal.h"

/***************************************************************************************************************
**                                            HARDWARE PIN MAPPING
***************************************************************************************************************/
/* SPI1 Instance */
#define NRF24_SPI_INSTANCE              SPI1

/* SPI1 GPIOs: PA5 (SCK), PA6 (MISO), PA7 (MOSI) */
#define NRF24_SPI_PORT                  GPIOA
#define NRF24_SCK_PIN                   GPIO_PIN_5
#define NRF24_MISO_PIN                  GPIO_PIN_6
#define NRF24_MOSI_PIN                  GPIO_PIN_7

/* Chip Select Not (CSN / NSS1): PA4 */
#define NRF24_CSN_PORT                  GPIOA
#define NRF24_CSN_PIN                   GPIO_PIN_4

/* Chip Enable (CE): PB8 */
#define NRF24_CE_PORT                   GPIOB
#define NRF24_CE_PIN                    GPIO_PIN_8

/* Interrupt Request (IRQ): PB9 */
#define NRF24_IRQ_PORT                  GPIOB
#define NRF24_IRQ_PIN                   GPIO_PIN_9
#define NRF24_EXTI_IRQN                 EXTI9_5_IRQn

/***************************************************************************************************************
**                                          NRF24L01+ COMMANDS
***************************************************************************************************************/
#define NRF24_CMD_R_REGISTER            0x00U   /* Read command and status registers: 000A AAAA */
#define NRF24_CMD_W_REGISTER            0x20U   /* Write command and status registers: 001A AAAA */
#define NRF24_CMD_R_RX_PAYLOAD          0x61U   /* Read RX payload: 0110 0001 */
#define NRF24_CMD_W_TX_PAYLOAD          0xA0U   /* Write TX payload: 1010 0000 */
#define NRF24_CMD_FLUSH_TX              0xE1U   /* Flush TX FIFO: 1110 0001 */
#define NRF24_CMD_FLUSH_RX              0xE2U   /* Flush RX FIFO: 1110 0010 */
#define NRF24_CMD_REUSE_TX_PL           0xE3U   /* Reuse last transmitted payload: 1110 0011 */
#define NRF24_CMD_R_RX_PL_WID           0x60U   /* Read RX payload width: 0110 0000 */
#define NRF24_CMD_W_ACK_PAYLOAD         0xA8U   /* Write payload with ACK packet: 1010 1PPP */
#define NRF24_CMD_W_TX_PAYLOAD_NOACK    0xB0U   /* Disables AUTOACK on this specific packet: 1011 0000 */
#define NRF24_CMD_NOP                   0xFFU   /* No Operation: 1111 1111 */

#define NRF24_REG_MASK                  0x1FU   /* Register address mask */

/***************************************************************************************************************
**                                         NRF24L01+ REGISTER MAP
***************************************************************************************************************/
#define NRF24_REG_CONFIG                0x00U   /* Configuration Register */
#define NRF24_REG_EN_AA                 0x01U   /* Enable 'Auto Acknowledgment' Function */
#define NRF24_REG_EN_RXADDR             0x02U   /* Enabled RX Addresses */
#define NRF24_REG_SETUP_AW              0x03U   /* Setup of Address Widths */
#define NRF24_REG_SETUP_RETR            0x04U   /* Setup of Automatic Retransmission */
#define NRF24_REG_RF_CH                 0x05U   /* RF Channel */
#define NRF24_REG_RF_SETUP              0x06U   /* RF Setup Register */
#define NRF24_REG_STATUS                0x07U   /* Status Register */
#define NRF24_REG_OBSERVE_TX            0x08U   /* Transmit observe register */
#define NRF24_REG_RPD                   0x09U   /* Received Power Detector */
#define NRF24_REG_RX_ADDR_P0            0x0AU   /* Receive address data pipe 0 (5 bytes) */
#define NRF24_REG_RX_ADDR_P1            0x0BU   /* Receive address data pipe 1 (5 bytes) */
#define NRF24_REG_RX_ADDR_P2            0x0CU   /* Receive address data pipe 2 (1 byte) */
#define NRF24_REG_RX_ADDR_P3            0x0DU   /* Receive address data pipe 3 (1 byte) */
#define NRF24_REG_RX_ADDR_P4            0x0EU   /* Receive address data pipe 4 (1 byte) */
#define NRF24_REG_RX_ADDR_P5            0x0FU   /* Receive address data pipe 5 (1 byte) */
#define NRF24_REG_TX_ADDR               0x10U   /* Transmit address (5 bytes) */
#define NRF24_REG_RX_PW_P0              0x11U   /* Number of bytes in RX payload data pipe 0 */
#define NRF24_REG_RX_PW_P1              0x12U   /* Number of bytes in RX payload data pipe 1 */
#define NRF24_REG_RX_PW_P2              0x13U   /* Number of bytes in RX payload data pipe 2 */
#define NRF24_REG_RX_PW_P3              0x14U   /* Number of bytes in RX payload data pipe 3 */
#define NRF24_REG_RX_PW_P4              0x15U   /* Number of bytes in RX payload data pipe 4 */
#define NRF24_REG_RX_PW_P5              0x16U   /* Number of bytes in RX payload data pipe 5 */
#define NRF24_REG_FIFO_STATUS           0x17U   /* FIFO Status Register */
#define NRF24_REG_DYNPD                 0x1CU   /* Enable dynamic payload length */
#define NRF24_REG_FEATURE               0x1DU   /* Feature Register */

/***************************************************************************************************************
**                                           REGISTER BIT DEFINITIONS
***************************************************************************************************************/
/* CONFIG register bits */
#define NRF24_CONFIG_MASK_RX_DR         (1U << 6)   /* Mask interrupt caused by RX_DR */
#define NRF24_CONFIG_MASK_TX_DS         (1U << 5)   /* Mask interrupt caused by TX_DS */
#define NRF24_CONFIG_MASK_MAX_RT        (1U << 4)   /* Mask interrupt caused by MAX_RT */
#define NRF24_CONFIG_EN_CRC             (1U << 3)   /* Enable CRC */
#define NRF24_CONFIG_CRCO_2BYTE         (1U << 2)   /* CRC encoding: 0=1 byte, 1=2 bytes */
#define NRF24_CONFIG_PWR_UP             (1U << 1)   /* 1: POWER UP, 0: POWER DOWN */
#define NRF24_CONFIG_PRIM_RX            (1U << 0)   /* RX/TX control: 1=PRX, 0=PTX */

/* STATUS register bits */
#define NRF24_STATUS_RX_DR              (1U << 6)   /* Data Ready RX FIFO interrupt */
#define NRF24_STATUS_TX_DS              (1U << 5)   /* Data Sent TX FIFO interrupt */
#define NRF24_STATUS_MAX_RT             (1U << 4)   /* Maximum number of TX retransmits interrupt */
#define NRF24_STATUS_RX_P_NO_MASK       (0x07U << 1)/* Data pipe number for payload available */
#define NRF24_STATUS_TX_FULL            (1U << 0)   /* TX FIFO full flag */

/* FIFO_STATUS register bits */
#define NRF24_FIFO_TX_REUSE             (1U << 6)
#define NRF24_FIFO_TX_FULL              (1U << 5)
#define NRF24_FIFO_TX_EMPTY             (1U << 4)
#define NRF24_FIFO_RX_FULL              (1U << 1)
#define NRF24_FIFO_RX_EMPTY             (1U << 0)

/* RF_SETUP register bits */
#define NRF24_RF_SETUP_CONT_WAVE        (1U << 7)
#define NRF24_RF_SETUP_RF_DR_LOW        (1U << 5)   /* Set RF Data Rate to 250kbps */
#define NRF24_RF_SETUP_PLL_LOCK         (1U << 4)
#define NRF24_RF_SETUP_RF_DR_HIGH       (1U << 3)   /* Set RF Data Rate to 2Mbps */
#define NRF24_RF_SETUP_RF_PWR_MASK      (0x03U << 1)/* RF output power mask */

/* FEATURE register bits */
#define NRF24_FEATURE_EN_DPL            (1U << 2)   /* Enables Dynamic Payload Length */
#define NRF24_FEATURE_EN_ACK_PAY        (1U << 1)   /* Enables Payload with ACK */
#define NRF24_FEATURE_EN_DYN_ACK        (1U << 0)   /* Enables the W_TX_PAYLOAD_NOACK command */

/***************************************************************************************************************
**                                            CONFIGURATION ENUMS
***************************************************************************************************************/
/* Air Data Rate */
typedef enum
{
    NRF24_DATARATE_1MBPS = 0,
    NRF24_DATARATE_2MBPS,
    NRF24_DATARATE_250KBPS
} nrf24_datarate_t;

/* RF Output Power */
typedef enum
{
    NRF24_TXPOWER_MIN_18DBM = 0,    /* -18 dBm */
    NRF24_TXPOWER_LOW_12DBM,        /* -12 dBm */
    NRF24_TXPOWER_HIGH_6DBM,        /* -6 dBm */
    NRF24_TXPOWER_MAX_0DBM          /* 0 dBm */
} nrf24_power_t;

/* CRC Encoding Scheme */
typedef enum
{
    NRF24_CRC_DISABLED = 0,
    NRF24_CRC_8BIT,
    NRF24_CRC_16BIT
} nrf24_crc_t;

/* Address Width */
typedef enum
{
    NRF24_ADDR_WIDTH_3BYTES = 1,
    NRF24_ADDR_WIDTH_4BYTES = 2,
    NRF24_ADDR_WIDTH_5BYTES = 3
} nrf24_addr_width_t;

/* Data Pipe identifiers */
typedef enum
{
    NRF24_PIPE_0 = 0,
    NRF24_PIPE_1,
    NRF24_PIPE_2,
    NRF24_PIPE_3,
    NRF24_PIPE_4,
    NRF24_PIPE_5
} nrf24_pipe_t;

/***************************************************************************************************************
**                                         DRIVER OBJECT STRUCTURE
***************************************************************************************************************/
typedef struct NRF24L01_DRIVER_S nrf24l01_driver_t;

struct NRF24L01_DRIVER_S
{
    code_status_t (*init)(void);
    code_status_t (*checkConnection)(void);
    void          (*setChannel)(uint8_t channel);
    uint8_t       (*getChannel)(void);
    void          (*setDataRate)(nrf24_datarate_t datarate);
    void          (*setTxPower)(nrf24_power_t power);
    void          (*setCrc)(nrf24_crc_t crc);
    void          (*setAutoRetransmit)(uint8_t delay_250us, uint8_t count);
    void          (*openWritingPipe)(const uint8_t *addr);
    void          (*openReadingPipe)(uint8_t pipe, const uint8_t *addr);
    void          (*closeReadingPipe)(uint8_t pipe);
    void          (*startListening)(void);
    void          (*stopListening)(void);
    bool          (*available)(uint8_t *pipe_num);
    code_status_t (*read)(void *buf, uint8_t len);
    code_status_t (*write)(const void *buf, uint8_t len);
    void          (*flushRx)(void);
    void          (*flushTx)(void);
    uint8_t       (*getStatus)(void);
    void          (*clearInterrupts)(void);
    void          (*powerUp)(void);
    void          (*powerDown)(void);
};

/***************************************************************************************************************
**                                         FUNCTION PROTOTYPES
***************************************************************************************************************/

/**
 * @brief  Initialize SPI1 and GPIO pins for NRF24L01+ and apply default configuration.
 *         Default: Channel 76, 1Mbps, 0dBm, 16-bit CRC, Auto-ACK enabled, 5-byte address.
 * @return ROBO_SUCCESS if hardware and SPI initialized, ROBO_ERROR otherwise.
 */
code_status_t NRF24L01_Init(void);

/**
 * @brief  Verify SPI communication with NRF24L01+ by writing and verifying test data to TX_ADDR.
 * @return ROBO_SUCCESS if module responds correctly, ROBO_ERROR if not detected.
 */
code_status_t NRF24L01_CheckConnection(void);

/**
 * @brief  Set RF frequency channel.
 * @param  channel: Channel number (0 to 125, representing 2400MHz to 2525MHz).
 */
void NRF24L01_SetRFChannel(uint8_t channel);

/**
 * @brief  Get current RF frequency channel.
 * @return Channel number (0 to 125).
 */
uint8_t NRF24L01_GetRFChannel(void);

/**
 * @brief  Set RF Data Rate.
 * @param  datarate: NRF24_DATARATE_250KBPS, NRF24_DATARATE_1MBPS, or NRF24_DATARATE_2MBPS.
 */
void NRF24L01_SetDataRate(nrf24_datarate_t datarate);

/**
 * @brief  Set RF Output Power.
 * @param  power: NRF24_TXPOWER_MIN_18DBM, LOW_12DBM, HIGH_6DBM, or MAX_0DBM.
 */
void NRF24L01_SetTxPower(nrf24_power_t power);

/**
 * @brief  Set CRC encoding scheme.
 * @param  crc: NRF24_CRC_DISABLED, NRF24_CRC_8BIT, or NRF24_CRC_16BIT.
 */
void NRF24L01_SetCrc(nrf24_crc_t crc);

/**
 * @brief  Set Automatic Retransmission Delay and Count.
 * @param  delay_250us: Retransmit delay in multiples of 250us (0 = 250us, 15 = 4000us).
 * @param  count: Number of retransmissions (0 to 15, 0 = disabled).
 */
void NRF24L01_SetAutoRetransmit(uint8_t delay_250us, uint8_t count);

/**
 * @brief  Set Address Width for TX and RX.
 * @param  width: NRF24_ADDR_WIDTH_3BYTES, 4BYTES, or 5BYTES.
 */
void NRF24L01_SetAddressWidth(nrf24_addr_width_t width);

/**
 * @brief  Open pipe for transmission.
 * @param  addr: Pointer to 5-byte address buffer.
 */
void NRF24L01_OpenWritingPipe(const uint8_t *addr);

/**
 * @brief  Open data pipe for reception.
 * @param  pipe: Pipe index (0 to 5).
 * @param  addr: 5-byte address for Pipe 0 and 1; 1-byte LSB for Pipe 2-5.
 */
void NRF24L01_OpenReadingPipe(uint8_t pipe, const uint8_t *addr);

/**
 * @brief  Disable specified reading pipe.
 * @param  pipe: Pipe index (0 to 5).
 */
void NRF24L01_CloseReadingPipe(uint8_t pipe);

/**
 * @brief  Set static payload size for all pipes.
 * @param  size: Payload size in bytes (1 to 32).
 */
void NRF24L01_SetPayloadSize(uint8_t size);

/**
 * @brief  Get current static payload size.
 * @return Payload size in bytes.
 */
uint8_t NRF24L01_GetPayloadSize(void);

/**
 * @brief  Enable or disable Dynamic Payload length feature.
 * @param  enable: true to enable dynamic payload, false to disable.
 */
void NRF24L01_EnableDynamicPayloads(bool enable);

/**
 * @brief  Enable or disable custom Payload with ACK packet.
 * @param  enable: true to enable ACK payloads, false to disable.
 */
void NRF24L01_EnableAckPayload(bool enable);

/**
 * @brief  Start listening mode (PRX mode, CE high).
 */
void NRF24L01_StartListening(void);

/**
 * @brief  Stop listening mode (Standby-I mode, CE low).
 */
void NRF24L01_StopListening(void);

/**
 * @brief  Check if data is available in the RX FIFO.
 * @param  pipe_num: Pointer to store pipe number from which data arrived (can be NULL).
 * @return true if data is ready to be read, false otherwise.
 */
bool NRF24L01_Available(uint8_t *pipe_num);

/**
 * @brief  Get dynamic payload size of the received packet.
 * @return Size of the packet in RX FIFO (0 to 32 bytes).
 */
uint8_t NRF24L01_GetDynamicPayloadSize(void);

/**
 * @brief  Read received payload from RX FIFO.
 * @param  buf: Destination buffer.
 * @param  len: Number of bytes to read.
 * @return ROBO_SUCCESS if read successfully, ROBO_ERROR otherwise.
 */
code_status_t NRF24L01_Read(void *buf, uint8_t len);

/**
 * @brief  Transmit payload (blocking mode, waits for TX_DS or MAX_RT).
 * @param  buf: Data buffer to transmit.
 * @param  len: Number of bytes to transmit (max 32).
 * @return ROBO_SUCCESS if acknowledged/sent, ROBO_ERROR on timeout or MAX_RT failure.
 */
code_status_t NRF24L01_Write(const void *buf, uint8_t len);

/**
 * @brief  Transmit payload without requesting Auto-ACK.
 * @param  buf: Data buffer to transmit.
 * @param  len: Number of bytes to transmit (max 32).
 * @return ROBO_SUCCESS if transmitted, ROBO_ERROR on error.
 */
code_status_t NRF24L01_WriteNoAck(const void *buf, uint8_t len);

/**
 * @brief  Non-blocking write into TX FIFO and pulse CE to begin transmission.
 * @param  buf: Data buffer.
 * @param  len: Number of bytes (max 32).
 */
void NRF24L01_StartWrite(const void *buf, uint8_t len);

/**
 * @brief  Flush RX FIFO.
 */
void NRF24L01_FlushRx(void);

/**
 * @brief  Flush TX FIFO.
 */
void NRF24L01_FlushTx(void);

/**
 * @brief  Read STATUS register.
 * @return 8-bit STATUS register value.
 */
uint8_t NRF24L01_GetStatus(void);

/**
 * @brief  Clear RX_DR, TX_DS, and MAX_RT interrupt flags in STATUS register.
 */
void NRF24L01_ClearInterrupts(void);

/**
 * @brief  Power up radio (PWR_UP bit in CONFIG).
 */
void NRF24L01_PowerUp(void);

/**
 * @brief  Power down radio for lowest power consumption.
 */
void NRF24L01_PowerDown(void);

/**
 * @brief  Read single register from NRF24L01+.
 * @param  reg: Register address.
 * @return Register value.
 */
uint8_t NRF24L01_ReadReg(uint8_t reg);

/**
 * @brief  Write single register to NRF24L01+.
 * @param  reg: Register address.
 * @param  val: Value to write.
 */
void NRF24L01_WriteReg(uint8_t reg, uint8_t val);

/**
 * @brief  NRF24L01+ IRQ line interrupt service routine (called by EXTI9_5_IRQHandler).
 */
void NRF24L01_IRQ_Handler(void);

/**
 * @brief  Weak user callbacks invoked on hardware events (can be overridden in application code).
 */
void NRF24L01_OnDataReadyCallback(uint8_t pipe_num);
void NRF24L01_OnTxSuccessCallback(void);
void NRF24L01_OnTxFailedCallback(void);

/**
 * @brief  Get singleton driver interface instance.
 * @return Pointer to nrf24l01_driver_t.
 */
nrf24l01_driver_t *NRF24L01_GetDriver(void);

#ifdef __cplusplus
}
#endif

#endif /* _NRF24L01_H_ */
