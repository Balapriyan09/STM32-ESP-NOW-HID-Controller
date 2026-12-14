#ifndef NRF24_H
#define NRF24_H

/*
 * ============================================================
 * nRF24L01+ LOW-LEVEL DRIVER
 * ============================================================
 *
 * STM32F411CEUx
 *
 * SPI1:
 *   PA5 -> SCK
 *   PA6 -> MISO
 *   PA7 -> MOSI
 *
 * Control:
 *   PA9  -> CE   (moved from PB0, see board_pins.h)
 *   PB2  -> CSN
 *   PB10 -> IRQ / EXTI
 *
 * Architecture:
 *
 *   EXTI ISR
 *       |
 *       v
 *   FreeRTOS notification
 *       |
 *       v
 *   RadioTask
 *       |
 *       v
 *   NRF24_GetStatus()
 *
 * This module is the ONLY module that should perform
 * nRF24 SPI/register operations.
 * ============================================================
 */

#include "main.h"

#include <stdint.h>
#include <stdbool.h>


#ifdef __cplusplus
extern "C" {
#endif


/* ============================================================
 * nRF24 REGISTER ADDRESSES
 * ============================================================
 */

#define NRF24_REG_CONFIG          0x00U
#define NRF24_REG_EN_AA           0x01U
#define NRF24_REG_EN_RXADDR       0x02U
#define NRF24_REG_SETUP_AW        0x03U
#define NRF24_REG_SETUP_RETR      0x04U
#define NRF24_REG_RF_CH           0x05U
#define NRF24_REG_RF_SETUP        0x06U
#define NRF24_REG_STATUS          0x07U
#define NRF24_REG_OBSERVE_TX      0x08U
#define NRF24_REG_RPD             0x09U

#define NRF24_REG_RX_ADDR_P0      0x0AU
#define NRF24_REG_TX_ADDR         0x10U

#define NRF24_REG_RX_PW_P0        0x11U

#define NRF24_REG_FIFO_STATUS     0x17U

#define NRF24_REG_DYNPD           0x1CU
#define NRF24_REG_FEATURE         0x1DU


/* ============================================================
 * nRF24 SPI COMMANDS
 * ============================================================
 */

#define NRF24_CMD_R_REGISTER      0x00U
#define NRF24_CMD_W_REGISTER      0x20U

#define NRF24_CMD_R_RX_PAYLOAD    0x61U
#define NRF24_CMD_W_TX_PAYLOAD    0xA0U

#define NRF24_CMD_FLUSH_TX        0xE1U
#define NRF24_CMD_FLUSH_RX        0xE2U

#define NRF24_CMD_REUSE_TX_PL     0xE3U

#define NRF24_CMD_NOP             0xFFU


/* ============================================================
 * STATUS BITS
 * ============================================================
 */

#define NRF24_STATUS_RX_DR_BIT    6U
#define NRF24_STATUS_TX_DS_BIT    5U
#define NRF24_STATUS_MAX_RT_BIT   4U

#define NRF24_STATUS_RX_DR        (1U << NRF24_STATUS_RX_DR_BIT)
#define NRF24_STATUS_TX_DS        (1U << NRF24_STATUS_TX_DS_BIT)
#define NRF24_STATUS_MAX_RT       (1U << NRF24_STATUS_MAX_RT_BIT)


/* ============================================================
 * CONFIG BITS
 * ============================================================
 */

#define NRF24_CONFIG_PRIM_RX_BIT  0U
#define NRF24_CONFIG_PWR_UP_BIT   1U
#define NRF24_CONFIG_CRCO_BIT     2U
#define NRF24_CONFIG_EN_CRC_BIT   3U

#define NRF24_CONFIG_PRIM_RX      (1U << NRF24_CONFIG_PRIM_RX_BIT)
#define NRF24_CONFIG_PWR_UP       (1U << NRF24_CONFIG_PWR_UP_BIT)
#define NRF24_CONFIG_CRCO         (1U << NRF24_CONFIG_CRCO_BIT)
#define NRF24_CONFIG_EN_CRC       (1U << NRF24_CONFIG_EN_CRC_BIT)


/* ============================================================
 * RF_SETUP BITS
 * ============================================================
 */

#define NRF24_RF_SETUP_RF_DR_LOW  (1U << 5U)
#define NRF24_RF_SETUP_RF_DR_HIGH (1U << 3U)

#define NRF24_RF_SETUP_RF_PWR_LOW (1U << 1U)
#define NRF24_RF_SETUP_RF_PWR_HIGH (1U << 2U)


/* ============================================================
 * FIFO STATUS
 * ============================================================
 */

#define NRF24_FIFO_TX_REUSE       (1U << 6U)
#define NRF24_FIFO_TX_FULL        (1U << 5U)
#define NRF24_FIFO_TX_EMPTY       (1U << 4U)


/* ============================================================
 * LIMITS
 * ============================================================
 */

#define NRF24_MIN_CHANNEL         0U
#define NRF24_MAX_CHANNEL         125U

#define NRF24_MIN_ADDRESS_WIDTH   3U
#define NRF24_MAX_ADDRESS_WIDTH   5U

#define NRF24_MAX_PAYLOAD_SIZE    32U

#define NRF24_MIN_PAYLOAD_SIZE    1U


/* ============================================================
 * DATA RATE
 * ============================================================
 *
 * All three nRF24L01+ data rates are supported.
 * ============================================================
 */

typedef enum
{
    NRF24_DATA_RATE_250KBPS = 0,
    NRF24_DATA_RATE_1MBPS,
    NRF24_DATA_RATE_2MBPS

} NRF24_DataRate;


/* ============================================================
 * PA LEVEL
 * ============================================================
 */

typedef enum
{
    NRF24_PA_MIN = 0,
    NRF24_PA_LOW,
    NRF24_PA_HIGH,
    NRF24_PA_MAX

} NRF24_PaLevel;


/* ============================================================
 * CONFIGURATION
 * ============================================================
 */

typedef struct
{
    /*
     * RF channel:
     *
     * 0..125
     *
     * RF frequency = 2400 + channel MHz
     */
    uint8_t channel;


    /*
     * All supported data rates:
     *
     * NRF24_DATA_RATE_250KBPS
     * NRF24_DATA_RATE_1MBPS
     * NRF24_DATA_RATE_2MBPS
     */
    NRF24_DataRate data_rate;


    /*
     * PA:
     *
     * NRF24_PA_MIN
     * NRF24_PA_LOW
     * NRF24_PA_HIGH
     * NRF24_PA_MAX
     */
    NRF24_PaLevel pa_level;


    /*
     * Address width:
     *
     * 3, 4 or 5 bytes
     */
    uint8_t address_width;


    /*
     * Fixed payload length.
     *
     * Maximum = 32 bytes.
     */
    uint8_t payload_len;


    /*
     * Auto retransmit delay.
     *
     * 0..15
     *
     * Delay = (retry_delay + 1) * 250 us
     */
    uint8_t retry_delay;


    /*
     * Auto retransmit count.
     *
     * 0..15
     */
    uint8_t retry_count;


    /*
     * Enable Enhanced ShockBurst auto ACK.
     *
     * true  = ACK enabled
     * false = ACK disabled
     */
    bool auto_ack;


    /*
     * Enable CRC.
     */
    bool crc_enabled;


    /*
     * false = 1-byte CRC
     * true  = 2-byte CRC
     *
     * Ignored if crc_enabled == false.
     */
    bool crc_two_bytes;

} NRF24_Config;


/* ============================================================
 * INITIALIZATION
 * ============================================================
 */

bool NRF24_Init(
    const NRF24_Config *cfg,
    const uint8_t *tx_address
);


/* ============================================================
 * RUNTIME CONFIGURATION
 * ============================================================
 */

bool NRF24_SetChannel(
    uint8_t channel
);


bool NRF24_SetDataRate(
    NRF24_DataRate data_rate
);


bool NRF24_SetPALevel(
    NRF24_PaLevel pa_level
);


bool NRF24_SetAddressWidth(
    uint8_t address_width
);


bool NRF24_SetPayloadLength(
    uint8_t payload_len
);


bool NRF24_SetRetry(
    uint8_t retry_delay,
    uint8_t retry_count
);


bool NRF24_SetAddress(
    const uint8_t *address
);


/* ============================================================
 * TRANSMISSION
 * ============================================================
 *
 * Non-blocking.
 *
 * The function writes the packet into the TX FIFO and
 * pulses CE. It returns immediately.
 *
 * The result is later determined from STATUS:
 *
 *   TX_DS  -> successful transmission
 *   MAX_RT -> maximum retransmissions reached
 *
 * IMPORTANT:
 * Only RadioTask should call this.
 * ============================================================
 */

/*
 * Starts a non-blocking transmission.
 *
 * Returns true only when the payload was accepted by the driver
 * and CE was pulsed. This does not mean the packet was delivered;
 * check TX_DS or MAX_RT later.
 */
typedef enum
{
    NRF24_TX_OK = 0,
    NRF24_TX_INVALID_ARGUMENT,
    NRF24_TX_NOT_INITIALIZED,
    NRF24_TX_FIFO_FULL,
    NRF24_TX_SPI_ERROR,
    NRF24_TX_DRIVER_ERROR
} NRF24_TxResult;

NRF24_TxResult NRF24_StartTransmit(
    const uint8_t *data,
    uint8_t length
);


/* ============================================================
 * STATUS / IRQ
 * ============================================================
 */

uint8_t NRF24_GetStatus(
    void
);


void NRF24_ClearIRQFlags(
    uint8_t status_mask
);


/* ============================================================
 * FIFO CONTROL
 * ============================================================
 */

void NRF24_FlushTX(
    void
);


void NRF24_FlushRX(
    void
);


/* ============================================================
 * POWER CONTROL
 * ============================================================
 */

bool NRF24_PowerUp(
    void
);


bool NRF24_PowerDown(
    void
);


/* ============================================================
 * LOW-LEVEL DIAGNOSTICS
 * ============================================================
 *
 * These are intentionally exposed for diagnostics/test mode.
 *
 * Normal application code should not need them.
 * ============================================================
 */

uint8_t NRF24_ReadRegister(
    uint8_t reg
);


void NRF24_WriteRegister(
    uint8_t reg,
    uint8_t value
);


/* ============================================================
 * RADIO STATUS HELPERS
 * ============================================================
 */

bool NRF24_IsTXFull(
    void
);


bool NRF24_IsTXEmpty(
    void
);



bool NRF24_GetStatusChecked(uint8_t *status);


/* ============================================================
 * SPI FAULT HANDLING (for RTOS supervision)
 * ============================================================
 * After the first failed SPI byte, further transfers fail fast
 * until the latch is cleared.
 */
bool NRF24_SpiFaulted(void);
void NRF24_SpiClearFault(void);
uint32_t NRF24_GetSpiErrorCount(void);
uint32_t NRF24_GetSpiTransferCount(void);



bool NRF24_ClearIRQFlagsChecked(uint8_t flags);
bool NRF24_FlushTXChecked(void);
/* Register read that reports SPI failure (value is 0xFF on failure). */
bool NRF24_ReadRegisterChecked(uint8_t reg, uint8_t *value);

/* Hot-path helpers: read STATUS and clear IRQ flags in one transaction;
 * read OBSERVE_TX (retry counters); reset PLOS counter. */
bool NRF24_ReadClearIrq(uint8_t clear_mask, uint8_t *status_before);
bool NRF24_ReadObserveTx(uint8_t *observe);
bool NRF24_ResetPlosCount(void);

#ifdef __cplusplus
}
#endif


#endif /* NRF24_H */
