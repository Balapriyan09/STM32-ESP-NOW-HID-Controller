/*
 * nrf24.c - nRF24L01+ low-level driver (STM32F411, HAL SPI1)
 *
 * Changes in this revision (architecture unchanged, API preserved):
 *  - CE is PA9 (via board_pins.h). IRQ on PB10 is used by the radio
 *    task through EXTI (see radio_manager / app_tasks).
 *  - Bulk SPI transfers (one HAL call per command, not per byte).
 *  - Hot-path additions: NRF24_ReadClearIrq() (read STATUS and clear
 *    TX_DS/MAX_RT in ONE 2-byte transaction), NRF24_ReadObserveTx().
 *  - NRF24_StartTransmit() no longer does two extra SPI reads
 *    (FIFO_STATUS, STATUS clear) before loading the payload: TX_FULL
 *    is taken from the STATUS byte returned by W_TX_PAYLOAD, and the
 *    IRQ flags are cleared at completion time.
 *  - Blocking waits go through NRF24_DelayMs(): RTOS delay once the
 *    scheduler runs (never spins a high priority task).
 *  - ~1500 lines of commented-out legacy code were removed.
 */
#include "nrf24.h"
#include "board_pins.h"
#include "board_config.h"

#include <string.h>
#include "FreeRTOS.h"
#include "task.h"

extern SPI_HandleTypeDef hspi1;

/* Driver timing */
/*
 * One SPI byte takes ~2 us on the wire. A failed byte must not hold
 * a high-priority RTOS task for long: 2 ms (1-2 HAL ticks) bounds it.
 */
#define NRF24_SPI_TIMEOUT_MS        2U
#define NRF24_POWERUP_DELAY_MS      2U
#define NRF24_CE_PULSE_US          15U

/* Driver state */
static NRF24_Config nrf24_config;
static uint8_t nrf24_address[NRF24_MAX_ADDRESS_WIDTH];
static bool nrf24_initialized = false;
static bool dwt_initialized = false;

/* ============================================================
 * DWT MICROSECOND DELAY
 * ============================================================ */

static void NRF24_DWT_Init(void)
{
    if (dwt_initialized) {
        return;
    }

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    dwt_initialized = true;
}

static void NRF24_DelayUs(uint32_t us)
{
    uint32_t start;
    uint32_t cycles;

    NRF24_DWT_Init();

    cycles = (SystemCoreClock / 1000000U) * us;
    start = DWT->CYCCNT;

    while ((uint32_t)(DWT->CYCCNT - start) < cycles) {
        __NOP();
    }
}

/*
 * Millisecond delay. Before the scheduler starts HAL_Delay() is fine;
 * afterwards an RTOS delay is used so that re-initialisation (run in
 * the supervisor task) never spin-waits and starves other tasks.
 */
static void NRF24_DelayMs(uint32_t ms)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
    {
        vTaskDelay(pdMS_TO_TICKS(ms) + 1U);
    }
    else
    {
        /* before the scheduler: busy-wait on the DWT cycle counter, NOT
         * HAL_Delay() - that depends on the tick interrupt, which stays masked
         * after any FreeRTOS call made before the scheduler starts. */
        while (ms-- > 0U) { NRF24_DelayUs(1000U); }
    }
}

/* ============================================================
 * GPIO CONTROL
 * ============================================================ */

static inline void NRF24_CE_High(void)
{
    HAL_GPIO_WritePin(
        NRF24_CE_GPIO_Port,
        NRF24_CE_Pin,
        GPIO_PIN_SET
    );
}

static inline void NRF24_CE_Low(void)
{
    HAL_GPIO_WritePin(
        NRF24_CE_GPIO_Port,
        NRF24_CE_Pin,
        GPIO_PIN_RESET
    );
}

static inline void NRF24_CSN_High(void)
{
    HAL_GPIO_WritePin(
        NRF24_CSN_GPIO_Port,
        NRF24_CSN_Pin,
        GPIO_PIN_SET
    );
}

static inline void NRF24_CSN_Low(void)
{
    HAL_GPIO_WritePin(
        NRF24_CSN_GPIO_Port,
        NRF24_CSN_Pin,
        GPIO_PIN_RESET
    );
}

/* ============================================================
 * SPI TRANSFER
 *
 * Returns true only when HAL_SPI_TransmitReceive succeeds.
 * ============================================================ */

/*
 * SPI fault latch.
 *
 * After the first failed transfer every later transfer fails fast
 * (no HAL call) until NRF24_SpiClearFault(). A multi-byte driver
 * sequence therefore costs at most ONE SPI timeout, not one per
 * byte. The RTOS radio task clears the latch and applies back-off.
 */
static volatile bool nrf24_spi_fault = false;
static volatile uint32_t nrf24_spi_transfer_count = 0U;
static volatile uint32_t nrf24_spi_error_count = 0U;


uint32_t NRF24_GetSpiTransferCount(void)
{
    return nrf24_spi_transfer_count;
}

bool NRF24_SpiFaulted(void)
{
    return nrf24_spi_fault;
}

void NRF24_SpiClearFault(void)
{
    nrf24_spi_fault = false;
}

uint32_t NRF24_GetSpiErrorCount(void)
{
    return nrf24_spi_error_count;
}

static bool NRF24_SPI_Transfer(uint8_t tx, uint8_t *rx)
{
    uint8_t received = 0xFFU;

    if (rx == NULL) {
        return false;
    }

    if (nrf24_spi_fault) {
        *rx = 0xFFU;
        return false;
    }

    if (HAL_SPI_TransmitReceive(
            &hspi1,
            &tx,
            &received,
            1U,
            NRF24_SPI_TIMEOUT_MS) != HAL_OK) {

        nrf24_spi_fault = true;
        nrf24_spi_error_count++;

        *rx = 0xFFU;
        return false;
    }

    *rx = received;
    return true;
}

/* ============================================================
 * CHECKED REGISTER ACCESS
 * ============================================================ */

 bool NRF24_ReadRegisterChecked(
    uint8_t reg,
    uint8_t *value)
{
    uint8_t ignored;
    bool ok;

    if (value == NULL) {
        return false;
    }

    NRF24_CSN_Low();

    ok = NRF24_SPI_Transfer(
        (uint8_t)(NRF24_CMD_R_REGISTER | (reg & 0x1FU)),
        &ignored
    );

    if (ok) {
        ok = NRF24_SPI_Transfer(
            NRF24_CMD_NOP,
            value
        );
    }

    NRF24_CSN_High();

    if (!ok) {
        *value = 0xFFU;
    }

    return ok;
}

static bool NRF24_WriteRegisterChecked(
    uint8_t reg,
    uint8_t value)
{
    uint8_t ignored;
    bool ok;

    NRF24_CSN_Low();

    ok = NRF24_SPI_Transfer(
        (uint8_t)(NRF24_CMD_W_REGISTER | (reg & 0x1FU)),
        &ignored
    );

    if (ok) {
        ok = NRF24_SPI_Transfer(value, &ignored);
    }

    NRF24_CSN_High();

    return ok;
}

static bool NRF24_WriteRegisterBufferChecked(
    uint8_t reg,
    const uint8_t *data,
    uint8_t length)
{
    uint8_t ignored;
    bool ok;

    if ((data == NULL) || (length == 0U)) {
        return false;
    }

    NRF24_CSN_Low();

    ok = NRF24_SPI_Transfer(
        (uint8_t)(NRF24_CMD_W_REGISTER | (reg & 0x1FU)),
        &ignored
    );

    for (uint8_t i = 0U; (i < length) && ok; i++) {
        ok = NRF24_SPI_Transfer(data[i], &ignored);
    }

    NRF24_CSN_High();

    return ok;
}

static bool NRF24_CommandChecked(uint8_t command)
{
    uint8_t ignored;
    bool ok;

    NRF24_CSN_Low();

    ok = NRF24_SPI_Transfer(command, &ignored);

    NRF24_CSN_High();

    return ok;
}

/* ============================================================
 * TX PAYLOAD
 * ============================================================ */

static bool NRF24_SPI_TransferBuffer(const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    if (nrf24_spi_fault)
    {
        return false;
    }

    nrf24_spi_transfer_count++;

    if (HAL_SPI_TransmitReceive(&hspi1, (uint8_t *)tx, rx, len,
                                NRF24_SPI_TIMEOUT_MS) != HAL_OK)
    {
        nrf24_spi_fault = true;
        nrf24_spi_error_count++;
        return false;
    }
    return true;
}

/*
 * W_TX_PAYLOAD in a single bulk transfer. The STATUS byte clocked out
 * with the command is returned (bit0 = TX_FULL).
 */
static bool NRF24_WriteTXPayload(
    const uint8_t *data,
    uint8_t length,
    uint8_t *status_out)
{
    uint8_t txbuf[1U + NRF24_MAX_PAYLOAD_SIZE];
    uint8_t rxbuf[1U + NRF24_MAX_PAYLOAD_SIZE];
    bool ok;

    if ((data == NULL) ||
        (length == 0U) ||
        (length > NRF24_MAX_PAYLOAD_SIZE)) {
        return false;
    }

    txbuf[0] = NRF24_CMD_W_TX_PAYLOAD;
    memcpy(&txbuf[1], data, length);

    NRF24_CSN_Low();
    ok = NRF24_SPI_TransferBuffer(txbuf, rxbuf, (uint16_t)(1U + length));
    NRF24_CSN_High();

    if (ok && (status_out != NULL)) {
        *status_out = rxbuf[0];
    }
    return ok;
}

/* ============================================================
 * CONFIGURATION HELPERS
 * ============================================================ */

static uint8_t NRF24_BuildRFSetup(
    NRF24_DataRate data_rate,
    NRF24_PaLevel pa_level)
{
    uint8_t value = 0U;

    switch (data_rate) {
        case NRF24_DATA_RATE_250KBPS:
            value |= NRF24_RF_SETUP_RF_DR_LOW;
            break;

        case NRF24_DATA_RATE_1MBPS:
            break;

        case NRF24_DATA_RATE_2MBPS:
            value |= NRF24_RF_SETUP_RF_DR_HIGH;
            break;

        default:
            break;
    }

    switch (pa_level) {
        case NRF24_PA_MIN:
            break;

        case NRF24_PA_LOW:
            value |= NRF24_RF_SETUP_RF_PWR_LOW;
            break;

        case NRF24_PA_HIGH:
            value |= NRF24_RF_SETUP_RF_PWR_HIGH;
            break;

        case NRF24_PA_MAX:
            value |= NRF24_RF_SETUP_RF_PWR_LOW |
                     NRF24_RF_SETUP_RF_PWR_HIGH;
            break;

        default:
            break;
    }

    return value;
}

static bool NRF24_ValidateConfig(const NRF24_Config *cfg)
{
    if (cfg == NULL) {
        return false;
    }

    if (cfg->channel > NRF24_MAX_CHANNEL) {
        return false;
    }

    if ((cfg->address_width < NRF24_MIN_ADDRESS_WIDTH) ||
        (cfg->address_width > NRF24_MAX_ADDRESS_WIDTH)) {
        return false;
    }

    if ((cfg->payload_len < NRF24_MIN_PAYLOAD_SIZE) ||
        (cfg->payload_len > NRF24_MAX_PAYLOAD_SIZE)) {
        return false;
    }

    if ((cfg->retry_delay > 15U) ||
        (cfg->retry_count > 15U)) {
        return false;
    }

    if ((cfg->data_rate < NRF24_DATA_RATE_250KBPS) ||
        (cfg->data_rate > NRF24_DATA_RATE_2MBPS)) {
        return false;
    }

    if ((cfg->pa_level < NRF24_PA_MIN) ||
        (cfg->pa_level > NRF24_PA_MAX)) {
        return false;
    }

    return true;
}

/* ============================================================
 * PUBLIC REGISTER DIAGNOSTICS
 *
 * These preserve the existing nrf24.h API.
 * For error-sensitive code, use checked functions internally.
 * ============================================================ */

uint8_t NRF24_ReadRegister(uint8_t reg)
{
    uint8_t value = 0xFFU;

    (void)NRF24_ReadRegisterChecked(reg, &value);

    return value;
}

void NRF24_WriteRegister(uint8_t reg, uint8_t value)
{
    (void)NRF24_WriteRegisterChecked(reg, value);
}

/* ============================================================
 * INITIALIZATION
 * ============================================================ */

bool NRF24_Init(
    const NRF24_Config *cfg,
    const uint8_t *tx_address)
{
    uint8_t config_reg;
    uint8_t readback;

    nrf24_initialized = false;

    NRF24_CE_Low();
    NRF24_CSN_High();

    if (!NRF24_ValidateConfig(cfg) || (tx_address == NULL)) {
        return false;
    }

    memcpy(&nrf24_config, cfg, sizeof(nrf24_config));

    memset(nrf24_address, 0, sizeof(nrf24_address));

    memcpy(
        nrf24_address,
        tx_address,
        cfg->address_width
    );

    NRF24_DWT_Init();

    /* Let the module and supply settle. */
    NRF24_DelayMs(5U);

    /* Enter powered-down configuration state. */
    if (!NRF24_WriteRegisterChecked(NRF24_REG_CONFIG, 0U)) {
        goto fail;
    }

    /* Auto acknowledgement and RX pipe 0. */
    if (!NRF24_WriteRegisterChecked(
            NRF24_REG_EN_AA,
            cfg->auto_ack ? 0x01U : 0x00U)) {
        goto fail;
    }

    if (!NRF24_WriteRegisterChecked(
            NRF24_REG_EN_RXADDR,
            cfg->auto_ack ? 0x01U : 0x00U)) {
        goto fail;
    }

    /* Address width: 3, 4 or 5 bytes -> register values 1, 2, 3. */
    if (!NRF24_WriteRegisterChecked(
            NRF24_REG_SETUP_AW,
            (uint8_t)(cfg->address_width - 2U))) {
        goto fail;
    }

    /* Auto-retransmit delay and count. */
    if (!NRF24_WriteRegisterChecked(
            NRF24_REG_SETUP_RETR,
            (uint8_t)((cfg->retry_delay << 4U) |
                       cfg->retry_count))) {
        goto fail;
    }

    if (!NRF24_WriteRegisterChecked(
            NRF24_REG_RF_CH,
            cfg->channel)) {
        goto fail;
    }

    if (!NRF24_WriteRegisterChecked(
            NRF24_REG_RF_SETUP,
            NRF24_BuildRFSetup(cfg->data_rate, cfg->pa_level))) {
        goto fail;
    }

    /* TX address. */
    if (!NRF24_WriteRegisterBufferChecked(
            NRF24_REG_TX_ADDR,
            nrf24_address,
            cfg->address_width)) {
        goto fail;
    }

    /* ACK address must match TX address when auto-ACK is enabled. */
    if (cfg->auto_ack) {
        if (!NRF24_WriteRegisterBufferChecked(
                NRF24_REG_RX_ADDR_P0,
                nrf24_address,
                cfg->address_width)) {
            goto fail;
        }
    }

    /* Fixed-size payload configuration. */
    if (!NRF24_WriteRegisterChecked(
            NRF24_REG_RX_PW_P0,
            cfg->payload_len)) {
        goto fail;
    }

    /* Disable dynamic payload and FEATURE functionality. */
    if (!NRF24_WriteRegisterChecked(NRF24_REG_DYNPD, 0x00U)) {
        goto fail;
    }

    if (!NRF24_WriteRegisterChecked(NRF24_REG_FEATURE, 0x00U)) {
        goto fail;
    }

    /* CRC configuration. */
    config_reg = 0U;

    if (cfg->crc_enabled) {
        config_reg |= NRF24_CONFIG_EN_CRC;

        if (cfg->crc_two_bytes) {
            config_reg |= NRF24_CONFIG_CRCO;
        }
    }

    /* Clear pending interrupt flags (write 1 to clear). */
    if (!NRF24_WriteRegisterChecked(
            NRF24_REG_STATUS,
            NRF24_STATUS_RX_DR |
            NRF24_STATUS_TX_DS |
            NRF24_STATUS_MAX_RT)) {
        goto fail;
    }

    if (!NRF24_CommandChecked(NRF24_CMD_FLUSH_TX)) {
        goto fail;
    }

    if (!NRF24_CommandChecked(NRF24_CMD_FLUSH_RX)) {
        goto fail;
    }

    /* PTX mode: PRIM_RX remains zero. */
    config_reg |= NRF24_CONFIG_PWR_UP;

    if (!NRF24_WriteRegisterChecked(
            NRF24_REG_CONFIG,
            config_reg)) {
        goto fail;
    }

    NRF24_DelayMs(NRF24_POWERUP_DELAY_MS);

    /* Verify SPI communication with a register readback. */
    if (!NRF24_ReadRegisterChecked(
            NRF24_REG_RF_CH,
            &readback)) {
        goto fail;
    }

    if (readback != cfg->channel) {
        goto fail;
    }

    nrf24_initialized = true;

    return true;

fail:
    NRF24_CE_Low();
    NRF24_CSN_High();
    nrf24_initialized = false;

    return false;
}

/* ============================================================
 * RUNTIME CONFIGURATION
 * ============================================================ */

bool NRF24_SetChannel(uint8_t channel)
{
    if (!nrf24_initialized ||
        (channel > NRF24_MAX_CHANNEL)) {
        return false;
    }

    if (!NRF24_WriteRegisterChecked(
            NRF24_REG_RF_CH,
            channel)) {
        return false;
    }

    nrf24_config.channel = channel;

    return true;
}

bool NRF24_SetDataRate(NRF24_DataRate data_rate)
{
    if (!nrf24_initialized ||
        (data_rate < NRF24_DATA_RATE_250KBPS) ||
        (data_rate > NRF24_DATA_RATE_2MBPS)) {
        return false;
    }

    if (!NRF24_WriteRegisterChecked(
            NRF24_REG_RF_SETUP,
            NRF24_BuildRFSetup(
                data_rate,
                nrf24_config.pa_level))) {
        return false;
    }

    nrf24_config.data_rate = data_rate;

    return true;
}

bool NRF24_SetPALevel(NRF24_PaLevel pa_level)
{
    if (!nrf24_initialized ||
        (pa_level < NRF24_PA_MIN) ||
        (pa_level > NRF24_PA_MAX)) {
        return false;
    }

    if (!NRF24_WriteRegisterChecked(
            NRF24_REG_RF_SETUP,
            NRF24_BuildRFSetup(
                nrf24_config.data_rate,
                pa_level))) {
        return false;
    }

    nrf24_config.pa_level = pa_level;

    return true;
}

bool NRF24_SetAddressWidth(uint8_t address_width)
{
    if (!nrf24_initialized ||
        (address_width < NRF24_MIN_ADDRESS_WIDTH) ||
        (address_width > NRF24_MAX_ADDRESS_WIDTH)) {
        return false;
    }

    if (!NRF24_WriteRegisterChecked(
            NRF24_REG_SETUP_AW,
            (uint8_t)(address_width - 2U))) {
        return false;
    }

    if (!NRF24_WriteRegisterBufferChecked(
            NRF24_REG_TX_ADDR,
            nrf24_address,
            address_width)) {
        return false;
    }

    if (nrf24_config.auto_ack) {
        if (!NRF24_WriteRegisterBufferChecked(
                NRF24_REG_RX_ADDR_P0,
                nrf24_address,
                address_width)) {
            return false;
        }
    }

    nrf24_config.address_width = address_width;

    return true;
}

bool NRF24_SetPayloadLength(uint8_t payload_len)
{
    if (!nrf24_initialized ||
        (payload_len < NRF24_MIN_PAYLOAD_SIZE) ||
        (payload_len > NRF24_MAX_PAYLOAD_SIZE)) {
        return false;
    }

    if (!NRF24_WriteRegisterChecked(
            NRF24_REG_RX_PW_P0,
            payload_len)) {
        return false;
    }

    nrf24_config.payload_len = payload_len;

    return true;
}

bool NRF24_SetRetry(
    uint8_t retry_delay,
    uint8_t retry_count)
{
    if (!nrf24_initialized ||
        (retry_delay > 15U) ||
        (retry_count > 15U)) {
        return false;
    }

    if (!NRF24_WriteRegisterChecked(
            NRF24_REG_SETUP_RETR,
            (uint8_t)((retry_delay << 4U) | retry_count))) {
        return false;
    }

    nrf24_config.retry_delay = retry_delay;
    nrf24_config.retry_count = retry_count;

    return true;
}

bool NRF24_SetAddress(const uint8_t *address)
{
    if (!nrf24_initialized || (address == NULL)) {
        return false;
    }

    if (!NRF24_WriteRegisterBufferChecked(
            NRF24_REG_TX_ADDR,
            address,
            nrf24_config.address_width)) {
        return false;
    }

    if (nrf24_config.auto_ack) {
        if (!NRF24_WriteRegisterBufferChecked(
                NRF24_REG_RX_ADDR_P0,
                address,
                nrf24_config.address_width)) {
            return false;
        }
    }

    memcpy(
        nrf24_address,
        address,
        nrf24_config.address_width
    );

    return true;
}

/* ============================================================
 * NON-BLOCKING TRANSMISSION
 * ============================================================ */
NRF24_TxResult NRF24_StartTransmit(
    const uint8_t *data,
    uint8_t length)
{
    uint8_t status = 0U;

    if (!nrf24_initialized)
    {
        NRF24_CE_Low();
        return NRF24_TX_NOT_INITIALIZED;
    }

    if ((data == NULL) ||
        (length == 0U) ||
        (length > NRF24_MAX_PAYLOAD_SIZE) ||
        (length != nrf24_config.payload_len))
    {
        NRF24_CE_Low();
        return NRF24_TX_INVALID_ARGUMENT;
    }

    NRF24_CE_Low();

    if (!NRF24_WriteTXPayload(data, length, &status))
    {
        NRF24_CE_Low();
        return NRF24_SpiFaulted()
            ? NRF24_TX_SPI_ERROR
            : NRF24_TX_DRIVER_ERROR;
    }

    /* STATUS bit0 is TX_FULL: the payload was not accepted. */
    if ((status & 0x01U) != 0U)
    {
        return NRF24_TX_FIFO_FULL;
    }

    /* >= 10 us CE pulse starts the transmission (bounded busy wait). */
    NRF24_CE_High();
    NRF24_DelayUs(NRF24_CE_PULSE_US);
    NRF24_CE_Low();

    return NRF24_TX_OK;
}

/* ============================================================
 * STATUS AND IRQ
 * ============================================================ */

uint8_t NRF24_GetStatus(void)
{
    uint8_t status = 0xFFU;

    NRF24_CSN_Low();

    (void)NRF24_SPI_Transfer(
        NRF24_CMD_NOP,
        &status
    );

    NRF24_CSN_High();

    return status;
}

void NRF24_ClearIRQFlags(uint8_t status_mask)
{
    status_mask &= (
        NRF24_STATUS_RX_DR |
        NRF24_STATUS_TX_DS |
        NRF24_STATUS_MAX_RT
    );

    if (status_mask == 0U) {
        return;
    }

    (void)NRF24_WriteRegisterChecked(
        NRF24_REG_STATUS,
        status_mask
    );
}

/* ============================================================
 * FIFO CONTROL
 * ============================================================ */

void NRF24_FlushTX(void)
{
    (void)NRF24_CommandChecked(NRF24_CMD_FLUSH_TX);
}

void NRF24_FlushRX(void)
{
    (void)NRF24_CommandChecked(NRF24_CMD_FLUSH_RX);
}

/* ============================================================
 * POWER CONTROL
 * ============================================================ */

bool NRF24_PowerUp(void)
{
    uint8_t config_reg;

    if (!nrf24_initialized) {
        return false;
    }

    if (!NRF24_ReadRegisterChecked(
            NRF24_REG_CONFIG,
            &config_reg)) {
        return false;
    }

    config_reg |= NRF24_CONFIG_PWR_UP;

    /* Keep the radio in PTX mode. */
    config_reg &= (uint8_t)~NRF24_CONFIG_PRIM_RX;

    if (!NRF24_WriteRegisterChecked(
            NRF24_REG_CONFIG,
            config_reg)) {
        return false;
    }

    NRF24_DelayMs(NRF24_POWERUP_DELAY_MS);

    return true;
}

bool NRF24_PowerDown(void)
{
    uint8_t config_reg;

    if (!nrf24_initialized) {
        return false;
    }

    NRF24_CE_Low();

    if (!NRF24_ReadRegisterChecked(
            NRF24_REG_CONFIG,
            &config_reg)) {
        return false;
    }

    config_reg &= (uint8_t)~NRF24_CONFIG_PWR_UP;

    return NRF24_WriteRegisterChecked(
        NRF24_REG_CONFIG,
        config_reg
    );
}

/* ============================================================
 * TX FIFO STATUS HELPERS
 * ============================================================ */

bool NRF24_IsTXFull(void)
{
    uint8_t fifo_status;

    if (!NRF24_ReadRegisterChecked(
            NRF24_REG_FIFO_STATUS,
            &fifo_status)) {
        /* Fail safe: treat an SPI error as unavailable/full. */
        return true;
    }

    return ((fifo_status & NRF24_FIFO_TX_FULL) != 0U);
}

bool NRF24_IsTXEmpty(void)
{
    uint8_t fifo_status;

    if (!NRF24_ReadRegisterChecked(
            NRF24_REG_FIFO_STATUS,
            &fifo_status)) {
        return false;
    }

    return ((fifo_status & NRF24_FIFO_TX_EMPTY) != 0U);
}



bool NRF24_GetStatusChecked(uint8_t *status)
{
    if (status == NULL) {
        return false;
    }

    *status = 0xFFU;

    NRF24_CSN_Low();

    bool ok = NRF24_SPI_Transfer(NRF24_CMD_NOP, status);

    NRF24_CSN_High();

    return ok;
}


bool NRF24_ClearIRQFlagsChecked(uint8_t status_mask)
{
    status_mask &= (
        NRF24_STATUS_RX_DR |
        NRF24_STATUS_TX_DS |
        NRF24_STATUS_MAX_RT
    );

    if (status_mask == 0U)
    {
        return true;
    }

    if (!nrf24_initialized || NRF24_SpiFaulted())
    {
        return false;
    }

    return NRF24_WriteRegisterChecked(
        NRF24_REG_STATUS,
        status_mask
    );
}

bool NRF24_FlushTXChecked(void)
{
    if (!nrf24_initialized || NRF24_SpiFaulted())
    {
        return false;
    }

    return NRF24_CommandChecked(NRF24_CMD_FLUSH_TX);
}





/* ============================================================
 * HOT-PATH HELPERS (radio task)
 * ============================================================ */

/*
 * One 2-byte transaction: W_REGISTER|STATUS with the flag mask.
 * The first byte clocked out is STATUS as it was BEFORE the clear, so
 * the radio task reads and acknowledges the interrupt flags atomically.
 */
bool NRF24_ReadClearIrq(uint8_t clear_mask, uint8_t *status_before)
{
    uint8_t tx[2];
    uint8_t rx[2] = {0xFFU, 0xFFU};
    bool ok;

    if (status_before == NULL) {
        return false;
    }
    *status_before = 0xFFU;

    if (!nrf24_initialized) {
        return false;
    }

    tx[0] = (uint8_t)(NRF24_CMD_W_REGISTER | NRF24_REG_STATUS);
    tx[1] = (uint8_t)(clear_mask & (NRF24_STATUS_RX_DR |
                                    NRF24_STATUS_TX_DS |
                                    NRF24_STATUS_MAX_RT));

    NRF24_CSN_Low();
    ok = NRF24_SPI_TransferBuffer(tx, rx, 2U);
    NRF24_CSN_High();

    if (ok) {
        *status_before = rx[0];
    }
    return ok;
}

/* OBSERVE_TX: [7:4] PLOS_CNT (lost packets), [3:0] ARC_CNT (retries). */
bool NRF24_ReadObserveTx(uint8_t *observe)
{
    return NRF24_ReadRegisterChecked(NRF24_REG_OBSERVE_TX, observe);
}

/* Reset PLOS_CNT (writing RF_CH clears it). */
bool NRF24_ResetPlosCount(void)
{
    return NRF24_WriteRegisterChecked(NRF24_REG_RF_CH, nrf24_config.channel);
}
