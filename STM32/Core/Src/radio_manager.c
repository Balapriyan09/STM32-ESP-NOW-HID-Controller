/*
 * radio_manager.c
 *
 * High-level non-blocking TX state machine (one packet in flight).
 *
 * Completion is IRQ driven: nRF24 IRQ (PB10, falling edge) ->
 * EXTI ISR -> RadioManager_OnIrq() + task notification -> Radio task
 * -> RadioManager_Service(true). A polling fallback (Service(false))
 * covers a missed edge; both paths are counted.
 *
 * Retry policy (v3.1): ARD = 250 us (500 us at 250 kbit/s) and ARC = 3 at 2 / 1 Mbit/s.
 * ARC = 3 keeps the radio busy up to ~1.9..2.0 ms, which used to delay the next 2 ms frame
 * (sample->TX 2.29 ms, frames superseded). RadioManager_AbortStale() fixes that: when a newer frame
 * is waiting, the stale one is flushed instead of finishing its retries, so the retries only use the
 * idle part of the slot. See APP_RADIO_ARC_* / APP_RADIO_ABORT_MIN_AGE_US in app_config.h.
 */
#include "radio_manager.h"
#include "nrf24.h"
#include "app_config.h"

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#ifdef HOST_TEST
extern uint32_t host_now_us(void);
#define NOW_US()  host_now_us()
#else
#include "diag.h"
#define NOW_US()  Diag_Now_us()
#endif

static const uint8_t RADIO_TX_ADDRESS[5] = { 'T', 'X', '0', '0', '1' };

#define QUAL_WINDOW 64U

static bool     s_initialized = false;
static uint32_t s_tx_start_us;
static uint32_t s_tx_timeout_us = RADIO_MANAGER_TX_TIMEOUT_MIN_US;
static volatile uint32_t s_irq_us;

static RadioManager_Config s_cfg =
{ RADIO_DEFAULT_CHANNEL, (uint8_t)NRF24_DATA_RATE_2MBPS, (uint8_t)NRF24_PA_HIGH };
static volatile bool s_pending_cfg;
static RadioManager_Config s_pending;

static uint8_t  s_q[QUAL_WINDOW];
static uint8_t  s_q_head;
static uint8_t  s_q_count;
static uint32_t s_q_sum;

volatile RadioManager_DebugStats g_radio_debug;

/* ---------------- helpers ---------------- */

static uint8_t ArdForRate(uint8_t rate)
{
    /* 250 kbit/s needs ARD >= 500 us (setting 1); others 250 us. */
    return (rate == (uint8_t)NRF24_DATA_RATE_250KBPS) ? 1U : 0U;
}

/*
 * Retry count per data rate (app_config.h). The worst-case busy time of a frame that never gets an
 * ACK is  130 + (ARC+1) * (packet + ARD + RX settle)  and must stay far below the 2 ms period,
 * otherwise the next frame waits behind it:
 *   2 Mbit/s: ARC 1 -> ~1.11 ms   1 Mbit/s: ARC 1 -> ~1.32 ms   250 kbit/s: ARC 0 -> ~1.63 ms
 * (the old ARC 3 gave 2.09 ms with the same model; 1.88..2.0 ms were measured on hardware).
 */
static uint8_t ArcForRate(uint8_t rate)
{
    if (rate == (uint8_t)NRF24_DATA_RATE_2MBPS) { return (uint8_t)APP_RADIO_ARC_2MBPS; }
    if (rate == (uint8_t)NRF24_DATA_RATE_1MBPS) { return (uint8_t)APP_RADIO_ARC_1MBPS; }
    return (uint8_t)APP_RADIO_ARC_250KBPS;
}

static uint32_t PacketUs(uint8_t rate, uint32_t payload)
{
    /* bits = 8*(preamble1 + addr5 + payload + crc2) + 9 (PCF) */
    uint32_t bits = (8U * (1U + 5U + payload + 2U)) + 9U;
    uint32_t bps = (rate == (uint8_t)NRF24_DATA_RATE_2MBPS) ? 2000000U :
                   (rate == (uint8_t)NRF24_DATA_RATE_1MBPS) ? 1000000U : 250000U;
    return (bits * 1000000U + bps - 1U) / bps;
}

uint32_t RadioManager_WorstCaseTxUs(void)
{
    uint32_t ard = (uint32_t)(ArdForRate(s_cfg.data_rate) + 1U) * 250U;
    return 130U + ((1U + ArcForRate(s_cfg.data_rate)) *
                   (PacketUs(s_cfg.data_rate, RADIO_MANAGER_PAYLOAD_SIZE) + ard +
                    APP_RADIO_RX_SETTLE_US));
}

uint32_t RadioManager_BoundedBusyUs(void)
{
    uint32_t w = RadioManager_WorstCaseTxUs();
    return (w < APP_RADIO_ABORT_MIN_AGE_US) ? w : APP_RADIO_ABORT_MIN_AGE_US;
}

static void UpdateTimeout(void)
{
    uint32_t t = RadioManager_WorstCaseTxUs() + 1500U;
    s_tx_timeout_us = (t < RADIO_MANAGER_TX_TIMEOUT_MIN_US)
                          ? RADIO_MANAGER_TX_TIMEOUT_MIN_US : t;
}

static void NoteSpiErrors(void)
{
    g_radio_debug.spi_errors = NRF24_GetSpiErrorCount();
}

static void QualityPush(uint8_t score)
{
    if (s_q_count == QUAL_WINDOW) { s_q_sum -= s_q[s_q_head]; }
    else { s_q_count++; }

    s_q[s_q_head] = score;
    s_q_sum += score;
    s_q_head = (uint8_t)((s_q_head + 1U) % QUAL_WINDOW);
    g_radio_debug.link_quality_pct = (uint8_t)(s_q_sum / s_q_count);
}

static void MarkRecoveryRequired(void)
{
    s_initialized = false;
    g_radio_debug.initialized = 0U;
    g_radio_debug.tx_busy = 0U;
    g_radio_debug.last_result = RADIO_RESULT_CLEANUP_FAILED;
    NoteSpiErrors();
}

/* ---------------- configuration ---------------- */

void RadioManager_SetConfig(const RadioManager_Config *cfg)
{
    if ((cfg == NULL) || (cfg->channel > NRF24_MAX_CHANNEL) ||
        (cfg->data_rate > (uint8_t)NRF24_DATA_RATE_2MBPS) ||
        (cfg->pa_level > (uint8_t)NRF24_PA_MAX))
    {
        return;
    }
    s_pending = *cfg;
    s_pending_cfg = true;
}

void RadioManager_GetConfig(RadioManager_Config *cfg)
{
    *cfg = s_cfg;
}

bool RadioManager_ApplyPending(void)
{
    RadioManager_Config c;

    if (!s_pending_cfg || !s_initialized || (g_radio_debug.tx_busy != 0U))
    {
        return true;
    }

    c = s_pending;
    s_pending_cfg = false;

    if (!NRF24_SetChannel(c.channel) ||
        !NRF24_SetDataRate((NRF24_DataRate)c.data_rate) ||
        !NRF24_SetPALevel((NRF24_PaLevel)c.pa_level) ||
        !NRF24_SetRetry(ArdForRate(c.data_rate), ArcForRate(c.data_rate)))
    {
        NoteSpiErrors();
        return false;
    }

    s_cfg = c;
    UpdateTimeout();
    return true;
}

/* ---------------- init ---------------- */

bool RadioManager_Init(void)
{
    NRF24_Config config;
    RadioManager_Config use;

    (void)memset(&config, 0, sizeof(config));

    /* A pending change made before init becomes the init config. */
    if (s_pending_cfg) { s_cfg = s_pending; s_pending_cfg = false; }
    use = s_cfg;

    config.channel        = use.channel;
    config.data_rate      = (NRF24_DataRate)use.data_rate;
    config.pa_level       = (NRF24_PaLevel)use.pa_level;
    config.address_width  = 5U;
    config.payload_len    = RADIO_MANAGER_PAYLOAD_SIZE;
    config.retry_delay    = ArdForRate(use.data_rate);
    config.retry_count    = ArcForRate(use.data_rate);
    config.auto_ack       = true;
    config.crc_enabled    = true;
    config.crc_two_bytes  = true;

    s_initialized = false;

    (void)memset((void *)&g_radio_debug, 0, sizeof(g_radio_debug));
    g_radio_debug.last_result = RADIO_RESULT_INIT_FAILED;
    g_radio_debug.air_time_min_us = 0xFFFFFFFFUL;
    s_q_head = 0U; s_q_count = 0U; s_q_sum = 0U;

    UpdateTimeout();

    if (!NRF24_Init(&config, RADIO_TX_ADDRESS) || NRF24_SpiFaulted())
    {
        NoteSpiErrors();
        return false;
    }

    s_initialized = true;
    g_radio_debug.initialized = 1U;
    g_radio_debug.last_result = RADIO_RESULT_IDLE;
    NoteSpiErrors();
    return true;
}

/* ---------------- transmit ---------------- */

bool RadioManager_TryTransmit(const uint8_t *frame, uint8_t length)
{
    NRF24_TxResult r;

    if (!s_initialized)
    {
        g_radio_debug.last_result = RADIO_RESULT_NOT_INITIALIZED;
        return false;
    }

    if ((frame == NULL) || (length != RADIO_MANAGER_PAYLOAD_SIZE))
    {
        g_radio_debug.tx_invalid_argument++;
        g_radio_debug.last_result = RADIO_RESULT_INVALID_ARGUMENT;
        return false;
    }

    if (g_radio_debug.tx_busy != 0U)
    {
        g_radio_debug.tx_rejected_busy++;
        g_radio_debug.last_result = RADIO_RESULT_BUSY;
        return false;
    }

    r = NRF24_StartTransmit(frame, length);

    if (r != NRF24_TX_OK)
    {
        switch (r)
        {
            case NRF24_TX_FIFO_FULL:
                /* Stale payload: flush so the next attempt succeeds. */
                g_radio_debug.tx_rejected_fifo++;
                g_radio_debug.last_result = RADIO_RESULT_FIFO_NOT_EMPTY;
                (void)NRF24_ClearIRQFlagsChecked(NRF24_STATUS_TX_DS |
                                                 NRF24_STATUS_MAX_RT);
                (void)NRF24_FlushTXChecked();
                break;
            case NRF24_TX_SPI_ERROR:
                g_radio_debug.tx_spi_rejected++;
                g_radio_debug.last_result = RADIO_RESULT_SPI_ERROR;
                break;
            case NRF24_TX_INVALID_ARGUMENT:
                g_radio_debug.tx_invalid_argument++;
                g_radio_debug.last_result = RADIO_RESULT_INVALID_ARGUMENT;
                break;
            case NRF24_TX_NOT_INITIALIZED:
                g_radio_debug.last_result = RADIO_RESULT_NOT_INITIALIZED;
                break;
            case NRF24_TX_DRIVER_ERROR:
            default:
                g_radio_debug.last_result = RADIO_RESULT_TX_REJECTED;
                break;
        }

        NoteSpiErrors();

        if (NRF24_SpiFaulted())
        {
            s_initialized = false;
            g_radio_debug.initialized = 0U;
            g_radio_debug.tx_busy = 0U;
        }
        return false;
    }

    s_tx_start_us = NOW_US();
    g_radio_debug.tx_started++;
    g_radio_debug.tx_busy = 1U;
    g_radio_debug.last_result = RADIO_RESULT_IDLE;
    return true;
}

/* ---------------- completion ---------------- */

static void AccountRetries(void)
{
    uint8_t obs = 0U;

    if (NRF24_ReadObserveTx(&obs))
    {
        uint8_t arc = (uint8_t)(obs & 0x0FU);

        g_radio_debug.retries_total += arc;
        if (arc > 0U) { g_radio_debug.retried_packets++; }
        g_radio_debug.retry_hist[(arc < RADIO_RETRY_HIST) ? arc
                                                         : (RADIO_RETRY_HIST - 1U)]++;
        g_radio_debug.plos_count = (uint32_t)(obs >> 4);
    }
}

static void NoteAirTime(bool by_irq)
{
    uint32_t end = by_irq ? s_irq_us : NOW_US();
    uint32_t air = (uint32_t)(end - s_tx_start_us);

    if (air > 100000U) { return; }   /* IRQ timestamp older than start */

    g_radio_debug.air_time_last_us = air;
    if (air > g_radio_debug.air_time_max_us) { g_radio_debug.air_time_max_us = air; }
    if (air < g_radio_debug.air_time_min_us) { g_radio_debug.air_time_min_us = air; }
}

bool RadioManager_Service(bool irq_hint)
{
    uint8_t status = 0U;
    bool have_flags = false;

    if (!s_initialized || (g_radio_debug.tx_busy == 0U))
    {
        return false;
    }

    /* A poll check is not the same as a poll-completed packet. Keep both visible in Live Expressions. */
    if (!irq_hint) { g_radio_debug.poll_checks++; }

    if (irq_hint)
    {
        /* Flags are already latched by the chip: safe to read+clear. */
        if (!NRF24_ReadClearIrq(NRF24_STATUS_TX_DS | NRF24_STATUS_MAX_RT,
                                &status))
        {
            NoteSpiErrors();
            return false;
        }
        have_flags = true;
    }
    else
    {
        if (!NRF24_GetStatusChecked(&status))
        {
            NoteSpiErrors();
            return false;
        }

        if ((status & (NRF24_STATUS_TX_DS | NRF24_STATUS_MAX_RT)) != 0U)
        {
            if (!NRF24_ClearIRQFlagsChecked(status & (NRF24_STATUS_TX_DS |
                                                       NRF24_STATUS_MAX_RT)))
            {
                NoteSpiErrors();
                return false;
            }
            have_flags = true;
        }
    }

    g_radio_debug.last_nrf_status = status;

    if (have_flags && ((status & NRF24_STATUS_MAX_RT) != 0U))
    {
        g_radio_debug.tx_max_retries++;
        g_radio_debug.tx_lost_packets++;
        NoteAirTime(irq_hint);
        AccountRetries();                 /* OBSERVE_TX must be sampled before FIFO cleanup */
        if (!NRF24_FlushTXChecked()) { MarkRecoveryRequired(); return true; }
        QualityPush(0U);
        g_radio_debug.last_result = RADIO_RESULT_MAX_RETRIES;
        g_radio_debug.tx_busy = 0U;
        if (irq_hint) { g_radio_debug.completions_by_irq++; }
        else { g_radio_debug.completions_by_poll++; }
        return true;
    }

    if (have_flags && ((status & NRF24_STATUS_TX_DS) != 0U))
    {
        uint32_t retries_before = g_radio_debug.retries_total;

        NoteAirTime(irq_hint);
        AccountRetries();
        g_radio_debug.tx_success++;
        QualityPush((g_radio_debug.retries_total != retries_before) ? 60U : 100U);
        g_radio_debug.last_result = RADIO_RESULT_SUCCESS;
        g_radio_debug.tx_busy = 0U;
        if (irq_hint) { g_radio_debug.completions_by_irq++; }
        else { g_radio_debug.completions_by_poll++; }
        return true;
    }

    /* No completion flag: this poll observed an in-flight packet. */
    if (!irq_hint) { g_radio_debug.poll_pending++; }

    /* No completion flag: timeout supervision. */
    if ((uint32_t)(NOW_US() - s_tx_start_us) >= s_tx_timeout_us)
    {
        g_radio_debug.tx_timeouts++;
        g_radio_debug.tx_lost_packets++;

        if (!NRF24_ClearIRQFlagsChecked(NRF24_STATUS_TX_DS | NRF24_STATUS_MAX_RT) ||
            !NRF24_FlushTXChecked())
        {
            MarkRecoveryRequired();
            return true;
        }

        QualityPush(0U);
        g_radio_debug.last_result = RADIO_RESULT_TIMEOUT;
        g_radio_debug.tx_busy = 0U;
        return true;
    }

    return false;
}

bool RadioManager_AbortStale(uint32_t now_us)
{
    uint8_t status = 0U;

    if (!s_initialized) { return false; }
    if (g_radio_debug.tx_busy == 0U) { return true; }

    /* Too young: still inside its own slot, let the retries run. */
    if ((uint32_t)(now_us - s_tx_start_us) < APP_RADIO_ABORT_MIN_AGE_US) { return false; }

    if (!NRF24_GetStatusChecked(&status)) { NoteSpiErrors(); return false; }

    /* This STATUS read is also a poll of the in-flight retry sequence. If it found a completion,
     * Service(false) accounts it and increments poll_checks/completions_by_poll exactly once. */
    if ((status & (NRF24_STATUS_TX_DS | NRF24_STATUS_MAX_RT)) != 0U)
    {
        (void)RadioManager_Service(false);
        return (g_radio_debug.tx_busy == 0U);
    }
    g_radio_debug.poll_checks++;
    g_radio_debug.poll_pending++;

    /* Count the retries done so far BEFORE the flush, then drop the payload: this ends the ARQ cycle. */
    NoteAirTime(false);
    AccountRetries();
    g_radio_debug.tx_aborted++;
    g_radio_debug.tx_lost_packets++;
    if (!NRF24_FlushTXChecked() ||
        !NRF24_ClearIRQFlagsChecked(NRF24_STATUS_TX_DS | NRF24_STATUS_MAX_RT))
    {
        MarkRecoveryRequired();
        return false;
    }

    QualityPush(0U);
    g_radio_debug.last_result = RADIO_RESULT_SUPERSEDED;
    g_radio_debug.tx_busy = 0U;
    return true;
}

void RadioManager_Poll(void)
{
    (void)RadioManager_Service(false);
    NoteSpiErrors();
}

bool RadioManager_IsBusy(void)
{
    return (g_radio_debug.tx_busy != 0U);
}

void RadioManager_OnIrq(uint32_t now_us)
{
    s_irq_us = now_us;
    g_radio_debug.irq_count++;
}

uint32_t RadioManager_LastIrqUs(void)
{
    return s_irq_us;
}

uint32_t RadioManager_TxAgeUs(uint32_t now_us)
{
    return (g_radio_debug.tx_busy != 0U) ? (uint32_t)(now_us - s_tx_start_us) : 0U;
}

uint8_t RadioManager_Probe(void)
{
    uint8_t cfg = 0U;

    if (!NRF24_ReadRegisterChecked(NRF24_REG_CONFIG, &cfg)) { return 1U; }

    return ((cfg & (NRF24_CONFIG_PWR_UP | NRF24_CONFIG_PRIM_RX)) ==
            NRF24_CONFIG_PWR_UP) ? 0U : 2U;
}
