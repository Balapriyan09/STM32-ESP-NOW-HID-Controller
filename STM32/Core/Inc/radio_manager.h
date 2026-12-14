/*
 * radio_manager.h
 *
 *  Created on: Oct 11, 2026
 *      Author: Balapriyan
 *
 * Non-blocking TX state machine on top of the nRF24 driver.
 * All functions except RadioManager_OnIrq() and the configuration
 * setters are called from the Radio task ONLY (it owns SPI1).
 * RadioManager_Init() may also run from the Supervisor task while the
 * Radio task is suspended (handshake in app_tasks.c).
 */
#ifndef RADIO_MANAGER_H
#define RADIO_MANAGER_H

#include <stdint.h>
#include <stdbool.h>

#define RADIO_MANAGER_PAYLOAD_SIZE       18U   /* = RC_PROTOCOL_FRAME_SIZE (v2) */

/* Worst-case on-air time (us) with the default ARD/ARC at 2 Mbit/s is
 * about 1.55 ms (see docs); the TX timeout is derived from the data
 * rate in the manager. This is the lower bound. */
#define RADIO_MANAGER_TX_TIMEOUT_MIN_US  4000U

#define RADIO_DEFAULT_CHANNEL            90U
#define RADIO_RETRY_COUNT_MAX            3U     /* histogram range; the ARC in use is APP_RADIO_ARC_* (app_config.h) */
#define RADIO_RETRY_HIST                 4U     /* 0..3 retries */

typedef enum
{
    RADIO_RESULT_IDLE = 0,
    RADIO_RESULT_SUCCESS,
    RADIO_RESULT_MAX_RETRIES,
    RADIO_RESULT_TIMEOUT,
    RADIO_RESULT_INVALID_ARGUMENT,
    RADIO_RESULT_BUSY,
    RADIO_RESULT_FIFO_NOT_EMPTY,
    RADIO_RESULT_NOT_INITIALIZED,
    RADIO_RESULT_INIT_FAILED,
    RADIO_RESULT_SPI_ERROR,
    RADIO_RESULT_TX_REJECTED,
    RADIO_RESULT_CLEANUP_FAILED,
    RADIO_RESULT_SUPERSEDED          /* v3.1: stale frame aborted for a newer one */
} RadioManager_Result;

typedef struct
{
    uint32_t tx_started;
    uint32_t tx_success;
    uint32_t tx_max_retries;
    uint32_t tx_timeouts;
    uint32_t tx_rejected_busy;
    uint32_t tx_rejected_fifo;
    uint32_t tx_invalid_argument;
    uint32_t tx_spi_rejected;
    uint32_t spi_errors;
    uint8_t  last_nrf_status;
    uint8_t  last_result;
    uint8_t  initialized;
    uint8_t  tx_busy;

    /* --- additions --- */
    uint32_t irq_count;              /* EXTI edges seen                    */
    uint32_t completions_by_irq;     /* completion handled after an IRQ    */
    uint32_t completions_by_poll;    /* completed packet discovered by polling */
    uint32_t poll_checks;            /* STATUS reads performed by non-IRQ polling paths */
    uint32_t poll_pending;           /* poll checks that found TX still in progress */
    uint32_t tx_lost_packets;        /* MAX_RT + stale-aborted + timed-out packets */
    uint32_t retries_total;          /* sum of ARC_CNT over completed pkts */
    uint32_t retried_packets;        /* packets needing >= 1 retry         */
    uint32_t retry_hist[RADIO_RETRY_HIST];
    uint32_t plos_count;             /* last PLOS_CNT (saturates at 15)    */
    uint32_t air_time_last_us;       /* CE pulse -> completion (IRQ time)  */
    uint32_t air_time_max_us;
    uint32_t air_time_min_us;
    uint8_t  link_quality_pct;       /* derived, 0..100                    */
    uint32_t tx_aborted;             /* v3.1: stale frames aborted (not ACKed in time) */
} RadioManager_DebugStats;

extern volatile RadioManager_DebugStats g_radio_debug;

/* Radio configuration (applied by Init, or at runtime by ApplyPending). */
typedef struct
{
    uint8_t channel;        /* 0..125                                  */
    uint8_t data_rate;      /* NRF24_DataRate (0=250k,1=1M,2=2M)       */
    uint8_t pa_level;       /* NRF24_PaLevel                           */
} RadioManager_Config;

void RadioManager_SetConfig(const RadioManager_Config *cfg);   /* any task */
void RadioManager_GetConfig(RadioManager_Config *cfg);

/* Blocking (uses RTOS delay when the scheduler runs). */
bool RadioManager_Init(void);

/* Radio task: apply a pending runtime config change when idle. */
bool RadioManager_ApplyPending(void);

bool RadioManager_TryTransmit(const uint8_t *frame, uint8_t length);

/*
 * Completion service. irq_hint tells that an EXTI edge was received
 * (statistics only). Returns true if a transmission completed (any
 * result) during this call.
 */
bool RadioManager_Service(bool irq_hint);

/* Compatibility wrapper: RadioManager_Service(false). */
void RadioManager_Poll(void);

bool RadioManager_IsBusy(void);

/* ISR context: timestamp + counter only (no RTOS calls). */
void RadioManager_OnIrq(uint32_t now_us);
uint32_t RadioManager_LastIrqUs(void);

/* Elapsed us since the current TX started (0 if idle). */
uint32_t RadioManager_TxAgeUs(uint32_t now_us);

/* Health probe: CONFIG must be PWR_UP && !PRIM_RX. 0 ok, 1 bus fail,
 * 2 value mismatch. */
uint8_t RadioManager_Probe(void);

/* Estimated worst-case busy time for the current rate (us) if a frame is allowed to finish ALL its
 * retries. With ARC = 3 this is ~2.1 ms, i.e. longer than the 2 ms frame period. */
uint32_t RadioManager_WorstCaseTxUs(void);

/* v3.1: worst-case time a NEW frame can be blocked by an old one = min(WorstCaseTxUs, abort age).
 * This is what the latency budget uses, because AbortStale() cuts the retries short. */
uint32_t RadioManager_BoundedBusyUs(void);

/* v3.1: a newer frame is waiting while one is still in flight. If the frame in flight is older than
 * APP_RADIO_ABORT_MIN_AGE_US and has not completed, flush it (counted in tx_aborted) and report the
 * radio free. A completion that raced the call is handled as a normal completion.
 * Returns true if the radio is free afterwards. Radio task only. */
bool RadioManager_AbortStale(uint32_t now_us);

#endif
