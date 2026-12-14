/*
 * operating_mode.h - RC mode <-> Bluetooth HID mode controller (core state machine)
 *
 * Pure C: no HAL, no RTOS, no display. Everything it needs from the outside (UART, nRF24 gate,
 * clock) is injected through OmPorts, so the whole machine is driven by the host tests in
 * tests/bluetooth/. The RTOS wiring (task, UART, display overlay) is in bluetooth_task.c.
 *
 *  power-up ──► BOOT_SYNC ──ESP32 answers "BLE off" / absent (timeout)──► RF_RESTORE ──► RC
 *                  │  ESP32 answers "BLE on/starting" (STM32 was reset while BLE ran)
 *                  └──────────────────────────────────────────► FORCE_EXIT ──ACK or proven off──► RF_RESTORE
 *
 *                   LONG                OK
 *   RC ───────────► CONFIRM_BT ───────► PREFLIGHT ──HELLO_ACK──► RF_STOP ──parked──► BT_ENTER
 *    ▲   ◄─BACK/timeout─┘   │ no HELLO_ACK in 600 ms (RF untouched: back to RC + notice)    │ ENTER_ACK(OK)
 *    │                      └─────────────────────────────────────────────────────────────  ▼
 *    │                                                                                      BT ◄──┐
 *    │      RC ◄──radio RUNNING── RF_RESTORE ◄──EXIT_ACK(OK)── BT_EXIT ◄──OK── CONFIRM_RC ◄─LONG─┘ │
 *    │                  ▲                               │ no/negative ACK      │ BACK/timeout──────┘
 *    │                  │                               ▼                      
 *    │                  └── ACK / ESP32 reports IDLE ── FORCE_EXIT ◄──BACK── ERROR ──OK (retry)──► BT_ENTER / BT_EXIT
 *    │                                                     │ no ACK, ESP32 silent                  ▲
 *    └─────────────────────────────────────────────────────┴──► ERROR (forced, UNCONFIRMED) ───────┘
 *                                                              RF stays OFF; HELLO probe every 500 ms
 *
 * Safety properties (checked by tests/bluetooth/test_bluetooth.cpp):
 *   - the nRF24 gate is released ONLY after the ESP32 has CONFIRMED "BLE off": an EXIT_BLE_MODE_ACK(OK)
 *     or a HELLO/HELLO_ACK/HEARTBEAT that reports IDLE. A forced exit (BACK from ERROR) that gets no
 *     confirmation stays in ERROR with the radio OFF - it never "assumes" BLE has stopped.
 *   - a missing ESP32 in PREFLIGHT leaves RC transmission completely untouched
 *   - after power-up the radio is held until the ESP32 has been interrogated (BOOT_SYNC, bounded)
 *   - RF_RESTORE ends in RC only when the radio task reports RUNNING (initialisation succeeded)
 *   - every wait has a deadline; every state has a path back to RC or to ERROR
 *   - all control frames go through the UART TX queue: none is dropped because the DMA is busy
 */
#ifndef OPERATING_MODE_H
#define OPERATING_MODE_H

#include <stdint.h>
#include <stdbool.h>
#include "bluetooth_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- timing (ms) ---- */
#define OM_HOLD_MS                2000U   /* mode key hold time                              */
#define OM_CONFIRM_TIMEOUT_MS     8000U   /* confirmation screen                             */
#define OM_PREFLIGHT_TIMEOUT_MS    600U   /* ESP32 must answer HELLO                         */
#define OM_HELLO_PERIOD_MS         150U
#define OM_RF_STOP_TIMEOUT_MS      250U   /* radio task must park the nRF24                  */
#define OM_ENTER_TIMEOUT_MS       2500U   /* BLE stack start can take a while                */
#define OM_ENTER_RETRY_MS          300U
#define OM_EXIT_TIMEOUT_MS        1500U
#define OM_EXIT_RETRY_MS           200U
#define OM_RF_RESTORE_TIMEOUT_MS  1000U   /* after this the failure is REPORTED; the wait continues */
#define OM_BOOT_SYNC_MS            400U   /* power-up: ESP32 must answer HELLO, else treated as absent */
#define OM_BOOT_HELLO_PERIOD_MS     80U
#define OM_FORCE_EXIT_TIMEOUT_MS  2500U   /* forced exit / boot exit: wait for a confirmation */
#define OM_PROBE_PERIOD_MS         500U   /* ERROR (unconfirmed): ask the ESP32 whether BLE is off */
#define OM_HEARTBEAT_MS           1000U   /* STM32 -> ESP32 while in BT mode                 */
#define OM_ESP_LINK_TIMEOUT_MS    2500U   /* no frame from the ESP32 -> "link lost" display  */
#define OM_BANNER_MS              1500U
#define OM_STREAM_HZ               200U   /* was 125 Hz / 8 ms: less sampling lag; 22-byte frame = 0.24 ms at 921600 */
#define OM_STREAM_PERIOD_MS          5U

/* Radio gate state as reported by the radio task (same values as AppRadioModeState). */
#define OM_RADIO_RUNNING   0U
#define OM_RADIO_PARKED    1U
#define OM_RADIO_RESTORING 2U

typedef enum
{
    OM_ST_RC = 0,
    OM_ST_CONFIRM_BT,
    OM_ST_PREFLIGHT,
    OM_ST_RF_STOP,
    OM_ST_BT_ENTER,
    OM_ST_BT,
    OM_ST_CONFIRM_RC,
    OM_ST_BT_EXIT,
    OM_ST_RF_RESTORE,
    OM_ST_ERROR,
    OM_ST_BOOT_SYNC,      /* v3: power-up interlock, radio held until the ESP32 state is known */
    OM_ST_FORCE_EXIT,     /* v3: forced / boot BLE shutdown, waiting for a confirmation        */
    OM_ST_OPTIONS,        /* v4: options of the selected mode (RC radio still running)          */

    OM_ST_COUNT
} OmState;

/* v4: OM_ST_CONFIRM_BT is now the MODE MENU (Bluetooth / ESP-NOW). Same state number, same RF-untouched rule. */
#define OM_ST_MODE_MENU   OM_ST_CONFIRM_BT

/* Wireless session kind served by the ESP32. RC mode (nRF24) is not a kind: it is the OM_ST_RC state. */
typedef enum { OM_KIND_BLE = 0, OM_KIND_ESPNOW = 1, OM_KIND_COUNT } OmKind;

#define OM_OPTIONS_TIMEOUT_MS    15000U   /* options screen: timeout = back to RC, radio untouched */
/* ESP-NOW option "Rate": index -> STM32 stream rate = ESP-NOW packet rate (one packet per stream frame). */
#define OM_ESPNOW_RATE_100HZ        0U    /* default: the rate documented by espnow-rclink                */
#define OM_ESPNOW_RATE_200HZ        1U    /* lowest latency (same stream rate as BLE)                     */
#define OM_ESPNOW_RATE_50HZ         2U    /* rate of the original tx.cpp                                  */
#define OM_ESPNOW_RATE_DEFAULT      OM_ESPNOW_RATE_100HZ

typedef enum
{
    OM_ERR_NONE = 0,
    OM_ERR_ENTER_NO_ACK,
    OM_ERR_ENTER_REFUSED,
    OM_ERR_EXIT_NO_ACK,
    OM_ERR_EXIT_REFUSED,
    OM_ERR_FORCED_UNCONFIRMED,   /* forced exit: ESP32 did not confirm BLE off; radio stays OFF */
    OM_ERR_BOOT_ESP_ACTIVE,      /* power-up: ESP32 reported BLE on and did not confirm the stop */
    OM_ERR_RADIO_RESTORE         /* radio initialisation keeps failing (shown, retried by the radio task) */
} OmError;

/* One-shot messages shown after returning to RC mode. */
typedef enum
{
    OM_NOTICE_NONE = 0,
    OM_NOTICE_ESP_NOT_FOUND,       /* preflight failed, RF untouched          */
    OM_NOTICE_RADIO_STOP_FAILED,   /* radio task did not park, BT not started */
    OM_NOTICE_FORCED_RC,           /* forced exit finished: ESP32 CONFIRMED BLE off */
    OM_NOTICE_BOOT_BLE_STOPPED,    /* power-up: ESP32 was in BLE mode, stopped and confirmed */
    OM_NOTICE_RADIO_RESTORE_SLOW   /* radio restore timed out; supervisor heals it */
} OmNotice;

typedef enum
{
    OM_BANNER_NONE = 0,
    OM_BANNER_BLUETOOTH,           /* "BLUETOOTH MODE" */
    OM_BANNER_RC,                  /* "RC MODE"        */
    OM_BANNER_ESPNOW               /* "ESP-NOW MODE"   */
} OmBanner;

typedef enum
{
    OM_EV_NONE = 0,
    OM_EV_LONG_PRESS,              /* mode key held OM_HOLD_MS (Keys task)      */
    OM_EV_OK,                      /* explicit confirm (existing UI OK event)   */
    OM_EV_BACK,                    /* explicit cancel  (existing UI BACK event) */
    OM_EV_UP,                      /* v4 menus: cursor up   */
    OM_EV_DOWN                     /* v4 menus: cursor down */
} OmEvent;

/* Everything the machine needs from the outside. All callbacks must be non-blocking. */
typedef struct
{
    /* Queue one frame. false = UART busy / not enabled (caller retries). seq_out may be NULL. */
    bool    (*send)(uint8_t type, const uint8_t *payload, uint8_t len, uint8_t *seq_out);
    void    (*uart_enable)(bool on);       /* clocks + pins + DMA on/off                  */
    void    (*radio_hold)(bool hold);      /* request: park (true) / restore (false)      */
    uint8_t (*radio_state)(void);          /* OM_RADIO_*                                  */
    uint8_t (*failsafe_mode)(void);        /* v5, may be NULL: BT_ESPNOW_FS_* = the STM32's own failsafe policy      */
} OmPorts;

typedef struct
{
    uint8_t  state;          /* OmState                                   */
    uint8_t  error;          /* OmError (valid in OM_ST_ERROR / restore failure) */
    uint8_t  result;         /* BtResult of the ESP32's last refusal (ENTER/EXIT ACK) */
    bool     forced;         /* FORCE_EXIT / forced ERROR: not a normal exit      */
    bool     restore_failed; /* RF_RESTORE past its deadline, radio not running yet */
    bool     ble_was_connected; /* host connection seen in this session, now gone  */
    BtEspStats esp;          /* last HEARTBEAT incl. v3 counters                   */
    uint8_t  notice;         /* OmNotice, cleared by OmFsm_AckNotice()    */
    uint8_t  banner;         /* OmBanner                                  */
    uint32_t banner_until_ms;
    uint32_t deadline_ms;    /* current state's deadline (0 = none)       */
    uint8_t  esp_state;      /* BtEspState from the last ESP32 frame      */
    uint8_t  esp_flags;      /* BT_ESPF_*                                 */
    bool     esp_link_ok;    /* ESP32 spoke within OM_ESP_LINK_TIMEOUT_MS */
    uint8_t  kind;           /* OmKind: selected (menus) / active (session) mode */
    uint8_t  cursor;         /* menu cursor (mode menu: OmKind, options: row)    */
    uint8_t  rate_idx;       /* ESP-NOW option: OM_ESPNOW_RATE_*                 */
    uint8_t  ble_opt;        /* Bluetooth option: BT_BLE_OPT_*                   */
    uint8_t  aux_map;        /* ESP-NOW option: BT_ESPNOW_AUX_*                  */
} OmStatus;

void    OmFsm_Init(const OmPorts *ports);                 /* starts in RC (legacy / tests)  */
void    OmFsm_InitEx(const OmPorts *ports, bool boot_sync, uint32_t now_ms);   /* boot_sync: start in BOOT_SYNC */
void    OmFsm_Event(OmEvent ev, uint32_t now_ms);
void    OmFsm_OnFrame(const BtFrame *f, uint32_t now_ms);
void    OmFsm_Step(uint32_t now_ms);

OmState OmFsm_State(void);
bool    OmFsm_WantsStream(void);        /* true in BT and CONFIRM_RC                  */
bool    OmFsm_UartActive(void);         /* true in every state except RC (and CONFIRM_BT) */
bool    OmFsm_IsBluetoothSession(void); /* BT, CONFIRM_RC, BT_EXIT, ERROR, BT_ENTER... = RF is off or going off */
void    OmFsm_GetStatus(OmStatus *out);
void    OmFsm_AckNotice(void);

OmKind  OmFsm_Kind(void);                /* selected / active wireless mode                          */
uint32_t OmFsm_StreamPeriodMs(void);     /* BLE: OM_STREAM_PERIOD_MS, ESP-NOW: 10 / 5 / 20 ms per the Rate option */
uint8_t OmFsm_EspNowHz(void);            /* 100 / 200 / 50 per the Rate option */
uint8_t OmFsm_OptionRows(void);          /* rows of the options screen for the selected kind (last row = START) */

const char *OmFsm_StateName(OmState s);

#ifdef __cplusplus
}
#endif

#endif /* OPERATING_MODE_H */
