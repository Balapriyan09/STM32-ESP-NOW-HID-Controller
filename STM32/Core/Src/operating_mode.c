/*
 * operating_mode.c - see operating_mode.h
 *
 * Runs in the Bluetooth task only (single context); the UI task reads OmFsm_State() /
 * OmFsm_GetStatus() (single-byte volatile fields, display use).
 * Nothing here blocks, allocates or touches hardware directly.
 *
 * v3 rules:
 *   - the radio is released (radio_hold(false)) only through Release(): after a normal EXIT ACK,
 *     after a forced-exit ACK, or after the ESP32 itself reported "IDLE" (BLE off). Never by assumption.
 *   - RF_RESTORE completes only when radio_state() == RUNNING.
 *   - every frame is handed to send(); the UART layer queues control frames, so "busy" is no
 *     longer a reason to lose RELEASE_ALL / EXIT.
 */
#include "operating_mode.h"
#include <string.h>

#define OM_FW_VERSION   0x10U   /* STM32 side 1.0 */

#define ORIGIN_ENTER    0U      /* enter failed             */
#define ORIGIN_EXIT     1U      /* normal exit failed       */
#define ORIGIN_FORCED   2U      /* forced / boot exit failed */

static OmPorts s_p;

static volatile uint8_t  s_state;
static volatile uint8_t  s_error;
static volatile uint8_t  s_result;
static volatile uint8_t  s_notice;
static volatile uint8_t  s_banner;
static volatile uint32_t s_banner_until;
static volatile uint32_t s_deadline;
static volatile uint8_t  s_esp_state;
static volatile uint8_t  s_esp_flags;
static volatile bool     s_link_ok;
static volatile bool     s_forced;
static volatile bool     s_restore_failed;
static volatile bool     s_ble_was_connected;
static BtEspStats        s_esp;

static uint8_t  s_err_origin;       /* ORIGIN_* */
static uint8_t  s_exit_stage;       /* 0 release buttons, 1 EXIT */
static bool     s_boot;             /* the current/last sequence started at power-up */
static bool     s_boot_uart_on;
static uint32_t s_next_tx;
static uint32_t s_next_hb;
static uint32_t s_next_probe;
static uint32_t s_last_esp;
static bool     s_have_esp;
static bool     s_ever_connected;

/* v4: selected mode + options (RAM only: the last choice is the next default) */
static volatile uint8_t s_kind;          /* OmKind */
static volatile uint8_t s_cursor;
static volatile uint8_t s_rate_idx;      /* OM_ESPNOW_RATE_* */
static volatile uint8_t s_ble_opt;       /* BT_BLE_OPT_* */
static volatile uint8_t s_aux_map;       /* BT_ESPNOW_AUX_* */

static bool Reached(uint32_t now, uint32_t t) { return (int32_t)(now - t) >= 0; }

static const char *const k_names[OM_ST_COUNT] =
{
    "RC", "CONFIRM_BT", "PREFLIGHT", "RF_STOP", "BT_ENTER", "BT",
    "CONFIRM_RC", "BT_EXIT", "RF_RESTORE", "ERROR", "BOOT_SYNC", "FORCE_EXIT", "OPTIONS"
};

const char *OmFsm_StateName(OmState s)
{
    return ((unsigned)s < (unsigned)OM_ST_COUNT) ? k_names[s] : "?";
}

static void Enter(OmState st, uint32_t now, uint32_t timeout_ms)
{
    s_state = (uint8_t)st;
    s_deadline = (timeout_ms != 0U) ? (now + timeout_ms) : 0U;
    s_next_tx = now;                       /* first transmission is immediate */
}

static bool TrySend(uint8_t type, const uint8_t *pl, uint8_t len, uint32_t now, uint32_t period)
{
    if (!Reached(now, s_next_tx)) { return false; }
    if ((s_p.send != 0) && s_p.send(type, pl, len, 0))
    {
        s_next_tx = now + period;
        return true;
    }
    return false;                          /* queue full / UART off: try again next step */
}

static void SendHello(uint8_t type, uint32_t now, uint32_t period)
{
    BtHello h;
    uint8_t pl[BT_HELLO_PAYLOAD_SIZE];

    h.proto_version = (uint8_t)BT_PROTO_VERSION;
    h.role = 0U;
    h.state = 0U;
    h.fw_version = (uint8_t)OM_FW_VERSION;
    BtProto_PackHello(&h, pl);
    (void)TrySend(type, pl, BT_HELLO_PAYLOAD_SIZE, now, period);
}

/* Queue a control frame now. The UART layer queues it (never drops it for a busy DMA); a full
 * queue is retried by the state that needs the frame. Used only where there is no retry loop. */
static void QueueNow(uint8_t type)
{
    if (s_p.send != 0) { (void)s_p.send(type, 0, 0U, 0); }
}

static void ClearSession(void)
{
    s_have_esp = false;
    s_link_ok = false;
    s_esp_state = 0U;
    s_esp_flags = 0U;
    s_ever_connected = false;
    s_ble_was_connected = false;
    (void)memset(&s_esp, 0, sizeof(s_esp));
}

static void GoRc(uint32_t now, OmNotice notice, bool banner)
{
    if (s_p.uart_enable != 0) { s_p.uart_enable(false); }
    s_state = (uint8_t)OM_ST_RC;
    s_deadline = 0U;
    s_forced = false;
    s_restore_failed = false;
    s_boot = false;
    ClearSession();
    if (notice != OM_NOTICE_NONE) { s_notice = (uint8_t)notice; }
    if (banner) { s_banner = (uint8_t)OM_BANNER_RC; s_banner_until = now + OM_BANNER_MS; }
}

static void GoError(OmError e, uint8_t origin, uint32_t now)
{
    s_error = (uint8_t)e;
    s_err_origin = origin;
    s_next_probe = now;
    Enter(OM_ST_ERROR, now, 0U);           /* RF stays OFF: this is the defined safe state */
}

/* The ONLY way the radio gate is released after a Bluetooth session or a power-up sync. The caller
 * has a confirmation that the ESP32's BLE is off (ACK or IDLE report) or never saw BLE running. */
static void Release(uint32_t now, OmNotice notice)
{
    if (s_p.radio_hold != 0) { s_p.radio_hold(false); }
    if (notice != OM_NOTICE_NONE) { s_notice = (uint8_t)notice; }
    s_restore_failed = false;
    Enter(OM_ST_RF_RESTORE, now, OM_RF_RESTORE_TIMEOUT_MS);
}

static void StartForceExit(uint32_t now, bool boot)
{
    s_forced = true;
    s_boot = boot;
    s_exit_stage = 0U;
    Enter(OM_ST_FORCE_EXIT, now, OM_FORCE_EXIT_TIMEOUT_MS);
}

static void NoteEsp(uint8_t state, uint8_t flags, uint32_t now)
{
    s_esp_state = state;
    s_esp_flags = flags;
    s_last_esp = now;
    s_have_esp = true;
    s_link_ok = true;
    if ((flags & (uint8_t)BT_ESPF_BLE_CONNECTED) != 0U) { s_ever_connected = true; }
    s_ble_was_connected = s_ever_connected && ((flags & (uint8_t)BT_ESPF_BLE_CONNECTED) == 0U);
}

static void InitCommon(const OmPorts *ports)
{
    (void)memset(&s_p, 0, sizeof(s_p));
    if (ports != 0) { s_p = *ports; }
    s_state = (uint8_t)OM_ST_RC;
    s_error = 0U; s_result = 0U; s_notice = 0U; s_banner = 0U; s_banner_until = 0U; s_deadline = 0U;
    s_esp_state = 0U; s_esp_flags = 0U; s_link_ok = false;
    s_forced = false; s_restore_failed = false; s_ble_was_connected = false;
    s_err_origin = 0U; s_exit_stage = 0U; s_boot = false; s_boot_uart_on = false;
    s_next_tx = 0U; s_next_hb = 0U; s_next_probe = 0U; s_last_esp = 0U; s_have_esp = false;
    s_ever_connected = false;
    s_kind = (uint8_t)OM_KIND_BLE; s_cursor = 0U; s_rate_idx = (uint8_t)OM_ESPNOW_RATE_DEFAULT; s_ble_opt = (uint8_t)BT_BLE_OPT_FAST; s_aux_map = (uint8_t)BT_ESPNOW_AUX_SW1_4;
    (void)memset(&s_esp, 0, sizeof(s_esp));
}

void OmFsm_Init(const OmPorts *ports)
{
    InitCommon(ports);
}

void OmFsm_InitEx(const OmPorts *ports, bool boot_sync, uint32_t now)
{
    InitCommon(ports);
    if (boot_sync)
    {
        s_boot = true;
        s_state = (uint8_t)OM_ST_BOOT_SYNC;
        s_deadline = now + OM_BOOT_SYNC_MS;
        s_next_tx = now;
        /* The radio hold for the power-up interlock is set statically in app_tasks.c
         * (s_mode_hold = 1) because this runs before the scheduler. */
    }
}

/* ------------------------------------------------------------------ */
/* v4 menus                                                            */
/* ------------------------------------------------------------------ */

uint8_t OmFsm_OptionRows(void)
{
    /* BLE: row 0 = profile (fixed, informational), row 1 = START.
     * ESP-NOW: row 0 = rate, row 1 = AUX map, row 2 = START. */
    return (s_kind == (uint8_t)OM_KIND_ESPNOW) ? 3U : 2U;
}

static uint8_t StartRow(void) { return (uint8_t)(OmFsm_OptionRows() - 1U); }

OmKind OmFsm_Kind(void) { return (OmKind)s_kind; }

uint8_t OmFsm_EspNowHz(void)
{
    switch (s_rate_idx)
    {
        case OM_ESPNOW_RATE_200HZ: return (uint8_t)BT_ESPNOW_HZ_200;
        case OM_ESPNOW_RATE_50HZ:  return (uint8_t)BT_ESPNOW_HZ_50;
        default:                   return (uint8_t)BT_ESPNOW_HZ_100;
    }
}

uint32_t OmFsm_StreamPeriodMs(void)
{
    if (s_kind == (uint8_t)OM_KIND_ESPNOW) { return 1000U / (uint32_t)OmFsm_EspNowHz(); }
    return OM_STREAM_PERIOD_MS;
}

static void CursorMove(bool down, uint8_t count)
{
    if (count == 0U) { return; }
    s_cursor = down ? (uint8_t)((s_cursor + 1U) % count) : (uint8_t)((s_cursor + count - 1U) % count);
}

static void BeginPreflight(uint32_t now)
{
    /* Preflight: look for the ESP32 BEFORE touching the radio. */
    if (s_p.uart_enable != 0) { s_p.uart_enable(true); }
    s_have_esp = false;
    Enter(OM_ST_PREFLIGHT, now, OM_PREFLIGHT_TIMEOUT_MS);
}

/* ------------------------------------------------------------------ */
/* user events                                                         */
/* ------------------------------------------------------------------ */

void OmFsm_Event(OmEvent ev, uint32_t now)
{
    switch ((OmState)s_state)
    {
        case OM_ST_RC:
            if (ev == OM_EV_LONG_PRESS)
            {
                s_cursor = s_kind;                       /* mode menu opens on the last used mode */
                Enter(OM_ST_MODE_MENU, now, OM_CONFIRM_TIMEOUT_MS);
            }
            break;

        case OM_ST_MODE_MENU:
            if (ev == OM_EV_UP)        { CursorMove(false, (uint8_t)OM_KIND_COUNT); Enter(OM_ST_MODE_MENU, now, OM_CONFIRM_TIMEOUT_MS); }
            else if (ev == OM_EV_DOWN) { CursorMove(true,  (uint8_t)OM_KIND_COUNT); Enter(OM_ST_MODE_MENU, now, OM_CONFIRM_TIMEOUT_MS); }
            else if (ev == OM_EV_OK)
            {
                s_kind = s_cursor;
                s_cursor = StartRow();                   /* one more OK starts the mode with the shown options */
                Enter(OM_ST_OPTIONS, now, OM_OPTIONS_TIMEOUT_MS);
            }
            else if (ev == OM_EV_BACK)
            {
                s_state = (uint8_t)OM_ST_RC;            /* radio never touched */
                s_deadline = 0U;
            }
            break;

        case OM_ST_OPTIONS:
            if (ev == OM_EV_UP)        { CursorMove(false, OmFsm_OptionRows()); Enter(OM_ST_OPTIONS, now, OM_OPTIONS_TIMEOUT_MS); }
            else if (ev == OM_EV_DOWN) { CursorMove(true,  OmFsm_OptionRows()); Enter(OM_ST_OPTIONS, now, OM_OPTIONS_TIMEOUT_MS); }
            else if (ev == OM_EV_OK)
            {
                if (s_cursor == StartRow())
                {
                    BeginPreflight(now);                 /* RC radio is still untouched here */
                }
                else
                {
                    if ((s_kind == (uint8_t)OM_KIND_ESPNOW) && (s_cursor == 0U)) { s_rate_idx = (uint8_t)((s_rate_idx + 1U) % BT_ESPNOW_RATE_COUNT); }
                    else if ((s_kind == (uint8_t)OM_KIND_ESPNOW) && (s_cursor == 1U))
                    {
                        s_aux_map = (uint8_t)((s_aux_map + 1U) % BT_ESPNOW_AUX_COUNT);
                    }
                    else { s_ble_opt = (uint8_t)((s_ble_opt + 1U) % BT_BLE_OPT_COUNT); }   /* BLE row 0: link interval */
                    Enter(OM_ST_OPTIONS, now, OM_OPTIONS_TIMEOUT_MS);
                }
            }
            else if (ev == OM_EV_BACK)
            {
                s_cursor = s_kind;
                Enter(OM_ST_MODE_MENU, now, OM_CONFIRM_TIMEOUT_MS);
            }
            break;

        case OM_ST_BT:
            if (ev == OM_EV_LONG_PRESS)
            {
                Enter(OM_ST_CONFIRM_RC, now, OM_CONFIRM_TIMEOUT_MS);
            }
            break;

        case OM_ST_CONFIRM_RC:
            if (ev == OM_EV_OK)
            {
                s_exit_stage = 0U;
                Enter(OM_ST_BT_EXIT, now, OM_EXIT_TIMEOUT_MS);
            }
            else if (ev == OM_EV_BACK)
            {
                s_state = (uint8_t)OM_ST_BT;            /* gamepad keeps running */
                s_deadline = 0U;
            }
            break;

        case OM_ST_ERROR:
            if (ev == OM_EV_OK)                         /* retry the failed transition */
            {
                if (s_err_origin == ORIGIN_ENTER)
                {
                    Enter(OM_ST_BT_ENTER, now, OM_ENTER_TIMEOUT_MS);
                }
                else if (s_err_origin == ORIGIN_EXIT)
                {
                    s_exit_stage = 0U;
                    Enter(OM_ST_BT_EXIT, now, OM_EXIT_TIMEOUT_MS);
                }
                else
                {
                    StartForceExit(now, s_boot);         /* forced exit failed before: try again */
                }
            }
            else if (ev == OM_EV_BACK)                  /* explicit forced exit: STAGED, confirmed */
            {
                StartForceExit(now, false);
            }
            break;

        default:                                        /* transitional states ignore events */
            break;
    }
}

/* ------------------------------------------------------------------ */
/* frames from the ESP32                                               */
/* ------------------------------------------------------------------ */

/* The ESP32 told us its BLE state. Returns true if that proves "BLE is off". */
static bool EspReportsOff(uint8_t esp_state) { return esp_state == (uint8_t)BT_ESP_IDLE; }

static void OnEspStateInSyncStates(uint8_t esp_state, uint32_t now)
{
    switch ((OmState)s_state)
    {
        case OM_ST_BOOT_SYNC:
            if (s_boot_uart_on == false) { break; }
            if (EspReportsOff(esp_state))
            {
                /* ESP32 present, BLE off: RC may start. UART goes back to its RC-mode (off) state. */
                if (s_p.uart_enable != 0) { s_p.uart_enable(false); }
                ClearSession();
                Release(now, OM_NOTICE_NONE);
            }
            else
            {
                StartForceExit(now, true);               /* STM32 was reset while BLE was running */
            }
            break;

        case OM_ST_FORCE_EXIT:
        case OM_ST_ERROR:
            if (EspReportsOff(esp_state) && ((s_state == (uint8_t)OM_ST_FORCE_EXIT) ||
                                             (s_err_origin == ORIGIN_FORCED)))
            {
                Release(now, s_boot ? OM_NOTICE_BOOT_BLE_STOPPED : OM_NOTICE_FORCED_RC);
            }
            break;

        default:
            break;
    }
}

void OmFsm_OnFrame(const BtFrame *f, uint32_t now)
{
    BtHello h;
    BtEspStats hb;

    if (f == 0) { return; }

    switch (f->type)
    {
        case BT_MSG_HELLO:
        case BT_MSG_HELLO_ACK:
            if (BtProto_UnpackHello(f->payload, f->len, &h) && (h.role == 1U))
            {
                NoteEsp(h.state, s_esp_flags, now);
                if (f->type == (uint8_t)BT_MSG_HELLO)   /* ESP32 (re)booted and announces itself */
                {
                    s_next_tx = now;
                    SendHello((uint8_t)BT_MSG_HELLO_ACK, now, 0U);
                }
                if ((s_state == (uint8_t)OM_ST_PREFLIGHT))
                {
                    if (s_p.radio_hold != 0) { s_p.radio_hold(true); }
                    Enter(OM_ST_RF_STOP, now, OM_RF_STOP_TIMEOUT_MS);
                }
                else if ((s_state == (uint8_t)OM_ST_BT) && (h.state == (uint8_t)BT_ESP_IDLE))
                {
                    Enter(OM_ST_BT_ENTER, now, OM_ENTER_TIMEOUT_MS);   /* ESP32 was reset: re-enter */
                }
                else { OnEspStateInSyncStates(h.state, now); }
            }
            break;

        case BT_MSG_HEARTBEAT:
            if (BtProto_UnpackHeartbeat(f->payload, f->len, &hb))
            {
                s_esp = hb;
                NoteEsp(hb.state, hb.flags, now);
                if ((s_state == (uint8_t)OM_ST_BT) && (hb.state == (uint8_t)BT_ESP_IDLE))
                {
                    Enter(OM_ST_BT_ENTER, now, OM_ENTER_TIMEOUT_MS);
                }
                else { OnEspStateInSyncStates(hb.state, now); }
            }
            break;

        case BT_MSG_ENTER_BLE_MODE_ACK:
        case BT_MSG_ENTER_ESPNOW_MODE_ACK:
            /* only the ACK that belongs to the requested kind counts */
            if ((f->type == (uint8_t)((s_kind == (uint8_t)OM_KIND_ESPNOW) ? BT_MSG_ENTER_ESPNOW_MODE_ACK : BT_MSG_ENTER_BLE_MODE_ACK)) &&
                (f->len >= 2U) && (s_state == (uint8_t)OM_ST_BT_ENTER))
            {
                if (f->payload[1] == (uint8_t)BT_RES_OK)
                {
                    NoteEsp((uint8_t)BT_ESP_ACTIVE, s_esp_flags, now);
                    s_banner = (s_kind == (uint8_t)OM_KIND_ESPNOW) ? (uint8_t)OM_BANNER_ESPNOW : (uint8_t)OM_BANNER_BLUETOOTH;
                    s_banner_until = now + OM_BANNER_MS;
                    s_next_hb = now;
                    Enter(OM_ST_BT, now, 0U);
                }
                else
                {
                    s_result = f->payload[1];
                    GoError(OM_ERR_ENTER_REFUSED, ORIGIN_ENTER, now);
                }
            }
            break;

        case BT_MSG_EXIT_BLE_MODE_ACK:
            if (f->len >= 2U)
            {
                if (s_state == (uint8_t)OM_ST_BT_EXIT)
                {
                    if (f->payload[1] == (uint8_t)BT_RES_OK)
                    {
                        NoteEsp((uint8_t)BT_ESP_IDLE, 0U, now);
                        Release(now, OM_NOTICE_NONE);                  /* only now */
                    }
                    else
                    {
                        s_result = f->payload[1];
                        GoError(OM_ERR_EXIT_REFUSED, ORIGIN_EXIT, now);
                    }
                }
                else if ((s_state == (uint8_t)OM_ST_FORCE_EXIT) ||
                         ((s_state == (uint8_t)OM_ST_ERROR) && (s_err_origin == ORIGIN_FORCED)))
                {
                    if (f->payload[1] == (uint8_t)BT_RES_OK)
                    {
                        NoteEsp((uint8_t)BT_ESP_IDLE, 0U, now);
                        Release(now, s_boot ? OM_NOTICE_BOOT_BLE_STOPPED : OM_NOTICE_FORCED_RC);
                    }
                    else { s_result = f->payload[1]; }                 /* keep retrying until the deadline */
                }
                else { /* stray ACK */ }
            }
            break;

        case BT_MSG_ERROR:
            if (f->len >= 1U)
            {
                s_have_esp = true; s_last_esp = now; s_link_ok = true;
                /* ESP32 is not in BLE mode although we stream (it timed out or was reset): re-enter */
                if ((s_state == (uint8_t)OM_ST_BT) && (f->payload[0] == (uint8_t)BT_RES_BAD_STATE))
                {
                    s_esp_state = (uint8_t)BT_ESP_IDLE;
                    Enter(OM_ST_BT_ENTER, now, OM_ENTER_TIMEOUT_MS);
                }
            }
            break;

        default:
            break;
    }
}

/* ------------------------------------------------------------------ */
/* periodic step                                                       */
/* ------------------------------------------------------------------ */

void OmFsm_Step(uint32_t now)
{
    /* ESP32 supervision: display only, never changes the radio state */
    if (s_have_esp && Reached(now, s_last_esp + OM_ESP_LINK_TIMEOUT_MS)) { s_link_ok = false; }

    switch ((OmState)s_state)
    {
        case OM_ST_RC:
            break;

        case OM_ST_BOOT_SYNC:
            if (!s_boot_uart_on)
            {
                if (s_p.uart_enable != 0) { s_p.uart_enable(true); }   /* first pass, in task context */
                s_boot_uart_on = true;
                s_next_tx = now;
            }
            SendHello((uint8_t)BT_MSG_HELLO, now, OM_BOOT_HELLO_PERIOD_MS);
            if ((s_state == (uint8_t)OM_ST_BOOT_SYNC) && Reached(now, s_deadline))
            {
                /* No answer: the ESP32 is absent / unpowered / not connected -> RC mode, as before.
                 * (A running ESP32 with a dead UART cable stops its own BLE after UART_SHUTDOWN_MS.) */
                if (s_p.uart_enable != 0) { s_p.uart_enable(false); }
                ClearSession();
                Release(now, OM_NOTICE_NONE);
            }
            break;

        case OM_ST_OPTIONS:
        case OM_ST_MODE_MENU:
            if (Reached(now, s_deadline))
            {
                s_state = (uint8_t)OM_ST_RC;            /* timeout = cancel, radio untouched */
                s_deadline = 0U;
            }
            break;

        case OM_ST_PREFLIGHT:
            SendHello((uint8_t)BT_MSG_HELLO, now, OM_HELLO_PERIOD_MS);
            if (Reached(now, s_deadline))
            {
                GoRc(now, OM_NOTICE_ESP_NOT_FOUND, false);   /* RC transmission was never interrupted */
            }
            break;

        case OM_ST_RF_STOP:
            if ((s_p.radio_state != 0) && (s_p.radio_state() == OM_RADIO_PARKED))
            {
                Enter(OM_ST_BT_ENTER, now, OM_ENTER_TIMEOUT_MS);
            }
            else if (Reached(now, s_deadline))
            {
                if (s_p.radio_hold != 0) { s_p.radio_hold(false); }
                GoRc(now, OM_NOTICE_RADIO_STOP_FAILED, false);
            }
            else { /* wait */ }
            break;

        case OM_ST_BT_ENTER:
        {
            if (s_kind == (uint8_t)OM_KIND_ESPNOW)
            {
                uint8_t pl[BT_ESPNOW_ENTER_SIZE];
                pl[0] = OmFsm_EspNowHz();
                pl[1] = s_aux_map;
                pl[2] = ((s_p.failsafe_mode != 0) && (s_p.failsafe_mode() == (uint8_t)BT_ESPNOW_FS_SAFE)) ? (uint8_t)BT_ESPNOW_FS_SAFE
                                                                                                         : (uint8_t)BT_ESPNOW_FS_STOP;
                (void)TrySend((uint8_t)BT_MSG_ENTER_ESPNOW_MODE, pl, BT_ESPNOW_ENTER_SIZE, now, OM_ENTER_RETRY_MS);
            }
            else
            {
                uint8_t pl[BT_BLE_ENTER_SIZE];
                pl[0] = (uint8_t)OM_STREAM_HZ;
                pl[1] = 0U;
                pl[2] = s_ble_opt;
                (void)TrySend((uint8_t)BT_MSG_ENTER_BLE_MODE, pl, BT_BLE_ENTER_SIZE, now, OM_ENTER_RETRY_MS);
            }
            if (Reached(now, s_deadline))
            {
                QueueNow((uint8_t)BT_MSG_EXIT_BLE_MODE);     /* make sure BLE is not left running */
                GoError(OM_ERR_ENTER_NO_ACK, ORIGIN_ENTER, now);
            }
            break;
        }

        case OM_ST_BT:
        case OM_ST_CONFIRM_RC:
            if (Reached(now, s_next_hb))
            {
                uint8_t pl[2];
                pl[0] = s_state; pl[1] = 0U;
                s_next_tx = now;
                if (TrySend((uint8_t)BT_MSG_HEARTBEAT, pl, 2U, now, 0U)) { s_next_hb = now + OM_HEARTBEAT_MS; }
            }
            if ((s_state == (uint8_t)OM_ST_CONFIRM_RC) && Reached(now, s_deadline))
            {
                s_state = (uint8_t)OM_ST_BT;
                s_deadline = 0U;
            }
            break;

        case OM_ST_BT_EXIT:
            if (s_exit_stage == 0U)
            {
                if (TrySend((uint8_t)BT_MSG_RELEASE_ALL_BUTTONS, 0, 0U, now, 0U))
                {
                    s_exit_stage = 1U;
                    s_next_tx = now;
                }
            }
            else
            {
                (void)TrySend((uint8_t)BT_MSG_EXIT_BLE_MODE, 0, 0U, now, OM_EXIT_RETRY_MS);
            }
            if (Reached(now, s_deadline))
            {
                GoError(OM_ERR_EXIT_NO_ACK, ORIGIN_EXIT, now);   /* RF stays off */
            }
            break;

        case OM_ST_FORCE_EXIT:
            /* Same two frames as the normal exit, but the way out is only a CONFIRMATION
             * (EXIT ACK or an IDLE report); no confirmation by the deadline = ERROR, radio OFF. */
            if (s_exit_stage == 0U)
            {
                if (TrySend((uint8_t)BT_MSG_RELEASE_ALL_BUTTONS, 0, 0U, now, 0U))
                {
                    s_exit_stage = 1U;
                    s_next_tx = now;
                }
            }
            else
            {
                (void)TrySend((uint8_t)BT_MSG_EXIT_BLE_MODE, 0, 0U, now, OM_EXIT_RETRY_MS);
            }
            if ((s_state == (uint8_t)OM_ST_FORCE_EXIT) && Reached(now, s_deadline))
            {
                GoError(s_boot ? OM_ERR_BOOT_ESP_ACTIVE : OM_ERR_FORCED_UNCONFIRMED, ORIGIN_FORCED, now);
            }
            break;

        case OM_ST_RF_RESTORE:
            if ((s_p.radio_state != 0) && (s_p.radio_state() == OM_RADIO_RUNNING))
            {
                GoRc(now, OM_NOTICE_NONE, !s_boot);
            }
            else if (Reached(now, s_deadline) && !s_restore_failed)
            {
                /* The radio task keeps retrying with back-off. We never report RC as restored
                 * until it really runs; the failure is shown instead. */
                s_restore_failed = true;
                s_error = (uint8_t)OM_ERR_RADIO_RESTORE;
            }
            else { /* wait */ }
            break;

        case OM_ST_ERROR:
            if (s_err_origin == ORIGIN_FORCED)
            {
                /* ESP32 unresponsive to the stop request: ask it periodically. A reply that says IDLE
                 * (e.g. after the user reset / power-cycled the ESP32) is the confirmation we need. */
                SendHello((uint8_t)BT_MSG_HELLO, now, OM_PROBE_PERIOD_MS);
            }
            break;

        default:
            break;
    }
}

/* ------------------------------------------------------------------ */
/* queries                                                             */
/* ------------------------------------------------------------------ */

OmState OmFsm_State(void) { return (OmState)s_state; }

bool OmFsm_WantsStream(void)
{
    return (s_state == (uint8_t)OM_ST_BT) || (s_state == (uint8_t)OM_ST_CONFIRM_RC);
}

bool OmFsm_UartActive(void)
{
    return (s_state != (uint8_t)OM_ST_RC) && (s_state != (uint8_t)OM_ST_MODE_MENU) &&
           (s_state != (uint8_t)OM_ST_OPTIONS);
}

bool OmFsm_IsBluetoothSession(void)
{
    switch ((OmState)s_state)
    {
        case OM_ST_RF_STOP: case OM_ST_BT_ENTER: case OM_ST_BT:
        case OM_ST_CONFIRM_RC: case OM_ST_BT_EXIT: case OM_ST_ERROR:
        case OM_ST_FORCE_EXIT: case OM_ST_BOOT_SYNC:
            return true;
        default:
            return false;
    }
}

void OmFsm_GetStatus(OmStatus *out)
{
    if (out == 0) { return; }
    out->state = s_state;
    out->error = s_error;
    out->result = s_result;
    out->forced = s_forced;
    out->restore_failed = s_restore_failed;
    out->ble_was_connected = s_ble_was_connected;
    out->esp = s_esp;
    out->notice = s_notice;
    out->banner = s_banner;
    out->banner_until_ms = s_banner_until;
    out->deadline_ms = s_deadline;
    out->esp_state = s_esp_state;
    out->esp_flags = s_esp_flags;
    out->esp_link_ok = s_link_ok;
    out->kind = s_kind;
    out->cursor = s_cursor;
    out->rate_idx = s_rate_idx;
    out->ble_opt = s_ble_opt;
    out->aux_map = s_aux_map;
}

void OmFsm_AckNotice(void) { s_notice = (uint8_t)OM_NOTICE_NONE; }
