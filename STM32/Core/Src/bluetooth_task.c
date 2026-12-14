/*
 * bluetooth_task.c - see bluetooth_task.h
 *
 * Task context rules:
 *   - BtTaskMain()           Bluetooth task only: FSM, UART, parser, streaming
 *   - BtTask_PostLongPress() Keys task (non-blocking notification)
 *   - BtTask_UiCommand / DrawOverlay / DrawHome / ScreenNeeded / UseBtHome: UI task
 * The UI task only READS the FSM state (volatile single-byte fields) and posts
 * notifications; it never calls the UART or the radio.
 */
#include "bluetooth_task.h"
#include "bluetooth_uart.h"
#include "bt_input_map.h"
#include "bluetooth_protocol.h"
#include "operating_mode.h"
#include "app_config.h"
#include "app_tasks.h"
#include "control_manager.h"
#include "button_actions.h"
#include "buzzer_manager.h"
#include "diag.h"
#include "sh1106.h"
#include "ui_cmd.h"

#include "FreeRTOS.h"
#include "task.h"

#include <string.h>

/* ---- notification bits (Bluetooth task) ---- */
#define EVT_BT_LONG   (1UL << 0)
#define EVT_BT_OK     (1UL << 1)
#define EVT_BT_BACK   (1UL << 2)
#define EVT_BT_UP     (1UL << 3)
#define EVT_BT_DOWN   (1UL << 4)

_Static_assert((OM_RADIO_RUNNING == APP_RADIO_MODE_RUNNING) && (OM_RADIO_PARKED == APP_RADIO_MODE_PARKED) &&
               (OM_RADIO_RESTORING == APP_RADIO_MODE_RESTORING),
               "operating_mode.h OM_RADIO_* must match app_tasks.h AppRadioModeState");

volatile BtTaskStats g_bt_task;

static StaticTask_t s_tcb;
static StackType_t  s_stk[APP_STACK_BLUETOOTH_WORDS];
static TaskHandle_t s_task;

/* ------------------------------------------------------------------ */
/* ports handed to the state machine                                   */
/* ------------------------------------------------------------------ */

static bool PortSend(uint8_t type, const uint8_t *pl, uint8_t len, uint8_t *seq)
{
    return BtUart_Send(type, pl, len, seq);
}

static void PortUart(bool on)
{
    if (on) { BtUart_Enable(); } else { BtUart_Disable(); }
}

static void PortRadioHold(bool hold) { AppTasks_RadioHold(hold); }
static uint8_t PortRadioState(void)  { return AppTasks_RadioModeState(); }

/* ------------------------------------------------------------------ */
/* joystick snapshot -> BT-UART payload (no recalibration: uses the    */
/* values the RC firmware already computed for the radio frame)        */
/* ------------------------------------------------------------------ */

static bool     s_aux_unipolar[2];
static uint32_t s_aux_cfg_ms;

/* channel (0 roll, 1 pitch, 2 throttle, 3 yaw) that is fed by physical axis {J1_X, J1_Y, J2_X, J2_Y};
 * 0xFF = not found (legacy channel order is then used) */
static uint8_t s_stick_src[4] = { 0xFFU, 0xFFU, 0xFFU, 0xFFU };

static void RefreshAuxConfig(uint32_t now)
{
    if (((int32_t)(now - s_aux_cfg_ms) >= 0))
    {
        Control_ChannelConfig cc;
        s_aux_cfg_ms = now + 250U;
        {
            static const Control_Channel chs[4] = { CONTROL_CHANNEL_ROLL, CONTROL_CHANNEL_PITCH,
                                                    CONTROL_CHANNEL_THROTTLE, CONTROL_CHANNEL_YAW };
            uint8_t found[4] = { 0xFFU, 0xFFU, 0xFFU, 0xFFU };

            for (uint8_t k = 0U; k < 4U; k++)
            {
                if (ControlManager_GetChannelConfig(chs[k], &cc))
                {
                    if (cc.source == INPUT_SRC_JOY1_X)      { found[0] = k; }
                    else if (cc.source == INPUT_SRC_JOY1_Y) { found[1] = k; }
                    else if (cc.source == INPUT_SRC_JOY2_X) { found[2] = k; }
                    else if (cc.source == INPUT_SRC_JOY2_Y) { found[3] = k; }
                    else { /* pot / none: not a stick */ }
                }
            }
            for (uint8_t k = 0U; k < 4U; k++) { s_stick_src[k] = found[k]; }
        }
        if (ControlManager_GetChannelConfig(CONTROL_CHANNEL_AUX1, &cc))
        {
            s_aux_unipolar[0] = (cc.source == INPUT_SRC_POT) || (cc.source == INPUT_SRC_AUX2);
        }
        if (ControlManager_GetChannelConfig(CONTROL_CHANNEL_AUX2, &cc))
        {
            s_aux_unipolar[1] = (cc.source == INPUT_SRC_POT) || (cc.source == INPUT_SRC_AUX2);
        }
    }
}

static void BuildJoystick(BtJoystick *j, uint32_t now)
{
    static const uint8_t pad_keys[8] = BT_PAD_KEY_IDS;
    Control_State c;
    uint16_t keys;

    RefreshAuxConfig(now);
    ControlManager_GetSnapshot(&c);

    (void)memset(j, 0, sizeof(*j));
    j->flags = (uint8_t)BT_JOYF_BT_MODE;

    if (!AppTasks_AdcHealthy())
    {
        j->flags |= (uint8_t)BT_JOYF_INPUT_INVALID;      /* neutral axes, no buttons */
        return;
    }

    {
        int16_t chv[4], st[4];

        chv[0] = BtProto_ClampAxis(c.roll);
        chv[1] = BtProto_ClampAxis(c.pitch);
        chv[2] = BtProto_ClampAxis(c.throttle);
        chv[3] = BtProto_ClampAxis(c.yaw);
#if BT_STICK_LAYOUT
        BtMap_StickAxes(chv, s_stick_src, st);        /* left stick -> X,Y ; right stick -> Z,Rz */
#else
        st[0] = chv[0]; st[1] = chv[1]; st[2] = chv[2]; st[3] = chv[3];
#endif
        j->axis[0] = st[0]; j->axis[1] = st[1]; j->axis[2] = st[2]; j->axis[3] = st[3];
    }
    j->axis[4] = s_aux_unipolar[0] ? BtProto_UnipolarToAxis(c.aux1) : BtProto_ClampAxis(c.aux1);
    j->axis[5] = s_aux_unipolar[1] ? BtProto_UnipolarToAxis(c.aux2) : BtProto_ClampAxis(c.aux2);

#if (BT_AXIS_INVERT_MASK != 0U)
    BtMap_InvertAxes(j->axis, (uint32_t)BT_AXIS_INVERT_MASK);
#endif

    /* Bluetooth gamepad buttons come ONLY from the debounced key mask through the Bluetooth-only mapping
     * layer (bt_input_map.c): d-pad, four independent trigger directions, independent keys 1 and 4, PC15.
     * c.switches (RC SW1..SW8, latched toggles) is deliberately not used. */
    /* Context-filtered mask: d-pad bits are removed while the Main Menu is active, and for a key that was held
     * across a screen change (see button_actions.c). Trigger directions and auxiliary switches are never filtered. */
    keys = ButtonActions_GetPadKeyMask();
    j->buttons = BtMap_PadButtons(keys);
    for (uint32_t i = 0U; i < BT_BTN_EXTRA_COUNT; i++)
    {
        if ((pad_keys[i] < 12U) && ((keys & (uint16_t)(1U << pad_keys[i])) != 0U))
        {
            j->buttons |= (uint16_t)(1U << (BT_BTN_EXTRA_SHIFT + i));
        }
    }
}

static bool SendJoystick(uint32_t now)
{
    BtJoystick j;
    uint8_t pl[BT_JOY_PAYLOAD_SIZE];

    BuildJoystick(&j, now);
    BtProto_PackJoystick(&j, pl);
    return BtUart_SendJoystick(pl, BT_JOY_PAYLOAD_SIZE);   /* latest wins; control frames have priority */
}

/* STM32 failsafe policy (same setting the RC radio obeys), as the ESP-NOW session's failsafe mode.
 * ControlManager_GetFailsafe() is the thread-safe copy; nothing of the RC data path is touched. */
static uint8_t FailsafeModeNow(void)
{
    Control_Failsafe fs;
    ControlManager_GetFailsafe(&fs);
    return (fs.mode == (uint8_t)CONTROL_FAILSAFE_SAFE_VALUES) ? (uint8_t)BT_ESPNOW_FS_SAFE : (uint8_t)BT_ESPNOW_FS_STOP;
}

static uint8_t PortFailsafeMode(void) { return FailsafeModeNow(); }

/* ESP-NOW session: the Control_State exactly as the RC radio frame carries it (no stick-layout swap, RC switch
 * bits included). Only the already-computed snapshot is read; nothing in the RC data path is written.
 * Invalid inputs (ADC stalled) follow the SAME policy as the RC path (app_tasks.c ControlTask):
 *   STOP_TX     -> flag INPUT_INVALID: the ESP32 transmits nothing, the receiver's own failsafe acts
 *   SAFE_VALUES -> send the configured safe values (+ current switch bits), flagged SAFE_FRAME */
static bool SendRcChannels(void)
{
    Control_State c;
    BtRcState r;
    uint8_t pl[BT_RC_PAYLOAD_SIZE];

    r.flags = (uint8_t)BT_JOYF_BT_MODE;
    if (AppTasks_AdcHealthy())
    {
        ControlManager_GetSnapshot(&c);
    }
    else if (FailsafeModeNow() == (uint8_t)BT_ESPNOW_FS_SAFE)
    {
        Control_Failsafe fs;
        ControlManager_GetFailsafe(&fs);
        c.roll     = fs.safe[CONTROL_CHANNEL_ROLL];
        c.pitch    = fs.safe[CONTROL_CHANNEL_PITCH];
        c.throttle = fs.safe[CONTROL_CHANNEL_THROTTLE];
        c.yaw      = fs.safe[CONTROL_CHANNEL_YAW];
        c.aux1     = fs.safe[CONTROL_CHANNEL_AUX1];
        c.aux2     = fs.safe[CONTROL_CHANNEL_AUX2];
        c.switches = ButtonActions_GetSwitchBits();
        r.flags |= (uint8_t)BT_JOYF_SAFE_FRAME;
    }
    else
    {
        (void)memset(&c, 0, sizeof(c));
        r.flags |= (uint8_t)BT_JOYF_INPUT_INVALID;
    }
    r.roll = BtProto_ClampAxis(c.roll);
    r.pitch = BtProto_ClampAxis(c.pitch);
    r.throttle = BtProto_ClampAxis(c.throttle);
    r.yaw = BtProto_ClampAxis(c.yaw);
    r.aux1 = c.aux1;
    r.aux2 = c.aux2;
    r.switches = c.switches;
    BtProto_PackRcState(&r, pl);
    return BtUart_SendStream((uint8_t)BT_MSG_RC_CHANNELS, pl, BT_RC_PAYLOAD_SIZE);   /* latest wins */
}

/* ------------------------------------------------------------------ */
/* the task                                                            */
/* ------------------------------------------------------------------ */

static bool Reached(uint32_t now, uint32_t t) { return (int32_t)(now - t) >= 0; }

static void ServiceRx(BtParser *parser, uint32_t now)
{
    uint8_t buf[32];
    BtFrame fr;

    for (uint32_t pass = 0U; pass < 4U; pass++)
    {
        size_t n = BtUart_Read(buf, sizeof(buf));
        const uint8_t *p = buf;

        if (n == 0U) { break; }
        while (n != 0U)
        {
            size_t k = BtParser_Write(parser, p, n);
            p += k; n -= k;
            while (BtParser_Next(parser, &fr))
            {
                g_bt_task.frames_rx++;
                OmFsm_OnFrame(&fr, now);
            }
        }
    }
}

static void BtTaskMain(void *arg)
{
    static BtParser parser;
    uint32_t next_stream = 0U;
    bool streaming = false;
    bool uart_active = false;

    (void)arg;
    BtParser_Init(&parser);

    for (;;)
    {
        uint32_t bits = 0U;
        TickType_t wait;
        uint32_t now;
        OmState st = OmFsm_State();

        if (st == OM_ST_RC)
        {
            wait = portMAX_DELAY;                         /* RC mode: completely idle */
        }
        else if (OmFsm_WantsStream())
        {
            int32_t d = (int32_t)(next_stream - xTaskGetTickCount());
            wait = (d < 1) ? 1U : (TickType_t)d;
            if (wait > pdMS_TO_TICKS(OmFsm_StreamPeriodMs())) { wait = pdMS_TO_TICKS(OmFsm_StreamPeriodMs()); }
        }
        else
        {
            wait = pdMS_TO_TICKS(5);                      /* handshake / waiting states */
        }
        if ((st != OM_ST_RC) && (BtUart_TxPending() != 0U))
        {
            wait = 1U;                                    /* queued control frame(s): next one right after the DMA */
        }

        (void)xTaskNotifyWait(0U, 0xFFFFFFFFUL, &bits, wait);
        now = xTaskGetTickCount();
        g_bt_task.wakeups++;

        if ((bits & EVT_BT_LONG) != 0U) { OmFsm_Event(OM_EV_LONG_PRESS, now); }
        if ((bits & EVT_BT_OK)   != 0U) { OmFsm_Event(OM_EV_OK, now); }
        if ((bits & EVT_BT_BACK) != 0U) { OmFsm_Event(OM_EV_BACK, now); }
        if ((bits & EVT_BT_UP)   != 0U) { OmFsm_Event(OM_EV_UP, now); }
        if ((bits & EVT_BT_DOWN) != 0U) { OmFsm_Event(OM_EV_DOWN, now); }

        /* parser starts clean every time the UART becomes active */
        if (OmFsm_UartActive() && BtUart_IsEnabled())
        {
            if (!uart_active) { BtParser_Reset(&parser); uart_active = true; }
            ServiceRx(&parser, now);
        }
        else
        {
            uart_active = false;
        }

        OmFsm_Step(now);
        BtUart_Service();                                 /* start the next queued frame / finish the DMA */

        /* ---- 125 Hz joystick stream (Bluetooth mode only) ---- */
        if (OmFsm_WantsStream() && BtUart_IsEnabled())
        {
            if (!streaming) { streaming = true; next_stream = now; }
            if (Reached(now, next_stream))
            {
                uint32_t t0 = Diag_Now_us();
                uint32_t d;

                const bool sent = (OmFsm_Kind() == OM_KIND_ESPNOW) ? SendRcChannels() : SendJoystick(now);
                if (sent) { g_bt_task.joystick_sent++; }
                else                   { g_bt_task.joystick_skipped_busy++; }

                d = (uint32_t)(Diag_Now_us() - t0);
                g_bt_task.last_stream_exec_us = d;
                if (d > g_bt_task.max_stream_exec_us) { g_bt_task.max_stream_exec_us = d; }

                next_stream += OmFsm_StreamPeriodMs();
                if ((int32_t)(now - next_stream) > (int32_t)(4U * OmFsm_StreamPeriodMs()))
                {
                    next_stream = now + OmFsm_StreamPeriodMs();   /* fell behind: do not burst */
                }
            }
        }
        else
        {
            streaming = false;
        }

        g_bt_task.stack_free_words = (uint32_t)uxTaskGetStackHighWaterMark(s_task);
    }
}

bool BtTask_Start(void)
{
    OmPorts ports;

    (void)memset((void *)&g_bt_task, 0, sizeof(g_bt_task));
    ports.send = PortSend;
    ports.uart_enable = PortUart;
    ports.radio_hold = PortRadioHold;
    ports.radio_state = PortRadioState;
    ports.failsafe_mode = PortFailsafeMode;
    /* Power-up interlock: start in BOOT_SYNC. The radio gate is already closed (app_tasks.c s_mode_hold = 1);
     * the Bluetooth task interrogates the ESP32 and releases it (<= OM_BOOT_SYNC_MS). */
    OmFsm_InitEx(&ports, true, xTaskGetTickCount());

    s_task = xTaskCreateStatic(BtTaskMain, "bt", APP_STACK_BLUETOOTH_WORDS, NULL,
                               APP_PRIO_BLUETOOTH, s_stk, &s_tcb);
    return (s_task != NULL);
}

void BtTask_PostLongPress(void)
{
    if (s_task != NULL) { (void)xTaskNotify(s_task, EVT_BT_LONG, eSetBits); }
}

/* Keys-task read-only views of the FSM state (one volatile byte; no locking, no side effects). */
/* The keys act as a gamepad ONLY in a Bluetooth session. In an ESP-NOW session they keep their normal RC function
 * (switch toggles, trims, menus), because the RC switch bits are what the ESP-NOW link transmits. */
bool BtTask_PadActive(void)         { return OmFsm_WantsStream() && (OmFsm_Kind() == OM_KIND_BLE); }
bool BtTask_PadNavActive(void)      { return (OmFsm_State() == OM_ST_BT) && (OmFsm_Kind() == OM_KIND_BLE); }
bool BtTask_PadConfirmPending(void) { return (OmFsm_State() == OM_ST_CONFIRM_RC) && (OmFsm_Kind() == OM_KIND_BLE); }

/* ------------------------------------------------------------------ */
/* UI task side                                                        */
/* ------------------------------------------------------------------ */

static bool TransitionalState(OmState s)
{
    return (s == OM_ST_PREFLIGHT) || (s == OM_ST_RF_STOP) || (s == OM_ST_BT_ENTER) ||
           (s == OM_ST_BT_EXIT) || (s == OM_ST_RF_RESTORE) || (s == OM_ST_BOOT_SYNC) ||
           (s == OM_ST_FORCE_EXIT);
}

static bool DecisionState(OmState s)
{
    return (s == OM_ST_MODE_MENU) || (s == OM_ST_OPTIONS) || (s == OM_ST_CONFIRM_RC) || (s == OM_ST_ERROR);
}

bool BtTask_UiCommand(uint8_t t)
{
    OmState s = OmFsm_State();

    if (DecisionState(s))
    {
        if (s_task != NULL)
        {
            if (t == (uint8_t)UI_CMD_OK)
            {
                (void)xTaskNotify(s_task, EVT_BT_OK, eSetBits);
            }
            else if (t == (uint8_t)UI_CMD_UP)
            {
                (void)xTaskNotify(s_task, EVT_BT_UP, eSetBits);
            }
            else if (t == (uint8_t)UI_CMD_DOWN)
            {
                (void)xTaskNotify(s_task, EVT_BT_DOWN, eSetBits);
            }
            else if ((t == (uint8_t)UI_CMD_BACK) || (t == (uint8_t)UI_CMD_HOME) ||
                     (t == (uint8_t)UI_CMD_MENU))
            {
                (void)xTaskNotify(s_task, EVT_BT_BACK, eSetBits);
            }
            else { /* navigation / encoder / trim: swallowed while a decision is pending */ }
        }
        return true;
    }
    return TransitionalState(s);           /* everything is ignored while switching */
}

/* ---- drawing helpers (UI task only; no printf, no heap) ---- */

static uint32_t s_notice_until;
static uint8_t  s_notice_shown;

static void Center(int16_t y, const char *s, bool invert)
{
    int16_t w = (int16_t)(6 * (int16_t)strlen(s));
    int16_t x = (int16_t)((128 - w) / 2);
    if (x < 0) { x = 0; }
    SH1106_DrawString(x, y, s, 1U, invert);
}

static char *PutU32(char *p, uint32_t v)
{
    char tmp[11];
    uint32_t n = 0U;

    do { tmp[n++] = (char)('0' + (v % 10U)); v /= 10U; } while ((v != 0U) && (n < 10U));
    while (n != 0U) { *p++ = tmp[--n]; }
    *p = '\0';
    return p;
}

static void TimeoutBar(const OmStatus *st, uint32_t now, uint32_t total_ms)
{
    int32_t left = (int32_t)(st->deadline_ms - now);
    int32_t w;

    if ((st->deadline_ms == 0U) || (total_ms == 0U)) { return; }
    if (left < 0) { left = 0; }
    if (left > (int32_t)total_ms) { left = (int32_t)total_ms; }
    w = (int32_t)(((int64_t)left * 124) / (int64_t)total_ms);
    SH1106_DrawRect(1, 60, 126, 4);
    SH1106_FillRect(2, 61, (int16_t)w, 2, true);
}

static const char *RefusalLine(uint8_t result)
{
    switch (result)
    {
        case BT_RES_BLE_INIT_FAILED: return "BLE INIT FAILED";
        case BT_RES_ADV_FAILED:      return "BLE ADV. FAILED";
        case BT_RES_STOP_FAILED:     return "BLE STOP FAILED";
        case BT_RES_ESPNOW_INIT_FAILED: return "ESP-NOW INIT FAILED";
        case BT_RES_BAD_STATE:       return "ESP32 BAD STATE";
        default:                     return NULL;
    }
}

static const char *ErrorLine(uint8_t e)
{
    switch (e)
    {
        case OM_ERR_ENTER_NO_ACK:   return "ESP32 NOT ANSWERING";
        case OM_ERR_ENTER_REFUSED:  return "ESP32 REFUSED START";
        case OM_ERR_EXIT_NO_ACK:    return "ESP32: NO STOP ACK";
        case OM_ERR_EXIT_REFUSED:   return "ESP32 REFUSED STOP";
        case OM_ERR_FORCED_UNCONFIRMED: return "BLE OFF NOT CONFIRMED";
        case OM_ERR_BOOT_ESP_ACTIVE:    return "ESP32 BLE STILL ON";
        default:                    return "UNKNOWN ERROR";
    }
}

/* The OLED must never hide the Bluetooth operating state: every state except plain RC keeps the screen
 * awake (confirmations, transitions, errors AND the whole active BT session), independent of the RC
 * "screen off" timeout the user saved. RC mode itself is unchanged (notice / banner only). */
bool BtTask_ScreenNeeded(void)
{
    OmStatus st;

    if (OmFsm_State() != OM_ST_RC) { return true; }
    OmFsm_GetStatus(&st);
    /* v3 fix: the banner field is never cleared by the FSM (its Step() does not run in RC mode), so it must be
     * judged by its expiry time. Before, ONE Bluetooth round trip kept the RC screen on for ever. */
    return (st.notice != 0U) ||
           ((st.banner != 0U) && ((int32_t)(st.banner_until_ms - xTaskGetTickCount()) > 0));
}

static bool IsEsp(uint8_t kind) { return kind == (uint8_t)OM_KIND_ESPNOW; }
static const char *KindTitle(uint8_t k)    { return IsEsp(k) ? "ESP-NOW" : "BLUETOOTH"; }
static const char *KindStarting(uint8_t k) { return IsEsp(k) ? "STARTING ESP-NOW..." : "STARTING BLE..."; }
static const char *KindStopping(uint8_t k) { return IsEsp(k) ? "STOPPING ESP-NOW..." : "STOPPING BLUETOOTH..."; }

/* Menu row: cursor row is drawn inverted. 6x8 font, 21 characters per line. */
static void MenuRow(int16_t y, const char *text, bool selected)
{
    SH1106_DrawString(2, y, text, 1U, selected);
}

static const char *RateText(uint8_t idx)
{
    switch (idx)
    {
        case OM_ESPNOW_RATE_200HZ: return "Rate: 200 Hz (fast)";
        case OM_ESPNOW_RATE_50HZ:  return "Rate: 50 Hz";
        default:                   return "Rate: 100 Hz";
    }
}
static const char *RateShort(uint8_t idx)
{
    return (idx == (uint8_t)OM_ESPNOW_RATE_200HZ) ? "200Hz" : ((idx == (uint8_t)OM_ESPNOW_RATE_50HZ) ? "50Hz" : "100Hz");
}
static const char *LinkText(uint8_t opt) { return (opt != 0U) ? "Link: 15 ms (safe)" : "Link: 7.5 ms (fast)"; }
static const char *AuxText(uint8_t m)
{
    switch (m)
    {
        case BT_ESPNOW_AUX_SW5_8:  return "AUX ch5-8: SW5-SW8";
        case BT_ESPNOW_AUX_POT_SW: return "AUX: POT1,POT2,SW1,2";
        default:                   return "AUX ch5-8: SW1-SW4";
    }
}

bool BtTask_DrawOverlay(uint32_t now)
{
    OmStatus st;
    OmState s = OmFsm_State();

    OmFsm_GetStatus(&st);

    switch (s)
    {
        case OM_ST_MODE_MENU:
            Center(2, "SELECT MODE", true);
            MenuRow(16, "Bluetooth gamepad", st.cursor == (uint8_t)OM_KIND_BLE);
            MenuRow(27, "ESP-NOW RC link", st.cursor == (uint8_t)OM_KIND_ESPNOW);
            Center(42, "RC radio stops at START", false);
            Center(52, "OK: select  BACK: RC", false);
            TimeoutBar(&st, now, OM_CONFIRM_TIMEOUT_MS);
            return true;

        case OM_ST_OPTIONS:
            if (IsEsp(st.kind))
            {
                Center(2, "ESP-NOW OPTIONS", true);
                MenuRow(14, RateText(st.rate_idx), st.cursor == 0U);
                MenuRow(25, AuxText(st.aux_map), st.cursor == 1U);
                MenuRow(36, "START ESP-NOW", st.cursor == 2U);
            }
            else
            {
                Center(2, "BLUETOOTH OPTIONS", true);
                MenuRow(14, LinkText(st.ble_opt), st.cursor == 0U);   /* BLE connection interval requested from the host */
                MenuRow(25, "START BLUETOOTH", st.cursor == 1U);
            }
            Center(47, "UP/DOWN  OK: change", false);
            TimeoutBar(&st, now, OM_OPTIONS_TIMEOUT_MS);
            return true;

        case OM_ST_CONFIRM_RC:
            Center(4, "SWITCH TO RC MODE?", true);
            Center(20, IsEsp(st.kind) ? "ESP-NOW will stop" : "Bluetooth will stop", false);
            Center(34, "Confirm: OK", false);
            Center(45, "Cancel: BACK", false);
            TimeoutBar(&st, now, OM_CONFIRM_TIMEOUT_MS);
            return true;

        case OM_ST_PREFLIGHT:
            Center(14, KindTitle(st.kind), true);
            Center(34, "CHECKING ESP32...", false);
            Center(46, "RC still active", false);
            return true;

        case OM_ST_RF_STOP:
            Center(14, KindTitle(st.kind), true);
            Center(34, "STOPPING RC RADIO...", false);
            return true;

        case OM_ST_BT_ENTER:
            Center(14, KindTitle(st.kind), true);
            Center(34, KindStarting(st.kind), false);
            Center(46, "RC radio is off", false);
            return true;

        case OM_ST_BT_EXIT:
            Center(14, "RC MODE", true);
            Center(34, KindStopping(st.kind), false);
            return true;

        case OM_ST_RF_RESTORE:
            Center(14, "RC MODE", true);
            if (st.restore_failed)
            {
                Center(30, "RADIO RESTORE FAILED", false);
                Center(42, "Retrying... RC is OFF", false);
            }
            else
            {
                Center(34, "STARTING RC RADIO...", false);
            }
            return true;

        case OM_ST_BOOT_SYNC:
            Center(14, "POWER-UP CHECK", true);
            Center(30, "CHECKING ESP32...", false);
            Center(42, "RC radio starts after", false);
            Center(52, "the check", false);
            return true;

        case OM_ST_FORCE_EXIT:
            Center(6, "FORCED STOP", true);
            Center(24, "Stopping ESP32 link..", false);
            Center(36, "RC radio stays OFF", false);
            Center(46, "until confirmed", false);
            TimeoutBar(&st, now, OM_FORCE_EXIT_TIMEOUT_MS);
            return true;

        case OM_ST_ERROR:
            Center(2, IsEsp(st.kind) ? "ESP-NOW ERROR" : "BLUETOOTH ERROR", true);
            {
                const char *why = (st.error == (uint8_t)OM_ERR_ENTER_REFUSED) ? RefusalLine(st.result) : NULL;
                Center(14, (why != NULL) ? why : ErrorLine(st.error), false);
            }
            Center(25, "RC radio OFF (safe)", false);
            if ((st.error == (uint8_t)OM_ERR_FORCED_UNCONFIRMED) || (st.error == (uint8_t)OM_ERR_BOOT_ESP_ACTIVE))
            {
                Center(36, "Power-cycle ESP32", false);
                Center(47, "OK/BACK: retry stop", false);
            }
            else
            {
                Center(40, "OK: Retry", false);
                Center(51, "BACK: Forced BLE stop", false);
            }
            return true;

        default:
            break;
    }

    /* one-shot notice after a failed attempt (RC mode is active again) */
    if (st.notice != 0U)
    {
        if (s_notice_shown != st.notice)
        {
            s_notice_shown = st.notice;
            s_notice_until = now + (2U * OM_BANNER_MS);
        }
        if ((int32_t)(s_notice_until - now) > 0)
        {
            switch (st.notice)
            {
                case OM_NOTICE_ESP_NOT_FOUND:
                    Center(10, "ESP32 NOT FOUND", true);
                    Center(30, "Check power + wiring", false);
                    Center(42, "RC mode unchanged", false);
                    break;
                case OM_NOTICE_RADIO_STOP_FAILED:
                    Center(10, "RADIO STOP FAILED", true);
                    Center(34, "RC mode unchanged", false);
                    break;
                case OM_NOTICE_FORCED_RC:
                    Center(10, "RC MODE (FORCED)", true);
                    Center(30, "ESP32 confirmed", false);
                    Center(42, "BLE is OFF", false);
                    break;
                case OM_NOTICE_BOOT_BLE_STOPPED:
                    Center(10, "ESP32 LINK WAS ON", true);
                    Center(30, "Stopped + confirmed", false);
                    Center(42, "RC mode active", false);
                    break;
                default:
                    Center(10, "RC MODE", true);
                    Center(34, "Radio restarting...", false);
                    break;
            }
            return true;
        }
        OmFsm_AckNotice();
        s_notice_shown = 0U;
    }

    /* transition banner */
    if ((st.banner != 0U) && ((int32_t)(st.banner_until_ms - now) > 0))
    {
        if (st.banner == (uint8_t)OM_BANNER_BLUETOOTH)
        {
            SH1106_DrawRect(2, 14, 124, 36);
            Center(28, "BLUETOOTH MODE", false);
        }
        else if (st.banner == (uint8_t)OM_BANNER_ESPNOW)
        {
            SH1106_DrawRect(2, 14, 124, 36);
            Center(28, "ESP-NOW MODE", false);
        }
        else
        {
            SH1106_DrawRect(2, 14, 124, 36);
            Center(28, "RC MODE", false);
        }
        return true;
    }

    return false;
}

bool BtTask_UseBtHome(void)
{
    return OmFsm_State() == OM_ST_BT;
}

/* ---- Bluetooth home (UI task only). 128 x 64, 6x8 font:
 *   y 0   [BLUETOOTH]                       battery V + %
 *   y 10  BLE state                         UART/ESP32 health
 *   y 20  R  [bar]  Y  [bar]     six axes, centre tick, bar grows from the centre
 *   y 29  P  [bar]  A1 [bar]
 *   y 38  T  [bar]  A2 [bar]
 *   y 47  gamepad buttons 1..12 boxes                   HID reports sent (ESP32 counter)
 *   y 56  warning / hint
 * Only values that really exist are shown: the BLE library gives no RSSI / quality figure. */

static void AxisBar(int16_t x, int16_t y, const char *lab, int32_t v)
{
    int16_t w = 48;                                   /* bar width (pixels), centre at x0 + w/2 */
    int16_t x0 = (int16_t)(x + 13);
    int16_t mid = (int16_t)(x0 + (w / 2));
    int16_t len;

    if (v < -1000) { v = -1000; }
    if (v >  1000) { v =  1000; }
    SH1106_DrawString(x, y, lab, 1U, false);
    SH1106_DrawRect(x0, (int16_t)(y + 1), (int16_t)(w + 1), 7);
    len = (int16_t)((v * (int32_t)(w / 2)) / 1000);
    if (len > 0)      { SH1106_FillRect(mid, (int16_t)(y + 2), len, 5, true); }
    else if (len < 0) { SH1106_FillRect((int16_t)(mid + len), (int16_t)(y + 2), (int16_t)(-len), 5, true); }
    SH1106_VLine(mid, (int16_t)(y + 1), 7, true);
}

static int32_t UniToAxis(int32_t v) { return (v * 2) - 1000; }       /* 0..1000 -> -1000..+1000 */

static bool AuxUnipolar(Control_Channel ch)
{
    Control_ChannelConfig cc;

    if (!ControlManager_GetChannelConfig(ch, &cc)) { return false; }
    return (cc.source == INPUT_SRC_POT) || (cc.source == INPUT_SRC_AUX2);
}

static char *PutFixed1(char *p, uint32_t mv)         /* 7400 mV -> "7.4" */
{
    p = PutU32(p, mv / 1000U);
    *p++ = '.';
    *p++ = (char)('0' + ((mv % 1000U) / 100U));
    *p = '\0';
    return p;
}

/* ESP-NOW home (UI task only): link state, the four stick axes as sent, SW1..SW8 as sent, packet counter.
 * The ESP32 reports "receiver linked" / "searching" / failsafe in the heartbeat flags. */
static void DrawEspNowHome(uint32_t now, const OmStatus *st)
{
    AppStatus as;
    Control_State c;
    char line[24];
    char *p;
    const char *link;
    const char *rate = RateShort(st->rate_idx);
    const bool fs_safe = (FailsafeModeNow() == (uint8_t)BT_ESPNOW_FS_SAFE);

    AppTasks_GetStatus(&as);
    ControlManager_GetSnapshot(&c);

    SH1106_DrawString(0, 0, "ESP-NOW", 1U, true);
    SH1106_DrawString(50, 0, rate, 1U, false);
    if (as.battery_enabled && as.battery_valid)
    {
        p = PutFixed1(line, as.battery_mV);
        *p++ = 'V'; *p++ = ' ';
        p = PutU32(p, as.battery_pct);
        *p++ = '%'; *p = '\0';
        SH1106_DrawString((int16_t)(128 - (6 * (int16_t)strlen(line))), 0, line, 1U, as.battery_low);
    }

    if (!st->esp_link_ok)                                        { link = "ESP32 NO LINK"; }
    else if ((st->esp_flags & BT_ESPF_BLE_CONNECTED) != 0U)      { link = "RX:LINKED"; }   /* flag = receiver linked */
    else                                                         { link = "RX:SEARCHING"; }
    SH1106_DrawString(0, 10, link, 1U, false);
    {
        const char *d = ((st->esp_flags & BT_ESPF_UART_HEALTHY) != 0U) ? "DATA OK" : "DATA STALE";
        SH1106_DrawString((int16_t)(128 - (6 * (int16_t)strlen(d))), 10, d, 1U, false);
    }

    AxisBar(0,  20, "R", BtProto_ClampAxis(c.roll));
    AxisBar(0,  29, "P", BtProto_ClampAxis(c.pitch));
    AxisBar(0,  38, "T", BtProto_ClampAxis(c.throttle));
    AxisBar(64, 20, "Y", BtProto_ClampAxis(c.yaw));
    AxisBar(64, 29, "A1", UniToAxis(c.aux1));
    AxisBar(64, 38, "A2", UniToAxis(c.aux2));

    for (uint32_t i = 0U; i < 8U; i++)                           /* SW1..SW8 as the RC frame carries them */
    {
        int16_t bx = (int16_t)(i * 7U);
        SH1106_DrawRect(bx, 47, 6, 8);
        if ((c.switches & (uint8_t)(1U << i)) != 0U) { SH1106_FillRect((int16_t)(bx + 2), 49, 2, 4, true); }
    }
    if (st->esp.extended)
    {
        p = line; *p++ = 'T'; *p++ = 'X'; *p++ = ' ';
        p = PutU32(p, st->esp.hid_reports);
    }
    else { (void)memcpy(line, "TX --", 6U); }
    SH1106_DrawString((int16_t)(128 - (6 * (int16_t)strlen(line))), 47, line, 1U, false);

    if (!AppTasks_AdcHealthy())                                  { Center(56, fs_safe ? "INPUT BAD: SAFE VAL." : "INPUT INVALID: NO TX", true); }
    else if (!st->esp_link_ok)                                   { Center(56, "ESP32 LINK LOST", (now / 400U) % 2U); }
    else if ((st->esp_flags & BT_ESPF_FAILSAFE) != 0U)           { Center(56, fs_safe ? "FAILSAFE: SAFE FRAME" : "FAILSAFE: TX STOPPED", (now / 400U) % 2U); }
    else if (as.battery_low)                                     { Center(56, "LOW BATTERY", (now / 600U) % 2U); }
    else                                                         { Center(56, "Hold K11 2s: menu", false); }
}

void BtTask_DrawHome(uint32_t now)
{
    OmStatus st;
    AppStatus as;
    Control_State c;
    char line[24];
    char *p;
    const char *ble;
    const char *uart;
    bool fail;

    OmFsm_GetStatus(&st);
    if (IsEsp(st.kind)) { DrawEspNowHome(now, &st); return; }
    AppTasks_GetStatus(&as);
    ControlManager_GetSnapshot(&c);

    /* ---- header ---- */
    SH1106_DrawString(0, 0, "BLUETOOTH", 1U, true);
    if (as.battery_enabled && as.battery_valid)
    {
        p = PutFixed1(line, as.battery_mV);
        *p++ = 'V'; *p++ = ' ';
        p = PutU32(p, as.battery_pct);
        *p++ = '%'; *p = '\0';
        SH1106_DrawString((int16_t)(128 - (6 * (int16_t)strlen(line))), 0, line, 1U, as.battery_low);
    }

    /* ---- link status ---- */
    fail = false;
    if (!st.esp_link_ok)
    {
        ble = "BLE:?";
        uart = "ESP32 NO LINK";
        fail = true;
    }
    else
    {
        if ((st.esp_flags & BT_ESPF_BLE_CONNECTED) != 0U)  { ble = "BLE:CONN"; }
        else if (st.ble_was_connected)                      { ble = "BLE:LOST"; }
        else if ((st.esp_flags & BT_ESPF_ADVERTISING) != 0U){ ble = "BLE:ADV"; }
        else                                                { ble = "NO ADV!"; fail = true; }
        uart = ((st.esp_flags & BT_ESPF_UART_HEALTHY) != 0U) ? "DATA OK" : "DATA STALE";
        if ((st.esp_flags & BT_ESPF_UART_HEALTHY) == 0U) { fail = true; }
    }
    SH1106_DrawString(0, 10, ble, 1U, false);
    SH1106_DrawString((int16_t)(128 - (6 * (int16_t)strlen(uart))), 10, uart, 1U, false);

    /* ---- axes ---- */
    AxisBar(0,  20, "R",  BtProto_ClampAxis(c.roll));
    AxisBar(0,  29, "P",  BtProto_ClampAxis(c.pitch));
    AxisBar(0,  38, "T",  BtProto_ClampAxis(c.throttle));
    AxisBar(64, 20, "Y",  BtProto_ClampAxis(c.yaw));
    AxisBar(64, 29, "A1", AuxUnipolar(CONTROL_CHANNEL_AUX1) ? UniToAxis(c.aux1) : BtProto_ClampAxis(c.aux1));
    AxisBar(64, 38, "A2", AuxUnipolar(CONTROL_CHANNEL_AUX2) ? UniToAxis(c.aux2) : BtProto_ClampAxis(c.aux2));

    /* ---- buttons (SW1..SW8) + HID counter ---- */
    {
        uint16_t pad = BtMap_PadButtons(ButtonActions_GetPadKeyMask());  /* buttons 1..12, as sent */

        for (uint32_t i = 0U; i < 12U; i++)
        {
            int16_t bx = (int16_t)(i * 7U);
            SH1106_DrawRect(bx, 47, 6, 8);
            if ((pad & (uint16_t)(1U << i)) != 0U) { SH1106_FillRect((int16_t)(bx + 2), 49, 2, 4, true); }
        }
    }
    if (st.esp.extended)
    {
        p = line; *p++ = 'H'; *p++ = 'I'; *p++ = 'D'; *p++ = ' ';
        p = PutU32(p, st.esp.hid_reports);
    }
    else
    {
        (void)memcpy(line, "HID --", 7U);
    }
    SH1106_DrawString((int16_t)(128 - (6 * (int16_t)strlen(line))), 47, line, 1U, false);

    /* ---- warning line (most important first; failsafe blinks) ---- */
    if (!AppTasks_AdcHealthy())
    {
        Center(56, "INPUT INVALID", true);
    }
    else if (!st.esp_link_ok)
    {
        Center(56, "ESP32 LINK LOST", (now / 400U) % 2U);
    }
    else if ((st.esp_flags & BT_ESPF_FAILSAFE) != 0U)
    {
        Center(56, "FAILSAFE: NEUTRAL", (now / 400U) % 2U);
    }
    else if (as.battery_low)
    {
        Center(56, "LOW BATTERY", (now / 600U) % 2U);
    }
    else if (fail)
    {
        Center(56, "CHECK BLE / DATA LINK", false);
    }
    else
    {
        Center(56, "Hold K11 2s: RC mode", false);
    }
}
