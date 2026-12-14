/*
 * button_actions.c - runs in the Keys task (single context).
 * Outputs are single aligned 8/16-bit words, read lock-free elsewhere.
 */
#include "button_actions.h"
#include "ui_cmd.h"
#include "control_manager.h"
#include "buzzer_manager.h"
#include "board_keymap.h"
#include "pin_debug.h"
#include "bluetooth_task.h"     /* mode switch (long press) */
#include "bt_input_map.h"        /* Bluetooth-only input mapping */
#include "ui_manager.h"          /* UIManager_IsHomePage(): authoritative Bluetooth screen */
#include <string.h>

static uint8_t           s_func[BTN_ID_COUNT];
static volatile uint16_t s_down;           /* debounced pressed bits   */
static volatile uint8_t  s_momentary;
static volatile uint8_t  s_latched;
static volatile uint8_t  s_flight_mode;
static bool              s_fm_used;
static uint32_t          s_next_repeat[BTN_ID_COUNT];
static bool              s_hw_long_done[BTN_ID_COUNT];
/* mode-switch key: hold detection (keypad keys only, Keys task) */
static bool              s_mode_armed;
static uint8_t           s_mode_id;
static uint32_t          s_mode_press_ms;
static bool              s_mode_deferred;     /* shared mode key (K11): own function waits for the release */

/* Bluetooth d-pad context (Keys task writes, Bluetooth task reads the single word lock-free):
 *   bit 17 = valid (synced with the UI page since the pad became active), bit 16 = Main Menu active,
 *   bits 0..15 = d-pad keys held across a screen change (ignored until released). 0 = not synced / RC. */
#define PADCTX_VALID  (1UL << 17)
#define PADCTX_MENU   (1UL << 16)
static volatile uint32_t s_pad_ctx;
static uint16_t          s_menu_held;         /* d-pad keys whose menu press was issued (for auto-repeat) */

static const char *const s_names[BTN_FUNC_COUNT] =
{
    "NONE", "MENU", "UP", "DOWN", "LEFT-", "RIGHT+", "OK", "BACK", "HOME",
    "TRIM R-", "TRIM R+", "TRIM P-", "TRIM P+", "TRIM T-", "TRIM T+",
    "TRIM Y-", "TRIM Y+",
    "SW1", "SW2", "SW3", "SW4", "SW5", "SW6",
    "SW1 TGL", "SW2 TGL", "SW3 TGL", "SW4 TGL", "SW5 TGL", "SW6 TGL",
    "FLT MODE", "SW7", "SW8", "SW7 TGL", "SW8 TGL", "MODE SW"
};

/* Switch bit (0..7) of a momentary / latching SWn function, or -1. */
static int MomentaryBit(uint8_t fn)
{
    if ((fn >= BTN_FUNC_SW1) && (fn <= BTN_FUNC_SW6)) { return (int)(fn - BTN_FUNC_SW1); }
    if (fn == BTN_FUNC_SW7) { return 6; }
    if (fn == BTN_FUNC_SW8) { return 7; }
    return -1;
}

static int ToggleBit(uint8_t fn)
{
    if ((fn >= BTN_FUNC_SW1_TOGGLE) && (fn <= BTN_FUNC_SW6_TOGGLE)) { return (int)(fn - BTN_FUNC_SW1_TOGGLE); }
    if (fn == BTN_FUNC_SW7_TOGGLE) { return 6; }
    if (fn == BTN_FUNC_SW8_TOGGLE) { return 7; }
    return -1;
}

const char *ButtonActions_FunctionName(uint8_t func)
{
    return (func < BTN_FUNC_COUNT) ? s_names[func] : "?";
}

void ButtonActions_DefaultAssignments(uint8_t f[BTN_ID_COUNT])
{
    /* Tables live in board/board_keymap.h (BOARD_DEFAULT_KEY_FUNCS / BOARD_DEFAULT_BTN_FUNCS). */
    static const uint8_t key_funcs[MATRIX_NKEYS] = BOARD_DEFAULT_KEY_FUNCS;
    static const uint8_t btn_funcs[GPIO_BTN_MAX] = BOARD_DEFAULT_BTN_FUNCS;

    (void)memset(f, 0, BTN_ID_COUNT);
    (void)memcpy(f, key_funcs, MATRIX_NKEYS);                       /* K1..K12     */
    f[BTN_ID_PB4]  = btn_funcs[0];
    f[BTN_ID_PB5]  = btn_funcs[1];
    f[BTN_ID_PC14] = btn_funcs[2];                                   /* two-position switches: */
    f[BTN_ID_PC15] = btn_funcs[3];                                   /* closed to GND = bit set */
}

static void RecomputeFmUsed(void)
{
    s_fm_used = false;
    for (uint32_t i = 0U; i < BTN_ID_COUNT; i++)
    {
        if (s_func[i] == BTN_FUNC_FLIGHT_MODE_NEXT) { s_fm_used = true; }
    }
}

void ButtonActions_Init(void)
{
    ButtonActions_DefaultAssignments(s_func);
    s_down = 0U; s_momentary = 0U; s_latched = 0U; s_flight_mode = 0U;
    (void)memset(s_next_repeat, 0, sizeof(s_next_repeat));
    (void)memset(s_hw_long_done, 0, sizeof(s_hw_long_done));
    s_mode_armed = false;
    s_mode_deferred = false;
    s_pad_ctx = 0U; s_menu_held = 0U;
    RecomputeFmUsed();
}

bool ButtonActions_SetAssignments(const uint8_t f[BTN_ID_COUNT])
{
    for (uint32_t i = 0U; i < BTN_ID_COUNT; i++)
    {
        if (f[i] >= BTN_FUNC_COUNT) { return false; }
    }
    (void)memcpy(s_func, f, BTN_ID_COUNT);
    s_mode_armed = false;
    s_mode_deferred = false;
    s_momentary = 0U;
    s_latched = 0U;
    RecomputeFmUsed();
    if (!s_fm_used) { s_flight_mode = 0U; }
    return true;
}

void ButtonActions_GetAssignments(uint8_t f[BTN_ID_COUNT])
{
    (void)memcpy(f, s_func, BTN_ID_COUNT);
}

static bool IsRepeatable(uint8_t fn)
{
    return ((fn >= BTN_FUNC_UI_UP) && (fn <= BTN_FUNC_UI_INC)) ||
           ((fn >= BTN_FUNC_TRIM_ROLL_DEC) && (fn <= BTN_FUNC_TRIM_YAW_INC));
}

static void PostUi(UiCmdType t)
{
    UiCmd c; c.type = (uint8_t)t; c.value = 0;
    (void)UiCmd_Post(&c);
}

/* Perform the "press" action of a function. */
static void DoPress(uint8_t fn)
{
    if ((fn >= BTN_FUNC_UI_MENU) && (fn <= BTN_FUNC_UI_HOME))
    {
        static const UiCmdType map[] =
        { UI_CMD_MENU, UI_CMD_UP, UI_CMD_DOWN, UI_CMD_DEC, UI_CMD_INC,
          UI_CMD_OK, UI_CMD_BACK, UI_CMD_HOME };
        PostUi(map[fn - BTN_FUNC_UI_MENU]);
    }
    else if ((fn >= BTN_FUNC_TRIM_ROLL_DEC) && (fn <= BTN_FUNC_TRIM_YAW_INC))
    {
        uint8_t k = (uint8_t)(fn - BTN_FUNC_TRIM_ROLL_DEC);
        static const Control_Channel ch[4] =
        { CONTROL_CHANNEL_ROLL, CONTROL_CHANNEL_PITCH,
          CONTROL_CHANNEL_THROTTLE, CONTROL_CHANNEL_YAW };
        int16_t d = ((k & 1U) != 0U) ? CONTROL_TRIM_STEP : -CONTROL_TRIM_STEP;
        UiCmd c;

        (void)ControlManager_AdjustTrim(ch[k >> 1], d);
        BuzzerManager_Play(BUZZER_EVENT_KEY, 0U);
        c.type = (uint8_t)UI_CMD_TRIM; c.value = (int16_t)ch[k >> 1];
        (void)UiCmd_Post(&c);
    }
    else if (MomentaryBit(fn) >= 0)
    {
        s_momentary |= (uint8_t)(1U << MomentaryBit(fn));
    }
    else if (ToggleBit(fn) >= 0)
    {
        s_latched ^= (uint8_t)(1U << ToggleBit(fn));
        BuzzerManager_Play(BUZZER_EVENT_SELECT, 0U);
    }
    else if (fn == BTN_FUNC_FLIGHT_MODE_NEXT)
    {
        s_flight_mode = (uint8_t)((s_flight_mode + 1U) % 3U);
        BuzzerManager_Play(BUZZER_EVENT_SELECT, 0U);
    }
    else
    {
        /* NONE */
    }
}

static void DoRelease(uint8_t fn)
{
    if (MomentaryBit(fn) >= 0)
    {
        s_momentary &= (uint8_t)~(1U << MomentaryBit(fn));
    }
}

static void SetDown(uint8_t id, bool down)
{
    if (down) { s_down |= (uint16_t)(1U << id); }
    else      { s_down &= (uint16_t)~(1U << id); }
}

/* Resolve a mode-key release against the hold threshold before clearing its armed state.
 * Matrix release can be delivered before the 1 ms Keys tick at exactly OM_HOLD_MS. */
static bool ModeLongPressOnRelease(uint8_t id, uint32_t now_ms)
{
    if (!s_mode_armed || (s_mode_id != id)) { return false; }

    uint32_t held_ms = (uint32_t)(now_ms - s_mode_press_ms);
    s_mode_armed = false;
    if (held_ms < OM_HOLD_MS) { return false; }

    if (id == BT_MODE_KEY_ID)
    {
        s_mode_deferred = false;
        DoRelease(s_func[BT_MODE_KEY_ID]);
    }
    BtTask_PostLongPress();
    return true;
}

/* ------------------------------------------------------------------ */
/* Bluetooth gamepad mode (BtTask_PadActive(): BT or "back to RC?")    */
/* Entered ONLY from the two event handlers below, after the mode      */
/* check; the RC code path is untouched. In this mode the keys carry    */
/* gamepad meaning (bt_input_map.c reads s_down through                 */
/* ButtonActions_GetKeyMask()), so no UI / trim / switch action may     */
/* fire from them. What remains here:                                   */
/*   - debounced state tracking (s_down) for every key                  */
/*   - the mode key (hold 2 s -> existing confirmation flow)            */
/*   - OK / BACK from two NON-gamepad keys while the "SWITCH TO RC?"    */
/*     screen is up (so a trigger can never confirm it)                 */
/*   - PC14: Home <-> Main Menu toggle (steady Bluetooth mode only)     */
/* ------------------------------------------------------------------ */

/* One authoritative source: the UI page (UIManager_IsHomePage). Called at every pad event and every 1 ms tick,
 * so a screen change is seen within one Keys tick and BEFORE the next key event is classified. A change (and the
 * first sync after the pad became active) blocks every d-pad key that is down right now: it neither acts as a
 * menu key nor as a HID button until it has been released, and it never auto-repeats. */
static void PadContextSync(void)
{
    uint32_t menu = UIManager_IsHomePage() ? 0UL : PADCTX_MENU;
    uint32_t cur = s_pad_ctx;

    if (((cur & PADCTX_VALID) == 0U) || ((cur & PADCTX_MENU) != menu))
    {
        s_menu_held = 0U;
        s_pad_ctx = PADCTX_VALID | menu | (uint32_t)(s_down & BT_DPAD_KEY_MASK);   /* one aligned store */
    }
}

static void PadReset(void)
{
    s_pad_ctx = 0U;
    s_menu_held = 0U;
}

static uint8_t PadMenuFunc(BtMenuAction a)
{
    switch (a)
    {
        case BT_MENU_UP:    return BTN_FUNC_UI_UP;
        case BT_MENU_DOWN:  return BTN_FUNC_UI_DOWN;
        case BT_MENU_LEFT:  return BTN_FUNC_UI_DEC;
        case BT_MENU_RIGHT: return BTN_FUNC_UI_INC;
        case BT_MENU_OK:    return BTN_FUNC_UI_OK;
        default:            return BTN_FUNC_NONE;
    }
}

/* Main Menu context, steady Bluetooth mode: the d-pad drives the existing OLED menu through the existing
 * UI commands (DoPress -> PostUi). Not repeatable functions (OK) fire once per physical press. */
static void PadMenuPress(uint8_t id, uint32_t now_ms)
{
    BtMenuAction a = BtMap_DpadMenuAction(id);
    uint32_t c = s_pad_ctx;

    if ((a == BT_MENU_NONE) || ((c & PADCTX_MENU) == 0U) || ((c & (1UL << id)) != 0U)) { return; }
    s_menu_held |= (uint16_t)(1U << id);
    s_next_repeat[id] = now_ms + BTN_REPEAT_START_MS;
    DoPress(PadMenuFunc(a));
}

static void PadTick(uint32_t now_ms)
{
    PadContextSync();
    if ((s_menu_held != 0U) && BtTask_PadNavActive())
    {
        for (uint8_t id = 0U; id < MATRIX_NKEYS; id++)
        {
            if (((s_menu_held & (1U << id)) != 0U) && ((s_down & (1U << id)) != 0U) &&
                ((int32_t)(now_ms - s_next_repeat[id]) >= 0))
            {
                uint8_t fn = PadMenuFunc(BtMap_DpadMenuAction(id));
                if (IsRepeatable(fn))                  /* UP / DOWN / DEC / INC repeat; OK never does */
                {
                    s_next_repeat[id] = now_ms + BTN_REPEAT_PERIOD_MS;
                    DoPress(fn);
                }
            }
        }
    }
    else
    {
        s_menu_held = 0U;
    }
}

uint16_t ButtonActions_GetPadKeyMask(void)
{
    uint32_t c = s_pad_ctx;
    uint16_t m = s_down;

    if (((c & PADCTX_VALID) == 0U) || ((c & PADCTX_MENU) != 0U)) { m &= (uint16_t)~BT_DPAD_KEY_MASK; }
    else                                                           { m &= (uint16_t)~(c & 0xFFFFU); }
    return m;
}

static bool PadIsModeKey(uint8_t id)
{
    return (id == BT_MODE_KEY_ID) ||
           ((s_func[id] == BTN_FUNC_MODE_SWITCH) && !BtMap_IsPadInput(id));
}

static void PadOnMatrixEvent(const Matrix_Event *ev, uint32_t now_ms)
{
    uint8_t id = ev->key;

    PadContextSync();                   /* classify this event against the CURRENT screen */
    if (ev->type == (uint8_t)KEY_EVT_PRESS)
    {
        SetDown(id, true);
        if (PadIsModeKey(id))
        {
            s_mode_armed = true; s_mode_id = id; s_mode_press_ms = now_ms;
        }
        else if (BtTask_PadConfirmPending())
        {
            /* Decision screen takes priority over HID: D-pad center = OK, D-pad left = BACK. */
            if (id == BT_CONFIRM_OK_KEY)        { PostUi(UI_CMD_OK); }
            else if (id == BT_CONFIRM_BACK_KEY) { PostUi(UI_CMD_BACK); }
            else { /* gamepad key: no UI effect */ }
        }
        else if (BtTask_PadNavActive())
        {
            PadMenuPress(id, now_ms);   /* Main Menu: d-pad -> menu command; Home: no-op (HID via the mask) */
        }
        else { /* gamepad key: state only */ }
    }
    else
    {
        SetDown(id, false);
        s_pad_ctx &= ~(1UL << id);      /* released: a blocked d-pad key is armed again */
        s_menu_held &= (uint16_t)~(1U << id);
        (void)ModeLongPressOnRelease(id, now_ms);
        DoRelease(s_func[id]);          /* clears a momentary bit that was set before entering this mode */
    }
}

static void PadOnButtonEvent(const Button_Event *ev, uint8_t id)
{
    switch (ev->type)
    {
        case BTN_EVT_PRESS:
            SetDown(id, true);
            s_hw_long_done[id] = true;  /* no short-press action on the release, even after returning to RC */
            if ((id == BTN_ID_PC14) && BtTask_PadNavActive())
            {
                PostUi(UI_CMD_BT_NAV);
            }
            break;

        case BTN_EVT_LONG:
            s_hw_long_done[id] = true;  /* the hard-wired PB4 MENU / PB5 HOME long presses are RC-mode only */
            break;

        case BTN_EVT_RELEASE:
        default:
            SetDown(id, false);
            DoRelease(s_func[id]);
#if BT_NAV_BOTH_EDGES
            if ((id == BTN_ID_PC14) && BtTask_PadNavActive())
            {
                PostUi(UI_CMD_BT_NAV);  /* maintained switch: both debounced edges toggle, once each */
            }
#endif
            break;
    }
}

void ButtonActions_OnMatrixEvent(const Matrix_Event *ev, uint32_t now_ms)
{
    uint8_t id = ev->key;
    uint8_t fn;

    if (id >= MATRIX_NKEYS) { return; }
    if (BtTask_PadActive()) { PadOnMatrixEvent(ev, now_ms); return; }   /* Bluetooth gamepad mode */
    fn = s_func[id];

    if (ev->type == (uint8_t)KEY_EVT_PRESS)
    {
        SetDown(id, true);
        s_next_repeat[id] = now_ms + BTN_REPEAT_START_MS;
        PinDebug_OnFunc(id, fn, ButtonActions_FunctionName(fn));
        if (fn == BTN_FUNC_MODE_SWITCH)          /* arm the 2 s hold detector */
        {
            s_mode_armed = true; s_mode_id = id; s_mode_press_ms = now_ms;
        }
        else if (id == BT_MODE_KEY_ID)           /* K11: shared RC <-> Bluetooth mode key (any assignment) */
        {
            s_mode_armed = true; s_mode_id = id; s_mode_press_ms = now_ms;
            if (MomentaryBit(fn) < 0)            /* level (momentary SW) functions keep acting on press */
            {
                s_mode_deferred = true;          /* everything else waits: short press -> on release */
                return;
            }
        }
        else { /* ordinary key */ }
        DoPress(fn);
    }
    else
    {
        SetDown(id, false);
        (void)ModeLongPressOnRelease(id, now_ms);
        if ((id == BT_MODE_KEY_ID) && s_mode_deferred)
        {
            s_mode_deferred = false;             /* released before 2 s: the original short-press function */
            DoPress(fn);
        }
        DoRelease(fn);
    }
}

void ButtonActions_OnButtonEvent(const Button_Event *ev, uint32_t now_ms)
{
    uint8_t id = (uint8_t)(BTN_ID_PB4 + ev->button);
    uint8_t fn;

    (void)now_ms;
    if (id >= BTN_ID_COUNT) { return; }
    fn = s_func[id];
    PinDebug_OnButton(ev->button, ev->type);
    if (BtTask_PadActive()) { PadOnButtonEvent(ev, id); return; }       /* Bluetooth gamepad mode */

    switch (ev->type)
    {
        case BTN_EVT_PRESS:
            SetDown(id, true);
            s_hw_long_done[id] = false;
            if (MomentaryBit(fn) >= 0)
            {
                PinDebug_OnFunc(id, fn, ButtonActions_FunctionName(fn));
                DoPress(fn);
            }
#if BT_NAV_IN_RC
            if (id == BTN_ID_PC14) { PostUi(UI_CMD_BT_NAV); }       /* Home <-> Main Menu, same as Bluetooth mode */
#endif
            break;

        case BTN_EVT_LONG:
            s_hw_long_done[id] = true;
            if (id == BTN_ID_PB4)
            {
                PinDebug_OnFunc(id, BTN_FUNC_UI_MENU, "MENU (long)");
                PostUi(UI_CMD_MENU);
            }
            else if (id == BTN_ID_PB5)
            {
                PinDebug_OnFunc(id, BTN_FUNC_UI_HOME, "HOME (long)");
                PostUi(UI_CMD_HOME);
            }
            else { /* no long-press action */ }
            break;

        case BTN_EVT_RELEASE:
        default:
            SetDown(id, false);
            DoRelease(fn);
#if BT_NAV_IN_RC && BT_NAV_BOTH_EDGES
            if (id == BTN_ID_PC14) { PostUi(UI_CMD_BT_NAV); }       /* maintained switch: every edge toggles */
#endif
            if (!s_hw_long_done[id] && (MomentaryBit(fn) < 0))
            {
                PinDebug_OnFunc(id, fn, ButtonActions_FunctionName(fn));
                DoPress(fn);            /* short press acts on release */
            }
            break;
    }
}

void ButtonActions_Tick(uint32_t now_ms)
{
    if (BtTask_PadActive()) { PadTick(now_ms); }          /* Bluetooth: screen sync + menu auto-repeat */
    else if (s_pad_ctx != 0U) { PadReset(); }

    if (s_mode_armed && ((uint32_t)(now_ms - s_mode_press_ms) >= OM_HOLD_MS))
    {
        s_mode_armed = false;                    /* one event per hold */
        if (s_mode_id == BT_MODE_KEY_ID)         /* accepted as a mode request: no short-press function */
        {
            s_mode_deferred = false;
            DoRelease(s_func[BT_MODE_KEY_ID]);   /* a momentary SW set on press is cleared again */
        }
        BtTask_PostLongPress();                  /* non-blocking notification */
    }
    for (uint8_t id = 0U; id < MATRIX_NKEYS; id++)
    {
        if (((s_down & (1U << id)) != 0U) && IsRepeatable(s_func[id]) &&
            (id != BT_MODE_KEY_ID) &&                 /* shared mode key: acts once on release, never repeats */
            ((int32_t)(now_ms - s_next_repeat[id]) >= 0))
        {
            s_next_repeat[id] = now_ms + BTN_REPEAT_PERIOD_MS;
            if (!BtTask_PadActive()) { DoPress(s_func[id]); }   /* no UI auto-repeat while the keys are a gamepad */
        }
    }
}

uint8_t ButtonActions_GetSwitchBits(void)
{
    uint8_t b = (uint8_t)(s_momentary | s_latched);      /* SW1..SW8 */

    if (s_fm_used)
    {
        /* flight mode replaces SW5/SW6 (bits 4,5); SW7/SW8 stay independent */
        b = (uint8_t)((b & 0xCFU) | ((s_flight_mode & 3U) << 4));
    }
    return b;
}

uint16_t ButtonActions_GetKeyMask(void)   { return s_down; }
uint8_t  ButtonActions_GetFlightMode(void){ return s_flight_mode; }
bool     ButtonActions_FlightModeActive(void) { return s_fm_used; }

void ButtonActions_ClearLatches(void)
{
    s_latched = 0U;
    s_momentary = 0U;
}
