/*
 * ui_manager.c
 *
 *  Created on: Oct 12, 2026
 *      Author: Balapriyan
 *
 * Menu UI. Pages are table driven (PageDef): a row generator, an
 * adjust() for values and an action() for commands. Editing follows
 * one scheme everywhere:
 *   encoder / LEFT / RIGHT / OK on an editable row -> edit mode
 *   encoder (or UP/DOWN, LEFT/RIGHT) changes the value (applied live)
 *   OK confirms (marks the configuration for saving)
 *   BACK cancels (restores the snapshot taken when editing started)
 * No printf: tiny integer formatters, no heap, no floating point.
 */
#include "ui_manager.h"
#include "bluetooth_task.h"   /* mode-switch overlay / Bluetooth home */
#include "ui_config.h"
#include "board_config.h"
#include "sh1106.h"
#include "settings_store.h"
#include "settings_apply.h"
#include "button_actions.h"
#include "buzzer_manager.h"
#include "radio_manager.h"
#include "nrf24.h"
#include "diag.h"
#include <string.h>

/* ------------------------------------------------------------------ */
/* formatting helpers                                                  */
/* ------------------------------------------------------------------ */

static char *Fs(char *d, const char *s)
{
    while (*s != '\0') { *d++ = *s++; }
    return d;
}

static char *Fu(char *d, uint32_t v)
{
    char t[11];
    uint8_t n = 0U;

    do { t[n++] = (char)('0' + (v % 10U)); v /= 10U; } while (v != 0U);
    while (n != 0U) { *d++ = t[--n]; }
    return d;
}

static char *Fi(char *d, int32_t v)
{
    if (v < 0) { *d++ = '-'; return Fu(d, (uint32_t)(-v)); }
    return Fu(d, (uint32_t)v);
}

/* signed with explicit '+' */
static char *Fsi(char *d, int32_t v)
{
    if (v > 0) { *d++ = '+'; }
    return Fi(d, v);
}

/* milli-units with 2 decimals: 3950 -> "3.95" */
static char *Fmv(char *d, uint32_t mv)
{
    uint32_t c = (mv + 5U) / 10U;
    d = Fu(d, c / 100U);
    *d++ = '.';
    *d++ = (char)('0' + ((c / 10U) % 10U));
    *d++ = (char)('0' + (c % 10U));
    return d;
}

static void End(char *d) { *d = '\0'; }

/* ------------------------------------------------------------------ */
/* rows / pages                                                        */
/* ------------------------------------------------------------------ */

typedef enum { ROW_INFO = 0, ROW_EDIT, ROW_ACTION } RowKind;

typedef struct
{
    char    label[16];
    char    value[16];
    uint8_t kind;
    uint8_t confirm;        /* action needs a second OK */
} Row;

/* Fs() does not terminate and many row builders never call End(), so a
 * Row must start zeroed or characters of the previous row show through
 * ("UI SOUNDFF", "ONVER"). All row labels/values are <= 15 chars. */
static void RowInit(Row *r)
{
    (void)memset(r, 0, sizeof(*r));
    r->kind = (uint8_t)ROW_INFO;
}

typedef struct
{
    const char *title;
    uint8_t (*count)(void);
    void    (*row)(uint8_t i, Row *r);
    void    (*adjust)(uint8_t i, int8_t delta);
    void    (*action)(uint8_t i);
    bool    (*back)(void);              /* true = consumed */
    void    (*enter)(void);
    void    (*extra)(void);             /* custom drawing */
    uint8_t hdr_rows;                   /* 8-px lines reserved above rows */
} PageDef;

/* ------------------------------------------------------------------ */
/* state                                                               */
/* ------------------------------------------------------------------ */

static UI_Context s_ctx;
static UI_Page    s_page = UI_PAGE_HOME;
static uint8_t    s_cursor, s_top;
static bool       s_edit;
static System_Config s_snap_sys;
static Model_Config  s_snap_model;
static uint32_t   s_last_render_ms;
static bool       s_dirty = true;
static uint32_t   s_last_input_ms;
static bool       s_screen_on = true;
static uint32_t   s_last_enc_ms;
static uint32_t   s_confirm_until_ms;
static uint8_t    s_confirm_row = 0xFFU;
static uint32_t   s_popup_until_ms;
static uint8_t    s_popup_ch;
static uint32_t   s_now_ms;
static int8_t     s_chan_sel = -1;          /* channel sub-page */
static bool       s_name_mode;
static uint8_t    s_name_pos;
static bool       s_learning;
static Input_Calibration s_learn_cal;
static uint32_t   s_msg_until_ms;
static const char *s_msg;

static const char *const s_ch_name[CONTROL_CHANNEL_COUNT] =
{ "ROLL", "PITCH", "THR", "YAW", "AUX1", "AUX2" };
static const char *const s_src_name[INPUT_SRC_COUNT] =
{ "NONE", "J1 X", "J1 Y", "J2 X", "J2 Y", "POT", "AUX2" };
static const char *const s_rate_name[3] = { "250K", "1M", "2M" };
static const char *const s_pwr_name[4] = { "MIN", "LOW", "HIGH", "MAX" };
static const uint32_t s_timeout_ms[UI_TIMEOUT_COUNT] = { 0U, 30000U, 60000U, 300000U };
static const char *const s_timeout_name[UI_TIMEOUT_COUNT] = { "NEVER", "30 S", "60 S", "5 MIN" };
static const char *const s_refresh_name[UI_REFRESH_COUNT] = { "20 FPS", "10 FPS", "5 FPS" };
static const uint16_t    s_refresh_ms[UI_REFRESH_COUNT]   = { UI_RENDER_PERIOD_MS, 100U, 200U };

static const PageDef *PageDefFor(UI_Page p);

static int32_t Clamp32(int32_t v, int32_t lo, int32_t hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static uint8_t Act(void) { return Settings_ActiveModel(); }

static void Beep(Buzzer_Event e) { BuzzerManager_Play(e, 0U); }

static void ShowMsg(const char *m)
{
    s_msg = m;
    s_msg_until_ms = s_now_ms + 1500U;
    s_dirty = true;
}

/* mark current live state of the active model for saving */
static void SaveModelLive(void)
{
    Settings_CaptureModel(Act());
    Settings_MarkModelDirty(Act(), s_now_ms);
}

static void MarkAll(void)
{
    Settings_CaptureModel(Act());
    Settings_CaptureSystemCalibration();
    Settings_MarkModelDirty(Act(), s_now_ms);
    Settings_MarkSystemDirty(s_now_ms);
}

/* ------------------------------------------------------------------ */
/* HOME + channel monitor (custom drawn)                               */
/* ------------------------------------------------------------------ */

/* 16x8 horizontal battery outline (bit0 = top row) */
static const uint8_t s_icon_batt[16] =
{ 0x7E,0x42,0x42,0x42,0x42,0x42,0x42,0x42,0x42,0x42,0x42,0x42,0x7E,0x18,0x18,0x00 };
static const uint8_t s_icon_ant[9] = { 0x03,0x05,0x09,0x7F,0x09,0x05,0x03,0x00,0x00 };

static void DrawBar(int16_t x, int16_t y, int16_t w, int16_t h, int32_t v,
                    int32_t lo, int32_t hi)
{
    int32_t span = hi - lo;
    int32_t p = ((Clamp32(v, lo, hi) - lo) * (w - 2)) / (span != 0 ? span : 1);

    SH1106_DrawRect(x, y, w, h);
    SH1106_FillRect((int16_t)(x + 1), (int16_t)(y + 1), (int16_t)p, (int16_t)(h - 2), true);
    if (lo < 0)                               /* centre tick */
    {
        SH1106_VLine((int16_t)(x + (w / 2)), (int16_t)(y - 1), (int16_t)(h + 2), true);
    }
}

static const char *TopWarning(void)
{
    uint32_t w = s_ctx.status.warnings;

    if ((w & APP_WARN_INPUT_INVALID) != 0U) { return "INPUT FAULT"; }
    if ((w & APP_WARN_RADIO_FAULT) != 0U)   { return "RADIO FAULT"; }
    if ((w & APP_WARN_LOW_BATTERY) != 0U)   { return "LOW BATTERY"; }
    if ((w & APP_WARN_LINK_LOST) != 0U)     { return s_ctx.status.link_ever_up ? "LINK LOST" : "NO LINK"; }
    if ((w & APP_WARN_STORAGE) != 0U)       { return "STORAGE"; }
    if ((w & APP_WARN_DISPLAY_FAULT) != 0U) { return "DISPLAY"; }
    return 0;
}

static void DrawSwitches(int16_t x, int16_t y)
{
    for (uint8_t i = 0U; i < INPUT_SWITCH_COUNT; i++)          /* SW1..SW8 */
    {
        bool on = (s_ctx.control.switches & (1U << i)) != 0U;
        SH1106_DrawRect((int16_t)(x + (i * 7)), y, 6, 8);
        if (on) { SH1106_FillRect((int16_t)(x + (i * 7) + 2), (int16_t)(y + 2), 2, 4, true); }
    }
}

static void DrawHome(void)
{
    char b[24];
    char *p;
    const Model_Config *m = Settings_Model(Act());
    const AppStatus *st = &s_ctx.status;
    const char *warn;
    int16_t vals[4];
    static const char lab[4] = { 'R', 'P', 'T', 'Y' };

    /* header: model name | antenna + link % | battery icon */
    SH1106_DrawString(0, 0, m->name, 1U, false);
    SH1106_DrawIcon8(64, 0, 9, s_icon_ant, false);
    p = Fu(b, st->link_up ? st->link_quality_pct : 0U); End(p);
    SH1106_DrawString(75, 0, b, 1U, false);
    if (st->battery_enabled && st->battery_valid)
    {
        int16_t w = (int16_t)((st->battery_pct * 10U) / 100U);
        SH1106_DrawIcon8(106, 0, 16, s_icon_batt, false);
        SH1106_FillRect(108, 2, w, 4, true);
    }

    /* status line */
    if ((int32_t)(s_popup_until_ms - s_now_ms) > 0)
    {
        p = Fs(b, "TRIM "); p = Fs(p, s_ch_name[s_popup_ch]); *p++ = ' ';
        {
            Control_ChannelConfig cc;
            (void)ControlManager_GetChannelConfig((Control_Channel)s_popup_ch, &cc);
            p = Fsi(p, cc.trim);
        }
        End(p);
        SH1106_DrawString(0, 11, b, 1U, true);
    }
    else
    {
        SH1106_DrawString(0, 11, st->link_up ? "LINK" : "NOLINK", 1U, false);
        if (st->battery_enabled && st->battery_valid)
        {
            p = Fmv(b, st->battery_mV); *p++ = 'V'; End(p);
            SH1106_DrawString(44, 11, b, 1U, false);
        }

        p = b;
        if (st->arm_enabled) { p = Fs(p, st->armed ? "ARMED " : "SAFE "); }
        if (s_ctx.flight_mode_active) { p = Fs(p, "FM"); p = Fu(p, (uint32_t)s_ctx.flight_mode + 1U); }
        End(p);
        SH1106_DrawString((int16_t)(128 - (6 * (int16_t)strlen(b))), 11, b, 1U, false);
    }

    vals[0] = s_ctx.control.roll;  vals[1] = s_ctx.control.pitch;
    vals[2] = s_ctx.control.throttle; vals[3] = s_ctx.control.yaw;

    for (uint8_t i = 0U; i < 4U; i++)
    {
        int16_t y = (int16_t)(21 + (i * 8));
        char c[2] = { lab[i], '\0' };
        int32_t pct = vals[i] / 10;

        SH1106_DrawString(0, y, c, 1U, false);
        DrawBar(8, y, 92, 7, vals[i], -1000, 1000);
        p = Fi(b, pct); End(p);
        SH1106_DrawString((int16_t)(128 - (6 * (int16_t)strlen(b))), y, b, 1U, false);
    }

    /* bottom line: warning (blinking) or switch states */
    warn = TopWarning();
    if ((warn != 0) && (((s_now_ms / UI_BLINK_MS) & 1U) == 0U))
    {
        SH1106_FillRect(0, 54, 128, 10, true);
        SH1106_DrawString(2, 55, warn, 1U, true);
    }
    else if (warn != 0)
    {
        SH1106_DrawString(2, 55, warn, 1U, false);
    }
    else
    {
        SH1106_DrawString(0, 55, "SW", 1U, false);
        DrawSwitches(14, 54);
        p = Fs(b, "A"); p = Fi(p, s_ctx.control.aux1 / 10); *p++ = ' '; p = Fi(p, s_ctx.control.aux2 / 10); End(p);
        SH1106_DrawString((int16_t)(128 - (6 * (int16_t)strlen(b))), 55, b, 1U, false);
    }
}

static uint8_t s_mon_view;

static void DrawMonitor(void)
{
    char b[24];
    char *p;
    int16_t v[CONTROL_CHANNEL_COUNT];

    SH1106_FillRect(0, 0, 128, UI_TITLE_H, true);
    SH1106_DrawString(2, 1, s_mon_view == 0U ? "CHANNEL MONITOR" : "RAW INPUTS", 1U, true);

    if (s_mon_view == 0U)
    {
        v[0] = s_ctx.control.roll; v[1] = s_ctx.control.pitch;
        v[2] = s_ctx.control.throttle; v[3] = s_ctx.control.yaw;
        v[4] = s_ctx.control.aux1;
        v[5] = s_ctx.control.aux2;

        for (uint8_t i = 0U; i < CONTROL_CHANNEL_COUNT; i++)
        {
            int16_t y = (int16_t)(9 + (i * 8));     /* 6 rows end at y=55, switch boxes start at y=56 */
            Control_ChannelConfig cc;
            (void)ControlManager_GetChannelConfig((Control_Channel)i, &cc);

            SH1106_DrawString(0, y, s_ch_name[i], 1U, false);
            DrawBar(32, y, 66, 6, v[i], cc.minimum, cc.maximum);
            p = Fi(b, v[i]); End(p);
            SH1106_DrawString((int16_t)(128 - (6 * (int16_t)strlen(b))), y, b, 1U, false);
        }
        SH1106_DrawString(0, 57, "SW", 1U, false);
        DrawSwitches(14, 56);
    }
    else
    {
        const Input_State *in = &s_ctx.input;
        static const char *const nm[7] = { "J1X", "J1Y", "J2X", "J2Y", "POT", "AX2", "BAT" };
        uint16_t raw[7];

        raw[0] = in->joy1_x_raw; raw[1] = in->joy1_y_raw;
        raw[2] = in->joy2_x_raw; raw[3] = in->joy2_y_raw;
        raw[4] = in->pot_raw;    raw[5] = in->aux2_raw;  raw[6] = in->batt_raw;

        for (uint8_t i = 0U; i < 7U; i++)
        {
            int16_t y = (int16_t)(11 + (i * 7));
            SH1106_DrawString(0, y, nm[i], 1U, false);
            p = Fu(b, raw[i]); End(p);
            SH1106_DrawString(26, y, b, 1U, false);
            DrawBar(60, y, 68, 6, raw[i], 0, 4095);
        }
    }
}

/* ------------------------------------------------------------------ */
/* MENU                                                                */
/* ------------------------------------------------------------------ */

static const struct { const char *name; UI_Page page; } s_menu[] =
{
    { "MODEL SELECT",   UI_PAGE_MODEL_MANAGEMENT },
    { "CHANNEL MONITOR",UI_PAGE_CHANNEL_MONITOR },
    { "CHANNEL SETUP",  UI_PAGE_MODEL_SETUP },
    { "CALIBRATION",    UI_PAGE_INPUT_CALIBRATION },
    { "SWITCHES / KEYS",UI_PAGE_SWITCH_STATUS },
    { "TRIMS / ALERTS", UI_PAGE_TRIM_ALERTS },
    { "RADIO",          UI_PAGE_RADIO_RECEIVER },
    { "FAILSAFE",       UI_PAGE_FAILSAFE_SAFETY },
    { "DISPLAY / SOUND",UI_PAGE_DISPLAY_SOUND },
    { "SYSTEM",         UI_PAGE_SYSTEM_SETTINGS },
    { "DIAGNOSTICS",    UI_PAGE_DIAGNOSTICS }
};
#define MENU_COUNT ((uint8_t)(sizeof(s_menu) / sizeof(s_menu[0])))

static uint8_t Menu_Count(void) { return MENU_COUNT; }
static void Menu_Row(uint8_t i, Row *r)
{
    (void)Fs(r->label, s_menu[i].name);
    r->value[0] = '\0';
    r->kind = ROW_ACTION;
}

static void GoPage(UI_Page p);
static void Menu_Action(uint8_t i) { GoPage(s_menu[i].page); }

/* ------------------------------------------------------------------ */
/* MODEL SELECT                                                        */
/* ------------------------------------------------------------------ */

static const char s_name_chars[] = " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-";
#define NAME_CHARS_N ((int32_t)(sizeof(s_name_chars) - 1U))

static uint8_t Model_Count(void) { return (uint8_t)(MODEL_COUNT + 2U); }

static void Model_Row(uint8_t i, Row *r)
{
    r->kind = ROW_ACTION;
    r->value[0] = '\0';

    if (i < MODEL_COUNT)
    {
        char *p = Fu(r->label, (uint32_t)i + 1U);
        *p++ = ' ';
        p = Fs(p, Settings_Model(i)->name);
        End(p);
        if (i == Act()) { (void)Fs(r->value, "ACTIVE"); }
    }
    else if (i == MODEL_COUNT)
    {
        (void)Fs(r->label, "RENAME ACTIVE");
    }
    else
    {
        (void)Fs(r->label, "RESET ACTIVE");
        r->confirm = 1U;
    }
}

static void Model_Action(uint8_t i)
{
    if (i < MODEL_COUNT)
    {
        if (s_ctx.status.armed) { Beep(BUZZER_EVENT_ERROR); ShowMsg("DISARM FIRST"); return; }
        if (i == Act()) { return; }

        SaveModelLive();                         /* keep trims of the old one */
        Settings_ApplyModel(i);
        Settings_MarkSystemDirty(s_now_ms);
        Beep(BUZZER_EVENT_SUCCESS);
        ShowMsg("MODEL LOADED");
    }
    else if (i == MODEL_COUNT)
    {
        s_name_mode = true;
        s_name_pos = 0U;
    }
    else
    {
        if (s_ctx.status.armed) { Beep(BUZZER_EVENT_ERROR); ShowMsg("DISARM FIRST"); return; }
        Settings_ResetModel(Act());
        Settings_ApplyModel(Act());
        Settings_MarkModelDirty(Act(), s_now_ms);
        Beep(BUZZER_EVENT_SUCCESS);
        ShowMsg("MODEL RESET");
    }
}

static void NameAdjust(int8_t d)
{
    Model_Config *m = Settings_ModelMut(Act());
    char *c = &m->name[s_name_pos];
    int32_t idx = 0;

    if (*c == '\0') { *c = ' '; }
    for (int32_t k = 0; k < NAME_CHARS_N; k++) { if (s_name_chars[k] == *c) { idx = k; } }
    idx += d;
    while (idx < 0) { idx += NAME_CHARS_N; }
    idx %= NAME_CHARS_N;
    *c = s_name_chars[idx];
}

static void NameFinish(void)
{
    Model_Config *m = Settings_ModelMut(Act());
    int32_t n = MODEL_NAME_LEN;

    m->name[MODEL_NAME_LEN] = '\0';
    for (uint8_t i = 0U; i < MODEL_NAME_LEN; i++) { if (m->name[i] == '\0') { m->name[i] = ' '; } }
    while ((n > 0) && (m->name[n - 1] == ' ')) { m->name[--n] = '\0'; }
    if (n == 0) { (void)Fs(m->name, "MODEL"); }

    s_name_mode = false;
    Settings_MarkModelDirty(Act(), s_now_ms);
}

static void DrawNameEditor(void)
{
    const Model_Config *m = Settings_Model(Act());
    char buf[MODEL_NAME_LEN + 1U];

    SH1106_FillRect(0, 0, 128, UI_TITLE_H, true);
    SH1106_DrawString(2, 1, "RENAME MODEL", 1U, true);

    for (uint8_t i = 0U; i < MODEL_NAME_LEN; i++)
    {
        buf[i] = (m->name[i] == '\0') ? ' ' : m->name[i];
    }
    buf[MODEL_NAME_LEN] = '\0';

    SH1106_DrawString(34, 24, buf, 1U, false);
    SH1106_HLine((int16_t)(34 + (s_name_pos * 6)), 33, 5, true);
    SH1106_DrawString(0, 44, "ENC=CHAR  OK=NEXT", 1U, false);
    SH1106_DrawString(0, 54, "BACK=DONE", 1U, false);
}

/* ------------------------------------------------------------------ */
/* CHANNEL SETUP                                                       */
/* ------------------------------------------------------------------ */

static uint8_t Chan_Count(void) { return (s_chan_sel < 0) ? (uint8_t)(1U + CONTROL_CHANNEL_COUNT) : 5U; }

static void Chan_Row(uint8_t i, Row *r)
{
    r->value[0] = '\0';
    r->kind = ROW_EDIT;

    if (s_chan_sel < 0)
    {
        if (i == 0U)
        {
            (void)Fs(r->label, "STICK MODE");
            char *p = Fs(r->value, "MODE "); p = Fu(p, ControlManager_GetMode()); End(p);
        }
        else
        {
            Control_ChannelConfig cc;
            char *p;
            (void)ControlManager_GetChannelConfig((Control_Channel)(i - 1U), &cc);
            p = Fs(r->label, "CH"); p = Fu(p, i); *p++ = ' '; p = Fs(p, s_ch_name[i - 1U]); End(p);
            p = Fs(r->value, s_src_name[cc.source]);
            if (cc.reversed != 0U) { p = Fs(p, " R"); }
            End(p);
            r->kind = ROW_ACTION;
        }
    }
    else
    {
        Control_ChannelConfig cc;
        char *p;
        (void)ControlManager_GetChannelConfig((Control_Channel)s_chan_sel, &cc);

        switch (i)
        {
            case 0: (void)Fs(r->label, "SOURCE");  (void)Fs(r->value, s_src_name[cc.source]); break;
            case 1: (void)Fs(r->label, "REVERSE"); (void)Fs(r->value, cc.reversed ? "ON" : "OFF"); break;
            case 2: (void)Fs(r->label, "TRIM");    p = Fsi(r->value, cc.trim); End(p); break;
            case 3: (void)Fs(r->label, "MIN");     p = Fi(r->value, cc.minimum); End(p); break;
            default:(void)Fs(r->label, "MAX");     p = Fi(r->value, cc.maximum); End(p); break;
        }
    }
}

static void Chan_Adjust(uint8_t i, int8_t d)
{
    if (s_chan_sel < 0)
    {
        if (i == 0U)
        {
            int32_t m = Clamp32((int32_t)ControlManager_GetMode() + d, 1, 4);
            (void)ControlManager_SetMode((uint8_t)m);
        }
        return;
    }

    {
        Control_ChannelConfig cc;
        (void)ControlManager_GetChannelConfig((Control_Channel)s_chan_sel, &cc);

        switch (i)
        {
            case 0:
            {
                int32_t s = (int32_t)cc.source + d;
                while (s < 0) { s += (int32_t)INPUT_SRC_COUNT; }
                cc.source = (Control_InputSource)(s % (int32_t)INPUT_SRC_COUNT);
                break;
            }
            case 1: cc.reversed = (uint8_t)(cc.reversed ^ 1U); break;
            case 2: cc.trim = (int16_t)Clamp32((int32_t)cc.trim + ((int32_t)d * CONTROL_TRIM_STEP),
                                               -CONTROL_TRIM_LIMIT, CONTROL_TRIM_LIMIT); break;
            case 3: cc.minimum = (int16_t)Clamp32((int32_t)cc.minimum + ((int32_t)d * 10),
                                                  -1000, (int32_t)cc.maximum - 10); break;
            default:cc.maximum = (int16_t)Clamp32((int32_t)cc.maximum + ((int32_t)d * 10),
                                                  (int32_t)cc.minimum + 10, 1000); break;
        }
        (void)ControlManager_SetChannelConfig((Control_Channel)s_chan_sel, &cc);
    }
}

static void Chan_Action(uint8_t i)
{
    if ((s_chan_sel < 0) && (i >= 1U)) { s_chan_sel = (int8_t)(i - 1U); s_cursor = 0U; s_top = 0U; }
}

static bool Chan_Back(void)
{
    if (s_chan_sel >= 0) { s_chan_sel = -1; s_cursor = 0U; s_top = 0U; return true; }
    return false;
}

/* ------------------------------------------------------------------ */
/* CALIBRATION                                                         */
/* ------------------------------------------------------------------ */

static uint16_t RawAxis(uint8_t i)
{
    const Input_State *in = &s_ctx.input;
    switch (i)
    {
        case 0: return in->joy1_x_raw;
        case 1: return in->joy1_y_raw;
        case 2: return in->joy2_x_raw;
        case 3: return in->joy2_y_raw;
        case 4: return in->pot_raw;
        default:return in->aux2_raw;
    }
}

static uint8_t Cal_Count(void) { return 7U; }

static void Cal_Row(uint8_t i, Row *r)
{
    char *p;

    r->value[0] = '\0';
    r->kind = ROW_INFO;

    switch (i)
    {
        case 0: (void)Fs(r->label, "CENTER");   (void)Fs(r->value, "CAPTURE"); r->kind = ROW_ACTION; break;
        case 1: (void)Fs(r->label, "RANGE");
                (void)Fs(r->value, s_learning ? "OK=DONE" : "LEARN");
                r->kind = ROW_ACTION; break;
        case 2: (void)Fs(r->label, "DEADZONE");
                {
                    Input_Calibration c; InputProcessor_GetCalibration(&c);
                    p = Fu(r->value, c.deadzone); End(p);
                }
                r->kind = ROW_EDIT; break;
        case 3: (void)Fs(r->label, "RESET CAL"); r->kind = ROW_ACTION; r->confirm = 1U; break;
        case 4: (void)Fs(r->label, "J1 X Y");
                p = Fu(r->value, RawAxis(0)); *p++ = ' '; p = Fu(p, RawAxis(1)); End(p); break;
        case 5: (void)Fs(r->label, "J2 X Y");
                p = Fu(r->value, RawAxis(2)); *p++ = ' '; p = Fu(p, RawAxis(3)); End(p); break;
        default:(void)Fs(r->label, "POT AUX2");
                p = Fu(r->value, RawAxis(4)); *p++ = ' '; p = Fu(p, RawAxis(5)); End(p); break;
    }
}

static void Cal_Adjust(uint8_t i, int8_t d)
{
    if (i == 2U)
    {
        Input_Calibration c;
        System_Config *s = Settings_SystemMut();

        Settings_CaptureSystemCalibration();
        InputProcessor_GetCalibration(&c);
        c.deadzone = (uint16_t)Clamp32((int32_t)c.deadzone + ((int32_t)d * 5), 0, 300);
        s->deadzone = c.deadzone;
        (void)InputProcessor_SetCalibration(&c);
    }
}

static void Cal_Learn_Finish(void)
{
    Input_Calibration cur;
    bool ok = true;

    InputProcessor_GetCalibration(&cur);

    for (uint8_t a = 0U; a < INPUT_CAL_AXES; a++)
    {
        uint16_t mn = s_learn_cal.axis[a].min, mx = s_learn_cal.axis[a].max;
        uint16_t need = (a < 4U) ? 1500U : 800U;

        if ((uint16_t)(mx - mn) < need)
        {
            if (a < 4U) { ok = false; }          /* sticks must be moved */
            continue;                            /* pots: keep old range */
        }
        mn = (uint16_t)(mn + 16U);
        mx = (uint16_t)(mx - 16U);
        if ((a < 4U) && ((cur.axis[a].center <= mn) || (cur.axis[a].center >= mx))) { ok = false; continue; }
        cur.axis[a].min = mn;
        cur.axis[a].max = mx;
    }

    s_learning = false;

    if (ok && InputProcessor_SetCalibration(&cur))
    {
        MarkAll();
        Beep(BUZZER_EVENT_SUCCESS);
        ShowMsg("RANGE SAVED");
    }
    else
    {
        Beep(BUZZER_EVENT_ERROR);
        ShowMsg("MOVE ALL STICKS FULLY");
    }
}

static void Cal_Action(uint8_t i)
{
    Input_Calibration c;

    InputProcessor_GetCalibration(&c);

    if (i == 0U)
    {
        for (uint8_t a = 0U; a < 4U; a++) { c.axis[a].center = RawAxis(a); }
        if (InputProcessor_SetCalibration(&c)) { MarkAll(); Beep(BUZZER_EVENT_SUCCESS); ShowMsg("CENTER SAVED"); }
        else { Beep(BUZZER_EVENT_ERROR); ShowMsg("CENTER INVALID"); }
    }
    else if (i == 1U)
    {
        if (!s_learning)
        {
            for (uint8_t a = 0U; a < INPUT_CAL_AXES; a++)
            {
                s_learn_cal.axis[a].min = RawAxis(a);
                s_learn_cal.axis[a].max = RawAxis(a);
            }
            s_learning = true;
            ShowMsg("MOVE ALL TO LIMITS");
        }
        else { Cal_Learn_Finish(); }
    }
    else if (i == 3U)
    {
        InputProcessor_SetDefaultCalibration(&c);
        (void)InputProcessor_SetCalibration(&c);
        MarkAll();
        Beep(BUZZER_EVENT_SUCCESS);
        ShowMsg("CAL RESET");
    }
    else { /* info */ }
}

static bool Cal_Back(void)
{
    if (s_learning) { s_learning = false; return true; }
    return false;
}

static void LearnTrack(void)
{
    for (uint8_t a = 0U; a < INPUT_CAL_AXES; a++)
    {
        uint16_t v = RawAxis(a);
        if (v < s_learn_cal.axis[a].min) { s_learn_cal.axis[a].min = v; }
        if (v > s_learn_cal.axis[a].max) { s_learn_cal.axis[a].max = v; }
    }
}

/* ------------------------------------------------------------------ */
/* SWITCHES / KEYS                                                     */
/* ------------------------------------------------------------------ */

#define SW_BUTTONS ((uint8_t)(12U + BOARD_BUTTON_COUNT))

static uint8_t Sw_Count(void) { return (uint8_t)(1U + SW_BUTTONS); }

static void Sw_Row(uint8_t i, Row *r)
{
    r->kind = ROW_EDIT;
    r->value[0] = '\0';

    if (i == 0U)
    {
        uint8_t a = Settings_Model(Act())->arm_switch;
        char *p;
        (void)Fs(r->label, "ARM SWITCH");
        if (a == 0U) { (void)Fs(r->value, "OFF"); }
        else { p = Fs(r->value, "SW"); p = Fu(p, a); End(p); }
    }
    else
    {
        uint8_t id = (uint8_t)(i - 1U);
        uint8_t f[BTN_ID_COUNT];
        char *p;

        ButtonActions_GetAssignments(f);
        if (id < 12U) { p = Fs(r->label, "K"); p = Fu(p, (uint32_t)id + 1U); End(p); }
        else if (id == BTN_ID_PB4) { (void)Fs(r->label, "PB4"); }
        else if (id == BTN_ID_PB5) { (void)Fs(r->label, "PB5"); }
        else if (id == BTN_ID_PC14) { (void)Fs(r->label, "PC14 SW7"); }
        else { (void)Fs(r->label, "PC15 SW8"); }
        (void)Fs(r->value, ButtonActions_FunctionName(f[id]));
    }
}

static void Sw_Adjust(uint8_t i, int8_t d)
{
    if (i == 0U)
    {
        Model_Config *m = Settings_ModelMut(Act());
        int32_t a = Clamp32((int32_t)m->arm_switch + d, 0, (int32_t)INPUT_SWITCH_COUNT);
        m->arm_switch = (uint8_t)a;
        AppTasks_SetArmSwitch(m->arm_switch);
    }
    else
    {
        uint8_t id = (uint8_t)(i - 1U);
        uint8_t f[BTN_ID_COUNT];
        int32_t v;

        ButtonActions_GetAssignments(f);
        v = (int32_t)f[id] + d;
        while (v < 0) { v += (int32_t)BTN_FUNC_COUNT; }
        f[id] = (uint8_t)(v % (int32_t)BTN_FUNC_COUNT);
        (void)ButtonActions_SetAssignments(f);
    }
}

static void Sw_Extra(void)
{
    uint16_t k = s_ctx.key_mask;
    for (uint8_t i = 0U; i < SW_BUTTONS; i++)
    {
        int16_t x = (int16_t)(2 + (i * 7));              /* 16 keys must fit in 128 px */
        SH1106_DrawRect(x, 11, 6, 7);
        if ((k & (1U << i)) != 0U) { SH1106_FillRect((int16_t)(x + 2), 13, 2, 3, true); }
    }
}

/* ------------------------------------------------------------------ */
/* TRIMS / ALERTS                                                      */
/* ------------------------------------------------------------------ */

static uint8_t Trim_Count(void) { return 6U; }

static void Trim_Row(uint8_t i, Row *r)
{
    r->value[0] = '\0';
    r->kind = ROW_EDIT;

    if (i < 4U)
    {
        Control_ChannelConfig cc;
        char *p;
        (void)ControlManager_GetChannelConfig((Control_Channel)i, &cc);
        p = Fs(r->label, "TRIM "); p = Fs(p, s_ch_name[i]); End(p);
        p = Fsi(r->value, cc.trim); End(p);
    }
    else if (i == 4U)
    {
        (void)Fs(r->label, "RESET TRIMS"); r->kind = ROW_ACTION; r->confirm = 1U;
    }
    else
    {
        char *p = Fu(r->value, Settings_System()->battery_warn_mv); p = Fs(p, "mV"); End(p);
        (void)Fs(r->label, "BATT WARN");
    }
}

static void Trim_Adjust(uint8_t i, int8_t d)
{
    if (i < 4U)
    {
        (void)ControlManager_AdjustTrim((Control_Channel)i, (int16_t)((int32_t)d * CONTROL_TRIM_STEP));
    }
    else if (i == 5U)
    {
        System_Config *s = Settings_SystemMut();
        s->battery_warn_mv = (uint16_t)Clamp32((int32_t)s->battery_warn_mv + ((int32_t)d * 50), 2500, 20000);
        Settings_ApplySystem();
    }
    else { /* reset row */ }
}

static void Trim_Action(uint8_t i)
{
    if (i == 4U)
    {
        ControlManager_ResetTrims();
        SaveModelLive();
        Beep(BUZZER_EVENT_SUCCESS);
        ShowMsg("TRIMS RESET");
    }
}

/* ------------------------------------------------------------------ */
/* RADIO                                                               */
/* ------------------------------------------------------------------ */

static uint8_t Radio_Count(void) { return 12U; }

static void Radio_Row(uint8_t i, Row *r)
{
    const System_Config *s = Settings_System();
    char *p;

    r->value[0] = '\0';
    r->kind = (i < 3U) ? ROW_EDIT : ROW_INFO;

    switch (i)
    {
        case 0: (void)Fs(r->label, "CHANNEL"); p = Fu(r->value, s->radio_channel); End(p); break;
        case 1: (void)Fs(r->label, "DATA RATE"); (void)Fs(r->value, s_rate_name[s->radio_rate % 3U]); break;
        case 2: (void)Fs(r->label, "TX POWER");  (void)Fs(r->value, s_pwr_name[s->radio_power % 4U]); break;
        case 3: (void)Fs(r->label, "LINK");
                (void)Fs(r->value, s_ctx.status.link_up ? "UP" : (s_ctx.status.link_ever_up ? "LOST" : "NONE")); break;
        case 4: (void)Fs(r->label, "QUALITY"); p = Fu(r->value, s_ctx.status.link_quality_pct); *p++ = '%'; End(p); break;
        case 5: (void)Fs(r->label, "ACK AGE");
                if (s_ctx.status.link_ever_up || s_ctx.status.link_up)
                { p = Fu(r->value, s_ctx.status.last_ack_age_ms > 99999U ? 99999U : s_ctx.status.last_ack_age_ms); p = Fs(p, "ms"); End(p); }
                else { (void)Fs(r->value, "--"); }
                break;
        case 6: (void)Fs(r->label, "TX OK"); p = Fu(r->value, g_radio_debug.tx_success); End(p); break;
        case 7: (void)Fs(r->label, "MAX RETRY"); p = Fu(r->value, g_radio_debug.tx_max_retries); End(p); break;
        case 8: (void)Fs(r->label, "RETRIED");
                p = Fu(r->value, g_radio_debug.retried_packets); End(p); break;
        case 9: (void)Fs(r->label, "AIR TIME");
                p = Fu(r->value, g_radio_debug.air_time_last_us); p = Fs(p, "us"); End(p); break;
        case 10: (void)Fs(r->label, "LOST/ABORT"); p = Fu(r->value, g_radio_debug.tx_lost_packets); *p++ = '/';
                 p = Fu(p, g_radio_debug.tx_aborted); End(p); break;
        default:(void)Fs(r->label, "RX MUST MATCH"); (void)Fs(r->value, "CH/RATE"); break;
    }
}

static void Radio_Adjust(uint8_t i, int8_t d)
{
    System_Config *s = Settings_SystemMut();

    if (i == 0U)      { s->radio_channel = (uint8_t)Clamp32((int32_t)s->radio_channel + d, 0, 125); }
    else if (i == 1U) { s->radio_rate = (uint8_t)Clamp32((int32_t)s->radio_rate + d, 0, 2); }
    else if (i == 2U) { s->radio_power = (uint8_t)Clamp32((int32_t)s->radio_power + d, 0, 3); }
    else { return; }
    Settings_ApplySystem();
}

/* ------------------------------------------------------------------ */
/* FAILSAFE                                                            */
/* ------------------------------------------------------------------ */

static uint8_t Fs_Count(void) { return (uint8_t)(CONTROL_CHANNEL_COUNT + 4U); }   /* mode, warn, safe values, status, info */

static void Fs_Row(uint8_t i, Row *r)
{
    Control_Failsafe fs;
    char *p;

    ControlManager_GetFailsafe(&fs);
    r->value[0] = '\0';
    r->kind = (i < (2U + CONTROL_CHANNEL_COUNT)) ? ROW_EDIT : ROW_INFO;

    if (i == 0U) { (void)Fs(r->label, "ON INPUT LOSS"); (void)Fs(r->value, fs.mode ? "SAFE VAL" : "STOP TX"); }
    else if (i == 1U) { (void)Fs(r->label, "LINK WARN"); p = Fu(r->value, Settings_System()->link_loss_ms); p = Fs(p, "ms"); End(p); }
    else if (i < (2U + CONTROL_CHANNEL_COUNT))
    {
        p = Fs(r->label, "SAFE "); p = Fs(p, s_ch_name[i - 2U]); End(p);
        p = Fi(r->value, fs.safe[i - 2U]); End(p);
    }
    else if (i == (2U + CONTROL_CHANNEL_COUNT))
    {
        const char *st = "OK";
        if (!s_ctx.status.adc_ok) { st = "INPUT FAULT"; }
        else if (!s_ctx.status.link_up) { st = s_ctx.status.link_ever_up ? "LINK LOST" : "NO LINK"; }
        (void)Fs(r->label, "STATUS"); (void)Fs(r->value, st);
    }
    else { (void)Fs(r->label, "RX FAILSAFE"); (void)Fs(r->value, "SET ON RX"); }
}

static void Fs_Adjust(uint8_t i, int8_t d)
{
    Control_Failsafe fs;

    ControlManager_GetFailsafe(&fs);

    if (i == 0U) { fs.mode = (uint8_t)(fs.mode ^ 1U); (void)ControlManager_SetFailsafe(&fs); }
    else if (i == 1U)
    {
        System_Config *s = Settings_SystemMut();
        s->link_loss_ms = (uint16_t)Clamp32((int32_t)s->link_loss_ms + ((int32_t)d * 100), 200, 5000);
        Settings_ApplySystem();
    }
    else if (i < (2U + CONTROL_CHANNEL_COUNT))
    {
        int32_t lo = ((i - 2U == CONTROL_CHANNEL_AUX1) || (i - 2U == CONTROL_CHANNEL_AUX2)) ? 0 : -1000;
        fs.safe[i - 2U] = (int16_t)Clamp32((int32_t)fs.safe[i - 2U] + ((int32_t)d * 10), lo, 1000);
        (void)ControlManager_SetFailsafe(&fs);
    }
    else { /* info */ }
}

/* ------------------------------------------------------------------ */
/* DISPLAY / SOUND                                                     */
/* ------------------------------------------------------------------ */

static uint8_t Disp_Count(void) { return 5U; }

static void Disp_Row(uint8_t i, Row *r)
{
    const System_Config *s = Settings_System();
    char *p;

    r->kind = ROW_EDIT;
    r->value[0] = '\0';
    switch (i)
    {
        case 0: (void)Fs(r->label, "CONTRAST"); p = Fu(r->value, s->contrast); End(p); break;
        case 1: (void)Fs(r->label, "SCREEN OFF"); (void)Fs(r->value, s_timeout_name[s->screen_timeout_idx % UI_TIMEOUT_COUNT]); break;
        case 2: (void)Fs(r->label, "UI SOUND"); (void)Fs(r->value, s->ui_sound ? "ON" : "OFF"); break;
        case 3: (void)Fs(r->label, "NAV CLICK"); (void)Fs(r->value, s->key_click ? "ON" : "OFF"); break;
        default:(void)Fs(r->label, "REFRESH"); (void)Fs(r->value, s_refresh_name[s->refresh_idx % UI_REFRESH_COUNT]); break;
    }
}

static void Disp_Adjust(uint8_t i, int8_t d)
{
    System_Config *s = Settings_SystemMut();

    switch (i)
    {
        case 0: s->contrast = (uint8_t)Clamp32((int32_t)s->contrast + ((int32_t)d * 8), 0, 255); break;
        case 1: s->screen_timeout_idx = (uint8_t)Clamp32((int32_t)s->screen_timeout_idx + d, 0, (int32_t)UI_TIMEOUT_COUNT - 1); break;
        case 2: s->ui_sound = (uint8_t)(s->ui_sound ^ 1U); break;
        case 3: s->key_click = (uint8_t)(s->key_click ^ 1U); break;
        default:s->refresh_idx = (uint8_t)Clamp32((int32_t)s->refresh_idx + d, 0, (int32_t)UI_REFRESH_COUNT - 1); break;
    }
    Settings_ApplySystem();
}

/* ------------------------------------------------------------------ */
/* SYSTEM                                                              */
/* ------------------------------------------------------------------ */

static uint8_t Sys_Count(void) { return 8U; }

static void Sys_Row(uint8_t i, Row *r)
{
    const System_Config *s = Settings_System();
    char *p;

    r->kind = ROW_INFO;
    r->value[0] = '\0';

    switch (i)
    {
        case 0: (void)Fs(r->label, "BATT SENSE"); (void)Fs(r->value, s->battery_enabled ? "ON" : "OFF"); r->kind = ROW_EDIT; break;
        case 1: (void)Fs(r->label, "BATT NOW");
                if (s_ctx.status.battery_valid) { p = Fmv(r->value, s_ctx.status.battery_mV); *p++ = 'V'; End(p); }
                else { (void)Fs(r->value, "--"); }
                break;
        case 2: (void)Fs(r->label, "BATT CAL"); p = Fu(r->value, s->battery_cal_permille); End(p); r->kind = ROW_EDIT; break;
        case 3: (void)Fs(r->label, "SAVE NOW"); r->kind = ROW_ACTION; break;
        case 4: (void)Fs(r->label, "COMPACT FLASH"); r->kind = ROW_ACTION; r->confirm = 1U;
                if (Settings_NeedsErase()) { (void)Fs(r->value, "NEEDED"); }
                break;
        case 5: (void)Fs(r->label, "FACTORY RESET"); r->kind = ROW_ACTION; r->confirm = 1U; break;
        case 6: (void)Fs(r->label, "STORAGE");
                p = Fu(r->value, Settings_UsedSlots()); *p++ = '/'; p = Fu(p, Settings_TotalSlots()); End(p); break;
        default:(void)Fs(r->label, "FIRMWARE"); (void)Fs(r->value, UI_FW_VERSION); break;
    }
}

static void Sys_Adjust(uint8_t i, int8_t d)
{
    System_Config *s = Settings_SystemMut();

    if (i == 0U) { s->battery_enabled = (uint8_t)(s->battery_enabled ^ 1U); }
    else if (i == 2U)
    {
        s->battery_cal_permille = (uint16_t)Clamp32((int32_t)s->battery_cal_permille + ((int32_t)d * 5), 800, 1200);
    }
    else { return; }
    Settings_ApplySystem();
}

static void Sys_Action(uint8_t i)
{
    if (i == 3U)
    {
        MarkAll();
        AppTasks_RequestSave(false);
        ShowMsg("SAVING...");
    }
    else if (i == 4U)
    {
        if (s_ctx.status.armed) { Beep(BUZZER_EVENT_ERROR); ShowMsg("DISARM FIRST"); return; }
        MarkAll();
        AppTasks_RequestSave(true);
        ShowMsg("RADIO PAUSED ~2S");
    }
    else if (i == 5U)
    {
        if (s_ctx.status.armed) { Beep(BUZZER_EVENT_ERROR); ShowMsg("DISARM FIRST"); return; }
        Settings_ResetAll();
        Settings_ApplySystem();
        Settings_ApplyModel(0U);
        Settings_MarkSystemDirty(s_now_ms);
        for (uint8_t m = 0U; m < MODEL_COUNT; m++) { Settings_MarkModelDirty(m, s_now_ms); }
        Beep(BUZZER_EVENT_SUCCESS);
        ShowMsg("DEFAULTS LOADED");
    }
    else { /* info / edit rows */ }
}

/* ------------------------------------------------------------------ */
/* DIAGNOSTICS                                                         */
/* ------------------------------------------------------------------ */

static uint8_t Diag_Count(void) { return 19U; }

static void Diag_Row(uint8_t i, Row *r)
{
    char *p = r->value;

    r->kind = ROW_INFO;
    r->value[0] = '\0';

    switch (i)
    {
        case 0:  (void)Fs(r->label, "ADC");
                 (void)Fs(p, g_app_adc.state == APP_ADC_RUNNING ? "RUN" :
                             g_app_adc.state == APP_ADC_STALLED ? "STALL" :
                             g_app_adc.state == APP_ADC_FAULT ? "FAULT" : "--"); break;
        case 1:  (void)Fs(r->label, "ADC BLOCKS"); p = Fu(p, g_app_adc.blocks_processed); End(p); break;
        case 2:  (void)Fs(r->label, "ADC TORN/STALL"); p = Fu(p, g_app_adc.torn_blocks); *p++ = '/'; p = Fu(p, g_app_adc.stalls); End(p); break;
        case 3:  (void)Fs(r->label, "RADIO");
                 (void)Fs(p, s_ctx.status.radio_recovering ? "RECOVER" : (s_ctx.status.radio_ok ? "OK" : "DOWN")); break;
        case 4:  (void)Fs(r->label, "RECOVERIES"); p = Fu(p, s_ctx.status.radio_recoveries); End(p); break;
        case 5:  (void)Fs(r->label, "TX OK/RT/TO"); p = Fu(p, g_radio_debug.tx_success); *p++ = '/';
                 p = Fu(p, g_radio_debug.tx_max_retries); *p++ = '/'; p = Fu(p, g_radio_debug.tx_timeouts); End(p); break;
        case 6:  (void)Fs(r->label, "IRQ/POLL"); p = Fu(p, g_radio_debug.completions_by_irq); *p++ = '/';
                 p = Fu(p, g_radio_debug.completions_by_poll); End(p); break;
        case 7:  (void)Fs(r->label, "SAMPLE>TX us"); p = Fu(p, g_app_latency.sample_to_tx_last); *p++ = '/';
                 p = Fu(p, g_app_latency.sample_to_tx_max); End(p); break;
        case 8:  (void)Fs(r->label, "TX PERIOD us"); p = Fu(p, g_app_latency.tx_period_min); *p++ = '/';
                 p = Fu(p, g_app_latency.tx_period_max); End(p); break;
        case 9:  (void)Fs(r->label, "LATE/SUPERSED"); p = Fu(p, g_app_latency.tx_late_periods); *p++ = '/';
                 p = Fu(p, g_app_latency.frames_superseded); End(p); break;
        case 10: (void)Fs(r->label, "CPU LOAD"); p = Fu(p, s_ctx.status.cpu_load_pct); *p++ = '%'; End(p); break;
        case 11: (void)Fs(r->label, "STK RAD/CTL"); p = Fu(p, g_app_stats[APP_TASK_RADIO].stack_free_words); *p++ = '/';
                 p = Fu(p, g_app_stats[APP_TASK_CONTROL].stack_free_words); End(p); break;
        case 12: (void)Fs(r->label, "STK IN/UI"); p = Fu(p, g_app_stats[APP_TASK_INPUT].stack_free_words); *p++ = '/';
                 p = Fu(p, g_app_stats[APP_TASK_UI].stack_free_words); End(p); break;
        case 13: (void)Fs(r->label, "OLED ERR/REC"); p = Fu(p, g_sh1106.errors); *p++ = '/'; p = Fu(p, g_sh1106.recoveries_ok); End(p); break;
        case 14: (void)Fs(r->label, "OLED XFER us"); p = Fu(p, g_sh1106.last_xfer_us); *p++ = '/'; p = Fu(p, g_sh1106.max_xfer_us); End(p); break;
        case 15: (void)Fs(r->label, "ERRORS"); p = Fu(p, g_diag_errors.total); End(p); break;
        case 16: (void)Fs(r->label, "KEYS"); p = Fu(p, s_ctx.key_mask); End(p); break;
        case 17: (void)Fs(r->label, "POLL CHK/PEND"); p = Fu(p, g_radio_debug.poll_checks); *p++ = '/';
                 p = Fu(p, g_radio_debug.poll_pending); End(p); break;
        default: (void)Fs(r->label, "FLASH SLOTS");
                 p = Fu(p, Settings_UsedSlots()); *p++ = '/'; p = Fu(p, Settings_TotalSlots()); End(p); break;
    }
}

/* ------------------------------------------------------------------ */
/* page table                                                          */
/* ------------------------------------------------------------------ */

static const PageDef s_defs[] =
{
    [UI_PAGE_MENU]              = { "MAIN MENU",     Menu_Count,  Menu_Row,  0,           Menu_Action,  0,         0, 0, 0 },
    [UI_PAGE_MODEL_MANAGEMENT]  = { "MODEL SELECT",  Model_Count, Model_Row, 0,           Model_Action, 0,         0, 0, 0 },
    [UI_PAGE_MODEL_SETUP]       = { "CHANNEL SETUP", Chan_Count,  Chan_Row,  Chan_Adjust, Chan_Action,  Chan_Back, 0, 0, 0 },
    [UI_PAGE_INPUT_CALIBRATION] = { "CALIBRATION",   Cal_Count,   Cal_Row,   Cal_Adjust,  Cal_Action,   Cal_Back,  0, 0, 0 },
    [UI_PAGE_SWITCH_STATUS]     = { "SWITCHES/KEYS", Sw_Count,    Sw_Row,    Sw_Adjust,   0,            0,         0, Sw_Extra, 1 },
    [UI_PAGE_TRIM_ALERTS]       = { "TRIMS/ALERTS",  Trim_Count,  Trim_Row,  Trim_Adjust, Trim_Action,  0,         0, 0, 0 },
    [UI_PAGE_RADIO_RECEIVER]    = { "RADIO",         Radio_Count, Radio_Row, Radio_Adjust,0,            0,         0, 0, 0 },
    [UI_PAGE_FAILSAFE_SAFETY]   = { "FAILSAFE",      Fs_Count,    Fs_Row,    Fs_Adjust,   0,            0,         0, 0, 0 },
    [UI_PAGE_DISPLAY_SOUND]     = { "DISPLAY/SOUND", Disp_Count,  Disp_Row,  Disp_Adjust, 0,            0,         0, 0, 0 },
    [UI_PAGE_SYSTEM_SETTINGS]   = { "SYSTEM",        Sys_Count,   Sys_Row,   Sys_Adjust,  Sys_Action,   0,         0, 0, 0 },
    [UI_PAGE_DIAGNOSTICS]       = { "DIAGNOSTICS",   Diag_Count,  Diag_Row,  0,           0,            0,         0, 0, 0 }
};

static const PageDef *PageDefFor(UI_Page p)
{
    if ((p >= UI_PAGE_COUNT) || (p == UI_PAGE_HOME) || (p == UI_PAGE_CHANNEL_MONITOR)) { return 0; }
    return (s_defs[p].count != 0) ? &s_defs[p] : 0;
}

/* The transient message bar covers y >= UI_MSG_BAR_Y (the 6th row starts at
 * y = 51), so while it is up only 5 rows are drawn and the selected row is
 * scrolled into view (draw-time only; the stored scroll position is untouched). */
#define UI_MSG_BAR_Y 54
static bool MessageActive(void)
{
    return (s_msg != 0) && ((int32_t)(s_msg_until_ms - s_now_ms) > 0);
}

static uint8_t VisibleRows(const PageDef *d)
{
    return (uint8_t)(UI_ROWS_VISIBLE - d->hdr_rows);
}

static void FixScroll(const PageDef *d)
{
    uint8_t n = d->count();
    uint8_t vis = VisibleRows(d);

    if (s_cursor >= n) { s_cursor = (uint8_t)(n - 1U); }
    if (s_cursor < s_top) { s_top = s_cursor; }
    if (s_cursor >= (uint8_t)(s_top + vis)) { s_top = (uint8_t)(s_cursor - vis + 1U); }
}

/* ------------------------------------------------------------------ */
/* editing                                                             */
/* ------------------------------------------------------------------ */

static void SnapshotForEdit(void)
{
    Settings_CaptureModel(Act());
    Settings_CaptureSystemCalibration();
    s_snap_model = *Settings_Model(Act());
    s_snap_sys = *Settings_System();
}

static void ExitEdit(bool commit)
{
    if (commit)
    {
        Settings_CaptureModel(Act());
        Settings_CaptureSystemCalibration();
        if (memcmp(Settings_Model(Act()), &s_snap_model, sizeof(Model_Config)) != 0)
        {
            Settings_MarkModelDirty(Act(), s_now_ms);
        }
        if (memcmp(Settings_System(), &s_snap_sys, sizeof(System_Config)) != 0)
        {
            Settings_MarkSystemDirty(s_now_ms);
        }
        Beep(BUZZER_EVENT_SELECT);
    }
    else
    {
        *Settings_SystemMut() = s_snap_sys;
        *Settings_ModelMut(Act()) = s_snap_model;
        Settings_ApplySystem();
        Settings_ApplyModel(Act());
        Beep(BUZZER_EVENT_NAVIGATION);
    }
    s_edit = false;
}

static void GoPage(UI_Page p)
{
    if (s_edit) { ExitEdit(false); }
    s_learning = false;
    s_name_mode = false;
    s_chan_sel = -1;
    s_confirm_row = 0xFFU;
    s_page = p;
    s_cursor = 0U;
    s_top = 0U;
    s_dirty = true;
}

static void Wake(uint32_t now)
{
    s_last_input_ms = now;
    if (!s_screen_on) { s_screen_on = true; SH1106_SetPower(true); }
}

/* ------------------------------------------------------------------ */
/* command handling                                                    */
/* ------------------------------------------------------------------ */

static void MoveCursor(const PageDef *d, int32_t delta)
{
    int32_t n = d->count();
    int32_t c = (int32_t)s_cursor + delta;

    if (c < 0) { c = n - 1; }
    if (c >= n) { c = 0; }
    s_cursor = (uint8_t)c;
    FixScroll(d);
    if (Settings_System()->key_click != 0U) { Beep(BUZZER_EVENT_KEY); }
}

static void DoAdjust(const PageDef *d, int32_t delta)
{
    Row r;
    if (d->adjust == 0) { return; }
    RowInit(&r);
    d->row(s_cursor, &r);
    if (r.kind != ROW_EDIT) { return; }
    if (delta > 100) { delta = 100; }
    if (delta < -100) { delta = -100; }

    /* repeat single steps; adjust() takes +/-1 */
    for (int32_t k = 0; k < ((delta < 0) ? -delta : delta); k++)
    {
        d->adjust(s_cursor, (int8_t)((delta < 0) ? -1 : 1));
    }
}

static void HandleOk(const PageDef *d)
{
    Row r;

    if (s_edit) { ExitEdit(true); return; }

    RowInit(&r);
    d->row(s_cursor, &r);

    if (r.kind == ROW_EDIT)
    {
        SnapshotForEdit();
        s_edit = true;
        Beep(BUZZER_EVENT_NAVIGATION);
    }
    else if (r.kind == ROW_ACTION)
    {
        if (r.confirm != 0U)
        {
            if ((s_confirm_row == s_cursor) && ((int32_t)(s_confirm_until_ms - s_now_ms) > 0))
            {
                s_confirm_row = 0xFFU;
                if (d->action != 0) { d->action(s_cursor); }
            }
            else
            {
                s_confirm_row = s_cursor;
                s_confirm_until_ms = s_now_ms + UI_CONFIRM_MS;
                ShowMsg("PRESS OK TO CONFIRM");
                Beep(BUZZER_EVENT_WARNING);
            }
        }
        else
        {
            Beep(BUZZER_EVENT_SELECT);
            if (d->action != 0) { d->action(s_cursor); }
        }
    }
    else { /* info */ }
}

static void HandleBack(const PageDef *d)
{
    if (s_edit) { ExitEdit(false); return; }
    if ((d != 0) && (d->back != 0) && d->back()) { return; }

    if (s_page == UI_PAGE_MENU) { GoPage(UI_PAGE_HOME); }
    else if (s_page == UI_PAGE_HOME) { /* nothing */ }
    else
    {
        UI_Page from = s_page;
        GoPage(UI_PAGE_MENU);
        for (uint8_t i = 0U; i < MENU_COUNT; i++)
        {
            if (s_menu[i].page == from) { s_cursor = i; FixScroll(&s_defs[UI_PAGE_MENU]); }
        }
    }
}

bool UIManager_IsHomePage(void)
{
    return (*(volatile const UI_Page *)&s_page) == UI_PAGE_HOME;
}

void UIManager_HandleCommand(const UiCmd *cmd, uint32_t now_ms)
{
    const PageDef *d;
    bool was_off = !s_screen_on;
    int32_t mult = 1;

    s_now_ms = now_ms;
    Wake(now_ms);
    s_dirty = true;

    /* RC <-> Bluetooth mode switch: confirmation / error screens take OK and BACK. */
    if (BtTask_UiCommand(cmd->type)) { return; }

    if (cmd->type == (uint8_t)UI_CMD_TRIM)
    {
        s_popup_ch = (uint8_t)cmd->value;
        s_popup_until_ms = now_ms + UI_POPUP_MS;
        SaveModelLive();
        return;
    }

    if (was_off) { return; }                   /* first input only wakes */

    /* PC14 (Home/Menu button, RC and Bluetooth mode): Home -> Main Menu, any other page -> Home. */
    if (cmd->type == (uint8_t)UI_CMD_BT_NAV)
    {
        GoPage((s_page == UI_PAGE_HOME) ? UI_PAGE_MENU : UI_PAGE_HOME);
        return;
    }

    if (cmd->type == (uint8_t)UI_CMD_HOME)  { GoPage(UI_PAGE_HOME); return; }
    if (cmd->type == (uint8_t)UI_CMD_MENU)  { GoPage(UI_PAGE_MENU); return; }

    /* ---- rename editor ---- */
    if (s_name_mode)
    {
        switch (cmd->type)
        {
            case UI_CMD_ENCODER: NameAdjust((int8_t)cmd->value); break;
            case UI_CMD_UP: case UI_CMD_INC: NameAdjust(1); break;
            case UI_CMD_DOWN: case UI_CMD_DEC: NameAdjust(-1); break;
            case UI_CMD_OK:
                s_name_pos++;
                if (s_name_pos >= MODEL_NAME_LEN) { NameFinish(); }
                break;
            case UI_CMD_BACK: NameFinish(); break;
            default: break;
        }
        return;
    }

    if (cmd->type == (uint8_t)UI_CMD_ENCODER)
    {
        uint32_t dt = (uint32_t)(now_ms - s_last_enc_ms);
        s_last_enc_ms = now_ms;
        if (dt < UI_ENC_TURBO_MS) { mult = 10; }
        else if (dt < UI_ENC_FAST_MS) { mult = 4; }
    }

    /* ---- HOME / MONITOR ---- */
    if (s_page == UI_PAGE_HOME)
    {
        /* RC mode only: on the Bluetooth home OK/DOWN must NOT open the menu (PC14 does that). A menu command
         * queued just before a PC14 toggle back to Home would otherwise bounce straight into the menu again. */
        if (!BtTask_UseBtHome() &&
            ((cmd->type == (uint8_t)UI_CMD_OK) || (cmd->type == (uint8_t)UI_CMD_DOWN))) { GoPage(UI_PAGE_MENU); }
        return;
    }
    if (s_page == UI_PAGE_CHANNEL_MONITOR)
    {
        if ((cmd->type == (uint8_t)UI_CMD_OK) || (cmd->type == (uint8_t)UI_CMD_ENCODER)) { s_mon_view ^= 1U; }
        else if (cmd->type == (uint8_t)UI_CMD_BACK) { HandleBack(0); }
        return;
    }

    d = PageDefFor(s_page);
    if (d == 0) { GoPage(UI_PAGE_HOME); return; }

    switch (cmd->type)
    {
        case UI_CMD_ENCODER:
            if (s_edit) { DoAdjust(d, (int32_t)cmd->value * mult); }
            else { MoveCursor(d, cmd->value); }
            break;
        case UI_CMD_UP:
            if (s_edit) { DoAdjust(d, 1); } else { MoveCursor(d, -1); }
            break;
        case UI_CMD_DOWN:
            if (s_edit) { DoAdjust(d, -1); } else { MoveCursor(d, 1); }
            break;
        case UI_CMD_DEC:
        case UI_CMD_INC:
        {
            Row r;
            int32_t dir = (cmd->type == (uint8_t)UI_CMD_INC) ? 1 : -1;
            RowInit(&r);
    d->row(s_cursor, &r);
            if (r.kind == ROW_EDIT)
            {
                if (!s_edit) { SnapshotForEdit(); s_edit = true; }
                DoAdjust(d, dir);
            }
            break;
        }
        case UI_CMD_OK:
            HandleOk(d);
            break;
        case UI_CMD_BACK:
            HandleBack(d);
            break;
        default:
            break;
    }
}

/* ------------------------------------------------------------------ */
/* rendering                                                           */
/* ------------------------------------------------------------------ */

static void DrawList(const PageDef *d)
{
    uint8_t n = d->count();
    uint8_t vis = VisibleRows(d);
    int16_t y0 = (int16_t)(UI_ROW_Y0 + (d->hdr_rows * UI_ROW_H));

    SH1106_FillRect(0, 0, 128, UI_TITLE_H, true);
    SH1106_DrawString(2, 1, d->title, 1U, true);

    /* position indicator in the title bar */
    {
        char b[8];
        char *p = Fu(b, (uint32_t)s_cursor + 1U); *p++ = '/'; p = Fu(p, n); End(p);
        SH1106_DrawString((int16_t)(126 - (6 * (int16_t)strlen(b))), 1, b, 1U, true);
    }

    if (d->extra != 0) { d->extra(); }

    uint8_t show = vis;
    uint8_t top = s_top;

    if (MessageActive() && (show > 5U)) { show = 5U; }
    if (s_cursor >= (uint8_t)(top + show)) { top = (uint8_t)(s_cursor - show + 1U); }

    for (uint8_t r = 0U; r < show; r++)
    {
        uint8_t idx = (uint8_t)(top + r);
        Row row;
        int16_t y = (int16_t)(y0 + (r * UI_ROW_H));
        bool sel;
        int16_t vw;

        if (idx >= n) { break; }

        RowInit(&row);
        d->row(idx, &row);

        if ((row.confirm != 0U) && (s_confirm_row == idx) &&
            ((int32_t)(s_confirm_until_ms - s_now_ms) > 0))
        {
            End(Fs(row.value, "OK=YES"));
        }

        sel = (idx == s_cursor);
        vw = (int16_t)(6 * (int16_t)strlen(row.value));

        if (sel && !s_edit)
        {
            SH1106_FillRect(0, y, 128, UI_ROW_H, true);
            SH1106_DrawString(2, y, row.label, 1U, true);
            SH1106_DrawString((int16_t)(126 - vw), y, row.value, 1U, true);
        }
        else
        {
            SH1106_DrawString(2, y, row.label, 1U, false);
            if (sel && s_edit)
            {
                SH1106_FillRect((int16_t)(124 - vw), y, (int16_t)(vw + 4), UI_ROW_H, true);
                SH1106_DrawString((int16_t)(126 - vw), y, row.value, 1U, true);
            }
            else
            {
                SH1106_DrawString((int16_t)(126 - vw), y, row.value, 1U, false);
            }
        }
    }
}

static void DrawMessage(void)
{
    if (MessageActive())
    {
        SH1106_FillRect(0, UI_MSG_BAR_Y, 128, 64 - UI_MSG_BAR_Y, true);
        SH1106_DrawString(2, 55, s_msg, 1U, true);
    }
}

static void Render(void)
{
    SH1106_Clear();

    if (BtTask_DrawOverlay(s_now_ms)) { return; }   /* mode-switch screens (inactive in RC mode) */

    if (s_name_mode) { DrawNameEditor(); }
    else if (s_page == UI_PAGE_HOME) { if (BtTask_UseBtHome()) { BtTask_DrawHome(s_now_ms); } else { DrawHome(); } }
    else if (s_page == UI_PAGE_CHANNEL_MONITOR) { DrawMonitor(); }
    else
    {
        const PageDef *d = PageDefFor(s_page);
        if (d != 0) { FixScroll(d); DrawList(d); }
    }
    DrawMessage();
}

bool UIManager_Update(const UI_Context *context, uint32_t now_ms)
{
    uint32_t to;

    s_now_ms = now_ms;
    s_ctx = *context;

    /* storage result feedback */
    if (s_ctx.status.store_state != (uint8_t)STORE_NOTHING)
    {
        if (s_ctx.status.store_state == (uint8_t)STORE_OK) { ShowMsg("SAVED"); }
        else if (s_ctx.status.store_state == (uint8_t)STORE_NEEDS_ERASE) { ShowMsg("FLASH FULL: COMPACT"); }
        else if (s_ctx.status.store_state == (uint8_t)STORE_FAIL) { ShowMsg("SAVE FAILED"); }
        AppTasks_ClearStoreResult();
    }

    if (s_learning) { LearnTrack(); }

    /* screen-off timeout; any warning keeps / wakes the screen */
    to = s_timeout_ms[Settings_System()->screen_timeout_idx % UI_TIMEOUT_COUNT];
    {
        uint32_t w = s_ctx.status.warnings;
        if (!s_ctx.status.link_ever_up) { w &= ~APP_WARN_LINK_LOST; }
        if ((w != 0U) || BtTask_ScreenNeeded())
        {
            s_last_input_ms = now_ms; if (!s_screen_on) { Wake(now_ms); }
            /* Bluetooth session / overlay: ~15 fps (was: every 10 ms pass), independent of the RC refresh setting */
            if (BtTask_ScreenNeeded() && ((uint32_t)(now_ms - s_last_render_ms) >= UI_BT_RENDER_MS)) { s_dirty = true; }
        }
    }
    if ((to != 0U) && s_screen_on && ((uint32_t)(now_ms - s_last_input_ms) > to))
    {
        s_screen_on = false;
        SH1106_SetPower(false);
    }
    if (!s_screen_on) { return false; }

    if (!s_dirty && ((uint32_t)(now_ms - s_last_render_ms) <
                     s_refresh_ms[Settings_System()->refresh_idx % UI_REFRESH_COUNT]))
    {
        return false;
    }

    s_last_render_ms = now_ms;
    s_dirty = false;
    Render();
    return true;
}

void UIManager_BootUpdate(const char *stage, uint8_t progress_pct, bool complete, uint32_t now_ms)
{
    (void)now_ms;
    SH1106_Clear();
    SH1106_DrawString(8, 6, "RC TRANSMITTER", 1U, false);
    SH1106_DrawString(8, 18, UI_FW_VERSION, 1U, false);
    SH1106_DrawString(8, 36, stage != 0 ? stage : "", 1U, false);
    DrawBar(8, 50, 112, 8, (int32_t)(complete ? 100U : progress_pct), 0, 100);
}

UI_Page UIManager_GetPage(void) { return s_page; }

void UIManager_Init(void)
{
    s_page = UI_PAGE_HOME;
    s_cursor = 0U; s_top = 0U;
    s_edit = false; s_name_mode = false; s_learning = false;
    s_chan_sel = -1;
    s_dirty = true;
    s_screen_on = true;
    s_confirm_row = 0xFFU;
    s_msg = 0;
    s_mon_view = 0U;
    (void)memset(&s_ctx, 0, sizeof(s_ctx));
}
