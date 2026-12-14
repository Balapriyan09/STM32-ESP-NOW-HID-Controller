/*
 * settings_store.c - data + flash log (no dependency on the RTOS or on
 * the subsystems; applying settings is done in settings_apply.c).
 */
#include "settings_store.h"
#include "flash_if.h"
#include "app_config.h"
#include <string.h>

#define SLOT_SIZE      128U
#define HDR_SIZE       16U
#define PAYLOAD_MAX    (SLOT_SIZE - HDR_SIZE)
#define SLOT_COUNT     (FLASH_IF_SIZE / SLOT_SIZE)
#define MAGIC          0x52434D31UL            /* "RCM1" */
#define REC_SYSTEM     1U
#define REC_MODEL      2U

typedef struct
{
    uint32_t seq;
    uint8_t  type;
    uint8_t  idx;
    uint16_t len;
    uint32_t crc;
    uint32_t magic;
} SlotHdr;

_Static_assert(sizeof(SlotHdr) == HDR_SIZE, "slot header size");
_Static_assert(sizeof(System_Config) <= PAYLOAD_MAX, "system record too big");
_Static_assert(sizeof(Model_Config) <= PAYLOAD_MAX, "model record too big");

static System_Config s_sys;
static Model_Config  s_model[MODEL_COUNT];
static bool     s_loaded;
static bool     s_dirty_sys;
static uint8_t  s_dirty_models;                 /* bitmask */
static uint32_t s_last_change_ms;
static uint32_t s_next_slot;
static uint32_t s_seq;
static uint32_t s_used;
static uint32_t s_writes;

/* ---------------- crc ---------------- */

static uint32_t Crc32(const uint8_t *d, uint32_t n, uint32_t crc)
{
    crc = ~crc;
    for (uint32_t i = 0U; i < n; i++)
    {
        crc ^= d[i];
        for (uint8_t b = 0U; b < 8U; b++)
        {
            crc = ((crc & 1U) != 0U) ? ((crc >> 1) ^ 0xEDB88320UL) : (crc >> 1);
        }
    }
    return ~crc;
}

static uint32_t RecCrc(const SlotHdr *h, const uint8_t *payload)
{
    uint32_t c = Crc32((const uint8_t *)&h->seq, 8U, 0U);   /* seq,type,idx,len */
    return Crc32(payload, h->len, c);
}

/* ---------------- defaults ---------------- */

void Settings_DefaultSystem(System_Config *s)
{
    (void)memset(s, 0, sizeof(*s));
    s->active_model         = 0U;
    s->radio_channel        = 90U;
    s->radio_rate           = 2U;               /* NRF24_DATA_RATE_2MBPS */
    s->radio_power          = 2U;               /* NRF24_PA_HIGH         */
    s->contrast             = 0xCFU;
    s->screen_timeout_idx   = 0U;               /* never                 */
    s->ui_sound             = 1U;
    s->key_click            = 1U;
    s->battery_enabled      = 1U;
    s->battery_warn_mv      = APP_BATT_WARN_MV_DEFAULT;
    s->battery_cal_permille = 1000U;
    s->link_loss_ms         = APP_LINK_LOSS_TIMEOUT_MS;
    s->deadzone             = INPUT_JOYSTICK_DEADZONE;

    for (uint32_t i = 0U; i < INPUT_CAL_AXES; i++)
    {
        s->axis[i].min    = 0U;
        s->axis[i].center = (i < 4U) ? INPUT_JOYSTICK_CENTER : 0U;
        s->axis[i].max    = INPUT_ADC_MAX_VALUE;
    }
}

void Settings_DefaultModel(Model_Config *m, uint8_t idx)
{
    (void)memset(m, 0, sizeof(*m));

    (void)memcpy(m->name, "MODEL ", 6U);
    m->name[6] = (char)('1' + (idx % 9U));
    m->name[7] = '\0';

    m->control_mode  = 2U;
    m->arm_switch    = 0U;
    m->failsafe_mode = (uint8_t)CONTROL_FAILSAFE_STOP_TX;

    /* mode 2: thr=J1Y yaw=J1X pitch=J2Y roll=J2X aux1=POT */
    m->src[CONTROL_CHANNEL_ROLL]     = (uint8_t)INPUT_SRC_JOY2_X;
    m->src[CONTROL_CHANNEL_PITCH]    = (uint8_t)INPUT_SRC_JOY2_Y;
    m->src[CONTROL_CHANNEL_THROTTLE] = (uint8_t)INPUT_SRC_JOY1_Y;
    m->src[CONTROL_CHANNEL_YAW]      = (uint8_t)INPUT_SRC_JOY1_X;
    m->src[CONTROL_CHANNEL_AUX1]     = (uint8_t)INPUT_SRC_POT;
    m->src[CONTROL_CHANNEL_AUX2]     = (uint8_t)INPUT_SRC_AUX2;

    for (uint32_t i = 0U; i < CONTROL_CHANNEL_COUNT; i++)
    {
        m->vmin[i] = ((i == CONTROL_CHANNEL_AUX1) || (i == CONTROL_CHANNEL_AUX2)) ? 0 : -1000;
        m->vmax[i] = 1000;
    }
    m->safe[CONTROL_CHANNEL_THROTTLE] = -1000;

    ButtonActions_DefaultAssignments(m->btn);
}

/* ---------------- accessors ---------------- */

const System_Config *Settings_System(void)     { return &s_sys; }
System_Config       *Settings_SystemMut(void)  { return &s_sys; }

const Model_Config *Settings_Model(uint8_t idx)
{
    return &s_model[(idx < MODEL_COUNT) ? idx : 0U];
}

Model_Config *Settings_ModelMut(uint8_t idx)
{
    return &s_model[(idx < MODEL_COUNT) ? idx : 0U];
}

uint8_t Settings_ActiveModel(void) { return s_sys.active_model; }

void Settings_SetActiveModel(uint8_t idx)
{
    if (idx < MODEL_COUNT) { s_sys.active_model = idx; }
}

void Settings_ResetModel(uint8_t idx)
{
    if (idx < MODEL_COUNT) { Settings_DefaultModel(&s_model[idx], idx); }
}

void Settings_ResetAll(void)
{
    Settings_DefaultSystem(&s_sys);
    for (uint8_t i = 0U; i < MODEL_COUNT; i++) { Settings_DefaultModel(&s_model[i], i); }
}

void Settings_MarkSystemDirty(uint32_t now_ms)
{
    s_dirty_sys = true;
    s_last_change_ms = now_ms;
}

void Settings_MarkModelDirty(uint8_t idx, uint32_t now_ms)
{
    if (idx < MODEL_COUNT)
    {
        s_dirty_models |= (uint8_t)(1U << idx);
        s_last_change_ms = now_ms;
    }
}

bool Settings_IsDirty(void)
{
    return s_dirty_sys || (s_dirty_models != 0U);
}

uint32_t Settings_LastChangeMs(void) { return s_last_change_ms; }
bool     Settings_LoadedFromFlash(void) { return s_loaded; }
uint32_t Settings_UsedSlots(void)  { return s_used; }
uint32_t Settings_TotalSlots(void) { return SLOT_COUNT; }
uint32_t Settings_WriteCount(void) { return s_writes; }
bool     Settings_NeedsErase(void) { return s_next_slot >= SLOT_COUNT; }

/* ---------------- flash log ---------------- */

static bool SlotBlank(uint32_t slot)
{
    uint32_t w[SLOT_SIZE / 4U];

    FlashIf_Read(slot * SLOT_SIZE, w, SLOT_SIZE);
    for (uint32_t i = 0U; i < (SLOT_SIZE / 4U); i++)
    {
        if (w[i] != 0xFFFFFFFFUL) { return false; }
    }
    return true;
}

static bool ReadValid(uint32_t slot, SlotHdr *h, uint8_t *payload)
{
    FlashIf_Read(slot * SLOT_SIZE, h, HDR_SIZE);

    if ((h->magic != MAGIC) || (h->len == 0U) || (h->len > PAYLOAD_MAX))
    {
        return false;
    }
    FlashIf_Read((slot * SLOT_SIZE) + HDR_SIZE, payload, h->len);
    return RecCrc(h, payload) == h->crc;
}

/* ---------------- sanitising ---------------- */

/*
 * A record that passes its CRC can still hold values this firmware
 * version does not accept (older/newer layout, flash bit rot that keeps
 * a valid CRC is astronomically unlikely, but a bad build is not). Clamp
 * everything to the ranges the UI itself allows so a loaded value can
 * never be rejected later by the radio / control apply paths.
 */
static uint16_t Clamp16(uint16_t v, uint16_t lo, uint16_t hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static void Sanitise(void)
{
    System_Config *s = &s_sys;

    if (s->active_model >= MODEL_COUNT) { s->active_model = 0U; }
    if (s->radio_channel > 125U)        { s->radio_channel = 90U; }
    if (s->radio_rate > 2U)             { s->radio_rate = 2U; }
    if (s->radio_power > 3U)            { s->radio_power = 2U; }
    if (s->screen_timeout_idx >= 4U)    { s->screen_timeout_idx = 0U; }
    if (s->refresh_idx >= 3U)           { s->refresh_idx = 0U; }
    s->ui_sound        = (s->ui_sound != 0U)        ? 1U : 0U;
    s->key_click       = (s->key_click != 0U)       ? 1U : 0U;
    s->battery_enabled = (s->battery_enabled != 0U) ? 1U : 0U;
    s->battery_warn_mv      = Clamp16(s->battery_warn_mv, 2500U, 20000U);
    s->battery_cal_permille = Clamp16(s->battery_cal_permille, 800U, 1200U);
    s->link_loss_ms         = Clamp16(s->link_loss_ms, 200U, 5000U);
    s->deadzone             = Clamp16(s->deadzone, 0U, 300U);

    for (uint8_t i = 0U; i < MODEL_COUNT; i++)
    {
        Model_Config *m = &s_model[i];

        m->name[MODEL_NAME_LEN] = '\0';
        for (uint8_t k = 0U; (k < MODEL_NAME_LEN) && (m->name[k] != '\0'); k++)
        {
            if (((uint8_t)m->name[k] < 0x20U) || ((uint8_t)m->name[k] > 0x7EU)) { m->name[k] = '?'; }
        }
        if ((m->control_mode < 1U) || (m->control_mode > 4U)) { m->control_mode = 2U; }
        if (m->arm_switch > INPUT_SWITCH_COUNT) { m->arm_switch = 0U; }
    }
}

void Settings_Init(void)
{
    SlotHdr h;
    uint8_t buf[PAYLOAD_MAX];
    uint32_t best_sys = 0U;
    uint32_t best_mod[MODEL_COUNT] = {0};
    uint32_t last_used = 0U;
    bool any = false;

    Settings_ResetAll();
    s_loaded = false; s_seq = 0U; s_used = 0U; s_writes = 0U;
    s_dirty_sys = false; s_dirty_models = 0U;

    for (uint32_t slot = 0U; slot < SLOT_COUNT; slot++)
    {
        if (SlotBlank(slot)) { continue; }
        last_used = slot + 1U;
        s_used++;

        if (!ReadValid(slot, &h, buf)) { continue; }
        if (h.seq > s_seq) { s_seq = h.seq; }

        if ((h.type == REC_SYSTEM) && (h.len == sizeof(System_Config)) &&
            (h.seq >= best_sys))
        {
            (void)memcpy(&s_sys, buf, sizeof(s_sys));
            best_sys = h.seq; any = true;
        }
        else if ((h.type == REC_MODEL) && (h.idx < MODEL_COUNT) &&
                 (h.len == sizeof(Model_Config)) && (h.seq >= best_mod[h.idx]))
        {
            (void)memcpy(&s_model[h.idx], buf, sizeof(Model_Config));
            best_mod[h.idx] = h.seq; any = true;
        }
        else
        {
            /* unknown / wrong size: ignore */
        }
    }

    s_next_slot = last_used;
    s_loaded = any;

    Sanitise();
}

static bool Append(uint8_t type, uint8_t idx, const void *payload, uint16_t len)
{
    SlotHdr h;
    uint8_t buf[PAYLOAD_MAX];
    uint32_t base;
    uint32_t words[SLOT_SIZE / 4U];

    if (s_next_slot >= SLOT_COUNT) { return false; }

    (void)memset(buf, 0xFF, sizeof(buf));
    (void)memcpy(buf, payload, len);

    h.seq = ++s_seq; h.type = type; h.idx = idx; h.len = len;
    h.magic = MAGIC;
    h.crc = RecCrc(&h, buf);

    base = s_next_slot * SLOT_SIZE;
    s_next_slot++;                       /* never reuse a slot, even on failure */

    (void)memcpy(words, &h, HDR_SIZE);
    (void)memcpy(&words[HDR_SIZE / 4U], buf, PAYLOAD_MAX);

    /* payload first, header fields, magic LAST (commit point) */
    for (uint32_t i = HDR_SIZE / 4U; i < (SLOT_SIZE / 4U); i++)
    {
        if (!FlashIf_ProgramWord(base + (i * 4U), words[i])) { return false; }
    }
    for (uint32_t i = 0U; i < 4U; i++)
    {
        uint32_t wi = (i == 3U) ? 3U : i;      /* word 3 = magic, last */
        if (!FlashIf_ProgramWord(base + (wi * 4U), words[wi])) { return false; }
    }
    s_used++;
    s_writes++;
    return true;
}

static bool WriteAll(void)
{
    if (!Append(REC_SYSTEM, 0U, &s_sys, (uint16_t)sizeof(s_sys))) { return false; }
    for (uint8_t i = 0U; i < MODEL_COUNT; i++)
    {
        if (!Append(REC_MODEL, i, &s_model[i], (uint16_t)sizeof(Model_Config))) { return false; }
    }
    return true;
}

Store_Result Settings_Commit(bool allow_erase)
{
    uint32_t needed;

    if (!Settings_IsDirty()) { return STORE_NOTHING; }

    needed = (s_dirty_sys ? 1U : 0U);
    for (uint8_t i = 0U; i < MODEL_COUNT; i++)
    {
        if ((s_dirty_models & (1U << i)) != 0U) { needed++; }
    }

    if ((s_next_slot + needed) > SLOT_COUNT)
    {
        if (!allow_erase) { return STORE_NEEDS_ERASE; }

        if (!FlashIf_EraseAll()) { return STORE_FAIL; }
        s_next_slot = 0U; s_used = 0U;

        if (!WriteAll()) { return STORE_FAIL; }
        s_dirty_sys = false; s_dirty_models = 0U;
        return STORE_OK;
    }

    if (s_dirty_sys)
    {
        if (!Append(REC_SYSTEM, 0U, &s_sys, (uint16_t)sizeof(s_sys))) { return STORE_FAIL; }
        s_dirty_sys = false;
    }
    for (uint8_t i = 0U; i < MODEL_COUNT; i++)
    {
        if ((s_dirty_models & (1U << i)) != 0U)
        {
            if (!Append(REC_MODEL, i, &s_model[i], (uint16_t)sizeof(Model_Config))) { return STORE_FAIL; }
            s_dirty_models &= (uint8_t)~(1U << i);
        }
    }
    return STORE_OK;
}
