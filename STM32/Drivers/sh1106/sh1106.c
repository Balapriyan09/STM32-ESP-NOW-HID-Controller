/*
 * sh1106.c - see sh1106.h
 */
#include "sh1106.h"
#include "sh1106_font.h"
#include <string.h>

#ifndef HOST_TEST
#include "main.h"
#include "board_config.h"
#include "app_config.h"
#include "diag.h"
#endif

#define I2C_ADDR8_DEFAULT ((uint16_t)(BOARD_OLED_I2C_ADDR_7BIT << 1))
#define PAGE_HDR         7U                      /* 3x(0x80,cmd) + 0x40 */
#define XFER_PAGE        0U
#define XFER_CMD         1U

volatile SH1106_Stats g_sh1106;

static uint8_t s_fb[SH1106_FB_SIZE];             /* what the UI draws     */
static uint8_t s_shadow[SH1106_FB_SIZE];         /* what the panel shows  */
static uint8_t s_force[SH1106_PAGES];            /* resend whole page     */

static uint8_t  s_cursor_x, s_cursor_y;

/* ================= drawing ================= */

const uint8_t *SH1106_Framebuffer(void) { return s_fb; }

void SH1106_Clear(void)
{
    (void)memset(s_fb, 0, sizeof(s_fb));
}

void SH1106_SetPixel(int16_t x, int16_t y, bool on)
{
    if ((x < 0) || (x >= (int16_t)SH1106_WIDTH) ||
        (y < 0) || (y >= (int16_t)SH1106_HEIGHT))
    {
        return;
    }

    if (on) { s_fb[((uint32_t)(y >> 3) * SH1106_WIDTH) + (uint32_t)x] |= (uint8_t)(1U << (y & 7)); }
    else    { s_fb[((uint32_t)(y >> 3) * SH1106_WIDTH) + (uint32_t)x] &= (uint8_t)~(1U << (y & 7)); }
}

void SH1106_FillRect(int16_t x, int16_t y, int16_t w, int16_t h, bool on)
{
    int16_t x1, y1;

    if ((w <= 0) || (h <= 0)) { return; }
    x1 = (int16_t)(x + w);
    y1 = (int16_t)(y + h);
    if (x < 0) { x = 0; }
    if (y < 0) { y = 0; }
    if (x1 > (int16_t)SH1106_WIDTH)  { x1 = (int16_t)SH1106_WIDTH; }
    if (y1 > (int16_t)SH1106_HEIGHT) { y1 = (int16_t)SH1106_HEIGHT; }
    if ((x >= x1) || (y >= y1)) { return; }

    for (int16_t py = y; py < y1; )
    {
        uint8_t bit0 = (uint8_t)(py & 7);
        uint8_t n = (uint8_t)(8U - bit0);
        uint8_t mask;
        uint8_t *row = &s_fb[(uint32_t)(py >> 3) * SH1106_WIDTH];

        if ((int16_t)n > (y1 - py)) { n = (uint8_t)(y1 - py); }
        mask = (uint8_t)(((1U << n) - 1U) << bit0);

        for (int16_t cx = x; cx < x1; cx++)
        {
            if (on) { row[cx] |= mask; } else { row[cx] &= (uint8_t)~mask; }
        }
        py = (int16_t)(py + n);
    }
}

void SH1106_HLine(int16_t x, int16_t y, int16_t w, bool on)  { SH1106_FillRect(x, y, w, 1, on); }
void SH1106_VLine(int16_t x, int16_t y, int16_t h, bool on)  { SH1106_FillRect(x, y, 1, h, on); }

void SH1106_DrawRect(int16_t x, int16_t y, int16_t w, int16_t h)
{
    SH1106_HLine(x, y, w, true);
    SH1106_HLine(x, (int16_t)(y + h - 1), w, true);
    SH1106_VLine(x, y, h, true);
    SH1106_VLine((int16_t)(x + w - 1), y, h, true);
}

/* Write one 8-pixel column (bit0 = top) at (x,y), spans two pages. */
static void PutColumn(int16_t x, int16_t y, uint8_t b)
{
    int16_t page;
    uint8_t shift;

    if ((x < 0) || (x >= (int16_t)SH1106_WIDTH) ||
        (y <= -8) || (y >= (int16_t)SH1106_HEIGHT))
    {
        return;
    }

    if (y >= 0)
    {
        page = (int16_t)(y >> 3);
        shift = (uint8_t)(y & 7);
        {
            uint8_t lo = (uint8_t)(0xFFU << shift);
            uint8_t *p = &s_fb[((uint32_t)page * SH1106_WIDTH) + (uint32_t)x];
            *p = (uint8_t)((*p & (uint8_t)~lo) | (uint8_t)(b << shift));
        }
        if ((shift != 0U) && ((page + 1) < (int16_t)SH1106_PAGES))
        {
            uint8_t hi = (uint8_t)(0xFFU >> (8U - shift));
            uint8_t *p = &s_fb[((uint32_t)(page + 1) * SH1106_WIDTH) + (uint32_t)x];
            *p = (uint8_t)((*p & (uint8_t)~hi) | (uint8_t)(b >> (8U - shift)));
        }
    }
    else
    {
        /* partially above the screen: only the lower part is visible */
        uint8_t up = (uint8_t)(-y);
        uint8_t hi = (uint8_t)(0xFFU >> up);
        uint8_t *p = &s_fb[(uint32_t)x];
        *p = (uint8_t)((*p & (uint8_t)~hi) | (uint8_t)(b >> up));
    }
}

int16_t SH1106_DrawChar(int16_t x, int16_t y, char c, uint8_t scale, bool invert)
{
    const uint8_t *g;

    if ((c < 0x20) || (c > 0x7E)) { c = '?'; }
    g = s_font5x7[(uint8_t)c - 0x20U];

    if (scale <= 1U)
    {
        for (uint8_t col = 0U; col < 6U; col++)
        {
            uint8_t b = (col < 5U) ? g[col] : 0U;
            if (invert) { b = (uint8_t)~b; }
            PutColumn((int16_t)(x + col), y, b);
        }
        return 6;
    }

    /* scaled path (titles / big numbers) */
    if (invert) { SH1106_FillRect(x, y, (int16_t)(6U * scale), (int16_t)(8U * scale), true); }
    else        { SH1106_FillRect(x, y, (int16_t)(6U * scale), (int16_t)(8U * scale), false); }

    for (uint8_t col = 0U; col < 5U; col++)
    {
        for (uint8_t row = 0U; row < 7U; row++)
        {
            bool px = ((g[col] >> row) & 1U) != 0U;
            if (px != invert)
            {
                SH1106_FillRect((int16_t)(x + (col * scale)),
                                (int16_t)(y + (row * scale)),
                                scale, scale, true);
            }
        }
    }
    return (int16_t)(6U * scale);
}

int16_t SH1106_DrawString(int16_t x, int16_t y, const char *s,
                          uint8_t scale, bool invert)
{
    int16_t cx = x;

    if (s == 0) { return 0; }
    while (*s != '\0')
    {
        cx = (int16_t)(cx + SH1106_DrawChar(cx, y, *s, scale, invert));
        s++;
    }
    return (int16_t)(cx - x);
}

void SH1106_DrawIcon8(int16_t x, int16_t y, uint8_t w,
                      const uint8_t *cols, bool invert)
{
    for (uint8_t i = 0U; i < w; i++)
    {
        uint8_t b = cols[i];
        PutColumn((int16_t)(x + i), y, invert ? (uint8_t)~b : b);
    }
}

void SH1106_SetCursor(uint8_t x, uint8_t y) { s_cursor_x = x; s_cursor_y = y; }

void SH1106_WriteString(const char *s)
{
    s_cursor_x = (uint8_t)(s_cursor_x + SH1106_DrawString(s_cursor_x, s_cursor_y, s, 1U, false));
}

/* ================= diff ================= */

/* Find the changed column span of a page; false if nothing differs. */
static bool PageSpan(uint8_t page, uint8_t *x0, uint8_t *x1)
{
    const uint8_t *a = &s_fb[(uint32_t)page * SH1106_WIDTH];
    const uint8_t *b = &s_shadow[(uint32_t)page * SH1106_WIDTH];

    if (s_force[page] != 0U)
    {
        *x0 = 0U; *x1 = (uint8_t)(SH1106_WIDTH - 1U);
        return true;
    }

    uint8_t lo = 0U;
    while ((lo < SH1106_WIDTH) && (a[lo] == b[lo])) { lo++; }
    if (lo >= SH1106_WIDTH) { return false; }

    uint8_t hi = (uint8_t)(SH1106_WIDTH - 1U);
    while (a[hi] == b[hi]) { hi--; }

    *x0 = lo; *x1 = hi;
    return true;
}

#ifdef HOST_TEST
/* test hooks */
bool SH1106_TestPageSpan(uint8_t p, uint8_t *a, uint8_t *b) { return PageSpan(p, a, b); }
const uint8_t *SH1106_TestFramebuffer(void) { return s_fb; }
void SH1106_TestSyncShadow(void) { memcpy(s_shadow, s_fb, sizeof(s_fb)); memset(s_force, 0, sizeof(s_force)); }
#else

/* ================= transport ================= */

static uint8_t  s_tx[PAGE_HDR + SH1106_WIDTH];
static uint8_t  s_cmd[6];
static uint8_t  s_xfer_kind;
static uint8_t  s_xfer_page, s_xfer_x0, s_xfer_len;
static uint32_t s_xfer_start_us, s_xfer_start_ms;
static volatile uint8_t s_done, s_err;
static SH1106_NotifyFn  s_notify;
static bool     s_ready;
static bool     s_busy;
static uint8_t  s_next_page;
static bool     s_had_work;
static uint32_t s_next_try_ms;
static uint8_t  s_contrast = 0xCFU;
static bool     s_contrast_pending, s_power_pending;
static bool     s_power_on = true;
static bool     s_hw_up;               /* I2C peripheral initialised */
static uint16_t s_addr8 = I2C_ADDR8_DEFAULT;   /* address that answered (8-bit form) */

#define COL_OFFSET  (BOARD_OLED_ROTATE_180 ? 0U : BOARD_OLED_COLUMN_OFFSET)

void SH1106_SetNotify(SH1106_NotifyFn fn) { s_notify = fn; }

void SH1106_OnTxComplete(void)
{
    s_done = 1U;
    if (s_notify != 0) { s_notify(); }
}

void SH1106_OnError(void)
{
    s_err = 1U;
    if (s_notify != 0) { s_notify(); }
}

void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == &hi2c1) { SH1106_OnTxComplete(); }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == &hi2c1) { SH1106_OnError(); }
}

static void Delay5us(void)
{
    uint32_t c = DWT->CYCCNT;
    uint32_t n = (SystemCoreClock / 1000000U) * 5U;
    while ((uint32_t)(DWT->CYCCNT - c) < n) { }
}

/* One command byte per I2C transaction: [0x00, byte] (Co=0, D/C#=0).
 * Command arguments are sent the same way - exactly like the known-good
 * bring-up firmware and u8g2. Slower than one 25-byte burst (about 3 ms in
 * total) but accepted by every SH1106/SSD1306 clone; init-time only. */
static bool SendCmdsBlocking(const uint8_t *cmds, uint8_t n)
{
    for (uint8_t i = 0U; i < n; i++)
    {
        uint8_t b[2];
        b[0] = 0x00U; b[1] = cmds[i];
        if (HAL_I2C_Master_Transmit(&hi2c1, s_addr8, b, 2U, 20U) != HAL_OK) { return false; }
    }
    return true;
}

static bool ControllerInit(void)
{
    uint8_t seq[] =
    {
        0xAE,                   /* display off                   */
        0xD5, 0x80,             /* clock divide / osc            */
        0xA8, 0x3F,             /* multiplex 1/64                */
        0xD3, 0x00,             /* display offset                */
        0x40,                   /* start line 0                  */
        0xAD, 0x8B,             /* DC-DC on                      */
#if BOARD_OLED_ROTATE_180
        0xA0, 0xC0,
#else
        0xA1, 0xC8,             /* seg remap, COM scan reversed  */
#endif
        0xDA, 0x12,             /* COM pins                      */
        0x81, 0xCF,             /* contrast (overwritten below)  */
        0xD9, 0xF1,             /* pre-charge                    */
        0xDB, 0x40,             /* VCOMH                         */
        0x32,                   /* pump voltage 8.0 V            */
        0xA4, 0xA6,             /* RAM content, normal           */
        0xAF                    /* display on                    */
    };

    seq[15] = s_contrast;       /* index of the contrast argument */
    return SendCmdsBlocking(seq, (uint8_t)sizeof(seq));
}

static void MarkAllDirty(void)
{
    (void)memset(s_force, 1, sizeof(s_force));
}

static void BuildPage(uint8_t page, uint8_t x0, uint8_t x1)
{
    uint16_t col = (uint16_t)(x0 + COL_OFFSET);
    uint8_t n = (uint8_t)(x1 - x0 + 1U);

    s_tx[0] = 0x80U; s_tx[1] = (uint8_t)(0xB0U | page);
    s_tx[2] = 0x80U; s_tx[3] = (uint8_t)(col & 0x0FU);
    s_tx[4] = 0x80U; s_tx[5] = (uint8_t)(0x10U | ((col >> 4) & 0x0FU));
    s_tx[6] = 0x40U;
    (void)memcpy(&s_tx[PAGE_HDR], &s_fb[((uint32_t)page * SH1106_WIDTH) + x0], n);

    s_xfer_kind = XFER_PAGE;
    s_xfer_page = page; s_xfer_x0 = x0; s_xfer_len = n;
}

/* ---- bring-up helpers (boot / recovery only) ---- */

static void BusClear(void);                    /* defined in the recovery section */

/* Millisecond delay that does NOT depend on the HAL tick interrupt. */
static void DelayMsNoTick(uint32_t ms)
{
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U)
    {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CYCCNT = 0U;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }
    {
        uint32_t c = DWT->CYCCNT;
        uint32_t n = (SystemCoreClock / 1000U) * ms;
        while ((uint32_t)(DWT->CYCCNT - c) < n) { }
    }
}

/* Re-initialise the I2C peripheral at the speed this driver needs
 * (400 kHz fast mode, 2:1 duty) whatever the CubeMX project says. */
static bool I2cReinit(void)
{
    if (s_hw_up) { (void)HAL_DMA_Abort(&hdma_i2c1_tx); (void)HAL_I2C_DeInit(&hi2c1); }
    hi2c1.Init.ClockSpeed = BOARD_OLED_I2C_SPEED_HZ;
    hi2c1.Init.DutyCycle  = I2C_DUTYCYCLE_2;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) { s_hw_up = false; return false; }
    s_hw_up = true;
    return true;
}

static bool BusLow(void)
{
    g_sh1106.bus_sda_low = (HAL_GPIO_ReadPin(OLED_SDA_GPIO_Port, OLED_SDA_Pin) == GPIO_PIN_RESET) ? 1U : 0U;
    g_sh1106.bus_scl_low = (HAL_GPIO_ReadPin(OLED_SCL_GPIO_Port, OLED_SCL_Pin) == GPIO_PIN_RESET) ? 1U : 0U;
    return (g_sh1106.bus_sda_low != 0U) || (g_sh1106.bus_scl_low != 0U);
}

/* Both strap options of the module: 0x3C (SA0 low) and 0x3D (SA0 high). */
static bool ProbeAddress(void)
{
    uint8_t cand[2];
    cand[0] = (uint8_t)BOARD_OLED_I2C_ADDR_7BIT;
    cand[1] = (uint8_t)(BOARD_OLED_I2C_ADDR_7BIT ^ 1U);

    for (uint8_t i = 0U; i < 2U; i++)
    {
        if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(cand[i] << 1), 2U, 10U) == HAL_OK)
        {
            s_addr8 = (uint16_t)(cand[i] << 1);
            g_sh1106.addr7 = cand[i];
            return true;
        }
    }
    g_sh1106.addr7 = 0U;
    g_sh1106.init_i2c_error = HAL_I2C_GetError(&hi2c1);
    return false;
}

/*
 * Boot-time start of the panel. Differences to a naive init, each one a
 * way a panel stays dark although the driver "looks right":
 *  - the I2C speed is enforced instead of trusting the generated code;
 *  - a bus that a reset left half-way through a transfer (SDA/SCL held
 *    low by the panel, typical after re-flashing) is cleared first;
 *  - the address is probed (0x3C / 0x3D);
 *  - the 100 ms power-up wait uses the DWT counter, not the HAL tick;
 *  - three attempts with a bus reset in between.
 */
bool SH1106_Init(void)
{
    (void)memset(s_fb, 0, sizeof(s_fb));
    (void)memset(s_shadow, 0, sizeof(s_shadow));
    MarkAllDirty();
    (void)memset((void *)&g_sh1106, 0, sizeof(g_sh1106));
    s_addr8 = I2C_ADDR8_DEFAULT;
    s_ready = false;
    s_hw_up = (hi2c1.State != HAL_I2C_STATE_RESET);   /* MX_I2C1_Init() already ran? */

    DelayMsNoTick(100U);                     /* panel power-up */

    for (uint8_t attempt = 1U; attempt <= 3U; attempt++)
    {
        g_sh1106.init_attempts = attempt;

        if ((hi2c1.Init.ClockSpeed != BOARD_OLED_I2C_SPEED_HZ) || !s_hw_up || BusLow())
        {
            if (BusLow()) { BusClear(); }
            if (!I2cReinit()) { DelayMsNoTick(10U); continue; }
        }

        if (ProbeAddress() && ControllerInit())
        {
            s_ready = true;
            g_sh1106.ready = 1U;
            return SH1106_FlushBlocking();
        }

        g_sh1106.init_i2c_error = HAL_I2C_GetError(&hi2c1);
        if (s_hw_up)                         /* release the pins, free a stuck slave, retry */
        {
            (void)HAL_DMA_Abort(&hdma_i2c1_tx);
            (void)HAL_I2C_DeInit(&hi2c1);
            s_hw_up = false;
        }
        BusClear();
        (void)I2cReinit();
        DelayMsNoTick(10U);
    }

    s_next_try_ms = 0U;
    g_sh1106.backoff_ms = APP_DISPLAY_RECOVERY_MIN_MS;
    return false;
}

bool SH1106_FlushBlocking(void)
{
    uint8_t x0, x1;

    if (!s_ready) { return false; }

    for (uint8_t p = 0U; p < SH1106_PAGES; p++)
    {
        if (PageSpan(p, &x0, &x1))
        {
            BuildPage(p, x0, x1);
            if (HAL_I2C_Master_Transmit(&hi2c1, s_addr8, s_tx,
                    (uint16_t)(PAGE_HDR + s_xfer_len), 30U) != HAL_OK)
            {
                s_ready = false;
                g_sh1106.ready = 0U;
                g_sh1106.errors++;
                return false;
            }
            (void)memcpy(&s_shadow[((uint32_t)p * SH1106_WIDTH) + x0],
                         &s_tx[PAGE_HDR], s_xfer_len);
            s_force[p] = 0U;
        }
    }
    return true;
}

bool SH1106_IsReady(void) { return s_ready; }
bool SH1106_IsBusy(void)  { return s_busy; }

void SH1106_SetContrast(uint8_t contrast)
{
    s_contrast = contrast;
    s_contrast_pending = true;
}

void SH1106_SetPower(bool on)
{
    s_power_on = on;
    s_power_pending = true;
}

/* ================= recovery ================= */

static void BusClear(void)
{
    GPIO_InitTypeDef g = {0};

    g.Pin = OLED_SCL_Pin; g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(OLED_SCL_GPIO_Port, &g);
    g.Pin = OLED_SDA_Pin; g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(OLED_SDA_GPIO_Port, &g);

    HAL_GPIO_WritePin(OLED_SCL_GPIO_Port, OLED_SCL_Pin, GPIO_PIN_SET);
    Delay5us();

    /* Up to 9 clocks release a slave stuck holding SDA low. */
    for (uint8_t i = 0U; (i < 9U) &&
         (HAL_GPIO_ReadPin(OLED_SDA_GPIO_Port, OLED_SDA_Pin) == GPIO_PIN_RESET); i++)
    {
        HAL_GPIO_WritePin(OLED_SCL_GPIO_Port, OLED_SCL_Pin, GPIO_PIN_RESET);
        Delay5us();
        HAL_GPIO_WritePin(OLED_SCL_GPIO_Port, OLED_SCL_Pin, GPIO_PIN_SET);
        Delay5us();
    }

    /* STOP condition: SDA low -> high while SCL high */
    g.Pin = OLED_SDA_Pin; g.Mode = GPIO_MODE_OUTPUT_OD; g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(OLED_SDA_GPIO_Port, &g);
    HAL_GPIO_WritePin(OLED_SDA_GPIO_Port, OLED_SDA_Pin, GPIO_PIN_RESET);
    Delay5us();
    HAL_GPIO_WritePin(OLED_SDA_GPIO_Port, OLED_SDA_Pin, GPIO_PIN_SET);
    Delay5us();
}

static bool Recover(void)
{
    g_sh1106.recovery_attempts++;

    if (s_hw_up)
    {
        (void)HAL_DMA_Abort(&hdma_i2c1_tx);
        (void)HAL_I2C_DeInit(&hi2c1);
    }
    BusClear();

    hi2c1.Init.ClockSpeed = BOARD_OLED_I2C_SPEED_HZ;
    hi2c1.Init.DutyCycle  = I2C_DUTYCYCLE_2;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) { s_hw_up = false; return false; }
    s_hw_up = true;

    if (!ProbeAddress()) { return false; }   /* module may have been (re)connected on 0x3D */
    if (!ControllerInit()) { return false; }
    if (!s_power_on) { uint8_t off = 0xAEU; (void)SendCmdsBlocking(&off, 1U); }

    MarkAllDirty();
    g_sh1106.recoveries_ok++;
    return true;
}

static void Fail(uint32_t now_ms)
{
    s_busy = false;
    g_sh1106.busy = 0U;
    s_ready = false;
    g_sh1106.ready = 0U;
    g_sh1106.errors++;
    g_sh1106.last_error = HAL_I2C_GetError(&hi2c1);
    Diag_LogError(DIAG_ERR_DISPLAY_I2C, now_ms);

    if (g_sh1106.backoff_ms == 0U) { g_sh1106.backoff_ms = APP_DISPLAY_RECOVERY_MIN_MS; }
    s_next_try_ms = now_ms + g_sh1106.backoff_ms;
}

static bool StartTransfer(const uint8_t *buf, uint16_t len, uint32_t now_ms)
{
    s_done = 0U; s_err = 0U;
    s_xfer_start_us = Diag_Now_us();
    s_xfer_start_ms = now_ms;

    if (HAL_I2C_Master_Transmit_DMA(&hi2c1, s_addr8, (uint8_t *)buf, len) != HAL_OK)
    {
        return false;
    }
    s_busy = true;
    g_sh1106.busy = 1U;
    g_sh1106.transfers++;
    return true;
}

/*
 * HAL_I2C_Master_Transmit_DMA() spin-waits (up to 25 ms) for the BUSY flag
 * to clear. That wait would hold the UI task and, on a stuck bus, starve
 * every lower-priority task. Check the flag first: if the peripheral still
 * reports BUSY, defer the start to the next UI wake-up (nothing has been
 * consumed yet). A bus that stays busy longer than the transfer timeout is
 * treated as a fault so the normal bus-clear recovery runs.
 */
static bool DirtyAny(void)
{
    uint8_t a, b;

    for (uint8_t p = 0U; p < SH1106_PAGES; p++)
    {
        if (PageSpan(p, &a, &b)) { return true; }
    }
    return false;
}

static uint32_t s_busy_since_ms;
static bool     s_busy_waiting;

static bool BusDeferred(uint32_t now_ms)
{
    if (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) == RESET)
    {
        s_busy_waiting = false;
        return false;
    }
    if (!s_busy_waiting)
    {
        s_busy_waiting = true;
        s_busy_since_ms = now_ms;
    }
    else if ((uint32_t)(now_ms - s_busy_since_ms) > APP_DISPLAY_XFER_TIMEOUT_MS)
    {
        s_busy_waiting = false;
        g_sh1106.timeouts++;
        Fail(now_ms);
    }
    return true;
}

void SH1106_Service(uint32_t now_ms)
{
    uint8_t x0, x1;

    /* ---- not ready: timed recovery with exponential back-off ---- */
    if (!s_ready)
    {
        if ((int32_t)(now_ms - s_next_try_ms) >= 0)
        {
            if (Recover())
            {
                s_ready = true;
                g_sh1106.ready = 1U;
                g_sh1106.backoff_ms = 0U;
            }
            else
            {
                uint32_t b = g_sh1106.backoff_ms * 2U;
                if (b < APP_DISPLAY_RECOVERY_MIN_MS) { b = APP_DISPLAY_RECOVERY_MIN_MS; }
                if (b > APP_DISPLAY_RECOVERY_MAX_MS) { b = APP_DISPLAY_RECOVERY_MAX_MS; }
                g_sh1106.backoff_ms = b;
                s_next_try_ms = now_ms + b;
                Diag_LogError(DIAG_ERR_DISPLAY_RECOVERY, now_ms);
            }
        }
        return;
    }

    /* ---- transfer in flight ---- */
    if (s_busy)
    {
        if (s_err != 0U)
        {
            Fail(now_ms);
            return;
        }
        if (s_done != 0U)
        {
            uint32_t d = (uint32_t)(Diag_Now_us() - s_xfer_start_us);

            g_sh1106.last_xfer_us = d;
            if (d > g_sh1106.max_xfer_us) { g_sh1106.max_xfer_us = d; }

            if (s_xfer_kind == XFER_PAGE)
            {
                (void)memcpy(&s_shadow[((uint32_t)s_xfer_page * SH1106_WIDTH) + s_xfer_x0],
                             &s_tx[PAGE_HDR], s_xfer_len);
                s_force[s_xfer_page] = 0U;
                g_sh1106.bytes_sent += s_xfer_len;
            }
            s_busy = false;
            g_sh1106.busy = 0U;
            g_sh1106.backoff_ms = 0U;
        }
        else if ((uint32_t)(now_ms - s_xfer_start_ms) > APP_DISPLAY_XFER_TIMEOUT_MS)
        {
            g_sh1106.timeouts++;
            Fail(now_ms);
            return;
        }
        else
        {
            return;
        }
    }

    /* ---- idle: queued settings first, then the next dirty span ---- */
    if ((s_power_pending || s_contrast_pending || DirtyAny()) && BusDeferred(now_ms))
    {
        return;
    }
    if (s_power_pending)
    {
        s_cmd[0] = 0x00U; s_cmd[1] = s_power_on ? 0xAFU : 0xAEU;
        s_xfer_kind = XFER_CMD;
        s_power_pending = false;
        if (!StartTransfer(s_cmd, 2U, now_ms)) { Fail(now_ms); }
        return;
    }
    if (s_contrast_pending)
    {
        s_cmd[0] = 0x00U; s_cmd[1] = 0x81U; s_cmd[2] = s_contrast;
        s_xfer_kind = XFER_CMD;
        s_contrast_pending = false;
        if (!StartTransfer(s_cmd, 3U, now_ms)) { Fail(now_ms); }
        return;
    }

    for (uint8_t i = 0U; i < SH1106_PAGES; i++)
    {
        uint8_t p = (uint8_t)((s_next_page + i) % SH1106_PAGES);

        if (PageSpan(p, &x0, &x1))
        {
            BuildPage(p, x0, x1);
            s_next_page = (uint8_t)((p + 1U) % SH1106_PAGES);
            s_had_work = true;
            if (!StartTransfer(s_tx, (uint16_t)(PAGE_HDR + s_xfer_len), now_ms))
            {
                Fail(now_ms);
            }
            return;
        }
    }

    if (s_had_work)                 /* panel just caught up with the framebuffer */
    {
        s_had_work = false;
        g_sh1106.frames_complete++;
    }
}

#endif /* HOST_TEST */
