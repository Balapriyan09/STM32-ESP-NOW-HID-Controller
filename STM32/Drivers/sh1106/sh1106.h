/*
 * sh1106.h - SH1106 128x64 monochrome OLED driver (1.3", I2C1)
 *
 * Replaces the SSD1306 driver. Differences handled here:
 *  - SH1106 supports PAGE addressing only (no horizontal mode), so
 *    every page transfer starts with page/column commands.
 *  - RAM is 132 columns wide; visible window starts at column 2 on
 *    most 1.3" modules (BOARD_OLED_COLUMN_OFFSET).
 *  - DC-DC is enabled with 0xAD 0x8B (there is no 0x8D charge pump).
 *
 * Runtime flushing is asynchronous: one I2C DMA transfer per changed
 * page span, driven by SH1106_Service() from the UI task. Nothing in
 * this driver blocks after boot. Blocking calls (Init, FlushBlocking)
 * are for the boot sequence before the scheduler starts.
 *
 * Wire format of one page transfer (single I2C transaction):
 *   [0x80,0xB0|page][0x80,col_lo][0x80,col_hi][0x40, data...]
 * (Co=1 control bytes for the three commands, Co=0/D=1 for the data.)
 */
#ifndef SH1106_H
#define SH1106_H

#include <stdint.h>
#include <stdbool.h>

#define SH1106_WIDTH         128U
#define SH1106_HEIGHT        64U
#define SH1106_PAGES         (SH1106_HEIGHT / 8U)
#define SH1106_FB_SIZE       (SH1106_WIDTH * SH1106_PAGES)

typedef struct
{
    uint32_t frames_complete;    /* times the shadow caught up with fb   */
    uint32_t transfers;          /* I2C transactions started             */
    uint32_t bytes_sent;         /* payload bytes                        */
    uint32_t errors;             /* I2C errors + timeouts                */
    uint32_t timeouts;
    uint32_t recoveries_ok;
    uint32_t recovery_attempts;
    uint32_t last_xfer_us;       /* duration of last transfer            */
    uint32_t max_xfer_us;
    uint32_t last_error;         /* HAL_I2C_GetError() of last failure   */
    uint8_t  ready;
    uint8_t  busy;
    uint32_t backoff_ms;
    /* bring-up diagnostics (watch in the debugger when the panel stays dark) */
    uint8_t  addr7;              /* 7-bit address that ACKed (0 = nobody answered) */
    uint8_t  init_attempts;      /* tries used by the last SH1106_Init()           */
    uint8_t  bus_sda_low;        /* SDA was held low at start (bus was reset)      */
    uint8_t  bus_scl_low;        /* SCL was held low at start (bus was reset)      */
    uint32_t init_i2c_error;     /* HAL_I2C_GetError() of the last failed init try */
} SH1106_Stats;

extern volatile SH1106_Stats g_sh1106;

/* ---- lifecycle ---- */
bool SH1106_Init(void);             /* blocking, boot only                */
bool SH1106_FlushBlocking(void);    /* blocking, boot only                */
bool SH1106_IsReady(void);
bool SH1106_IsBusy(void);

/* Task context: advance the async state machine (never waits).
 * Handles completion, timeouts, error recovery with back-off. */
void SH1106_Service(uint32_t now_ms);

/* Called from ISR context when a transfer finished / failed. */
typedef void (*SH1106_NotifyFn)(void);
void SH1106_SetNotify(SH1106_NotifyFn fn);
void SH1106_OnTxComplete(void);
void SH1106_OnError(void);

/* ---- settings (queued, applied by Service) ---- */
void SH1106_SetContrast(uint8_t contrast);
void SH1106_SetPower(bool on);

/* ---- framebuffer drawing (no I2C) ---- */
void SH1106_Clear(void);
void SH1106_SetPixel(int16_t x, int16_t y, bool on);
void SH1106_FillRect(int16_t x, int16_t y, int16_t w, int16_t h, bool on);
void SH1106_DrawRect(int16_t x, int16_t y, int16_t w, int16_t h);
void SH1106_HLine(int16_t x, int16_t y, int16_t w, bool on);
void SH1106_VLine(int16_t x, int16_t y, int16_t h, bool on);

/* 5x7 font in a 6x8 cell. scale 1 is the fast path; invert draws light
 * text on a filled cell. Returns the x advance in pixels. */
int16_t SH1106_DrawChar(int16_t x, int16_t y, char c, uint8_t scale, bool invert);
int16_t SH1106_DrawString(int16_t x, int16_t y, const char *s,
                          uint8_t scale, bool invert);
/* 8-pixel-high column bitmap (bit0 = top), w columns. */
void SH1106_DrawIcon8(int16_t x, int16_t y, uint8_t w,
                      const uint8_t *cols, bool invert);

/* Legacy-style text cursor helpers used by simple pages. */
void SH1106_SetCursor(uint8_t x, uint8_t y);
void SH1106_WriteString(const char *s);

/* Access for tests / diagnostics */
const uint8_t *SH1106_Framebuffer(void);

#endif
