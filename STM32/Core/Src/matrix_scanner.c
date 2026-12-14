/*
 * matrix_scanner.c
 *
 * Pipeline (per Matrix_Scan call, ~1 ms):
 *   1. read columns   (row r has been low for a whole tick: settled)
 *   2. release row r  (BSRR set -> Hi-Z, open drain)
 *   3. drive row r+1 low
 * A frame (4 rows) therefore takes 4 ticks. Execution is a handful of
 * register accesses (< 2 us at 84 MHz); no delays, no critical section.
 *
 * Ghosting: without diodes, three pressed keys on the corners of a
 * rectangle make the fourth corner read as pressed. A rectangle with
 * all four corners visible is therefore ambiguous. Keys inside an
 * ambiguous rectangle that were NOT already stably pressed are not
 * accepted as new presses until the ambiguity clears (suppressed).
 * Existing presses/releases are unaffected. Per-key diodes remove the
 * limitation completely.
 */
#include "matrix_scanner.h"
#include <string.h>

#include "board_keymap.h"

#ifndef HOST_TEST
#include "main.h"
#include "board_pins.h"
#include "pin_debug.h"
#endif

static const uint8_t s_keymap[MATRIX_NKEYS] = BOARD_MATRIX_KEYMAP;

bool Matrix_KeymapValid(void)
{
    uint16_t seen = 0U;

    for (uint8_t i = 0U; i < MATRIX_NKEYS; i++)
    {
        if (s_keymap[i] >= MATRIX_NKEYS) { return false; }
        seen |= (uint16_t)(1U << s_keymap[i]);
    }
    return seen == 0x0FFFU;
}

/* An invalid table (not a permutation) falls back to identity: never duplicate ids. */
uint8_t Matrix_MapKey(uint8_t pos)
{
    return ((pos < MATRIX_NKEYS) && Matrix_KeymapValid()) ? s_keymap[pos] : pos;
}

void Matrix_MapEvents(Matrix_Event *ev, uint8_t n)
{
    for (uint8_t i = 0U; i < n; i++) { ev[i].key = Matrix_MapKey(ev[i].key); }
}

void Matrix_StateInit(Matrix_State *m)
{
    (void)memset(m, 0, sizeof(*m));
}

static uint16_t GhostMask(const uint8_t raw[MATRIX_NROWS])
{
    uint16_t amb = 0U;

    for (uint8_t r1 = 0U; r1 < MATRIX_NROWS; r1++)
    {
        for (uint8_t r2 = (uint8_t)(r1 + 1U); r2 < MATRIX_NROWS; r2++)
        {
            uint8_t common = (uint8_t)(raw[r1] & raw[r2]);

            /* two or more shared pressed columns => rectangle */
            if ((common & (uint8_t)(common - 1U)) != 0U)
            {
                for (uint8_t c = 0U; c < MATRIX_NCOLS; c++)
                {
                    if ((common & (1U << c)) != 0U)
                    {
                        amb |= (uint16_t)(1U << ((r1 * MATRIX_NCOLS) + c));
                        amb |= (uint16_t)(1U << ((r2 * MATRIX_NCOLS) + c));
                    }
                }
            }
        }
    }
    return amb;
}

uint8_t Matrix_Feed(Matrix_State *m, uint8_t row, uint8_t cols_pressed,
                    uint32_t now_ms, Matrix_Event *ev, uint8_t max_events)
{
    uint8_t n = 0U;
    uint16_t raw = 0U;
    uint16_t amb;

    if (row >= MATRIX_NROWS) { return 0U; }

    m->raw_row[row] = (uint8_t)(cols_pressed & 0x07U);

    if (row != (MATRIX_NROWS - 1U)) { return 0U; }     /* frame incomplete */

    m->frames++;

    for (uint8_t r = 0U; r < MATRIX_NROWS; r++)
    {
        raw |= (uint16_t)((uint16_t)m->raw_row[r] << (r * MATRIX_NCOLS));
    }

    amb = GhostMask(m->raw_row);

    if (!m->primed)
    {
        /* Keys already down at power-up are not reported as presses. */
        m->stable = (uint16_t)(raw & (uint16_t)~amb);
        m->cand   = m->stable;
        m->primed = true;
        return 0U;
    }

    for (uint8_t k = 0U; k < MATRIX_NKEYS; k++)
    {
        uint16_t bit = (uint16_t)(1U << k);
        bool want = (raw & bit) != 0U;
        bool st   = (m->stable & bit) != 0U;
        bool cand = (m->cand & bit) != 0U;

        /* Ambiguous new press: ignore until resolved. */
        if (want && !st && ((amb & bit) != 0U))
        {
            m->ghost_suppressed++;
            want = false;
        }

        if (want != cand)
        {
            if (want) { m->cand |= bit; } else { m->cand &= (uint16_t)~bit; }
            m->since_ms[k] = now_ms;
        }
        else if ((want != st) &&
                 ((uint32_t)(now_ms - m->since_ms[k]) >= MATRIX_DEBOUNCE_MS))
        {
            if (want) { m->stable |= bit; } else { m->stable &= (uint16_t)~bit; }

            if (n < max_events)
            {
                ev[n].key  = k;
                ev[n].type = want ? (uint8_t)KEY_EVT_PRESS
                                  : (uint8_t)KEY_EVT_RELEASE;
                n++;
            }
        }
    }

    return n;
}

#ifndef HOST_TEST

#define PIN_PRESSED(ref)  (((ref).port->IDR & (ref).pin) == 0U)

typedef struct { GPIO_TypeDef *port; uint16_t pin; } PinRef;

static const PinRef s_row[MATRIX_NROWS] =
{
    { MATRIX_ROW0_GPIO_Port, MATRIX_ROW0_Pin }, { MATRIX_ROW1_GPIO_Port, MATRIX_ROW1_Pin },
    { MATRIX_ROW2_GPIO_Port, MATRIX_ROW2_Pin }, { MATRIX_ROW3_GPIO_Port, MATRIX_ROW3_Pin }
};

static const PinRef s_col[MATRIX_NCOLS] =
{
    { MATRIX_COL0_GPIO_Port, MATRIX_COL0_Pin }, { MATRIX_COL1_GPIO_Port, MATRIX_COL1_Pin },
    { MATRIX_COL2_GPIO_Port, MATRIX_COL2_Pin }
};

static inline void RowRelease(uint8_t r)
{
    s_row[r].port->BSRR = s_row[r].pin;                      /* Hi-Z */
}

static inline void RowDrive(uint8_t r)
{
    s_row[r].port->BSRR = ((uint32_t)s_row[r].pin) << 16;    /* low  */
}

void Matrix_HwInit(void)
{
    /* GPIO modes are configured by Board_InitInputs() (open-drain rows, pulled-up
     * columns). Start with all rows released, row 0 driven. */
    for (uint8_t r = 0U; r < MATRIX_NROWS; r++) { RowRelease(r); }
    RowDrive(0U);
}

uint8_t Matrix_Scan(Matrix_State *m, uint32_t now_ms,
                    Matrix_Event *ev, uint8_t max_events)
{
    uint8_t r = m->active_row;
    uint8_t cols = 0U;
    uint8_t n;

    for (uint8_t c = 0U; c < MATRIX_NCOLS; c++)
    {
        if (PIN_PRESSED(s_col[c])) { cols |= (uint8_t)(1U << c); }
    }

    RowRelease(r);
    m->active_row = (uint8_t)((r + 1U) % MATRIX_NROWS);
    RowDrive(m->active_row);

    PinDebug_MatrixRaw(r, cols);

    n = Matrix_Feed(m, r, cols, now_ms, ev, max_events);

    for (uint8_t i = 0U; i < n; i++)
    {
        uint8_t pos = ev[i].key;
        bool down = (ev[i].type == (uint8_t)KEY_EVT_PRESS);

        ev[i].key = Matrix_MapKey(pos);
        PinDebug_OnKey(pos, ev[i].key, down, m->stable);
    }
    return n;
}

#endif /* !HOST_TEST */
