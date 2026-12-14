/*
 * matrix_scanner.h - 4x3 keypad, non-blocking, ghost-aware
 *
 * Rows (PB12..PB15) are open-drain outputs: the active row is pulled
 * low, the others float (Hi-Z), so simultaneous key presses can never
 * short two driven outputs. Columns (PA12, PA15, PB3) are inputs with
 * pull-ups. One row is serviced per call, the electrical settling
 * time is the call interval (no busy waits).
 *
 * The pure core works with scan POSITIONS (row * 3 + col); the hardware layer translates them to
 * key ids K1..K12 with BOARD_MATRIX_KEYMAP (identity by default).
 */
#ifndef MATRIX_SCANNER_H
#define MATRIX_SCANNER_H

#include <stdint.h>
#include <stdbool.h>

#define MATRIX_NROWS            4U
#define MATRIX_NCOLS            3U
#define MATRIX_NKEYS            12U
#define MATRIX_DEBOUNCE_MS      14U

typedef enum { KEY_EVT_PRESS = 0, KEY_EVT_RELEASE } Matrix_EventType;

typedef struct
{
    uint8_t  key;               /* 0..11 */
    uint8_t  type;              /* Matrix_EventType */
} Matrix_Event;

typedef struct
{
    uint16_t stable;                       /* debounced, bit k = pressed */
    uint16_t cand;                         /* candidate state            */
    uint32_t since_ms[MATRIX_NKEYS];       /* candidate start time       */
    uint8_t  raw_row[MATRIX_NROWS];        /* pressed column bits / row  */
    uint8_t  active_row;
    bool     primed;
    uint32_t ghost_suppressed;             /* diagnostics counter        */
    uint32_t frames;
} Matrix_State;

void Matrix_StateInit(Matrix_State *m);

/* Key numbering (board/board_keymap.h): scan position row*3+col -> key id K1..K12 (0..11). */
uint8_t Matrix_MapKey(uint8_t pos);
bool    Matrix_KeymapValid(void);              /* BOARD_MATRIX_KEYMAP is a permutation of 0..11 */
void    Matrix_MapEvents(Matrix_Event *ev, uint8_t n);   /* positions -> key ids, in place */

/*
 * Pure core: feed the column sample (bit c = pressed) taken while row
 * `row` was driven. When row == 3 a frame completes and the debounce /
 * ghost logic runs. Events (at most max_events) are appended; returns
 * the number written.
 */
uint8_t Matrix_Feed(Matrix_State *m, uint8_t row, uint8_t cols_pressed,
                    uint32_t now_ms, Matrix_Event *ev, uint8_t max_events);

/* Hardware layer (1 call per scan tick). */
void    Matrix_HwInit(void);
uint8_t Matrix_Scan(Matrix_State *m, uint32_t now_ms,
                    Matrix_Event *ev, uint8_t max_events);

#endif
