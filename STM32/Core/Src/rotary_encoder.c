/*
 * rotary_encoder.c - table driven quadrature decoder.
 * Tables follow the well known Buxton full-step / half-step design.
 */
#include "rotary_encoder.h"
#include <string.h>

#include "board_keymap.h"

#ifndef ROTARY_REVERSE
#define ROTARY_REVERSE BOARD_ENC_REVERSE
#endif

#ifndef HOST_TEST
#include "main.h"
#include "board_pins.h"
#endif

#define DIR_NONE 0x00U
#define DIR_CW   0x10U
#define DIR_CCW  0x20U

#ifndef ROTARY_HALF_STEP
#define ROTARY_HALF_STEP 0
#endif

#if ROTARY_HALF_STEP

#define R_START       0x0U
#define R_CCW_BEGIN   0x1U
#define R_CW_BEGIN    0x2U
#define R_START_M     0x3U
#define R_CW_BEGIN_M  0x4U
#define R_CCW_BEGIN_M 0x5U

static const uint8_t s_table[6][4] =
{
    { R_START_M,           R_CW_BEGIN,     R_CCW_BEGIN,  R_START },
    { R_START_M | DIR_CCW, R_START,        R_CCW_BEGIN,  R_START },
    { R_START_M | DIR_CW,  R_CW_BEGIN,     R_START,      R_START },
    { R_START_M,           R_CCW_BEGIN_M,  R_CW_BEGIN_M, R_START },
    { R_START_M,           R_START_M,      R_CW_BEGIN_M, R_START | DIR_CW },
    { R_START_M,           R_CCW_BEGIN_M,  R_START_M,    R_START | DIR_CCW }
};

#else

#define R_START     0x0U
#define R_CW_FINAL  0x1U
#define R_CW_BEGIN  0x2U
#define R_CW_NEXT   0x3U
#define R_CCW_BEGIN 0x4U
#define R_CCW_FINAL 0x5U
#define R_CCW_NEXT  0x6U

static const uint8_t s_table[7][4] =
{
    { R_START,    R_CW_BEGIN,  R_CCW_BEGIN, R_START },
    { R_CW_NEXT,  R_START,     R_CW_FINAL,  R_START | DIR_CW },
    { R_CW_NEXT,  R_CW_BEGIN,  R_START,     R_START },
    { R_CW_NEXT,  R_CW_BEGIN,  R_CW_FINAL,  R_START },
    { R_CCW_NEXT, R_START,     R_CCW_BEGIN, R_START },
    { R_CCW_NEXT, R_CCW_FINAL, R_START,     R_START | DIR_CCW },
    { R_CCW_NEXT, R_CCW_FINAL, R_CCW_BEGIN, R_START }
};

#endif

void Rotary_StateInit(Rotary_State *r)
{
    (void)memset(r, 0, sizeof(*r));
    r->state    = R_START;
    r->last_raw = 3U;
    r->filtered = 3U;
}

int8_t Rotary_Feed(Rotary_State *r, uint8_t pins)
{
    uint8_t out;

    pins &= 3U;

    if (!r->primed)
    {
        r->primed   = true;
        r->last_raw = pins;
        r->filtered = pins;
        return 0;
    }

    /* two-sample agreement filter */
    if (pins != r->last_raw)
    {
        r->last_raw = pins;
        return 0;
    }
    if (pins == r->filtered)
    {
        return 0;
    }
    r->filtered = pins;

    r->state = s_table[r->state & 0x0FU][pins];
    out = (uint8_t)(r->state & 0x30U);
    r->state &= 0x0FU;

#if defined(ROTARY_REVERSE) && ROTARY_REVERSE
    if (out == DIR_CW)  { return -1; }
    if (out == DIR_CCW) { return 1; }
#else
    if (out == DIR_CW)  { return 1; }
    if (out == DIR_CCW) { return -1; }
#endif
    return 0;
}

#ifndef HOST_TEST

void Rotary_HwInit(void)
{
    /* pins configured as pulled-up inputs by Board_InitInputs() */
}

uint8_t Rotary_ReadPins(void)
{
    uint8_t a = ((ENC_A_GPIO_Port->IDR & ENC_A_Pin) != 0U) ? 1U : 0U;
    uint8_t b = ((ENC_B_GPIO_Port->IDR & ENC_B_Pin) != 0U) ? 1U : 0U;
#if BOARD_ENC_SWAP_AB
    return (uint8_t)((a << 1) | b);
#else
    return (uint8_t)((b << 1) | a);
#endif
}

#endif
