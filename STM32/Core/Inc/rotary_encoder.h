/*
 * rotary_encoder.h - quadrature decoder (state table, polled)
 *
 * Sampled every 1 ms by the Keys task. A pin change is accepted only
 * when two consecutive samples agree (removes < 1 ms glitches); the
 * transition table rejects illegal / bouncing sequences. One count is
 * produced per detent.
 *
 * EC11-type encoders with 4 transitions per detent: default.
 * Encoders with 2 transitions per detent: build with
 * ROTARY_HALF_STEP=1.
 * Direction: build with ROTARY_REVERSE=1 to swap CW/CCW.
 */
#ifndef ROTARY_ENCODER_H
#define ROTARY_ENCODER_H

#include <stdint.h>
#include <stdbool.h>

typedef struct
{
    uint8_t state;
    uint8_t last_raw;      /* previous raw sample (2-bit)  */
    uint8_t filtered;      /* last accepted pin state      */
    bool    primed;
    uint32_t illegal;      /* rejected transitions counter */
} Rotary_State;

void Rotary_StateInit(Rotary_State *r);

/* Pure core. pins = (B << 1) | A, as logic levels (idle = 3, pull-ups).
 * Returns +1 (CW), -1 (CCW) or 0. */
int8_t Rotary_Feed(Rotary_State *r, uint8_t pins);

void   Rotary_HwInit(void);
uint8_t Rotary_ReadPins(void);

#endif
