/*
 * gpio_buttons.c - debounce by candidate-state + tick timestamp.
 * Active low (pull-ups). No delays, no critical sections.
 */
#include "gpio_buttons.h"
#include <string.h>

#ifndef HOST_TEST
#include "main.h"
#include "board_pins.h"
#include "board_config.h"
#endif

void Buttons_StateInit(Button_State *s, uint8_t count)
{
    (void)memset(s, 0, sizeof(*s));
    s->count = (count > GPIO_BTN_MAX) ? (uint8_t)GPIO_BTN_MAX : count;
}

uint8_t Buttons_Feed(Button_State *s, uint8_t pressed_mask, uint32_t now_ms,
                     Button_Event *ev, uint8_t max_events)
{
    uint8_t n = 0U;

    for (uint8_t i = 0U; i < s->count; i++)
    {
        Button_One *b = &s->b[i];
        bool raw = (pressed_mask & (1U << i)) != 0U;

        if (raw != b->cand)
        {
            b->cand = raw;
            b->since_ms = now_ms;
        }
        else if ((raw != b->stable) &&
                 ((uint32_t)(now_ms - b->since_ms) >= GPIO_BTN_DEBOUNCE_MS))
        {
            b->stable = raw;

            if (raw)
            {
                b->pressed_ms = now_ms;
                b->long_fired = false;
            }

            if (n < max_events)
            {
                ev[n].button = i;
                ev[n].type = raw ? (uint8_t)BTN_EVT_PRESS
                                 : (uint8_t)BTN_EVT_RELEASE;
                n++;
            }
        }

        if (b->stable && !b->long_fired &&
            ((uint32_t)(now_ms - b->pressed_ms) >= GPIO_BTN_LONG_MS))
        {
            b->long_fired = true;
            if (n < max_events)
            {
                ev[n].button = i;
                ev[n].type = (uint8_t)BTN_EVT_LONG;
                n++;
            }
        }
    }
    return n;
}

uint8_t Buttons_StableMask(const Button_State *s)
{
    uint8_t m = 0U;
    for (uint8_t i = 0U; i < s->count; i++)
    {
        if (s->b[i].stable) { m |= (uint8_t)(1U << i); }
    }
    return m;
}

#ifndef HOST_TEST

void Buttons_HwInit(void)
{
    /* pulled-up inputs configured by Board_InitInputs() */
}

uint8_t Buttons_ReadRaw(void)
{
    uint8_t m = 0U;

    if ((BTN1_GPIO_Port->IDR & BTN1_Pin) == 0U) { m |= 1U; }
    if ((BTN2_GPIO_Port->IDR & BTN2_Pin) == 0U) { m |= 2U; }
#if BOARD_EXTRA_SWITCHES_PRESENT
    if ((SW7_GPIO_Port->IDR & SW7_Pin) == 0U) { m |= 4U; }
    if ((SW8_GPIO_Port->IDR & SW8_Pin) == 0U) { m |= 8U; }
#endif
    return m;
}

#endif
