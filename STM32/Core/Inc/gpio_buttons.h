/*
 * gpio_buttons.h - independent buttons / switches (PB4, PB5, PC14, PC15)
 * with debounce, press / release / long-press.
 * These are NOT part of the keypad matrix.
 */
#ifndef GPIO_BUTTONS_H
#define GPIO_BUTTONS_H

#include <stdint.h>
#include <stdbool.h>

#define GPIO_BTN_MAX            4U
#define GPIO_BTN_DEBOUNCE_MS    15U
#define GPIO_BTN_LONG_MS        800U

typedef enum { BTN_EVT_PRESS = 0, BTN_EVT_RELEASE, BTN_EVT_LONG } Button_EventType;

typedef struct
{
    uint8_t button;     /* 0 = PB4, 1 = PB5, 2 = PC14 (SW7), 3 = PC15 (SW8) */
    uint8_t type;       /* Button_EventType */
} Button_Event;

typedef struct
{
    bool     stable;
    bool     cand;
    bool     long_fired;
    uint32_t since_ms;
    uint32_t pressed_ms;
} Button_One;

typedef struct
{
    Button_One b[GPIO_BTN_MAX];
    uint8_t    count;
} Button_State;

void Buttons_StateInit(Button_State *s, uint8_t count);

/* Pure core: pressed_mask bit i = button i currently pressed (raw). */
uint8_t Buttons_Feed(Button_State *s, uint8_t pressed_mask, uint32_t now_ms,
                     Button_Event *ev, uint8_t max_events);

uint8_t Buttons_StableMask(const Button_State *s);

void    Buttons_HwInit(void);
uint8_t Buttons_ReadRaw(void);

#endif
