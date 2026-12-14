/*
 * pin_probe_hw.c - hardware side of the keypad wiring finder (see pin_probe.h).
 * Only used when the firmware is built with -DAPP_PIN_PROBE (Keys task).
 */
#include "pin_probe.h"
#include "board_inputs.h"
#include "main.h"

static const BoardPin *s_line[PROBE_MAX_PINS];
static uint8_t s_n;
static uint8_t s_drive;

void PinProbe_HwInit(void)
{
    char nm[5];

    s_n = 0U;
    for (uint8_t i = 0U; (i < g_board_input_count) && (s_n < PROBE_MAX_PINS); i++)
    {
        if ((g_board_inputs[i].role == (uint8_t)BPIN_ROW) || (g_board_inputs[i].role == (uint8_t)BPIN_COL))
        {
            s_line[s_n++] = &g_board_inputs[i];
        }
    }

    PinProbe_Init(&g_pin_probe, s_n);

    for (uint8_t i = 0U; i < s_n; i++)
    {
        GPIO_InitTypeDef g = {0};

        /* every line: open-drain output (idle high = Hi-Z) with pull-up. The input data
         * register still shows the real pin level, so a line can be driven AND read. */
        HAL_GPIO_WritePin(s_line[i]->port, s_line[i]->pin, GPIO_PIN_SET);
        g.Pin = s_line[i]->pin; g.Mode = GPIO_MODE_OUTPUT_OD;
        g.Pull = GPIO_PULLUP; g.Speed = GPIO_SPEED_FREQ_LOW;
        HAL_GPIO_Init(s_line[i]->port, &g);

        Board_PinName(s_line[i]->port, s_line[i]->pin, nm);
        PinProbe_SetName(&g_pin_probe, i, nm);
    }

    s_drive = 0U;
    s_line[0]->port->BSRR = ((uint32_t)s_line[0]->pin) << 16;
}

void PinProbe_HwStep(void)
{
    uint8_t low = 0U;

    for (uint8_t j = 0U; j < s_n; j++)
    {
        if ((j != s_drive) && ((s_line[j]->port->IDR & s_line[j]->pin) == 0U)) { low |= (uint8_t)(1U << j); }
    }

    PinProbe_Feed(&g_pin_probe, s_drive, low);

    s_line[s_drive]->port->BSRR = s_line[s_drive]->pin;                       /* release */
    s_drive = (uint8_t)((s_drive + 1U) % s_n);
    s_line[s_drive]->port->BSRR = ((uint32_t)s_line[s_drive]->pin) << 16;     /* drive low */
}
