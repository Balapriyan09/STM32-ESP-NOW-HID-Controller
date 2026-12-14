/*
 * board_inputs.c - configures the keypad / encoder / button / switch pins from the tables in
 * board/board_pins.h. Runs once from App_Init(), after MX_GPIO_Init(), so editing board_pins.h is
 * enough to move a signal to another pin (no hand-written GPIO code to keep in sync).
 */
#include "board_inputs.h"
#include "board_pins.h"

const BoardPin g_board_inputs[] =
{
    { MATRIX_ROW0_GPIO_Port, MATRIX_ROW0_Pin, BPIN_ROW, 0U },
    { MATRIX_ROW1_GPIO_Port, MATRIX_ROW1_Pin, BPIN_ROW, 1U },
    { MATRIX_ROW2_GPIO_Port, MATRIX_ROW2_Pin, BPIN_ROW, 2U },
    { MATRIX_ROW3_GPIO_Port, MATRIX_ROW3_Pin, BPIN_ROW, 3U },
    { MATRIX_COL0_GPIO_Port, MATRIX_COL0_Pin, BPIN_COL, 0U },
    { MATRIX_COL1_GPIO_Port, MATRIX_COL1_Pin, BPIN_COL, 1U },
    { MATRIX_COL2_GPIO_Port, MATRIX_COL2_Pin, BPIN_COL, 2U },
    { ENC_A_GPIO_Port,       ENC_A_Pin,       BPIN_ENC_A, 0U },
    { ENC_B_GPIO_Port,       ENC_B_Pin,       BPIN_ENC_B, 0U },
    { BTN1_GPIO_Port,        BTN1_Pin,        BPIN_BUTTON, 0U },
    { BTN2_GPIO_Port,        BTN2_Pin,        BPIN_BUTTON, 1U },
#if BOARD_EXTRA_SWITCHES_PRESENT
    { SW7_GPIO_Port,         SW7_Pin,         BPIN_SWITCH, 0U },
    { SW8_GPIO_Port,         SW8_Pin,         BPIN_SWITCH, 1U },
#endif
};
const uint8_t g_board_input_count = (uint8_t)(sizeof(g_board_inputs) / sizeof(g_board_inputs[0]));

static void EnableClock(const GPIO_TypeDef *port)
{
    if (port == GPIOA)      { __HAL_RCC_GPIOA_CLK_ENABLE(); }
    else if (port == GPIOB) { __HAL_RCC_GPIOB_CLK_ENABLE(); }
    else if (port == GPIOC) { __HAL_RCC_GPIOC_CLK_ENABLE(); }
    else { /* GPIOH is not used for inputs */ }
}

void Board_InitInputs(void)
{
    for (uint8_t i = 0U; i < g_board_input_count; i++)
    {
        const BoardPin *b = &g_board_inputs[i];
        GPIO_InitTypeDef g = {0};

        EnableClock(b->port);

        if (b->role == (uint8_t)BPIN_ROW)
        {
            /* idle level high BEFORE the pin becomes an output: no glitch */
            HAL_GPIO_WritePin(b->port, b->pin, GPIO_PIN_SET);
            g.Mode = GPIO_MODE_OUTPUT_OD;
            g.Pull = GPIO_NOPULL;
        }
        else
        {
            /* PA15 / PB3 / PB4 come out of reset as JTAG pins: this releases them (SWD only) */
            g.Mode = GPIO_MODE_INPUT;
            g.Pull = GPIO_PULLUP;
        }
        g.Pin   = b->pin;
        g.Speed = GPIO_SPEED_FREQ_LOW;
        HAL_GPIO_Init(b->port, &g);
    }
}

void Board_PinName(const GPIO_TypeDef *port, uint16_t pin, char out[5])
{
    uint8_t n = 0U;

    while ((n < 15U) && (((uint32_t)pin >> n) & 1U) == 0U) { n++; }

    out[0] = 'P';
    out[1] = (port == GPIOA) ? 'A' : (port == GPIOB) ? 'B' : (port == GPIOC) ? 'C' : '?';
    if (n >= 10U) { out[2] = '1'; out[3] = (char)('0' + (n - 10U)); out[4] = '\0'; }
    else          { out[2] = (char)('0' + n); out[3] = '\0'; out[4] = '\0'; }
}
