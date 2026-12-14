/*
 * board_tests.c - peripheral bring-up tests, see board_tests.h
 * Blocking code by design: only used when APP_TEST_MODE is defined.
 */
#include "board_tests.h"
#include "main.h"
#include "board_config.h"
#include "app_config.h"
#include "diag.h"
#include "sh1106.h"
#include "nrf24.h"
#include "radio_manager.h"
#include "rc_protocol.h"
#include "matrix_scanner.h"
#include "rotary_encoder.h"
#include "gpio_buttons.h"
#include "input_processor.h"
#include <string.h>

volatile BoardTestState g_board_test;

#define TEST_HALF   APP_ADC_SCANS_PER_HALF
static volatile uint16_t s_dma[2U * TEST_HALF * 7U];

/* ---- tiny formatting (no printf) ---- */
static char *Fu(char *d, uint32_t v)
{
    char t[11]; uint8_t n = 0U;
    do { t[n++] = (char)('0' + (v % 10U)); v /= 10U; } while (v != 0U);
    while (n != 0U) { *d++ = t[--n]; }
    return d;
}
static char *Fs(char *d, const char *s) { while (*s != '\0') { *d++ = *s++; } return d; }

static void Show(uint8_t line, const char *s)
{
    SH1106_FillRect(0, (int16_t)(line * 8), 128, 8, false);
    SH1106_DrawString(0, (int16_t)(line * 8), s, 1U, false);
}

static void Title(const char *s)
{
    SH1106_Clear();
    SH1106_FillRect(0, 0, 128, 8, true);
    SH1106_DrawString(2, 0, s, 1U, true);
}

static void Flush(void) { (void)SH1106_FlushBlocking(); }

static bool SkipPressed(void)
{
    return (BTN1_GPIO_Port->IDR & BTN1_Pin) == 0U;
}

static void WaitRelease(void)
{
    while (SkipPressed()) { HAL_Delay(10U); }
    HAL_Delay(30U);
}

/* ---------------- 1: ADC ---------------- */
static void TestAdc(void)
{
    char b[24]; char *p;
    static const char *const nm[7] = { "PA0 J1X", "PA1 J1Y", "PA2 J2X", "PA3 J2Y", "PA4 POT", "PB0 AX2", "PB1 BAT" };

    g_board_test.test_id = 1U;
    (void)memset((void *)s_dma, 0, sizeof(s_dma));
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_dma, 2U * TEST_HALF * 7U) != HAL_OK) { Title("ADC START FAIL"); Flush(); HAL_Delay(2000U); return; }
    (void)HAL_TIM_Base_Start(&htim3);

    while (!SkipPressed())
    {
        for (uint8_t c = 0U; c < 7U; c++)
        {
            uint32_t sum = 0U;
            for (uint8_t s = 0U; s < (2U * TEST_HALF); s++) { sum += s_dma[(s * 7U) + c]; }
            g_board_test.adc[c] = (uint16_t)(sum / (2U * TEST_HALF));
        }
        Title("TEST 1: ADC 7CH");
        for (uint8_t c = 0U; c < 7U; c++)
        {
            p = Fs(b, nm[c]); *p++ = ' '; p = Fu(p, g_board_test.adc[c]); *p = '\0';
            Show((uint8_t)(c + 1U), b);
        }
        Flush();
        HAL_Delay(150U);
    }
    (void)HAL_TIM_Base_Stop(&htim3);
    (void)HAL_ADC_Stop_DMA(&hadc1);
    WaitRelease();
}

/* ---------------- 2: nRF24 ---------------- */
static void TestRadio(void)
{
    char b[24]; char *p;
    uint8_t frame[RC_PROTOCOL_FRAME_SIZE];
    Control_State c = {0};
    uint16_t seq = 0U;

    g_board_test.test_id = 2U;

    /* CE pin: drive and read back the output data register */
    HAL_GPIO_WritePin(NRF24_CE_GPIO_Port, NRF24_CE_Pin, GPIO_PIN_SET);
    g_board_test.nrf_ce_ok = ((NRF24_CE_GPIO_Port->ODR & NRF24_CE_Pin) != 0U) ? 1U : 0U;
    HAL_GPIO_WritePin(NRF24_CE_GPIO_Port, NRF24_CE_Pin, GPIO_PIN_RESET);
    g_board_test.nrf_ce_ok &= ((NRF24_CE_GPIO_Port->ODR & NRF24_CE_Pin) == 0U) ? 1U : 0U;

    g_board_test.nrf_init_ok = RadioManager_Init() ? 1U : 0U;
    g_board_test.nrf_probe = g_board_test.nrf_init_ok ? RadioManager_Probe() : 0xFFU;

    while (!SkipPressed())
    {
        if (g_board_test.nrf_init_ok != 0U)
        {
            (void)RCProtocol_Encode(&c, seq++, frame, sizeof(frame));
            if (RadioManager_TryTransmit(frame, sizeof(frame)))
            {
                uint32_t t0 = HAL_GetTick();
                while (RadioManager_IsBusy() && ((HAL_GetTick() - t0) < 20U)) { (void)RadioManager_Service(false); }
                if (g_radio_debug.last_result == (uint8_t)RADIO_RESULT_SUCCESS) { g_board_test.nrf_tx_ok++; }
                else { g_board_test.nrf_tx_fail++; }
            }
        }
        g_board_test.nrf_irq_level = (HAL_GPIO_ReadPin(NRF24_IRQ_GPIO_Port, NRF24_IRQ_Pin) == GPIO_PIN_SET) ? 1U : 0U;

        Title("TEST 2: NRF24");
        p = Fs(b, "CE "); p = Fs(p, g_board_test.nrf_ce_ok ? "OK" : "FAIL"); *p = '\0'; Show(1U, b);
        p = Fs(b, "INIT "); p = Fs(p, g_board_test.nrf_init_ok ? "OK" : "FAIL"); *p = '\0'; Show(2U, b);
        p = Fs(b, "PROBE "); p = Fu(p, g_board_test.nrf_probe); *p = '\0'; Show(3U, b);
        p = Fs(b, "ACK "); p = Fu(p, g_board_test.nrf_tx_ok); *p = '\0'; Show(4U, b);
        p = Fs(b, "NOACK "); p = Fu(p, g_board_test.nrf_tx_fail); *p = '\0'; Show(5U, b);
        p = Fs(b, "IRQ PIN "); p = Fu(p, g_board_test.nrf_irq_level); *p = '\0'; Show(6U, b);
        Show(7U, "NO ACK = RX OFF/MISMATCH");
        Flush();
        HAL_Delay(100U);
    }
    WaitRelease();
}

/* ---------------- 3: matrix ---------------- */
static void TestMatrix(void)
{
    Matrix_State m;
    uint32_t last = 0U;

    g_board_test.test_id = 3U;
    Matrix_StateInit(&m);
    Matrix_HwInit();

    while (!SkipPressed())
    {
        Matrix_Event ev[4];
        uint32_t now = HAL_GetTick();
        (void)Matrix_Scan(&m, now, ev, 4U);
        g_board_test.keys = m.stable;
        HAL_Delay(1U);

        if ((now - last) > 100U)
        {
            last = now;
            Title("TEST 3: KEYPAD 4x3");
            for (uint8_t k = 0U; k < 12U; k++)
            {
                int16_t x = (int16_t)(20 + ((k % 3U) * 28));
                int16_t y = (int16_t)(14 + ((k / 3U) * 12));
                SH1106_DrawRect(x, y, 22, 10);
                if ((m.stable & (1U << k)) != 0U) { SH1106_FillRect((int16_t)(x + 2), (int16_t)(y + 2), 18, 6, true); }
            }
            Flush();
        }
    }
    WaitRelease();
}

/* ---------------- 4: encoder ---------------- */
static void TestEncoder(void)
{
    Rotary_State r;
    char b[24]; char *p;
    uint32_t last = 0U;

    g_board_test.test_id = 4U;
    g_board_test.enc_count = 0;
    Rotary_StateInit(&r);

    while (!SkipPressed())
    {
        g_board_test.enc_count += Rotary_Feed(&r, Rotary_ReadPins());
        HAL_Delay(1U);

        if ((HAL_GetTick() - last) > 100U)
        {
            int32_t v = g_board_test.enc_count;
            last = HAL_GetTick();
            Title("TEST 4: ENCODER");
            p = Fs(b, "COUNT "); if (v < 0) { *p++ = '-'; v = -v; } p = Fu(p, (uint32_t)v); *p = '\0';
            Show(3U, b);
            p = Fs(b, "A "); p = Fu(p, (Rotary_ReadPins() & 1U)); p = Fs(p, " B "); p = Fu(p, (Rotary_ReadPins() >> 1) & 1U); *p = '\0';
            Show(5U, b);
            Flush();
        }
    }
    WaitRelease();
}

/* ---------------- 5: buttons ---------------- */
static void TestButtons(void)
{
    Button_State s;
    char b[24]; char *p;
    uint32_t t0 = HAL_GetTick();
    uint32_t last = 0U;

    g_board_test.test_id = 5U;
    Buttons_StateInit(&s, (uint8_t)BOARD_BUTTON_COUNT);

    /* PB4 is also the "next test" key: ignore it for the first 700 ms */
    for (;;)
    {
        Button_Event ev[4];
        uint32_t now = HAL_GetTick();
        (void)Buttons_Feed(&s, Buttons_ReadRaw(), now, ev, 4U);
        g_board_test.buttons = Buttons_StableMask(&s);
        HAL_Delay(1U);

        if ((now - last) > 100U)
        {
            last = now;
            Title("TEST 5: BUTTONS");
            p = Fs(b, "PB4 "); p = Fs(p, (g_board_test.buttons & 1U) ? "PRESSED" : "released"); *p = '\0'; Show(2U, b);
            p = Fs(b, "PB5 "); p = Fs(p, (g_board_test.buttons & 2U) ? "PRESSED" : "released"); *p = '\0'; Show(4U, b);
            Show(7U, "HOLD PB5 = NEXT TEST");
            Flush();
        }
        if (((now - t0) > 700U) && ((BTN2_GPIO_Port->IDR & BTN2_Pin) == 0U) && (s.b[1].long_fired)) { break; }
    }
    while ((BTN2_GPIO_Port->IDR & BTN2_Pin) == 0U) { HAL_Delay(10U); }
}

/* ---------------- 6: display ---------------- */
static void TestDisplay(void)
{
    g_board_test.test_id = 6U;
    g_board_test.oled_ok = SH1106_IsReady() ? 1U : 0U;

    SH1106_Clear(); SH1106_FillRect(0, 0, 128, 64, true); Flush(); HAL_Delay(600U);
    SH1106_Clear();
    for (int16_t y = 0; y < 64; y++) { for (int16_t x = 0; x < 128; x++) { SH1106_SetPixel(x, y, (((x >> 2) + (y >> 2)) & 1) != 0); } }
    Flush(); HAL_Delay(600U);

    Title("TEST 6: SH1106");
    SH1106_DrawRect(0, 10, 128, 54);
    SH1106_DrawString(4, 14, "ABCDEFGHIJKLMNOPQRS", 1U, false);
    SH1106_DrawString(4, 24, "abcdefghijklmnopqrs", 1U, false);
    SH1106_DrawString(4, 34, "0123456789 +-*/=<>", 1U, false);
    SH1106_DrawString(4, 46, "BIG", 2U, false);
    SH1106_DrawString(60, 46, "INV", 1U, true);
    Flush();

    for (int32_t c = 255; (c >= 0) && !SkipPressed(); c -= 5)
    {
        uint8_t cmd[3] = { 0x00U, 0x81U, (uint8_t)c };
        (void)HAL_I2C_Master_Transmit(&hi2c1, (uint16_t)(BOARD_OLED_I2C_ADDR_7BIT << 1), cmd, 3U, 20U);
        HAL_Delay(30U);
    }
    SH1106_SetContrast(0xCFU);
    {
        uint8_t cmd[3] = { 0x00U, 0x81U, 0xCFU };
        (void)HAL_I2C_Master_Transmit(&hi2c1, (uint16_t)(BOARD_OLED_I2C_ADDR_7BIT << 1), cmd, 3U, 20U);
    }
    while (!SkipPressed()) { HAL_Delay(10U); }
    WaitRelease();
}

/* ---------------- 7: buzzer ---------------- */
static void TestBuzzer(void)
{
    g_board_test.test_id = 7U;
    Title("TEST 7: BUZZER"); Show(3U, "SWEEP 500-3000 HZ"); Flush();

    __HAL_TIM_SET_PRESCALER(&htim1, 83U);                 /* 1 MHz counter */
    (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);

    while (!SkipPressed())
    {
        for (uint32_t f = 500U; (f <= 3000U) && !SkipPressed(); f += 50U)
        {
            uint32_t per = 1000000UL / f;
            __HAL_TIM_SET_AUTORELOAD(&htim1, per - 1U);
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, per / 2U);
            HAL_Delay(40U);
        }
    }
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
    (void)HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
    WaitRelease();
}

void BoardTest_Run(void)
{
    (void)memset((void *)&g_board_test, 0, sizeof(g_board_test));

    (void)SH1106_Init();

    for (;;)
    {
#if BOARD_TEST_ID == 0
        TestAdc(); TestRadio(); TestMatrix(); TestEncoder(); TestButtons();
        TestDisplay(); TestBuzzer();
#elif BOARD_TEST_ID == 1
        TestAdc();
#elif BOARD_TEST_ID == 2
        TestRadio();
#elif BOARD_TEST_ID == 3
        TestMatrix();
#elif BOARD_TEST_ID == 4
        TestEncoder();
#elif BOARD_TEST_ID == 5
        TestButtons();
#elif BOARD_TEST_ID == 6
        TestDisplay();
#else
        TestBuzzer();
#endif
    }
}
