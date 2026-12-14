/*
 * bluetooth_uart.c - see bluetooth_uart.h
 *
 * Register-level USART1 + DMA2 so that neither the HAL UART module (disabled in
 * stm32f4xx_hal_conf.h) nor any interrupt handler has to be added to the project.
 * Called only from the Bluetooth task.
 *
 * Register facts used here (RM0383, STM32F411):
 *   DMA2 stream 7, channel 4 = USART1_TX      DMA2 stream 2, channel 4 = USART1_RX
 *   LISR/LIFCR cover streams 0..3 (stream 2: FEIF 16, DMEIF 18, TEIF 19, HTIF 20, TCIF 21)
 *   HISR/HIFCR cover streams 4..7 (stream 7: FEIF 22, DMEIF 24, TEIF 25, HTIF 26, TCIF 27)
 *   USART_SR: ORE/NE/FE/PE are cleared by reading SR and then DR; TC is cleared by writing 0.
 *   USART_BRR (oversampling by 16) = fck / baud. Bluetooth link uses 921600 baud;
 *   this UART is enabled only in Bluetooth sessions, never in the RC data path.
 */
#include "bluetooth_uart.h"
#include "bluetooth_protocol.h"
#include "main.h"
#include <string.h>

#define BT_UART_TX_PORT   GPIOB
#define BT_UART_TX_PIN    GPIO_PIN_6
#define BT_UART_RX_PORT   GPIOB
#define BT_UART_RX_PIN    GPIO_PIN_7

#define BT_DMA_RX         DMA2_Stream2          /* USART1_RX, channel 4 */
#define BT_DMA_TX         DMA2_Stream7          /* USART1_TX, channel 4 */

/* 32-bit bus address of a RAM object (host tests override this: pointers are 64 bit there). */
#ifndef BT_ADDR32
#define BT_ADDR32(p)      ((uint32_t)(p))
#endif

/* Interrupt-flag masks. Flags are polled; no interrupt is enabled. */
#define RX_FLAGS_CLEAR    (0x3DU << 16)         /* LIFCR, stream 2: FE | DME | TE | HT | TC */
#define RX_TC_FLAG        (1UL << 21)           /* LISR  TCIF2     */
#define RX_ERR_FLAGS      ((1UL << 19) | (1UL << 18))   /* TEIF2 | DMEIF2 */
#define TX_FLAGS_CLEAR    (0x3DU << 22)         /* HIFCR, stream 7 */
#define TX_TC_FLAG        (1UL << 27)           /* HISR  TCIF7     */
#define TX_ERR_FLAGS      ((1UL << 25) | (1UL << 24))   /* TEIF7 | DMEIF7 */

typedef struct
{
    uint8_t type;
    uint8_t len;
    uint8_t payload[BT_PROTO_MAX_PAYLOAD];
} TxItem;

volatile BtUartStats g_bt_uart;

static uint8_t s_rx[BT_UART_RX_RING] __attribute__((aligned(4)));
static uint8_t s_tx[BT_PROTO_MAX_FRAME] __attribute__((aligned(4)));
static uint16_t s_rx_tail;
static uint8_t  s_tx_seq;
static bool     s_enabled;

/* TX state machine */
static TxItem   s_q[BT_UART_TXQ_DEPTH];
static uint8_t  s_q_head, s_q_count;
static uint8_t  s_joy[BT_PROTO_MAX_PAYLOAD];
static uint8_t  s_joy_len;
static uint8_t  s_joy_type = (uint8_t)BT_MSG_JOYSTICK_STATE;   /* stream frame type: JOYSTICK_STATE (BLE) or RC_CHANNELS (ESP-NOW) */
static bool     s_joy_valid;
static bool     s_tx_active;
static uint8_t  s_tx_len;                       /* bytes of the frame in s_tx                 */
static uint8_t  s_tx_tries;                     /* restarts of the frame in flight            */
static uint32_t s_tx_t0;                        /* HAL tick when the transfer started         */

static void DmaStopWait(DMA_Stream_TypeDef *s)
{
    uint32_t guard = 100000U;

    s->CR &= ~DMA_SxCR_EN;
    while (((s->CR & DMA_SxCR_EN) != 0U) && (guard-- != 0U)) { }
}

/* ------------------------------------------------------------------ */
/* RX DMA arming (used by Enable and after an RX DMA error)            */
/* ------------------------------------------------------------------ */

static void RxArm(void)
{
    DmaStopWait(BT_DMA_RX);
    DMA2->LIFCR = RX_FLAGS_CLEAR;
    BT_DMA_RX->PAR  = (uint32_t)&USART1->DR;
    BT_DMA_RX->M0AR = BT_ADDR32(s_rx);
    BT_DMA_RX->NDTR = BT_UART_RX_RING;
    BT_DMA_RX->FCR  = 0U;                                           /* direct mode */
    BT_DMA_RX->CR   = DMA_SxCR_CHSEL_2 | DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_PL_0;
    s_rx_tail = 0U;
    BT_DMA_RX->CR  |= DMA_SxCR_EN;
}

void BtUart_Enable(void)
{
    GPIO_InitTypeDef gi;
    uint32_t pclk;

    if (s_enabled) { return; }

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();

    (void)memset(&gi, 0, sizeof(gi));
    gi.Pin = BT_UART_TX_PIN;
    gi.Mode = GPIO_MODE_AF_PP;
    gi.Pull = GPIO_NOPULL;
    gi.Speed = GPIO_SPEED_FREQ_HIGH;
    gi.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(BT_UART_TX_PORT, &gi);

    gi.Pin = BT_UART_RX_PIN;
    gi.Pull = GPIO_PULLUP;                 /* idle-high even if the ESP32 is absent/unpowered */
    HAL_GPIO_Init(BT_UART_RX_PORT, &gi);

    /* USART1: 8N1, oversampling 16, DMA for both directions */
    USART1->CR1 = 0U;
    USART1->CR2 = 0U;
    pclk = HAL_RCC_GetPCLK2Freq();
    USART1->BRR = (pclk + (BT_UART_BAUD / 2UL)) / BT_UART_BAUD;
    USART1->CR3 = USART_CR3_DMAR | USART_CR3_DMAT;
    USART1->SR = 0U;

    /* TX: configured now, armed per frame (normal mode, memory -> peripheral) */
    DmaStopWait(BT_DMA_TX);
    DMA2->HIFCR = TX_FLAGS_CLEAR;
    BT_DMA_TX->PAR  = (uint32_t)&USART1->DR;
    BT_DMA_TX->FCR  = 0U;
    BT_DMA_TX->CR   = DMA_SxCR_CHSEL_2 | DMA_SxCR_MINC | DMA_SxCR_DIR_0;

    s_tx_seq = 0U;
    s_q_head = 0U; s_q_count = 0U; s_joy_valid = false; s_tx_active = false; s_tx_tries = 0U;
    (void)memset((void *)&g_bt_uart, 0, sizeof(g_bt_uart));

    RxArm();                                                        /* circular RX, always running */
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;

    s_enabled = true;
    g_bt_uart.enabled = 1U;
}

void BtUart_Disable(void)
{
    uint32_t t0;

    if (!s_enabled) { return; }

    /* Let queued frames and the last byte leave (bounded 10 ms), then drop the rest. */
    t0 = HAL_GetTick();
    while (((s_tx_active || (s_q_count != 0U)) ||
            ((USART1->SR & USART_SR_TC) == 0U)) && ((uint32_t)(HAL_GetTick() - t0) < 10U))
    {
        BtUart_Service();
    }
    g_bt_uart.tx_flush_discarded += (uint32_t)s_q_count + (s_joy_valid ? 1U : 0U);

    USART1->CR1 = 0U;
    USART1->CR3 = 0U;
    DmaStopWait(BT_DMA_RX);
    DmaStopWait(BT_DMA_TX);
    DMA2->LIFCR = RX_FLAGS_CLEAR;
    DMA2->HIFCR = TX_FLAGS_CLEAR;

    HAL_GPIO_DeInit(BT_UART_TX_PORT, BT_UART_TX_PIN);
    HAL_GPIO_DeInit(BT_UART_RX_PORT, BT_UART_RX_PIN);
    __HAL_RCC_USART1_CLK_DISABLE();

    s_q_count = 0U; s_joy_valid = false; s_tx_active = false;
    s_enabled = false;
    g_bt_uart.enabled = 0U;
}

bool BtUart_IsEnabled(void) { return s_enabled; }

/* ------------------------------------------------------------------ */
/* TX                                                                  */
/* ------------------------------------------------------------------ */

bool BtUart_TxBusy(void) { return s_tx_active; }

size_t BtUart_TxPending(void)
{
    return (size_t)s_q_count + (s_tx_active ? 1U : 0U);
}

/* (Re)start the DMA transfer of the frame already encoded in s_tx. */
static void TxArm(void)
{
    DmaStopWait(BT_DMA_TX);                           /* already idle: returns at once */
    DMA2->HIFCR = TX_FLAGS_CLEAR;
    USART1->SR = ~USART_SR_TC;                        /* clear TC only (RXNE written 1 = no effect) */
    BT_DMA_TX->M0AR = BT_ADDR32(s_tx);
    BT_DMA_TX->NDTR = (uint32_t)s_tx_len;
    BT_DMA_TX->CR  |= DMA_SxCR_EN;
    s_tx_t0 = HAL_GetTick();
    s_tx_active = true;
}

/* Control frames first (in order), then the newest joystick frame. Sequence numbers are taken
 * here, at the moment a frame really starts, so wire order == sequence order. */
static void TxStartNext(void)
{
    size_t n = 0U;

    if (s_q_count != 0U)
    {
        const TxItem *it = &s_q[s_q_head];

        n = BtProto_Encode(it->type, s_tx_seq, it->payload, it->len, s_tx, sizeof(s_tx));
        s_q_head = (uint8_t)((s_q_head + 1U) % BT_UART_TXQ_DEPTH);
        s_q_count--;
    }
    else if (s_joy_valid)
    {
        n = BtProto_Encode(s_joy_type, s_tx_seq, s_joy, s_joy_len,
                           s_tx, sizeof(s_tx));
        s_joy_valid = false;
    }
    else { return; }

    if (n == 0U) { g_bt_uart.tx_failed_frames++; return; }   /* cannot happen: validated on entry */

    s_tx_seq++;
    s_tx_len = (uint8_t)n;
    s_tx_tries = 0U;
    TxArm();
}

static void TxRetryOrDrop(void)
{
    DmaStopWait(BT_DMA_TX);
    DMA2->HIFCR = TX_FLAGS_CLEAR;
    if (s_tx_tries < BT_UART_TX_RETRIES)
    {
        s_tx_tries++;
        g_bt_uart.tx_retries++;
        TxArm();                                      /* same bytes, same sequence number */
    }
    else
    {
        g_bt_uart.tx_failed_frames++;
        s_tx_active = false;
    }
}

void BtUart_Service(void)
{
    if (!s_enabled) { return; }

    if (s_tx_active)
    {
        uint32_t hisr = DMA2->HISR;

        if ((hisr & TX_ERR_FLAGS) != 0U)
        {
            g_bt_uart.tx_dma_errors++;
            TxRetryOrDrop();
        }
        else if (((hisr & TX_TC_FLAG) != 0U) ||
                 (((BT_DMA_TX->CR & DMA_SxCR_EN) == 0U) && (BT_DMA_TX->NDTR == 0U)))
        {
            DMA2->HIFCR = TX_FLAGS_CLEAR;
            g_bt_uart.tx_frames++;
            g_bt_uart.tx_bytes += (uint32_t)s_tx_len;
            s_tx_active = false;
        }
        else if ((uint32_t)(HAL_GetTick() - s_tx_t0) >= BT_UART_TX_STUCK_MS)
        {
            g_bt_uart.tx_stuck_aborts++;
            TxRetryOrDrop();
        }
        else { /* still shifting out */ }
    }

    if (!s_tx_active) { TxStartNext(); }
}

bool BtUart_Send(uint8_t type, const uint8_t *payload, uint8_t len, uint8_t *seq_out)
{
    TxItem *it;
    uint8_t seq_now;
    bool immediate;

    if (!s_enabled) { return false; }
    if ((len > BT_PROTO_MAX_PAYLOAD) || ((len != 0U) && (payload == NULL))) { return false; }

    if (s_q_count >= BT_UART_TXQ_DEPTH)
    {
        g_bt_uart.tx_queue_overflows++;               /* never silent: caller sees false and retries */
        return false;
    }

    seq_now = s_tx_seq;
    immediate = (!s_tx_active) && (s_q_count == 0U);

    it = &s_q[(uint8_t)((s_q_head + s_q_count) % BT_UART_TXQ_DEPTH)];
    it->type = type;
    it->len = len;
    if (len != 0U) { (void)memcpy(it->payload, payload, len); }
    s_q_count++;
    g_bt_uart.tx_queued++;
    if ((uint32_t)s_q_count > g_bt_uart.tx_queue_peak) { g_bt_uart.tx_queue_peak = s_q_count; }

    BtUart_Service();                                 /* starts it now if the DMA is idle */

    if (immediate && (seq_out != NULL)) { *seq_out = seq_now; }
    return true;
}

bool BtUart_SendStream(uint8_t type, const uint8_t *payload, uint8_t len)
{
    if (!s_enabled) { return false; }
    if ((payload == NULL) || (len > BT_PROTO_MAX_PAYLOAD)) { return false; }

    if (s_joy_valid) { g_bt_uart.tx_busy_drops++; }   /* replaced before it left: stale data is not queued */
    (void)memcpy(s_joy, payload, len);
    s_joy_len = len;
    s_joy_type = type;
    s_joy_valid = true;

    BtUart_Service();
    return true;
}

bool BtUart_SendJoystick(const uint8_t *payload, uint8_t len)
{
    return BtUart_SendStream((uint8_t)BT_MSG_JOYSTICK_STATE, payload, len);   /* BLE path: unchanged behaviour */
}

/* ------------------------------------------------------------------ */
/* RX                                                                  */
/* ------------------------------------------------------------------ */

size_t BtUart_Read(uint8_t *dst, size_t cap)
{
    uint16_t head = 0U;
    size_t got = 0U;
    uint32_t lisr = 0U;
    uint32_t sr;

    if (!s_enabled || (dst == NULL)) { return 0U; }

    sr = USART1->SR;
    if ((sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) != 0U)
    {
        (void)USART1->DR;                             /* SR read + DR read clears the flags */
        g_bt_uart.rx_line_errors++;
        if ((sr & USART_SR_ORE) != 0U) { g_bt_uart.rx_overrun_errors++; }
        if ((sr & USART_SR_FE)  != 0U) { g_bt_uart.rx_framing_errors++; }
        if ((sr & USART_SR_NE)  != 0U) { g_bt_uart.rx_noise_errors++; }
    }

    /* Snapshot "wrapped?" and "write position" consistently: if the wrap flag changes between
     * the two reads the DMA wrapped in between, so read again (bounded: 3 tries). */
    for (uint32_t i = 0U; i < 3U; i++)
    {
        uint32_t before = DMA2->LISR & RX_TC_FLAG;
        uint32_t ndtr = BT_DMA_RX->NDTR;

        head = (uint16_t)(BT_UART_RX_RING - (uint16_t)ndtr);
        if (head >= BT_UART_RX_RING) { head = 0U; }
        lisr = DMA2->LISR;
        if ((lisr & RX_TC_FLAG) == before) { break; }
    }

    if ((lisr & RX_ERR_FLAGS) != 0U)
    {
        g_bt_uart.rx_dma_errors++;
        RxArm();                                      /* ring restarted: the parser resynchronises */
        return 0U;
    }

    if ((lisr & RX_TC_FLAG) != 0U)
    {
        DMA2->LIFCR = RX_TC_FLAG;
        if (head >= s_rx_tail)
        {
            /* the DMA lapped us: oldest data is gone. Skip to the oldest byte still valid. */
            g_bt_uart.rx_ring_overruns++;
            s_rx_tail = head;
        }
    }

    while ((s_rx_tail != head) && (got < cap))
    {
        dst[got++] = s_rx[s_rx_tail];
        s_rx_tail++;
        if (s_rx_tail >= BT_UART_RX_RING) { s_rx_tail = 0U; }
    }
    g_bt_uart.rx_bytes += (uint32_t)got;
    return got;
}
