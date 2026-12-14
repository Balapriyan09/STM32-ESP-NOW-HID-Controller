/*
 * bluetooth_uart.h - USART1 (PB6 TX / PB7 RX) + DMA link to the ESP32.
 *
 * v3 changes (RC_Firmware_Hybrid_v3):
 *   - TX is a non-blocking staged state machine with a small PRIORITY QUEUE for control
 *     frames (HELLO / ENTER / EXIT / RELEASE_ALL / HEARTBEAT). Control frames are never
 *     dropped because the DMA is busy: they wait in the queue and go out in order, one
 *     DMA transfer at a time. Sequence numbers are assigned when a frame actually starts
 *     on the wire, so the wire order and the sequence order are always identical.
 *   - Joystick frames use a single "latest wins" slot. They are only started when the control
 *     queue is empty, so joystick traffic can never delay a shutdown command, and a stale
 *     joystick frame is overwritten instead of queued.
 *   - A DMA transfer error is retried (same frame, same sequence number); a transfer that does
 *     not finish within BT_UART_TX_STUCK_MS is aborted and retried.
 *   - RX ring 512 bytes (circular DMA; burst margin at 921600 baud); the wrap check no longer
 *     races with the DMA; USART ORE/FE/NE and DMA errors are counted separately and the
 *     DMA is re-armed after a transfer error.
 *
 * Design rules (RC latency protection, unchanged):
 *   - NO interrupts are used at all: not USART1, not DMA2. Nothing here can preempt
 *     the radio / ADC / control path. Everything is polled from the Bluetooth task.
 *   - In RC mode the peripheral is NOT configured: USART1 clock gated, PB6/PB7 left in
 *     their reset state. BtUart_Enable() / BtUart_Disable() bracket a Bluetooth session
 *     (and the short start-up synchronisation, see operating_mode.h).
 *   - All functions must be called from ONE task (the Bluetooth task).
 *
 * Pins (USART1 AF7):  PB6 TX -> ESP32 GPIO16 (RX2),  PB7 RX <- ESP32 GPIO17 (TX2),  921600 8N1
 * DMA: DMA2_Stream7 ch4 = USART1_TX (normal), DMA2_Stream2 ch4 = USART1_RX (circular).
 * UART ownership: this module only. The HAL UART module is disabled in stm32f4xx_hal_conf.h,
 * there is no huart1, no HAL_UART_MspInit()/MspDeInit() and no USART1/DMA2 IRQ handler.
 */
#ifndef BLUETOOTH_UART_H
#define BLUETOOTH_UART_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define BT_UART_BAUD          921600UL
#define BT_UART_RX_RING       512U         /* <= 65535; DMA circular RX ring, ample burst margin at 921600 baud */
#define BT_UART_TXQ_DEPTH     6U           /* queued control frames (ENTER/EXIT/RELEASE/HELLO/HB) */
#define BT_UART_TX_STUCK_MS   2U           /* >5x the 31-byte worst-case wire time at 921600 baud */
#define BT_UART_TX_RETRIES    3U           /* DMA error / stuck: restarts of the same frame       */

typedef struct
{
    uint8_t  enabled;
    uint32_t tx_frames;            /* frames completed on the wire                                  */
    uint32_t tx_bytes;
    uint32_t tx_busy_drops;        /* joystick frames overwritten in the slot before they went out  */
    uint32_t tx_queued;            /* control frames accepted into the queue                        */
    uint32_t tx_queue_overflows;   /* control frame REFUSED because the queue was full (caller retries) */
    uint32_t tx_queue_peak;        /* deepest queue seen                                            */
    uint32_t tx_dma_errors;        /* DMA transfer/direct-mode error flags on the TX stream         */
    uint32_t tx_stuck_aborts;      /* transfer aborted after BT_UART_TX_STUCK_MS                    */
    uint32_t tx_retries;           /* frame restarts after an error/stuck transfer                  */
    uint32_t tx_failed_frames;     /* frame given up after BT_UART_TX_RETRIES restarts              */
    uint32_t tx_flush_discarded;   /* frames still queued when the UART was disabled                */
    uint32_t rx_bytes;
    uint32_t rx_line_errors;       /* ORE + FE + NE + PE events (sum of the four below)             */
    uint32_t rx_overrun_errors;    /* USART ORE                                                     */
    uint32_t rx_framing_errors;    /* USART FE                                                      */
    uint32_t rx_noise_errors;      /* USART NE                                                      */
    uint32_t rx_dma_errors;        /* DMA error on the RX stream: ring re-armed                     */
    uint32_t rx_ring_overruns;     /* poll came too late: ring wrapped (data lost, parser resyncs)  */
} BtUartStats;

extern volatile BtUartStats g_bt_uart;

void BtUart_Enable(void);
void BtUart_Disable(void);
bool BtUart_IsEnabled(void);

/* Queue one CONTROL frame (never dropped for a busy DMA). Returns false only if the UART is
 * disabled, the arguments are invalid, or the queue is full (counted in tx_queue_overflows);
 * the caller keeps its own retry/deadline. seq_out is filled with the sequence number only if
 * the frame started immediately (otherwise the number is assigned later); it may be NULL. */
bool BtUart_Send(uint8_t type, const uint8_t *payload, uint8_t len, uint8_t *seq_out);

/* Joystick stream: best effort, latest wins. Always accepted while enabled (the previous
 * unsent joystick frame, if any, is replaced). Started only when no control frame waits. */
bool BtUart_SendJoystick(const uint8_t *payload, uint8_t len);
/* Same "latest wins" slot with an explicit frame type (RC_CHANNELS for the ESP-NOW session). */
bool BtUart_SendStream(uint8_t type, const uint8_t *payload, uint8_t len);

/* Advance the TX state machine: finish a completed DMA transfer, detect errors / stuck
 * transfers, start the next frame. Never blocks. Call every Bluetooth-task pass. */
void BtUart_Service(void);

bool   BtUart_TxBusy(void);        /* a DMA transfer is in flight                         */
size_t BtUart_TxPending(void);     /* queued control frames (+ the one in flight)         */

/* Copy up to cap received bytes out of the DMA ring. Never blocks. */
size_t BtUart_Read(uint8_t *dst, size_t cap);

#endif /* BLUETOOTH_UART_H */
