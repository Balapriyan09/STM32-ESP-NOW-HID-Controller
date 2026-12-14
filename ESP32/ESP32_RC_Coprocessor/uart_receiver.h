// uart_receiver.h - UART2 link to the STM32 (Arduino target only). Non-blocking.
//   ESP32 GPIO16 (RX2) <- STM32 PB6 (USART1_TX)
//   ESP32 GPIO17 (TX2) -> STM32 PB7 (USART1_RX)        921600 8N1, 3.3 V logic, common GND
// Pins / baud rate are set in app_config.h (WROVER modules use GPIO16/17 for PSRAM: pick other pins there).
#pragma once
#include <Arduino.h>
#include "app_config.h"
#include "protocol_parser.h"
#include "connection_manager.h"

class UartReceiver : public LinkOps {
 public:
  void begin();
  // Drain the UART into the parser and hand every valid frame to 'handler'. Never blocks.
  template <typename F> void poll(F handler) {
    uint8_t buf[64];
    int avail;
    int guard = 4;                                   // bounded work per loop pass
    while ((avail = serial_available()) > 0 && guard--) {
      size_t n = serial_read(buf, avail < (int)sizeof(buf) ? (size_t)avail : sizeof(buf));
      const uint8_t *p = buf;
      while (n) {
        size_t k = parser_.write(p, n); p += k; n -= k;
        btp::Frame f;
        while (parser_.next(f)) handler(f);
      }
    }
  }
  bool send(uint8_t type, const uint8_t *payload, uint8_t len) override;
  btp::Parser &parser() { return parser_; }
  uint32_t txFrames = 0, txDropped = 0;
 private:
  int serial_available();
  size_t serial_read(uint8_t *dst, size_t n);
  btp::Parser parser_;
  uint8_t txSeq_ = 0;
};
