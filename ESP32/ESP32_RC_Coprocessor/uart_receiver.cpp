#include "uart_receiver.h"

static HardwareSerial &link() { return Serial2; }

void UartReceiver::begin() {
  link().setRxBufferSize(2048);                      // burst headroom for the STM32 921600-baud stream
  link().begin(STM32_UART_BAUD, SERIAL_8N1, STM32_UART_RX_PIN, STM32_UART_TX_PIN);
}

int UartReceiver::serial_available() { return link().available(); }

size_t UartReceiver::serial_read(uint8_t *dst, size_t n) {
  // poll() already caps n to available(); use the non-blocking read overload so a
  // partially available UART burst never waits for Stream's read timeout.
  return link().read(dst, n);
}

bool UartReceiver::send(uint8_t type, const uint8_t *payload, uint8_t len) {
  uint8_t out[btp::MAX_FRAME];
  size_t n = btp::encode(type, txSeq_, payload, len, out, sizeof(out));
  if (n == 0 || (size_t)link().availableForWrite() < n) { txDropped++; return false; }   // never block
  link().write(out, n);
  txSeq_++; txFrames++;
  return true;
}
