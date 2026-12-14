// protocol_parser.h - BT-UART v1 frames (ESP32 side). Same byte layout as the STM32's
// Inc/bluetooth_protocol.h; no Arduino dependency (host-testable).
//
//  0 SOF1 0xA5 | 1 SOF2 0x5A | 2 VER 0x01 | 3 TYPE | 4 SEQ | 5 LEN | 6.. PAYLOAD | CRC-8/ATM
//  CRC-8/ATM (poly 0x07, init 0, no reflection) over every byte before the CRC. Little endian.
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace btp {

constexpr uint8_t SOF1 = 0xA5, SOF2 = 0x5A, VERSION = 0x01;
constexpr size_t  HEADER = 6, MAX_PAYLOAD = 24, MAX_FRAME = HEADER + MAX_PAYLOAD + 1;
constexpr size_t  PARSER_BUF = 96;

enum MsgType : uint8_t {
  HELLO = 0x01, HELLO_ACK = 0x02,
  ENTER_BLE_MODE = 0x10, ENTER_BLE_MODE_ACK = 0x11,
  EXIT_BLE_MODE = 0x12, EXIT_BLE_MODE_ACK = 0x13,        // EXIT is generic: stops whichever session is active
  ENTER_ESPNOW_MODE = 0x14, ENTER_ESPNOW_MODE_ACK = 0x15, // v3.1 additive: ESP-NOW RC-link session
  JOYSTICK_STATE = 0x20, RELEASE_ALL_BUTTONS = 0x21,
  RC_CHANNELS = 0x22,                                     // v3.1 additive: RC control state for ESP-NOW
  HEARTBEAT = 0x30, ERROR_MSG = 0x3F
};
enum Result : uint8_t { RES_OK = 0, RES_BAD_STATE = 1, RES_BLE_INIT_FAILED = 2, RES_BAD_VERSION = 3,
                        RES_BAD_PAYLOAD = 4, RES_UART_TIMEOUT = 5, RES_UNSUPPORTED = 6,
                        RES_ADV_FAILED = 7, RES_STOP_FAILED = 8,
                        RES_ESPNOW_INIT_FAILED = 9 };
enum EspState : uint8_t { ESP_IDLE = 0, ESP_STARTING = 1, ESP_ACTIVE = 2, ESP_STOPPING = 3 };

constexpr uint8_t ESPF_BLE_CONNECTED = 1u << 0, ESPF_ADVERTISING = 1u << 1,
                  ESPF_UART_HEALTHY = 1u << 2, ESPF_FAILSAFE = 1u << 3;
constexpr uint8_t JOYF_BT_MODE = 1u << 0, JOYF_INPUT_INVALID = 1u << 1, JOYF_SAFE_FRAME = 1u << 2;

constexpr size_t JOY_PAYLOAD = 15, HELLO_PAYLOAD = 4, HB_EXT_PAYLOAD = 8;
constexpr size_t RC_PAYLOAD = 14, ENTER_ESPNOW_PAYLOAD = 3;

// ENTER_ESPNOW_MODE payload: [0] STM32 stream Hz (50 / 100 / 200 = also the ESP-NOW packet rate, one packet per frame),
//                            [1] AUX map (see rc_mapper.h),
//                            [2] failsafe policy = the STM32's own CONTROL_FAILSAFE_* setting (ESPNOW_FS_*).
// 50 Hz = rate of the original tx.cpp, 100 Hz = rate documented by espnow-rclink, 200 Hz = lowest latency (the STM32
// already streams BLE at 200 Hz).
constexpr uint8_t ESPNOW_HZ_MIN = 50, ESPNOW_HZ_MAX = 200;
constexpr uint8_t ESPNOW_FS_STOP = 0,   // silence: the receiver's own failsafe acts (STM32 default CONTROL_FAILSAFE_STOP_TX)
                  ESPNOW_FS_SAFE = 1,   // keep transmitting a safe frame (STM32 CONTROL_FAILSAFE_SAFE_VALUES)
                  ESPNOW_FS_COUNT = 2;

// ENTER_BLE_MODE payload (v1 had one byte): [0] STM32 stream Hz, [1] transport (always 0 = BLE, kept for the v4 layout),
//                                          [2] BLE link option. Missing bytes mean 0 (old STM32 = unchanged behaviour).
constexpr uint8_t BLE_OPT_FAST = 0,   // 7.5 ms connection interval (the original, hard-coded value)
                  BLE_OPT_SAFE = 1,   // 15 ms: for hosts that refuse 7.5 ms
                  BLE_OPT_COUNT = 2;

struct Frame { uint8_t type = 0, seq = 0, len = 0; uint8_t payload[MAX_PAYLOAD] = {0}; };
struct Joystick { int16_t axis[6] = {0}; uint16_t buttons = 0; uint8_t flags = 0; };  // roll,pitch,thr,yaw,aux1,aux2
// RC_CHANNELS payload (14 B, little endian): the STM32 Control_State as the RC firmware computes it
// (trim / endpoints / reverse already applied). Stick axes -1000..+1000, AUX pots 0..1000, switches SW1..SW8.
struct RcState { int16_t roll = 0, pitch = 0, throttle = -1000, yaw = 0, aux1 = 0, aux2 = 0;
                 uint8_t switches = 0, flags = 0; };

uint8_t crc8(const uint8_t *d, size_t n);
size_t  encode(uint8_t type, uint8_t seq, const uint8_t *payload, uint8_t len, uint8_t *out, size_t cap);
bool    unpackJoystick(const uint8_t *p, uint8_t len, Joystick &j);
bool    unpackRcState(const uint8_t *p, uint8_t len, RcState &r);
void    packHello(uint8_t state, uint8_t fw, uint8_t out[HELLO_PAYLOAD]);
bool    seqIsNewer(uint8_t last, uint8_t seq);   // 1..127 ahead (mod 256)

class Parser {
 public:
  void   reset() { n_ = 0; }
  size_t write(const uint8_t *d, size_t n);      // returns bytes accepted
  bool   next(Frame &out);                       // drops garbage, one byte at a time on CRC failure
  uint32_t framesOk = 0, crcErrors = 0, lengthErrors = 0, versionErrors = 0, bytesSkipped = 0;
 private:
  void drop(size_t c, bool skipped);
  uint8_t buf_[PARSER_BUF];
  size_t n_ = 0;
};

}  // namespace btp
