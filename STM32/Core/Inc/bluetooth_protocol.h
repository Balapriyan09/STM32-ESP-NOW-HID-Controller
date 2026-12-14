/*
 * bluetooth_protocol.h - STM32 <-> ESP32 UART frame protocol (BT-UART v1)
 *
 * NEW MODULE (additive). Pure C, no HAL / RTOS dependency, host-testable.
 * The ESP32 side (bluetooth/ESP32_BLE_Gamepad/protocol_parser.cpp) implements
 * the same byte layout; tests/bluetooth/ checks both against each other.
 *
 * Frame layout (all multi-byte fields little-endian):
 *
 *   off  size  field
 *    0    1    SOF1     0xA5
 *    1    1    SOF2     0x5A
 *    2    1    VER      0x01
 *    3    1    TYPE     BtMsgType
 *    4    1    SEQ      per-direction sequence number, wraps 255 -> 0
 *    5    1    LEN      payload length, 0..BT_PROTO_MAX_PAYLOAD
 *    6   LEN   PAYLOAD
 *   6+LEN 1    CRC8     CRC-8/ATM (poly 0x07, init 0x00, no reflection, xorout 0x00)
 *                       over bytes 0 .. 5+LEN (SOF1 .. last payload byte)
 *
 * Max frame = 6 + 24 + 1 = 31 bytes. A JOYSTICK_STATE frame is 22 bytes
 * (0.24 ms on the wire at 921600 baud, about 4.8 % of the line at 200 Hz).
 *
 * Re-synchronisation (BtParser): the parser keeps a small window of bytes.
 * Whenever the window does not start with a frame that passes the length and
 * CRC checks, ONLY THE FIRST BYTE is discarded and the window is searched for
 * the next 0xA5 0x5A. A false start marker inside a payload therefore never
 * swallows the real frame that follows it.
 */
#ifndef BLUETOOTH_PROTOCOL_H
#define BLUETOOTH_PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BT_PROTO_SOF1            0xA5U
#define BT_PROTO_SOF2            0x5AU
#define BT_PROTO_VERSION         0x01U
#define BT_PROTO_HEADER_SIZE     6U
#define BT_PROTO_MAX_PAYLOAD     24U
#define BT_PROTO_MAX_FRAME       (BT_PROTO_HEADER_SIZE + BT_PROTO_MAX_PAYLOAD + 1U)

typedef enum
{
    BT_MSG_HELLO               = 0x01,  /* either way: payload BtHello. peer answers HELLO_ACK        */
    BT_MSG_HELLO_ACK           = 0x02,  /* payload BtHello                                              */
    BT_MSG_ENTER_BLE_MODE      = 0x10,  /* STM32 -> ESP32, payload 1 B: stream rate in Hz               */
    BT_MSG_ENTER_BLE_MODE_ACK  = 0x11,  /* ESP32 -> STM32, payload 2 B: acked seq, BtResult             */
    BT_MSG_EXIT_BLE_MODE       = 0x12,  /* STM32 -> ESP32, no payload                                   */
    BT_MSG_EXIT_BLE_MODE_ACK   = 0x13,  /* ESP32 -> STM32, payload 2 B: acked seq, BtResult             */
    BT_MSG_ENTER_ESPNOW_MODE     = 0x14,  /* STM32 -> ESP32, payload 3 B: stream Hz, AUX map, 0 (additive) */
    BT_MSG_ENTER_ESPNOW_MODE_ACK = 0x15,  /* ESP32 -> STM32, payload 2 B: acked seq, BtResult             */
    BT_MSG_JOYSTICK_STATE      = 0x20,  /* STM32 -> ESP32, payload BT_JOY_PAYLOAD_SIZE                  */
    BT_MSG_RELEASE_ALL_BUTTONS = 0x21,  /* STM32 -> ESP32, no payload: neutral axes + no buttons        */
    BT_MSG_RC_CHANNELS         = 0x22,  /* STM32 -> ESP32 (ESP-NOW session), payload BT_RC_PAYLOAD_SIZE */
    BT_MSG_HEARTBEAT           = 0x30,  /* either way, payload 2 B: state, flags                        */
    BT_MSG_ERROR               = 0x3F   /* either way, payload 2 B: BtResult, detail                    */
} BtMsgType;

/* Result / error codes (ACK payload byte 1, ERROR payload byte 0). */
typedef enum
{
    BT_RES_OK                 = 0,
    BT_RES_BAD_STATE          = 1,
    BT_RES_BLE_INIT_FAILED    = 2,
    BT_RES_BAD_VERSION        = 3,
    BT_RES_BAD_PAYLOAD        = 4,
    BT_RES_UART_TIMEOUT       = 5,
    BT_RES_UNSUPPORTED        = 6,
    BT_RES_ADV_FAILED         = 7,   /* v3: BLE stack up but advertising did not start (verified)   */
    BT_RES_STOP_FAILED        = 8,   /* v3: BLE still advertising/connected after the stop request  */
    BT_RES_ESPNOW_INIT_FAILED = 9    /* ESP-NOW session: Wi-Fi / ESP-NOW did not come up (verified) */
} BtResult;

/* ESP32 state, reported in HELLO/HELLO_ACK/HEARTBEAT. */
typedef enum
{
    BT_ESP_IDLE      = 0,   /* BLE off, waiting for ENTER_BLE_MODE           */
    BT_ESP_STARTING  = 1,   /* BLE stack coming up                           */
    BT_ESP_ACTIVE    = 2,   /* BLE HID running (advertising or connected)    */
    BT_ESP_STOPPING  = 3    /* v3: stop requested, BLE not yet verified off. NOT proof of "BLE off" */
} BtEspState;

/* Flag bits. ESP32 -> STM32 HEARTBEAT flags: */
#define BT_ESPF_BLE_CONNECTED    (1U << 0)
#define BT_ESPF_ADVERTISING      (1U << 1)
#define BT_ESPF_UART_HEALTHY     (1U << 2)   /* valid joystick frames arriving < 100 ms ago */
#define BT_ESPF_FAILSAFE         (1U << 3)   /* outputs are forced neutral                  */

/* JOYSTICK_STATE flags (STM32 -> ESP32): */
#define BT_JOYF_BT_MODE          (1U << 0)   /* STM32 is in Bluetooth mode (always 1 when streaming) */
#define BT_JOYF_INPUT_INVALID    (1U << 1)   /* ADC stalled / inputs not trustworthy                 */
#define BT_JOYF_SAFE_FRAME       (1U << 2)   /* values are the configured safe values                */

/* v3 HEARTBEAT extension (ESP32 -> STM32). Receivers only require the first 2 bytes, so an
 * old peer that sends 2 bytes (or ignores the rest) stays compatible. */
#define BT_HB_EXT_SIZE           8U
typedef struct
{
    uint8_t  state;          /* BtEspState                                          */
    uint8_t  flags;          /* BT_ESPF_*                                           */
    uint16_t hid_reports;    /* HID reports sent since BLE start (wraps at 65536)   */
    uint8_t  ble_reconnects; /* host disconnects seen in this session (saturating)  */
    uint8_t  failsafe_count; /* UART-stale failsafe activations (saturating)        */
    uint8_t  seq_drops;      /* joystick frames dropped: duplicate/old/bad (sat.)   */
    uint8_t  bad_frames;     /* UART frames with CRC/length errors (saturating)     */
    bool     extended;       /* false when the peer sent the 2-byte form            */
} BtEspStats;

#define BT_AXIS_MIN              (-1000)
#define BT_AXIS_MAX              (1000)

/* ---- payloads ---- */
#define BT_HELLO_PAYLOAD_SIZE    4U
typedef struct
{
    uint8_t proto_version;   /* BT_PROTO_VERSION                          */
    uint8_t role;            /* 0 = STM32, 1 = ESP32                      */
    uint8_t state;           /* BtEspState (ESP32) / 0 (STM32)            */
    uint8_t fw_version;      /* (major << 4) | minor                      */
} BtHello;

#define BT_JOY_PAYLOAD_SIZE      15U
typedef struct
{
    int16_t  axis[6];        /* roll, pitch, throttle, yaw, aux1, aux2; -1000..+1000 */
    uint16_t buttons;        /* bit n = gamepad button n+1                           */
    uint8_t  flags;          /* BT_JOYF_*                                            */
} BtJoystick;

/* RC_CHANNELS payload (ESP-NOW session): the Control_State exactly as the RC radio frame carries it (trim /
 * endpoints / reverse already applied). Axes -1000..+1000, AUX pots 0..1000, switch bits SW1..SW8. 14 bytes. */
#define BT_RC_PAYLOAD_SIZE       14U
#define BT_ESPNOW_ENTER_SIZE     3U           /* ENTER_ESPNOW_MODE payload: [0] Hz, [1] AUX map, [2] failsafe policy */
#define BT_ESPNOW_HZ_50          50U          /* = rate of the original tx.cpp                                       */
#define BT_ESPNOW_HZ_100         100U         /* = rate documented by espnow-rclink                                  */
#define BT_ESPNOW_HZ_200         200U         /* = lowest latency; the STM32 already streams BLE at 200 Hz            */
#define BT_ESPNOW_RATE_COUNT     3U
#define BT_ESPNOW_FS_STOP        0U           /* silence -> receiver failsafe (CONTROL_FAILSAFE_STOP_TX, default)     */
#define BT_ESPNOW_FS_SAFE        1U           /* keep transmitting safe values (CONTROL_FAILSAFE_SAFE_VALUES)         */
#define BT_ESPNOW_AUX_SW1_4      0U           /* ch5..ch8 = SW1..SW4 (default, as the original tx.cpp)  */
#define BT_ESPNOW_AUX_SW5_8      1U
#define BT_ESPNOW_AUX_POT_SW     2U           /* ch5,ch6 = AUX1/AUX2 pots, ch7,ch8 = SW1,SW2            */
#define BT_ESPNOW_AUX_COUNT      3U
/* ENTER_BLE_MODE payload (v1 = 1 byte; an old ESP32 ignores the extra bytes): [0] Hz, [1] 0 = BLE, [2] link option */
#define BT_BLE_ENTER_SIZE        3U
#define BT_BLE_OPT_FAST          0U           /* 7.5 ms connection interval (the original value) */
#define BT_BLE_OPT_SAFE          1U           /* 15 ms, for hosts that refuse 7.5 ms             */
#define BT_BLE_OPT_COUNT         2U
typedef struct
{
    int16_t  roll, pitch, throttle, yaw;
    int16_t  aux1, aux2;     /* 0..1000 */
    uint8_t  switches;       /* bit n = SW(n+1) */
    uint8_t  flags;          /* BT_JOYF_* */
} BtRcState;

void BtProto_PackRcState(const BtRcState *r, uint8_t out[BT_RC_PAYLOAD_SIZE]);
bool BtProto_UnpackRcState(const uint8_t *payload, uint8_t len, BtRcState *r);

typedef struct
{
    uint8_t type;
    uint8_t seq;
    uint8_t len;
    uint8_t payload[BT_PROTO_MAX_PAYLOAD];
} BtFrame;

/* ---- encode / decode ---- */
uint8_t BtProto_Crc8(const uint8_t *data, size_t length);

/* Returns the frame length, or 0 if payload/len/capacity are invalid. */
size_t  BtProto_Encode(uint8_t type, uint8_t seq, const uint8_t *payload, uint8_t len,
                       uint8_t *out, size_t out_cap);

void BtProto_PackJoystick(const BtJoystick *j, uint8_t out[BT_JOY_PAYLOAD_SIZE]);
bool BtProto_UnpackJoystick(const uint8_t *payload, uint8_t len, BtJoystick *j);
void BtProto_PackHello(const BtHello *h, uint8_t out[BT_HELLO_PAYLOAD_SIZE]);
bool BtProto_UnpackHello(const uint8_t *payload, uint8_t len, BtHello *h);
/* HEARTBEAT payload (2 bytes minimum). extended=false when only state/flags are present. */
bool BtProto_UnpackHeartbeat(const uint8_t *payload, uint8_t len, BtEspStats *s);
void BtProto_PackHeartbeat(const BtEspStats *s, uint8_t out[BT_HB_EXT_SIZE]);

/* ---- axis helpers (pure, shared by the mapper and the tests) ---- */
int16_t BtProto_ClampAxis(int32_t v);
/* 0..1000 (pot-like, unipolar) -> -1000..+1000 */
int16_t BtProto_UnipolarToAxis(int32_t v0_1000);

/* Sequence validation: true when 'seq' is strictly newer than 'last' in the
 * modulo-256 sense (1..127 ahead). Equal (duplicate) or older -> false. */
bool BtProto_SeqIsNewer(uint8_t last, uint8_t seq);

/* ---- streaming parser with resynchronisation ---- */
#define BT_PARSER_BUF            96U      /* must be >= 2 * BT_PROTO_MAX_FRAME */

typedef struct
{
    uint8_t  buf[BT_PARSER_BUF];
    uint8_t  n;
    /* statistics (never reset by Reset(), cleared by Init()) */
    uint32_t frames_ok;
    uint32_t crc_errors;       /* start marker + plausible length, CRC wrong        */
    uint32_t length_errors;    /* start marker with impossible LEN                  */
    uint32_t version_errors;   /* CRC ok, unsupported VER (frame consumed)          */
    uint32_t bytes_skipped;    /* bytes discarded while searching for a start marker */
} BtParser;

void   BtParser_Init(BtParser *p);
void   BtParser_Reset(BtParser *p);                 /* drop buffered bytes only */
/* Append bytes; returns how many were accepted (< n only if the window is full:
 * call BtParser_Next() until it returns false, then write the rest). */
size_t BtParser_Write(BtParser *p, const uint8_t *data, size_t n);
/* Extract the next complete valid frame, discarding garbage in front of it. */
bool   BtParser_Next(BtParser *p, BtFrame *out);

#ifdef __cplusplus
}
#endif

#endif /* BLUETOOTH_PROTOCOL_H */
