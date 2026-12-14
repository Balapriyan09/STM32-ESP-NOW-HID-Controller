
#ifndef RC_PROTOCOL_H
#define RC_PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "control_manager.h"

/* Fixed wire format */
#define RC_PROTOCOL_MAX_PAYLOAD   0x20
#define RC_PROTOCOL_HEADER          0xA5U
#define RC_PROTOCOL_VERSION         0x02U   /* v2: AUX2 + 8 switch bits (v1 was 16 bytes) */
#define RC_PROTOCOL_FRAME_SIZE      18U

#define RC_PROTOCOL_MIN_AXIS       (-1000)
#define RC_PROTOCOL_MAX_AXIS       (1000)
#define RC_PROTOCOL_MIN_AUX         0
#define RC_PROTOCOL_MAX_AUX         1000

typedef enum
{
    RC_PROTOCOL_OK = 0,
    RC_PROTOCOL_ERROR_NULL,
    RC_PROTOCOL_ERROR_LENGTH,
    RC_PROTOCOL_ERROR_HEADER,
    RC_PROTOCOL_ERROR_VERSION,
    RC_PROTOCOL_ERROR_CRC,
    RC_PROTOCOL_ERROR_RANGE
} RC_ProtocolStatus;

/*
 * Encode a Control_State into the 18-byte wire frame (protocol v2).
 *
 *   0 header 0xA5   1 version 0x02   2-3 sequence   4-5 roll   6-7 pitch
 *   8-9 throttle   10-11 yaw   12-13 aux1   14-15 aux2   16 switches SW1..SW8
 *   17 CRC-8/ATM over bytes 0..16        (all 16-bit values little-endian)
 *
 * sequence: caller-managed sequence number.
 * frame:    output buffer, at least RC_PROTOCOL_FRAME_SIZE bytes.
 * capacity: available bytes in frame.
 */
RC_ProtocolStatus RCProtocol_Encode(
    const Control_State *control,
    uint16_t sequence,
    uint8_t *frame,
    size_t capacity);

/*
 * Decode and validate a complete frame.
 *
 * control:  decoded channel values.
 * sequence: decoded sequence number.
 */
RC_ProtocolStatus RCProtocol_Decode(
    const uint8_t *frame,
    size_t length,
    Control_State *control,
    uint16_t *sequence);

/* CRC-8/ATM: polynomial 0x07, initial value 0x00. */
uint8_t RCProtocol_CalculateCRC8(
    const uint8_t *data,
    size_t length);

#ifdef __cplusplus
}
#endif

#endif /* RC_PROTOCOL_H */
