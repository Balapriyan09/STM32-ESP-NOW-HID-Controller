
#include "rc_protocol.h"

/* Frame byte offsets */
#define OFFSET_HEADER       0U
#define OFFSET_VERSION      1U
#define OFFSET_SEQUENCE     2U
#define OFFSET_ROLL         4U
#define OFFSET_PITCH        6U
#define OFFSET_THROTTLE     8U
#define OFFSET_YAW          10U
#define OFFSET_AUX1         12U
#define OFFSET_AUX2         14U
#define OFFSET_SWITCHES     16U
#define OFFSET_CRC          17U

/* ------------------------------------------------------------
 * Little-endian helpers
 * ------------------------------------------------------------ */

static void WriteU16LE(uint8_t *destination, uint16_t value)
{
    destination[0] = (uint8_t)(value & 0xFFU);
    destination[1] = (uint8_t)((value >> 8U) & 0xFFU);
}

static uint16_t ReadU16LE(const uint8_t *source)
{
    return (uint16_t)(
        (uint16_t)source[0] |
        ((uint16_t)source[1] << 8U));
}

static void WriteI16LE(uint8_t *destination, int16_t value)
{
    /* Signed-to-unsigned conversion is defined modulo 65536. */
    WriteU16LE(destination, (uint16_t)value);
}

static int16_t ReadI16LE(const uint8_t *source)
{
    uint16_t raw = ReadU16LE(source);
    int32_t value;

    if (raw <= 32767U)
    {
        value = (int32_t)raw;
    }
    else
    {
        value = (int32_t)raw - 65536;
    }

    return (int16_t)value;
}

/* ------------------------------------------------------------
 * Validation
 * ------------------------------------------------------------ */

static bool IsValidControl(const Control_State *control)
{
    if (control == NULL)
    {
        return false;
    }

    if ((control->roll < RC_PROTOCOL_MIN_AXIS) ||
        (control->roll > RC_PROTOCOL_MAX_AXIS) ||
        (control->pitch < RC_PROTOCOL_MIN_AXIS) ||
        (control->pitch > RC_PROTOCOL_MAX_AXIS) ||
        (control->throttle < RC_PROTOCOL_MIN_AXIS) ||
        (control->throttle > RC_PROTOCOL_MAX_AXIS) ||
        (control->yaw < RC_PROTOCOL_MIN_AXIS) ||
        (control->yaw > RC_PROTOCOL_MAX_AXIS))
    {
        return false;
    }

    if ((control->aux1 < RC_PROTOCOL_MIN_AUX) ||
        (control->aux1 > RC_PROTOCOL_MAX_AUX))
    {
        return false;
    }

    if ((control->aux2 < RC_PROTOCOL_MIN_AUX) ||
        (control->aux2 > RC_PROTOCOL_MAX_AUX))
    {
        return false;
    }

    /* All eight switch bits (SW1..SW8) are defined in protocol v2. */
    return true;
}

/* ------------------------------------------------------------
 * CRC-8/ATM
 *
 * Polynomial: 0x07
 * Initial:    0x00
 * RefIn:      false
 * RefOut:     false
 * XorOut:     0x00
 * ------------------------------------------------------------ */

/* Table-driven (256 B in flash): ~1 us for a 17-byte frame instead of
 * ~10 us bitwise. Output is identical to the bitwise algorithm. */
static const uint8_t s_crc8_table[256] =
{
    0x00, 0x07, 0x0E, 0x09, 0x1C, 0x1B, 0x12, 0x15,
    0x38, 0x3F, 0x36, 0x31, 0x24, 0x23, 0x2A, 0x2D,
    0x70, 0x77, 0x7E, 0x79, 0x6C, 0x6B, 0x62, 0x65,
    0x48, 0x4F, 0x46, 0x41, 0x54, 0x53, 0x5A, 0x5D,
    0xE0, 0xE7, 0xEE, 0xE9, 0xFC, 0xFB, 0xF2, 0xF5,
    0xD8, 0xDF, 0xD6, 0xD1, 0xC4, 0xC3, 0xCA, 0xCD,
    0x90, 0x97, 0x9E, 0x99, 0x8C, 0x8B, 0x82, 0x85,
    0xA8, 0xAF, 0xA6, 0xA1, 0xB4, 0xB3, 0xBA, 0xBD,
    0xC7, 0xC0, 0xC9, 0xCE, 0xDB, 0xDC, 0xD5, 0xD2,
    0xFF, 0xF8, 0xF1, 0xF6, 0xE3, 0xE4, 0xED, 0xEA,
    0xB7, 0xB0, 0xB9, 0xBE, 0xAB, 0xAC, 0xA5, 0xA2,
    0x8F, 0x88, 0x81, 0x86, 0x93, 0x94, 0x9D, 0x9A,
    0x27, 0x20, 0x29, 0x2E, 0x3B, 0x3C, 0x35, 0x32,
    0x1F, 0x18, 0x11, 0x16, 0x03, 0x04, 0x0D, 0x0A,
    0x57, 0x50, 0x59, 0x5E, 0x4B, 0x4C, 0x45, 0x42,
    0x6F, 0x68, 0x61, 0x66, 0x73, 0x74, 0x7D, 0x7A,
    0x89, 0x8E, 0x87, 0x80, 0x95, 0x92, 0x9B, 0x9C,
    0xB1, 0xB6, 0xBF, 0xB8, 0xAD, 0xAA, 0xA3, 0xA4,
    0xF9, 0xFE, 0xF7, 0xF0, 0xE5, 0xE2, 0xEB, 0xEC,
    0xC1, 0xC6, 0xCF, 0xC8, 0xDD, 0xDA, 0xD3, 0xD4,
    0x69, 0x6E, 0x67, 0x60, 0x75, 0x72, 0x7B, 0x7C,
    0x51, 0x56, 0x5F, 0x58, 0x4D, 0x4A, 0x43, 0x44,
    0x19, 0x1E, 0x17, 0x10, 0x05, 0x02, 0x0B, 0x0C,
    0x21, 0x26, 0x2F, 0x28, 0x3D, 0x3A, 0x33, 0x34,
    0x4E, 0x49, 0x40, 0x47, 0x52, 0x55, 0x5C, 0x5B,
    0x76, 0x71, 0x78, 0x7F, 0x6A, 0x6D, 0x64, 0x63,
    0x3E, 0x39, 0x30, 0x37, 0x22, 0x25, 0x2C, 0x2B,
    0x06, 0x01, 0x08, 0x0F, 0x1A, 0x1D, 0x14, 0x13,
    0xAE, 0xA9, 0xA0, 0xA7, 0xB2, 0xB5, 0xBC, 0xBB,
    0x96, 0x91, 0x98, 0x9F, 0x8A, 0x8D, 0x84, 0x83,
    0xDE, 0xD9, 0xD0, 0xD7, 0xC2, 0xC5, 0xCC, 0xCB,
    0xE6, 0xE1, 0xE8, 0xEF, 0xFA, 0xFD, 0xF4, 0xF3,
};

uint8_t RCProtocol_CalculateCRC8(
    const uint8_t *data,
    size_t length)
{
    uint8_t crc = 0U;

    if (data == NULL)
    {
        return 0U;
    }

    for (size_t i = 0U; i < length; i++)
    {
        crc = s_crc8_table[(uint8_t)(crc ^ data[i])];
    }

    return crc;
}

/* ------------------------------------------------------------
 * Encoder
 * ------------------------------------------------------------ */

RC_ProtocolStatus RCProtocol_Encode(
    const Control_State *control,
    uint16_t sequence,
    uint8_t *frame,
    size_t capacity)
{
    if ((control == NULL) || (frame == NULL))
    {
        return RC_PROTOCOL_ERROR_NULL;
    }

    if (capacity < RC_PROTOCOL_FRAME_SIZE)
    {
        return RC_PROTOCOL_ERROR_LENGTH;
    }

    if (!IsValidControl(control))
    {
        return RC_PROTOCOL_ERROR_RANGE;
    }

    frame[OFFSET_HEADER] = RC_PROTOCOL_HEADER;
    frame[OFFSET_VERSION] = RC_PROTOCOL_VERSION;

    WriteU16LE(&frame[OFFSET_SEQUENCE], sequence);

    WriteI16LE(&frame[OFFSET_ROLL], control->roll);
    WriteI16LE(&frame[OFFSET_PITCH], control->pitch);
    WriteI16LE(&frame[OFFSET_THROTTLE], control->throttle);
    WriteI16LE(&frame[OFFSET_YAW], control->yaw);

    WriteU16LE(&frame[OFFSET_AUX1], (uint16_t)control->aux1);
    WriteU16LE(&frame[OFFSET_AUX2], (uint16_t)control->aux2);

    frame[OFFSET_SWITCHES] = control->switches;

    /* CRC covers bytes 0 through 16. */
    frame[OFFSET_CRC] =
        RCProtocol_CalculateCRC8(frame, OFFSET_CRC);

    return RC_PROTOCOL_OK;
}

/* ------------------------------------------------------------
 * Decoder
 * ------------------------------------------------------------ */

RC_ProtocolStatus RCProtocol_Decode(
    const uint8_t *frame,
    size_t length,
    Control_State *control,
    uint16_t *sequence)
{
    Control_State decoded;
    uint8_t calculated_crc;

    if ((frame == NULL) ||
        (control == NULL) ||
        (sequence == NULL))
    {
        return RC_PROTOCOL_ERROR_NULL;
    }

    if (length != RC_PROTOCOL_FRAME_SIZE)
    {
        return RC_PROTOCOL_ERROR_LENGTH;
    }

    if (frame[OFFSET_HEADER] != RC_PROTOCOL_HEADER)
    {
        return RC_PROTOCOL_ERROR_HEADER;
    }

    if (frame[OFFSET_VERSION] != RC_PROTOCOL_VERSION)
    {
        return RC_PROTOCOL_ERROR_VERSION;
    }

    calculated_crc =
        RCProtocol_CalculateCRC8(frame, OFFSET_CRC);

    if (calculated_crc != frame[OFFSET_CRC])
    {
        return RC_PROTOCOL_ERROR_CRC;
    }

    decoded.roll = ReadI16LE(&frame[OFFSET_ROLL]);
    decoded.pitch = ReadI16LE(&frame[OFFSET_PITCH]);
    decoded.throttle = ReadI16LE(&frame[OFFSET_THROTTLE]);
    decoded.yaw = ReadI16LE(&frame[OFFSET_YAW]);

    decoded.aux1 = ReadU16LE(&frame[OFFSET_AUX1]);
    decoded.aux2 = ReadU16LE(&frame[OFFSET_AUX2]);
    decoded.switches = frame[OFFSET_SWITCHES];

    if (!IsValidControl(&decoded))
    {
        return RC_PROTOCOL_ERROR_RANGE;
    }

    *sequence = ReadU16LE(&frame[OFFSET_SEQUENCE]);
    *control = decoded;

    return RC_PROTOCOL_OK;
}
