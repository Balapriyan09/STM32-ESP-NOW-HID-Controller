/*
 * bluetooth_protocol.c - see bluetooth_protocol.h
 * NEW MODULE. No HAL / RTOS. CRC-8/ATM is the existing RCProtocol_CalculateCRC8().
 */
#include "bluetooth_protocol.h"
#include "rc_protocol.h"
#include <string.h>

uint8_t BtProto_Crc8(const uint8_t *data, size_t length)
{
    return RCProtocol_CalculateCRC8(data, length);
}

size_t BtProto_Encode(uint8_t type, uint8_t seq, const uint8_t *payload, uint8_t len,
                      uint8_t *out, size_t out_cap)
{
    size_t total = (size_t)BT_PROTO_HEADER_SIZE + (size_t)len + 1U;

    if ((out == NULL) || (len > BT_PROTO_MAX_PAYLOAD) || (out_cap < total) ||
        ((len != 0U) && (payload == NULL)))
    {
        return 0U;
    }

    out[0] = (uint8_t)BT_PROTO_SOF1;
    out[1] = (uint8_t)BT_PROTO_SOF2;
    out[2] = (uint8_t)BT_PROTO_VERSION;
    out[3] = type;
    out[4] = seq;
    out[5] = len;
    if (len != 0U) { (void)memcpy(&out[BT_PROTO_HEADER_SIZE], payload, len); }
    out[total - 1U] = BtProto_Crc8(out, total - 1U);
    return total;
}

static void PutLe16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)(v >> 8);
}

static uint16_t GetLe16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

void BtProto_PackJoystick(const BtJoystick *j, uint8_t out[BT_JOY_PAYLOAD_SIZE])
{
    for (uint32_t i = 0U; i < 6U; i++)
    {
        PutLe16(&out[2U * i], (uint16_t)BtProto_ClampAxis(j->axis[i]));
    }
    PutLe16(&out[12], j->buttons);
    out[14] = j->flags;
}

void BtProto_PackRcState(const BtRcState *r, uint8_t out[BT_RC_PAYLOAD_SIZE])
{
    PutLe16(&out[0],  (uint16_t)BtProto_ClampAxis(r->roll));
    PutLe16(&out[2],  (uint16_t)BtProto_ClampAxis(r->pitch));
    PutLe16(&out[4],  (uint16_t)BtProto_ClampAxis(r->throttle));
    PutLe16(&out[6],  (uint16_t)BtProto_ClampAxis(r->yaw));
    PutLe16(&out[8],  (uint16_t)BtProto_ClampAxis((r->aux1 < 0) ? 0 : r->aux1));
    PutLe16(&out[10], (uint16_t)BtProto_ClampAxis((r->aux2 < 0) ? 0 : r->aux2));
    out[12] = r->switches;
    out[13] = r->flags;
}

bool BtProto_UnpackRcState(const uint8_t *payload, uint8_t len, BtRcState *r)
{
    if ((payload == NULL) || (r == NULL) || (len != BT_RC_PAYLOAD_SIZE)) { return false; }
    r->roll     = BtProto_ClampAxis((int16_t)GetLe16(&payload[0]));
    r->pitch    = BtProto_ClampAxis((int16_t)GetLe16(&payload[2]));
    r->throttle = BtProto_ClampAxis((int16_t)GetLe16(&payload[4]));
    r->yaw      = BtProto_ClampAxis((int16_t)GetLe16(&payload[6]));
    r->aux1     = BtProto_ClampAxis((int16_t)GetLe16(&payload[8]));
    r->aux2     = BtProto_ClampAxis((int16_t)GetLe16(&payload[10]));
    if (r->aux1 < 0) { r->aux1 = 0; }
    if (r->aux2 < 0) { r->aux2 = 0; }
    r->switches = payload[12];
    r->flags    = payload[13];
    return true;
}

bool BtProto_UnpackJoystick(const uint8_t *payload, uint8_t len, BtJoystick *j)
{
    if ((payload == NULL) || (j == NULL) || (len != BT_JOY_PAYLOAD_SIZE)) { return false; }

    for (uint32_t i = 0U; i < 6U; i++)
    {
        j->axis[i] = BtProto_ClampAxis((int16_t)GetLe16(&payload[2U * i]));
    }
    j->buttons = GetLe16(&payload[12]);
    j->flags   = payload[14];
    return true;
}

void BtProto_PackHello(const BtHello *h, uint8_t out[BT_HELLO_PAYLOAD_SIZE])
{
    out[0] = h->proto_version;
    out[1] = h->role;
    out[2] = h->state;
    out[3] = h->fw_version;
}

bool BtProto_UnpackHello(const uint8_t *payload, uint8_t len, BtHello *h)
{
    if ((payload == NULL) || (h == NULL) || (len != BT_HELLO_PAYLOAD_SIZE)) { return false; }
    h->proto_version = payload[0];
    h->role          = payload[1];
    h->state         = payload[2];
    h->fw_version    = payload[3];
    return true;
}

int16_t BtProto_ClampAxis(int32_t v)
{
    if (v < (int32_t)BT_AXIS_MIN) { return (int16_t)BT_AXIS_MIN; }
    if (v > (int32_t)BT_AXIS_MAX) { return (int16_t)BT_AXIS_MAX; }
    return (int16_t)v;
}

int16_t BtProto_UnipolarToAxis(int32_t v0_1000)
{
    return BtProto_ClampAxis((v0_1000 * 2) - 1000);
}

bool BtProto_SeqIsNewer(uint8_t last, uint8_t seq)
{
    int8_t d = (int8_t)(uint8_t)(seq - last);
    return d > 0;
}

/* ------------------------------------------------------------------ */
/* parser                                                              */
/* ------------------------------------------------------------------ */

void BtParser_Init(BtParser *p)
{
    (void)memset(p, 0, sizeof(*p));
}

void BtParser_Reset(BtParser *p)
{
    p->n = 0U;
}

size_t BtParser_Write(BtParser *p, const uint8_t *data, size_t n)
{
    size_t room = (size_t)BT_PARSER_BUF - (size_t)p->n;
    size_t take = (n < room) ? n : room;

    if ((data != NULL) && (take != 0U))
    {
        (void)memcpy(&p->buf[p->n], data, take);
        p->n = (uint8_t)(p->n + take);
    }
    return take;
}

static void Drop(BtParser *p, uint8_t count, bool skipped)
{
    if (count >= p->n)
    {
        if (skipped) { p->bytes_skipped += p->n; }
        p->n = 0U;
        return;
    }
    if (skipped) { p->bytes_skipped += count; }
    (void)memmove(p->buf, &p->buf[count], (size_t)(p->n - count));
    p->n = (uint8_t)(p->n - count);
}

bool BtParser_Next(BtParser *p, BtFrame *out)
{
    for (;;)
    {
        uint8_t len, total;

        /* 1. discard everything in front of a possible start marker */
        if (p->n == 0U) { return false; }
        if (p->buf[0] != (uint8_t)BT_PROTO_SOF1) { Drop(p, 1U, true); continue; }
        if (p->n < 2U) { return false; }                          /* need SOF2 */
        if (p->buf[1] != (uint8_t)BT_PROTO_SOF2) { Drop(p, 1U, true); continue; }

        /* 2. header complete? */
        if (p->n < BT_PROTO_HEADER_SIZE) { return false; }

        len = p->buf[5];
        if (len > BT_PROTO_MAX_PAYLOAD)
        {
            p->length_errors++;
            Drop(p, 1U, true);                                    /* false start: rescan */
            continue;
        }

        /* 3. whole frame present? */
        total = (uint8_t)(BT_PROTO_HEADER_SIZE + len + 1U);
        if (p->n < total) { return false; }

        /* 4. CRC */
        if (BtProto_Crc8(p->buf, (size_t)total - 1U) != p->buf[total - 1U])
        {
            p->crc_errors++;
            Drop(p, 1U, true);                                    /* only the first byte */
            continue;
        }

        /* 5. valid frame */
        if (p->buf[2] != (uint8_t)BT_PROTO_VERSION)
        {
            p->version_errors++;
            Drop(p, total, false);
            continue;
        }

        if (out != NULL)
        {
            out->type = p->buf[3];
            out->seq  = p->buf[4];
            out->len  = len;
            (void)memset(out->payload, 0, sizeof(out->payload));
            if (len != 0U) { (void)memcpy(out->payload, &p->buf[BT_PROTO_HEADER_SIZE], len); }
        }
        p->frames_ok++;
        Drop(p, total, false);
        return true;
    }
}

bool BtProto_UnpackHeartbeat(const uint8_t *payload, uint8_t len, BtEspStats *s)
{
    if ((payload == NULL) || (s == NULL) || (len < 2U)) { return false; }

    (void)memset(s, 0, sizeof(*s));
    s->state = payload[0];
    s->flags = payload[1];
    if (len >= BT_HB_EXT_SIZE)
    {
        s->hid_reports    = (uint16_t)((uint16_t)payload[2] | ((uint16_t)payload[3] << 8));
        s->ble_reconnects = payload[4];
        s->failsafe_count = payload[5];
        s->seq_drops      = payload[6];
        s->bad_frames     = payload[7];
        s->extended       = true;
    }
    return true;
}

void BtProto_PackHeartbeat(const BtEspStats *s, uint8_t out[BT_HB_EXT_SIZE])
{
    out[0] = s->state;
    out[1] = s->flags;
    out[2] = (uint8_t)(s->hid_reports & 0xFFU);
    out[3] = (uint8_t)(s->hid_reports >> 8);
    out[4] = s->ble_reconnects;
    out[5] = s->failsafe_count;
    out[6] = s->seq_drops;
    out[7] = s->bad_frames;
}
