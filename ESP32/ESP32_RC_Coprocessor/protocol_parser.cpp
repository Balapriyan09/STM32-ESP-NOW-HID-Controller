#include "protocol_parser.h"
#include <string.h>

namespace btp {

uint8_t crc8(const uint8_t *d, size_t n) {
  uint8_t c = 0;
  for (size_t i = 0; i < n; i++) {
    c ^= d[i];
    for (int b = 0; b < 8; b++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}

size_t encode(uint8_t type, uint8_t seq, const uint8_t *payload, uint8_t len, uint8_t *out, size_t cap) {
  size_t total = HEADER + len + 1;
  if (!out || len > MAX_PAYLOAD || cap < total || (len && !payload)) return 0;
  out[0] = SOF1; out[1] = SOF2; out[2] = VERSION; out[3] = type; out[4] = seq; out[5] = len;
  if (len) memcpy(&out[HEADER], payload, len);
  out[total - 1] = crc8(out, total - 1);
  return total;
}

static int16_t clampAxis(int32_t v) { return v < -1000 ? -1000 : (v > 1000 ? 1000 : (int16_t)v); }

bool unpackJoystick(const uint8_t *p, uint8_t len, Joystick &j) {
  if (!p || len != JOY_PAYLOAD) return false;
  for (int i = 0; i < 6; i++) j.axis[i] = clampAxis((int16_t)(uint16_t)(p[2 * i] | (p[2 * i + 1] << 8)));
  j.buttons = (uint16_t)(p[12] | (p[13] << 8));
  j.flags = p[14];
  return true;
}

static int16_t clampRange(int32_t v, int32_t lo, int32_t hi) { return (int16_t)(v < lo ? lo : (v > hi ? hi : v)); }

bool unpackRcState(const uint8_t *p, uint8_t len, RcState &r) {
  if (!p || len != RC_PAYLOAD) return false;
  auto le = [&](int i) { return (int16_t)(uint16_t)(p[2 * i] | (p[2 * i + 1] << 8)); };
  r.roll     = clampRange(le(0), -1000, 1000);
  r.pitch    = clampRange(le(1), -1000, 1000);
  r.throttle = clampRange(le(2), -1000, 1000);
  r.yaw      = clampRange(le(3), -1000, 1000);
  r.aux1     = clampRange(le(4), 0, 1000);
  r.aux2     = clampRange(le(5), 0, 1000);
  r.switches = p[12];
  r.flags    = p[13];
  return true;
}

void packHello(uint8_t state, uint8_t fw, uint8_t out[HELLO_PAYLOAD]) {
  out[0] = VERSION; out[1] = 1 /* role: ESP32 */; out[2] = state; out[3] = fw;
}

bool seqIsNewer(uint8_t last, uint8_t seq) { return (int8_t)(uint8_t)(seq - last) > 0; }

size_t Parser::write(const uint8_t *d, size_t n) {
  size_t room = PARSER_BUF - n_, take = n < room ? n : room;
  if (d && take) { memcpy(&buf_[n_], d, take); n_ += take; }
  return take;
}

void Parser::drop(size_t c, bool skipped) {
  if (c >= n_) { if (skipped) bytesSkipped += n_; n_ = 0; return; }
  if (skipped) bytesSkipped += c;
  memmove(buf_, &buf_[c], n_ - c);
  n_ -= c;
}

bool Parser::next(Frame &out) {
  for (;;) {
    if (n_ == 0) return false;
    if (buf_[0] != SOF1) { drop(1, true); continue; }
    if (n_ < 2) return false;
    if (buf_[1] != SOF2) { drop(1, true); continue; }
    if (n_ < HEADER) return false;
    uint8_t len = buf_[5];
    if (len > MAX_PAYLOAD) { lengthErrors++; drop(1, true); continue; }
    size_t total = HEADER + len + 1;
    if (n_ < total) return false;
    if (crc8(buf_, total - 1) != buf_[total - 1]) { crcErrors++; drop(1, true); continue; }
    if (buf_[2] != VERSION) { versionErrors++; drop(total, false); continue; }
    out.type = buf_[3]; out.seq = buf_[4]; out.len = len;
    memset(out.payload, 0, sizeof(out.payload));
    if (len) memcpy(out.payload, &buf_[HEADER], len);
    framesOk++;
    drop(total, false);
    return true;
  }
}

}  // namespace btp
