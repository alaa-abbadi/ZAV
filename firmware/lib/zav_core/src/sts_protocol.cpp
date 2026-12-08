#include "sts_protocol.h"

namespace zav {
namespace sts {

uint8_t checksum(const uint8_t* p, size_t n) {
  uint32_t s = 0;
  for (size_t i = 0; i < n; i++) s += p[i];
  return (uint8_t)(~s & 0xFF);
}

static size_t finish(uint8_t* out, size_t len) {
  // out[2..len-2] = ID..params; checksum goes last.
  out[len - 1] = checksum(out + 2, len - 3);
  return len;
}

size_t buildPing(uint8_t id, uint8_t* out, size_t cap) {
  if (cap < 6) return 0;
  out[0] = 0xFF; out[1] = 0xFF; out[2] = id; out[3] = 2; out[4] = PING;
  return finish(out, 6);
}

size_t buildRead(uint8_t id, uint8_t addr, uint8_t len, uint8_t* out, size_t cap) {
  if (cap < 8) return 0;
  out[0] = 0xFF; out[1] = 0xFF; out[2] = id; out[3] = 4; out[4] = READ;
  out[5] = addr; out[6] = len;
  return finish(out, 8);
}

size_t buildWrite(uint8_t id, uint8_t addr, const uint8_t* data, uint8_t len, uint8_t* out, size_t cap) {
  size_t total = 7 + (size_t)len;
  if (cap < total) return 0;
  out[0] = 0xFF; out[1] = 0xFF; out[2] = id; out[3] = (uint8_t)(len + 3); out[4] = WRITE;
  out[5] = addr;
  for (uint8_t i = 0; i < len; i++) out[6 + i] = data[i];
  return finish(out, total);
}

size_t buildSyncWrite(uint8_t addr, uint8_t len, const uint8_t* ids, const uint8_t* data,
                      uint8_t count, uint8_t* out, size_t cap) {
  size_t params = 2 + (size_t)count * (1 + len);
  size_t total = 4 + 1 + params + 1;   // FF FF ID LEN | INSTR | params | CHK
  if (cap < total || params + 2 > 255) return 0;
  out[0] = 0xFF; out[1] = 0xFF; out[2] = kBroadcast; out[3] = (uint8_t)(params + 2);
  out[4] = SYNC_WRITE; out[5] = addr; out[6] = len;
  size_t k = 7;
  for (uint8_t i = 0; i < count; i++) {
    out[k++] = ids[i];
    for (uint8_t j = 0; j < len; j++) out[k++] = data[i * len + j];
  }
  return finish(out, total);
}

void packGoal(uint8_t acc, int16_t pos, uint16_t speed, uint8_t* o) {
  uint16_t p = encodeSigned(pos, 15);
  o[0] = acc;
  o[1] = (uint8_t)(p & 0xFF); o[2] = (uint8_t)(p >> 8);
  o[3] = 0; o[4] = 0;                       // goal time unused (speed mode)
  o[5] = (uint8_t)(speed & 0xFF); o[6] = (uint8_t)(speed >> 8);
}

bool ReplyParser::feed(uint8_t b, Reply& r) {
  switch (state_) {
    case 0: state_ = (b == 0xFF) ? 1 : 0; return false;
    case 1: state_ = (b == 0xFF) ? 2 : 0; return false;
    case 2:
      if (b == 0xFF) return false;          // tolerate extra 0xFF
      id_ = b; sum_ = b; state_ = 3; return false;
    case 3:
      if (b < 2 || b > 18) { state_ = 0; return false; }
      len_ = b; sum_ += b; idx_ = 0; state_ = 4; return false;
    case 4: {
      // len_ - 1 bytes of (error + data), then checksum
      if (idx_ < len_ - 1) { buf_[idx_++] = b; sum_ += b; return false; }
      state_ = 0;
      if ((uint8_t)(~sum_) != b) { badChecksums++; return false; }
      r.id = id_;
      r.error = buf_[0];
      r.len = (uint8_t)(len_ - 2);
      for (uint8_t i = 0; i < r.len && i < sizeof(r.data); i++) r.data[i] = buf_[1 + i];
      return true;
    }
  }
  state_ = 0;
  return false;
}

}  // namespace sts
}  // namespace zav
