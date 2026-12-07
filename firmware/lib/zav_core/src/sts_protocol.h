#pragma once
// Feetech STS / Waveshare ST3215 serial bus servo protocol (packets only).
// The UART part lives in src/servo_bus.cpp; this file only builds and checks
// bytes, so it can be unit tested on a PC.
//
// Packet:   FF FF  ID  LEN  INSTR  PARAM...  CHECKSUM
// LEN = number of params + 2.  CHECKSUM = ~(ID + LEN + INSTR + params) & 0xFF
// Reply:    FF FF  ID  LEN  ERROR  DATA...   CHECKSUM
// Multi-byte values are little endian (low byte first) on STS servos.
#include <cstddef>
#include <cstdint>

namespace zav {
namespace sts {

constexpr uint8_t kBroadcast = 0xFE;

enum Instr : uint8_t {
  PING = 0x01, READ = 0x02, WRITE = 0x03, REG_WRITE = 0x04, ACTION = 0x05,
  RESET = 0x06, SYNC_READ = 0x82, SYNC_WRITE = 0x83,
};

// Memory table (STS3215 / ST3215)
enum Reg : uint8_t {
  MODEL_L = 3, ID = 5, BAUD = 6, MIN_ANGLE_L = 9, MAX_ANGLE_L = 11,
  MAX_TEMP = 13, MAX_INPUT_V = 14, MIN_INPUT_V = 15, MAX_TORQUE_L = 16,
  OFS_L = 31, MODE = 33,
  TORQUE_ENABLE = 40, ACC = 41, GOAL_POSITION_L = 42, GOAL_TIME_L = 44,
  GOAL_SPEED_L = 46, TORQUE_LIMIT_L = 48, LOCK = 55,
  PRESENT_POSITION_L = 56, PRESENT_SPEED_L = 58, PRESENT_LOAD_L = 60,
  PRESENT_VOLTAGE = 62, PRESENT_TEMPERATURE = 63, MOVING = 66, PRESENT_CURRENT_L = 69,
};

// Error bits in the reply status byte
enum ErrBits : uint8_t {
  ERR_VOLTAGE = 0x01, ERR_SENSOR = 0x02, ERR_TEMP = 0x04, ERR_CURRENT = 0x08,
  ERR_ANGLE = 0x10, ERR_OVERLOAD = 0x20,
};

uint8_t checksum(const uint8_t* bytesFromId, size_t n);

// Each builder writes into `out` and returns the packet length (0 if it does not fit).
size_t buildPing(uint8_t id, uint8_t* out, size_t cap);
size_t buildRead(uint8_t id, uint8_t addr, uint8_t len, uint8_t* out, size_t cap);
size_t buildWrite(uint8_t id, uint8_t addr, const uint8_t* data, uint8_t len, uint8_t* out, size_t cap);
// Sync write of `len` bytes starting at `addr` to `count` servos.
// `data` holds count * len bytes in the same order as `ids`.
size_t buildSyncWrite(uint8_t addr, uint8_t len, const uint8_t* ids, const uint8_t* data,
                      uint8_t count, uint8_t* out, size_t cap);

// Pack acc + position + time + speed for GOAL block (7 bytes at ACC).
void packGoal(uint8_t acc, int16_t pos, uint16_t speed, uint8_t* out7);

// Signed values: STS uses sign-magnitude with bit 15 (speed, position) or bit 10 (load).
inline int16_t decodeSigned(uint16_t raw, int signBit) {
  uint16_t mask = (uint16_t)(1u << signBit);
  int16_t mag = (int16_t)(raw & (mask - 1));
  return (raw & mask) ? (int16_t)-mag : mag;
}
inline uint16_t encodeSigned(int16_t v, int signBit) {
  if (v < 0) return (uint16_t)((-v) | (1u << signBit));
  return (uint16_t)v;
}

struct Reply {
  uint8_t id = 0;
  uint8_t error = 0;
  uint8_t data[16] = {0};
  uint8_t len = 0;   // data bytes
};

// Incremental parser: feed bytes one by one; returns true when a full,
// checksum-valid reply is ready in `r`. Skips garbage and partial frames.
class ReplyParser {
 public:
  void reset() { state_ = 0; }
  bool feed(uint8_t b, Reply& r);
  uint32_t badChecksums = 0;
 private:
  int state_ = 0;
  uint8_t id_ = 0, len_ = 0, idx_ = 0, sum_ = 0;
  uint8_t buf_[20];
};

}  // namespace sts
}  // namespace zav
