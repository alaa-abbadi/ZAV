#pragma once
// UART side of the ST3215 servo bus (half duplex, 1 Mbps, DIR pin = UART RTS).
// Only the arm task (core 0) talks on this bus.
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include "sts_protocol.h"

struct ServoState {
  bool online = false;
  int16_t position = 0;     // ticks 0..4095
  int16_t speed = 0;        // ticks/s
  int16_t load = 0;         // 0.1 % units, signed
  float voltage = 0;        // V
  uint8_t temperature = 0;  // deg C
  uint8_t error = 0;        // status bits from the last reply
  uint8_t misses = 0;       // consecutive unanswered requests
};

class ServoBus {
 public:
  void begin();
  bool ping(uint8_t id);
  bool read(uint8_t id, uint8_t addr, uint8_t len, uint8_t* out, uint8_t* errorOut = nullptr);
  bool write(uint8_t id, uint8_t addr, const uint8_t* data, uint8_t len, bool waitReply = true);
  bool write8(uint8_t id, uint8_t addr, uint8_t v) { return write(id, addr, &v, 1); }
  bool write16(uint8_t id, uint8_t addr, uint16_t v) {
    uint8_t d[2] = {(uint8_t)(v & 0xFF), (uint8_t)(v >> 8)};
    return write(id, addr, d, 2);
  }
  // Sync-write goal position + speed to several servos in one packet (no reply).
  void syncGoal(const uint8_t* ids, const int16_t* pos, const uint16_t* speed, uint8_t count, uint8_t acc);
  // Read position, speed, load, voltage, temperature in one request (8 bytes at 56).
  bool readFeedback(uint8_t id, ServoState& s);
  bool torque(uint8_t id, bool on) { return write8(id, zav::sts::TORQUE_ENABLE, on ? 1 : 0); }
  bool torqueAll(bool on);
  // EEPROM helpers (servo setup)
  bool changeId(uint8_t oldId, uint8_t newId);
  bool setMiddle(uint8_t id);   // current position becomes 2048
  uint32_t timeouts() const { return timeouts_; }
  uint32_t badChecksums() const { return parser_.badChecksums; }

 private:
  void send(const uint8_t* pkt, size_t n);
  bool waitReply(uint8_t id, zav::sts::Reply& r, uint32_t timeoutUs);
  zav::sts::ReplyParser parser_;
  uint32_t timeouts_ = 0;
  SemaphoreHandle_t mutex_ = nullptr;   // arm task and console share the bus
  friend class BusLock;
};

extern ServoBus g_servos;
