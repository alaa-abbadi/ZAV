#include "servo_bus.h"
#include "config.h"

using namespace zav;

ServoBus g_servos;

// Holds the bus for one request/reply exchange.
class BusLock {
 public:
  explicit BusLock(ServoBus& b) : m_(b.mutex_) { if (m_) xSemaphoreTake(m_, portMAX_DELAY); }
  ~BusLock() { if (m_) xSemaphoreGive(m_); }
 private:
  SemaphoreHandle_t m_;
};

void ServoBus::begin() {
  if (!mutex_) mutex_ = xSemaphoreCreateMutex();
  Serial2.begin(SERVO_BAUD, SERIAL_8N1, PIN_SERVO_RX, PIN_SERVO_TX);
  // RTS on IO4 drives U4's direction: the UART raises it while sending and
  // drops it right after the last stop bit, so replies are never missed.
  Serial2.setPins(PIN_SERVO_RX, PIN_SERVO_TX, -1, PIN_SERVO_DIR);
  Serial2.setMode(UART_MODE_RS485_HALF_DUPLEX);
  Serial2.setRxBufferSize(256);
}

void ServoBus::send(const uint8_t* pkt, size_t n) {
  while (Serial2.available()) Serial2.read();   // drop stale bytes
  parser_.reset();
  Serial2.write(pkt, n);
  Serial2.flush();                               // wait until it is on the wire
  if (SERVO_BUS_ECHO) {                          // swallow our own echo
    uint32_t t0 = micros();
    size_t got = 0;
    while (got < n && micros() - t0 < 2000) {
      if (Serial2.available()) { Serial2.read(); got++; }
    }
  }
}

bool ServoBus::waitReply(uint8_t id, sts::Reply& r, uint32_t timeoutUs) {
  uint32_t t0 = micros();
  while (micros() - t0 < timeoutUs) {
    while (Serial2.available()) {
      if (parser_.feed((uint8_t)Serial2.read(), r) && r.id == id) return true;
    }
    delayMicroseconds(20);
  }
  timeouts_++;
  return false;
}

bool ServoBus::ping(uint8_t id) {
  BusLock lock(*this);
  uint8_t pkt[8];
  size_t n = sts::buildPing(id, pkt, sizeof(pkt));
  send(pkt, n);
  sts::Reply r;
  return waitReply(id, r, 3000);
}

bool ServoBus::read(uint8_t id, uint8_t addr, uint8_t len, uint8_t* out, uint8_t* err) {
  if (len > 16) return false;
  BusLock lock(*this);
  uint8_t pkt[8];
  size_t n = sts::buildRead(id, addr, len, pkt, sizeof(pkt));
  send(pkt, n);
  sts::Reply r;
  if (!waitReply(id, r, 3000)) return false;
  if (r.len != len) return false;
  memcpy(out, r.data, len);
  if (err) *err = r.error;
  return true;
}

bool ServoBus::write(uint8_t id, uint8_t addr, const uint8_t* data, uint8_t len, bool wait) {
  uint8_t pkt[32];
  size_t n = sts::buildWrite(id, addr, data, len, pkt, sizeof(pkt));
  if (!n) return false;
  BusLock lock(*this);
  send(pkt, n);
  if (!wait || id == sts::kBroadcast) return true;
  sts::Reply r;
  return waitReply(id, r, 3000);
}

void ServoBus::syncGoal(const uint8_t* ids, const int16_t* pos, const uint16_t* speed,
                        uint8_t count, uint8_t acc) {
  uint8_t data[7 * 8];
  if (count > 8) count = 8;
  for (uint8_t i = 0; i < count; i++) sts::packGoal(acc, pos[i], speed[i], &data[7 * i]);
  uint8_t pkt[128];
  size_t n = sts::buildSyncWrite(sts::ACC, 7, ids, data, count, pkt, sizeof(pkt));
  if (!n) return;
  BusLock lock(*this);
  send(pkt, n);
}

bool ServoBus::readFeedback(uint8_t id, ServoState& s) {
  uint8_t d[8], err = 0;
  if (!read(id, sts::PRESENT_POSITION_L, 8, d, &err)) {
    if (s.misses < 255) s.misses++;
    if (s.misses >= 5) s.online = false;
    return false;
  }
  s.position = sts::decodeSigned((uint16_t)(d[0] | (d[1] << 8)), 15);
  s.speed = sts::decodeSigned((uint16_t)(d[2] | (d[3] << 8)), 15);
  s.load = sts::decodeSigned((uint16_t)(d[4] | (d[5] << 8)), 10);
  s.voltage = d[6] * 0.1f;
  s.temperature = d[7];
  s.error = err;
  s.misses = 0;
  s.online = true;
  return true;
}

bool ServoBus::torqueAll(bool on) {
  bool ok = true;
  for (int i = 0; i < SERVO_COUNT; i++) ok &= torque(SERVO_IDS[i], on);
  return ok;
}

bool ServoBus::changeId(uint8_t oldId, uint8_t newId) {
  if (!ping(oldId) || ping(newId)) return false;   // new ID must be free
  if (!write8(oldId, sts::LOCK, 0)) return false;   // unlock EEPROM
  write8(oldId, sts::ID, newId);                    // reply comes from the new ID
  delay(10);
  bool ok = write8(newId, sts::LOCK, 1);            // lock again
  return ok && ping(newId);
}

bool ServoBus::setMiddle(uint8_t id) {
  // Writing 128 to TORQUE_ENABLE makes STS servos store the current
  // position as the centre (2048).
  return write8(id, sts::TORQUE_ENABLE, 128);
}
