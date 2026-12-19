#include "bus.h"

namespace hal {

namespace {
BusHealth gHealth[2];
}

BusHealth& busHealth(TwoWire& w) {
  return (&w == &Wire) ? gHealth[0] : gHealth[1];
}

void i2cBegin(TwoWire& w, int sda, int scl, uint32_t hz) {
#if defined(ARDUINO_ARCH_ESP32)
  if (sda >= 0 && scl >= 0) w.begin(sda, scl);
  else w.begin();
  w.setClock(hz);
  w.setTimeOut(5);  // ms: a stuck bus costs at most 5 ms per transfer
#else
  (void)sda;
  (void)scl;
  w.begin();
  w.setClock(hz);
#if defined(WIRE_HAS_TIMEOUT)
  w.setWireTimeout(3000, true);
#endif
#endif
}

bool i2cRecover(TwoWire& w, int sda, int scl, uint32_t hz) {
  if (sda < 0 || scl < 0) {  // the board's default I2C pins
    sda = SDA;
    scl = SCL;
  }
  if (sda < 0 || scl < 0) return false;
  BusHealth& h = busHealth(w);
  ++h.recoveries;
  h.failRun = 0;
  w.end();
  // Open-drain by hand: drive LOW, or release to the pull-up.
  pinMode(sda, INPUT_PULLUP);
  pinMode(scl, INPUT_PULLUP);
  delayMicroseconds(5);
  // Up to 9 clocks: a slave holding SDA low finishes its byte and lets go.
  for (int i = 0; i < 9 && digitalRead(sda) == LOW; ++i) {
    pinMode(scl, OUTPUT);
    digitalWrite(scl, LOW);
    delayMicroseconds(5);
    pinMode(scl, INPUT_PULLUP);
    delayMicroseconds(5);
  }
  // STOP: SDA low -> high while SCL is high.
  pinMode(sda, OUTPUT);
  digitalWrite(sda, LOW);
  delayMicroseconds(5);
  pinMode(sda, INPUT_PULLUP);
  delayMicroseconds(5);
  const bool freed = digitalRead(sda) == HIGH && digitalRead(scl) == HIGH;
  i2cBegin(w, sda, scl, hz);
  return freed;
}

bool i2cService(TwoWire& w, int sda, int scl, uint32_t hz, uint32_t nowMs) {
  BusHealth& h = busHealth(w);
  if (h.failRun < 8) return false;
  if (h.lastRecoverMs != 0 && nowMs - h.lastRecoverMs < 250) return false;
  h.lastRecoverMs = nowMs ? nowMs : 1;
  i2cRecover(w, sda, scl, hz);
  return true;
}

}  // namespace hal
