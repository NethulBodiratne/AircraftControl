// bus.h - Tiny I2C / SPI register helpers shared by the sensor drivers,
// plus I2C bus health and recovery.
//
// Every helper counts failures per bus. A bus whose transfers keep failing
// is usually held by a device stuck in the middle of a byte (SDA low after
// a glitch or a brown-out): i2cRecover() clocks SCL until the device lets
// go, sends a STOP and restarts the controller (NXP UM10204, 3.1.16).
#ifndef HAL_BUS_H
#define HAL_BUS_H

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>

namespace hal {

// Failure bookkeeping for one I2C bus.
struct BusHealth {
  uint16_t failRun = 0;      // failed transfers in a row
  uint32_t failTotal = 0;
  uint16_t recoveries = 0;
  uint32_t lastRecoverMs = 0;
};
BusHealth& busHealth(TwoWire& w);

inline void busNote(TwoWire& w, bool ok) {
  BusHealth& h = busHealth(w);
  if (ok) {
    h.failRun = 0;
  } else {
    if (h.failRun < 60000) ++h.failRun;
    ++h.failTotal;
  }
}

inline bool i2cWrite(TwoWire& w, uint8_t addr, uint8_t reg, uint8_t value) {
  w.beginTransmission(addr);
  w.write(reg);
  w.write(value);
  const bool ok = w.endTransmission() == 0;
  busNote(w, ok);
  return ok;
}

inline bool i2cRead(TwoWire& w, uint8_t addr, uint8_t reg, uint8_t* buf, uint8_t len) {
  w.beginTransmission(addr);
  w.write(reg);
  if (w.endTransmission(false) != 0) { busNote(w, false); return false; }
  if (w.requestFrom(addr, len) != len) { busNote(w, false); return false; }
  for (uint8_t i = 0; i < len; ++i) buf[i] = w.read();
  busNote(w, true);
  return true;
}

// Plain read without a register address (some devices just stream data).
inline bool i2cReadRaw(TwoWire& w, uint8_t addr, uint8_t* buf, uint8_t len) {
  if (w.requestFrom(addr, len) != len) { busNote(w, false); return false; }
  for (uint8_t i = 0; i < len; ++i) buf[i] = w.read();
  busNote(w, true);
  return true;
}

inline bool i2cProbe(TwoWire& w, uint8_t addr) {
  w.beginTransmission(addr);
  return w.endTransmission() == 0;  // a missing device is not a bus fault
}

// The main bus (Wire) versions used by most drivers.
inline bool i2cWrite(uint8_t addr, uint8_t reg, uint8_t value) { return i2cWrite(Wire, addr, reg, value); }
inline bool i2cRead(uint8_t addr, uint8_t reg, uint8_t* buf, uint8_t len) { return i2cRead(Wire, addr, reg, buf, len); }
inline bool i2cReadRaw(uint8_t addr, uint8_t* buf, uint8_t len) { return i2cReadRaw(Wire, addr, buf, len); }
inline bool i2cProbe(uint8_t addr) { return i2cProbe(Wire, addr); }

// Start a bus (pins < 0 = the board's default pins).
void i2cBegin(TwoWire& w, int sda, int scl, uint32_t hz);
// Free a stuck bus and restart the controller. Returns true if SDA was
// released. Takes about 0.2 ms.
bool i2cRecover(TwoWire& w, int sda, int scl, uint32_t hz);
// Call once per loop: recovers the bus after 8 failed transfers in a row,
// at most every 250 ms. Returns true when it ran a recovery.
bool i2cService(TwoWire& w, int sda, int scl, uint32_t hz, uint32_t nowMs);

}  // namespace hal

#endif  // HAL_BUS_H
