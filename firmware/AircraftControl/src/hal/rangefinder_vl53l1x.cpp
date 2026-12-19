#include "rangefinder_vl53l1x.h"

#include <Wire.h>

#include "bus.h"

namespace hal {

namespace {
// ULD default configuration for registers 0x2D..0x87 (ST, BSD-3-Clause).
const uint8_t kDefaultConfig[] = {
    0x00, 0x01, 0x01, 0x01, 0x02, 0x00, 0x02, 0x08, 0x00, 0x08, 0x10, 0x01,
    0x01, 0x00, 0x00, 0x00, 0x00, 0xff, 0x00, 0x0F, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x20, 0x0b, 0x00, 0x00, 0x02, 0x0a, 0x21, 0x00, 0x00, 0x05, 0x00,
    0x00, 0x00, 0x00, 0xc8, 0x00, 0x00, 0x38, 0xff, 0x01, 0x00, 0x08, 0x00,
    0x00, 0x01, 0xdb, 0x0f, 0x01, 0xf1, 0x0d, 0x01, 0x68, 0x00, 0x80, 0x08,
    0xb8, 0x00, 0x00, 0x00, 0x00, 0x0f, 0x89, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x01, 0x0f, 0x0d, 0x0e, 0x0e, 0x00, 0x00, 0x02, 0xc7, 0xff,
    0x9B, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00};
const uint16_t REG_VHV_LOOP_BOUND = 0x0008;
const uint16_t REG_GPIO_HV_MUX_CTRL = 0x0030;
const uint16_t REG_GPIO_TIO_HV_STATUS = 0x0031;
const uint16_t REG_PHASECAL_TIMEOUT = 0x004B;
const uint16_t REG_TIMEOUT_A = 0x005E;
const uint16_t REG_VCSEL_PERIOD_A = 0x0060;
const uint16_t REG_TIMEOUT_B = 0x0061;
const uint16_t REG_VCSEL_PERIOD_B = 0x0063;
const uint16_t REG_VALID_PHASE_HIGH = 0x0069;
const uint16_t REG_INTERMEASUREMENT = 0x006C;
const uint16_t REG_WOI_SD0 = 0x0078;
const uint16_t REG_INITIAL_PHASE_SD0 = 0x007A;
const uint16_t REG_INTERRUPT_CLEAR = 0x0086;
const uint16_t REG_MODE_START = 0x0087;
const uint16_t REG_RANGE_STATUS = 0x0089;
const uint16_t REG_RANGE_MM = 0x0096;
const uint16_t REG_OSC_CALIBRATE = 0x00DE;
const uint16_t REG_SYSTEM_STATUS = 0x00E5;
const uint16_t REG_MODEL_ID = 0x010F;
}  // namespace

bool RangefinderVl53l1x::wr8(uint16_t reg, uint8_t v) {
  Wire.beginTransmission(addr_);
  Wire.write(static_cast<uint8_t>(reg >> 8));
  Wire.write(static_cast<uint8_t>(reg & 0xFF));
  Wire.write(v);
  const bool ok = Wire.endTransmission() == 0;
  busNote(Wire, ok);
  return ok;
}

bool RangefinderVl53l1x::wr16(uint16_t reg, uint16_t v) {
  Wire.beginTransmission(addr_);
  Wire.write(static_cast<uint8_t>(reg >> 8));
  Wire.write(static_cast<uint8_t>(reg & 0xFF));
  Wire.write(static_cast<uint8_t>(v >> 8));
  Wire.write(static_cast<uint8_t>(v & 0xFF));
  const bool ok = Wire.endTransmission() == 0;
  busNote(Wire, ok);
  return ok;
}

bool RangefinderVl53l1x::wr32(uint16_t reg, uint32_t v) {
  Wire.beginTransmission(addr_);
  Wire.write(static_cast<uint8_t>(reg >> 8));
  Wire.write(static_cast<uint8_t>(reg & 0xFF));
  for (int s = 24; s >= 0; s -= 8) Wire.write(static_cast<uint8_t>((v >> s) & 0xFF));
  const bool ok = Wire.endTransmission() == 0;
  busNote(Wire, ok);
  return ok;
}

bool RangefinderVl53l1x::rd(uint16_t reg, uint8_t* buf, uint8_t len) {
  Wire.beginTransmission(addr_);
  Wire.write(static_cast<uint8_t>(reg >> 8));
  Wire.write(static_cast<uint8_t>(reg & 0xFF));
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(addr_, len) != len) {
    busNote(Wire, false);
    return false;
  }
  for (uint8_t i = 0; i < len; ++i) buf[i] = Wire.read();
  busNote(Wire, true);
  return true;
}

bool RangefinderVl53l1x::begin(uint8_t addr) {
  addr_ = addr;
  ok_ = false;
  errors_ = 0;
  uint8_t id[2];
  if (!rd(REG_MODEL_ID, id, 2) || id[0] != 0xEA || id[1] != 0xCC) return false;
  // wait for the sensor's own boot
  uint8_t st = 0;
  for (int i = 0; i < 50 && st == 0; ++i) {
    if (!rd(REG_SYSTEM_STATUS, &st, 1)) return false;
    if (st == 0) delay(2);
  }
  if (st == 0) return false;
  bool good = true;
  for (uint16_t r = 0x2D; r <= 0x87; ++r) good &= wr8(r, kDefaultConfig[r - 0x2D]);
  // one throw-away measurement (VHV calibration), as the ULD does
  good &= wr8(REG_INTERRUPT_CLEAR, 0x01) && wr8(REG_MODE_START, 0x40);
  uint8_t mux = 0, s = 0;
  good &= rd(REG_GPIO_HV_MUX_CTRL, &mux, 1);
  const uint8_t pol = !((mux & 0x10) >> 4);
  for (int i = 0; i < 150; ++i) {
    if (rd(REG_GPIO_TIO_HV_STATUS, &s, 1) && (s & 1) == pol) break;
    delay(1);
  }
  good &= wr8(REG_INTERRUPT_CLEAR, 0x01) && wr8(REG_MODE_START, 0x00);
  good &= wr8(REG_VHV_LOOP_BOUND, 0x09) && wr8(0x000B, 0x00);
  // Short distance mode: best in sunlight.
  good &= wr8(REG_PHASECAL_TIMEOUT, 0x14) && wr8(REG_VCSEL_PERIOD_A, 0x07) &&
          wr8(REG_VCSEL_PERIOD_B, 0x05) && wr8(REG_VALID_PHASE_HIGH, 0x38) &&
          wr16(REG_WOI_SD0, 0x0705) && wr16(REG_INITIAL_PHASE_SD0, 0x0606);
  // 33 ms timing budget (short mode values).
  good &= wr16(REG_TIMEOUT_A, 0x00D6) && wr16(REG_TIMEOUT_B, 0x006E);
  ok_ = good;
  good &= setFrameRate(25);
  good &= wr8(REG_INTERRUPT_CLEAR, 0x01) && wr8(REG_MODE_START, 0x40);
  ok_ = good;
  pol_ = pol;  // the interrupt polarity does not change: read it once, here
  paused_ = false;
  lastNewMs_ = millis();
  return ok_;
}

bool RangefinderVl53l1x::pause() {
  if (paused_) return true;
  if (!wr8(REG_MODE_START, 0x00)) return false;
  paused_ = true;
  return true;
}

bool RangefinderVl53l1x::resume() {
  if (!paused_) return true;
  if (!(wr8(REG_INTERRUPT_CLEAR, 0x01) && wr8(REG_MODE_START, 0x40))) return false;
  paused_ = false;
  lastNewMs_ = millis();  // the first sample is one period away
  return true;
}

bool RangefinderVl53l1x::setFrameRate(uint16_t hz) {
  if (!ok_) return false;
  if (hz < 1) hz = 1;
  // Above 25 Hz (landing, take-off, low flight) switch to the short 20 ms
  // timing budget: up to 40 readings a second, a little noisier, so the
  // flare and the touchdown see the ground sooner. Otherwise 33 ms.
  const bool fast = hz > 25;
  if (hz > 40) hz = 40;  // the period may not be shorter than the budget + overhead
  if (fast != fastBudget_) {
    bool good = wr8(REG_MODE_START, 0x00);  // stop, change the budget, restart
    good &= fast ? (wr16(REG_TIMEOUT_A, 0x0051) && wr16(REG_TIMEOUT_B, 0x006E))   // 20 ms (ST ULD, short mode)
                 : (wr16(REG_TIMEOUT_A, 0x00D6) && wr16(REG_TIMEOUT_B, 0x006E));  // 33 ms
    good &= wr8(REG_INTERRUPT_CLEAR, 0x01) && wr8(REG_MODE_START, 0x40);
    if (!good) return false;
    fastBudget_ = fast;
  }
  uint8_t b[2];
  if (!rd(REG_OSC_CALIBRATE, b, 2)) return false;
  const uint32_t pll = static_cast<uint32_t>((b[0] << 8) | b[1]) & 0x3FF;
  const uint32_t ms = 1000u / hz;
  periodMs_ = static_cast<uint16_t>(ms);
  lastNewMs_ = millis();  // give the new rate time to deliver
  return wr32(REG_INTERMEASUREMENT, pll * ms * 1075u / 1000u);
}

// Returns true only for a NEW measurement (the sensor's data-ready flag).
// No new measurement for about 3 periods means the sensor stopped ranging
// (a reset puts it back in standby, still answering on I2C): ok() then
// goes false, so the flight core never flies on a frozen height.
bool RangefinderVl53l1x::read(float* distanceM, bool* inLimits) {
  const uint32_t now = millis();
  if (paused_) return false;
  lastPollMs_ = now;
  const uint32_t staleMs = 3u * periodMs_ + 20u;
  uint8_t s = 0;
  // One status read per poll (the polarity was read at start-up).
  if (!rd(REG_GPIO_TIO_HV_STATUS, &s, 1)) {
    if (++errors_ > 20) ok_ = false;
    return false;
  }
  errors_ = 0;
  if ((s & 1) != pol_) {  // nothing new yet
    if (now - lastNewMs_ > staleMs) ok_ = false;
    return false;
  }
  uint8_t st = 0, mm[2];
  if (!rd(REG_RANGE_STATUS, &st, 1) || !rd(REG_RANGE_MM, mm, 2)) return false;
  // If this write fails the flag stays set and the same sample would be
  // read again; the next read retries the clear.
  wr8(REG_INTERRUPT_CLEAR, 0x01);
  const uint16_t mmv = static_cast<uint16_t>((mm[0] << 8) | mm[1]);
  lastMm_ = mmv;
  lastIn_ = (st & 0x1F) == 9;  // 9 = range valid
  lastNewMs_ = now;
  ok_ = true;
  *distanceM = lastMm_ * 0.001f;
  *inLimits = lastIn_ && lastMm_ > 0 && lastMm_ <= 4000;
  return true;
}

}  // namespace hal
