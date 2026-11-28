#include "airspeed_ms4525.h"

#include "bus.h"

namespace hal {

bool AirspeedMs4525::begin(uint8_t addr) {
  addr_ = addr;
  ok_ = i2cProbe(addr_);
  errors_ = 0;
  return ok_;
}

bool AirspeedMs4525::read(float* diffPressurePa) {
  uint8_t b[4];
  if (!i2cReadRaw(addr_, b, 4)) {
    if (++errors_ > 20) ok_ = false;
    return false;
  }
  const uint8_t status = b[0] >> 6;  // 0 ok, 2 stale, 3 fault
  if (status == 3) {
    if (++errors_ > 20) ok_ = false;
    return false;
  }
  if (status == 2) return false;  // no new data yet, not an error
  errors_ = 0;
  ok_ = true;
  const uint16_t counts = static_cast<uint16_t>(((b[0] & 0x3F) << 8) | b[1]);
  // Type A, +/-1 psi: 10 %..90 % of 16383 counts spans -1..+1 psi.
  const float psi = (counts - 0.1f * 16383.0f) * 2.0f / (0.8f * 16383.0f) - 1.0f;
  lastRaw_ = psi * 6894.757f;
  *diffPressurePa = lastRaw_ - offset_;
  return true;
}

void AirspeedMs4525::accumulateZero(float rawPa) {
  zeroSum_ += rawPa;
  ++zeroCount_;
}

void AirspeedMs4525::finishZero() {
  if (zeroCount_ > 10) offset_ = zeroSum_ / zeroCount_;
  zeroSum_ = 0.0f;
  zeroCount_ = 0;
}

}  // namespace hal
