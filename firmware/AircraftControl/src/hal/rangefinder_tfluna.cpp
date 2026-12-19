#include "rangefinder_tfluna.h"

#include "bus.h"

namespace hal {

namespace {
const uint8_t REG_DIST_LOW = 0x00;  // DIST_L, DIST_H (cm), AMP_L, AMP_H
const uint16_t kMinAmp = 100;       // below this the reading is unreliable
const uint16_t kMinCm = 20;
const uint16_t kMaxCm = 800;
}  // namespace

bool RangefinderTfLuna::begin(uint8_t addr) {
  addr_ = addr;
  ok_ = i2cProbe(addr_);
  errors_ = 0;
  return ok_;
}

bool RangefinderTfLuna::setFrameRate(uint16_t hz) {
  if (!ok_) return false;
  const bool a = i2cWrite(addr_, 0x26, static_cast<uint8_t>(hz & 0xFF));
  const bool b = i2cWrite(addr_, 0x27, static_cast<uint8_t>(hz >> 8));
  return a && b;
}

bool RangefinderTfLuna::read(float* distanceM, bool* inLimits) {
  uint8_t b[4];
  if (!i2cRead(addr_, REG_DIST_LOW, b, 4)) {
    if (++errors_ > 20) ok_ = false;
    return false;
  }
  errors_ = 0;
  ok_ = true;
  const uint16_t cm = static_cast<uint16_t>(b[0] | (b[1] << 8));
  const uint16_t amp = static_cast<uint16_t>(b[2] | (b[3] << 8));
  *distanceM = cm * 0.01f;
  *inLimits = amp >= kMinAmp && amp != 0xFFFF && cm >= kMinCm && cm <= kMaxCm;
  return true;
}

}  // namespace hal
