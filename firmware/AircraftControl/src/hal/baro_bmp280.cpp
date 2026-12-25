#include "baro_bmp280.h"

#include "bus.h"

namespace hal {

namespace {
// BMP280 datasheet BST-BMP280-DS001
const uint8_t REG_CALIB = 0x88;   // 24 bytes dig_T1..dig_P9, little endian
const uint8_t REG_ID = 0xD0;      // 0x58 (BME280 = 0x60 also works)
const uint8_t REG_RESET = 0xE0;
const uint8_t REG_CTRL_MEAS = 0xF4;
const uint8_t REG_CONFIG = 0xF5;
const uint8_t REG_DATA = 0xF7;    // press msb, lsb, xlsb, temp msb, lsb, xlsb
}  // namespace

bool BaroBmp280::begin(uint8_t addr, bool strict) {
  addr_ = addr;
  ok_ = false;
  if (!i2cProbe(addr_)) {
    // With two BMP280s (static 0x77, pitot 0x76) each must stay on its own
    // address: a missing static sensor must not "find" the pitot one.
    if (strict) return false;
    addr_ = (addr == 0x76) ? 0x77 : 0x76;
    if (!i2cProbe(addr_)) return false;
  }
  uint8_t id = 0;
  if (!i2cRead(addr_, REG_ID, &id, 1) || (id != 0x58 && id != 0x60)) return false;
  i2cWrite(addr_, REG_RESET, 0xB6);
  delay(5);
  uint8_t c[24];
  if (!i2cRead(addr_, REG_CALIB, c, 24)) return false;
  T1_ = c[0] | (c[1] << 8);
  T2_ = static_cast<int16_t>(c[2] | (c[3] << 8));
  T3_ = static_cast<int16_t>(c[4] | (c[5] << 8));
  P1_ = c[6] | (c[7] << 8);
  P2_ = static_cast<int16_t>(c[8] | (c[9] << 8));
  P3_ = static_cast<int16_t>(c[10] | (c[11] << 8));
  P4_ = static_cast<int16_t>(c[12] | (c[13] << 8));
  P5_ = static_cast<int16_t>(c[14] | (c[15] << 8));
  P6_ = static_cast<int16_t>(c[16] | (c[17] << 8));
  P7_ = static_cast<int16_t>(c[18] | (c[19] << 8));
  P8_ = static_cast<int16_t>(c[20] | (c[21] << 8));
  P9_ = static_cast<int16_t>(c[22] | (c[23] << 8));
  if (P1_ == 0) return false;
  if (!configure()) return false;
  delay(50);
  ok_ = true;
  errors_ = 0;
  lastAdcP_ = lastAdcT_ = -1;
  lastNewMs_ = millis();
  return true;
}

bool BaroBmp280::configure() {
  return i2cWrite(addr_, REG_CONFIG, (0 << 5) | (2 << 2)) &&           // standby 0.5 ms, IIR 4
         i2cWrite(addr_, REG_CTRL_MEAS, (2 << 5) | (5 << 2) | 0x03);   // T x2, P x16, normal
}

bool BaroBmp280::read(float* pressurePa, float* tempC) {
  uint8_t b[6];
  if (!i2cRead(addr_, REG_DATA, b, 6)) {
    if (++errors_ > 10) ok_ = false;
    return false;
  }
  const int32_t adcP = (static_cast<int32_t>(b[0]) << 12) | (b[1] << 4) | (b[2] >> 4);
  const int32_t adcT = (static_cast<int32_t>(b[3]) << 12) | (b[4] << 4) | (b[5] >> 4);
  // New data: the BMP280 has no data-ready flag (its "measuring" bit is set
  // for almost the whole cycle in normal mode), but a fresh conversion at
  // x16 oversampling always changes the low bits. Unchanged raw values are
  // the previous sample. Unchanged for 300 ms (about 7 conversions) means
  // the sensor stopped converting - a brown-out puts it back in sleep mode
  // with the last result frozen in its registers - so set it up again.
  const uint32_t now = millis();
  if (adcP == lastAdcP_ && adcT == lastAdcT_) {
    if (now - lastNewMs_ > 300) {
      ok_ = false;
      if (now - lastNewMs_ > 600) {  // try to restart it, twice a second
        configure();
        lastNewMs_ = now - 300;
      }
    }
    return false;
  }
  lastAdcP_ = adcP;
  lastAdcT_ = adcT;
  lastNewMs_ = now;
  // Datasheet 8.2 integer compensation.
  int32_t v1 = ((((adcT >> 3) - (static_cast<int32_t>(T1_) << 1))) * T2_) >> 11;
  int32_t v2 = (((((adcT >> 4) - static_cast<int32_t>(T1_)) *
                  ((adcT >> 4) - static_cast<int32_t>(T1_))) >> 12) * T3_) >> 14;
  const int32_t tFine = v1 + v2;
  const float t = ((tFine * 5 + 128) >> 8) / 100.0f;
  int64_t p1 = static_cast<int64_t>(tFine) - 128000;
  int64_t p2 = p1 * p1 * P6_;
  p2 = p2 + ((p1 * P5_) << 17);
  p2 = p2 + (static_cast<int64_t>(P4_) << 35);
  p1 = ((p1 * p1 * P3_) >> 8) + ((p1 * P2_) << 12);
  p1 = ((static_cast<int64_t>(1) << 47) + p1) * P1_ >> 33;
  if (p1 == 0) return false;
  int64_t p = 1048576 - adcP;
  p = (((p << 31) - p2) * 3125) / p1;
  p1 = (static_cast<int64_t>(P9_) * (p >> 13) * (p >> 13)) >> 25;
  p2 = (static_cast<int64_t>(P8_) * p) >> 19;
  p = ((p + p1 + p2) >> 8) + (static_cast<int64_t>(P7_) << 4);
  const float pa = static_cast<float>(p) / 256.0f;
  if (pa < 30000.0f || pa > 120000.0f) {
    if (++errors_ > 10) ok_ = false;
    return false;
  }
  errors_ = 0;
  ok_ = true;
  *pressurePa = pa;
  *tempC = t;
  return true;
}

}  // namespace hal
