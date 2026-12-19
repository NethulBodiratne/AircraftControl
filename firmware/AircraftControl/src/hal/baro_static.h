// baro_static.h - the static (altitude) barometer: a BMP581 (0x47/0x46) if
// fitted, otherwise a second BMP280 at 0x77 (SDO to 3.3 V). Two BMP280s
// from one cheap multipack then do both jobs: static at 0x77, pitot at 0x76.
#ifndef HAL_BARO_STATIC_H
#define HAL_BARO_STATIC_H

#include "baro_bmp280.h"
#include "baro_bmp581.h"

namespace hal {

class BaroStatic {
 public:
  bool begin() {
    if (b581_.begin(0x47) || b581_.begin(0x46)) type_ = 1;
    else if (b280_.begin(0x77, true)) type_ = 2;  // never the pitot one at 0x76
    else type_ = 0;
    return type_ != 0;
  }
  bool read(float* p, float* t) {
    return type_ == 1 ? b581_.read(p, t) : type_ == 2 ? b280_.read(p, t) : false;
  }
  bool ok() const { return type_ == 1 ? b581_.ok() : type_ == 2 ? b280_.ok() : false; }
  const char* name() const { return type_ == 1 ? "BMP581" : type_ == 2 ? "BMP280" : "-"; }

 private:
  BaroBmp581 b581_;
  BaroBmp280 b280_;
  uint8_t type_ = 0;
};

}  // namespace hal

#endif  // HAL_BARO_STATIC_H
