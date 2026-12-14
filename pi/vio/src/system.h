// system.h - Pi health (CPU, temperature, clock, throttling) and the power
// knobs: CPU clock cap and Wi-Fi on/off. Linux sysfs only; every call fails
// quietly (returns 0 / false) where a file is missing, e.g. on a PC.
#pragma once
#include <cstdint>
#include <string>

namespace vio {

class System {
 public:
  int cpuPercent();             // since the last call, whole CPU
  int temperatureC() const;
  void overrideTemperature(int c) { tempOverride_ = c; }  // tests
  int freqMhz() const;
  uint32_t throttled() const;   // firmware flags: bit0 under-voltage now, bit2 throttled now ...
  bool setMaxFreqMhz(int mhz);  // also picks an on-demand governor
  bool setWifi(bool on);        // rfkill soft block of the WLAN radio

 private:
  uint64_t lastTotal_ = 0, lastIdle_ = 0;
  int tempOverride_ = -1000;
};

int64_t monotonicNs();
std::string timestampDir();     // YYYYmmdd-HHMMSS (local time)

}  // namespace vio
