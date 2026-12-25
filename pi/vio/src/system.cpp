#include "system.h"

#include <cstdio>
#include <cstring>
#include <ctime>
#include <dirent.h>
#include <fstream>
#include <sstream>

namespace vio {

namespace {
long readLong(const char* path, int base = 10) {
  FILE* f = std::fopen(path, "r");
  if (!f) return 0;
  char buf[64] = {0};
  const bool ok = std::fgets(buf, sizeof(buf), f) != nullptr;
  std::fclose(f);
  return ok ? std::strtol(buf, nullptr, base) : 0;
}
bool writeStr(const std::string& path, const std::string& v) {
  FILE* f = std::fopen(path.c_str(), "w");
  if (!f) return false;
  const bool ok = std::fputs(v.c_str(), f) >= 0;
  std::fclose(f);
  return ok;
}
}  // namespace

int64_t monotonicNs() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

std::string timestampDir() {
  const std::time_t t = std::time(nullptr);
  std::tm tm;
  localtime_r(&t, &tm);
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y%m%d-%H%M%S", &tm);
  return buf;
}

int System::cpuPercent() {
  std::ifstream f("/proc/stat");
  std::string cpu;
  uint64_t v[8] = {0};
  if (!(f >> cpu)) return 0;
  for (int i = 0; i < 8; ++i) f >> v[i];
  uint64_t total = 0;
  for (int i = 0; i < 8; ++i) total += v[i];
  const uint64_t idle = v[3] + v[4];
  const uint64_t dt = total - lastTotal_, di = idle - lastIdle_;
  lastTotal_ = total;
  lastIdle_ = idle;
  if (dt == 0) return 0;
  return static_cast<int>(100 * (dt - di) / dt);
}

int System::temperatureC() const {
  if (tempOverride_ > -1000) return tempOverride_;
  return static_cast<int>(readLong("/sys/class/thermal/thermal_zone0/temp") / 1000);
}

int System::freqMhz() const {
  return static_cast<int>(readLong("/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq") / 1000);
}

uint32_t System::throttled() const {
  return static_cast<uint32_t>(readLong("/sys/devices/platform/soc/soc:firmware/get_throttled", 16));
}

bool System::setMaxFreqMhz(int mhz) {
  const std::string base = "/sys/devices/system/cpu/cpufreq/policy0/";
  // Prefer a governor that drops the clock between frames.
  if (!writeStr(base + "scaling_governor", "schedutil")) writeStr(base + "scaling_governor", "ondemand");
  return writeStr(base + "scaling_max_freq", std::to_string(mhz * 1000));
}

bool System::setWifi(bool on) {
  DIR* d = opendir("/sys/class/rfkill");
  if (!d) return false;
  bool any = false;
  while (dirent* e = readdir(d)) {
    if (std::strncmp(e->d_name, "rfkill", 6) != 0) continue;
    const std::string dir = std::string("/sys/class/rfkill/") + e->d_name + "/";
    std::ifstream t(dir + "type");
    std::string type;
    t >> type;
    if (type == "wlan") any = writeStr(dir + "soft", on ? "0" : "1") || any;
  }
  closedir(d);
  return any;
}

}  // namespace vio
