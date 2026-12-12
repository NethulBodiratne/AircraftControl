#include "storage.h"

#include "../board_config.h"

#if HAS_PARAM_STORAGE
#include <Preferences.h>
#endif
#if HAS_FLASH_LOG
#include <FS.h>
#include <LittleFS.h>
#include <freertos/FreeRTOS.h>
#include <freertos/stream_buffer.h>
#include <freertos/task.h>
#include <esp_task_wdt.h>
#endif

namespace hal {

// ---------------------------------------------------------------------------
// Parameters
// ---------------------------------------------------------------------------
#if HAS_PARAM_STORAGE
namespace {
// Changes whenever the parameter list changes, so old blobs are ignored.
uint32_t paramsSignature() {
  uint32_t h = 2166136261u;
  for (int i = 0; i < fc::paramCount(); ++i) {
    for (const char* c = fc::paramName(i); *c; ++c) {
      h ^= static_cast<uint8_t>(*c);
      h *= 16777619u;
    }
  }
  return h ^ sizeof(fc::Params);
}
}  // namespace

bool loadParams(fc::Params& p) {
  Preferences prefs;
  if (!prefs.begin("fc", true)) return false;
  bool ok = false;
  if (prefs.getUInt("sig", 0) == paramsSignature() &&
      prefs.getBytesLength("params") == sizeof(fc::Params)) {
    fc::Params tmp;
    prefs.getBytes("params", &tmp, sizeof(tmp));
    if (fc::validateParams(tmp) == 0) {
      p = tmp;
      ok = true;
    }
  }
  prefs.end();
  return ok;
}

bool saveParams(const fc::Params& p) {
  Preferences prefs;
  if (!prefs.begin("fc", false)) return false;
  const bool ok = prefs.putBytes("params", &p, sizeof(p)) == sizeof(p);
  prefs.putUInt("sig", paramsSignature());
  prefs.end();
  return ok;
}

void eraseParams() {
  Preferences prefs;
  if (prefs.begin("fc", false)) {
    prefs.remove("params");
    prefs.remove("sig");
    prefs.end();
  }
}

uint8_t loadMission(uint8_t fallback) {
  Preferences prefs;
  if (!prefs.begin("fc", true)) return fallback;
  const uint8_t m = prefs.getUChar("mission", fallback);
  prefs.end();
  return m;
}

void saveMission(uint8_t mission) {
  Preferences prefs;
  if (prefs.begin("fc", false)) {
    prefs.putUChar("mission", mission);
    prefs.end();
  }
}

bool loadWifi(char* ssid, size_t ssidCap, char* pass, size_t passCap) {
  Preferences prefs;
  if (!prefs.begin("wifi", true)) return false;
  prefs.getString("ssid", ssid, ssidCap);
  prefs.getString("pass", pass, passCap);
  prefs.end();
  return ssid[0] != '\0';
}

void saveWifi(const char* ssid, const char* pass) {
  Preferences prefs;
  if (prefs.begin("wifi", false)) {
    prefs.putString("ssid", ssid);
    prefs.putString("pass", pass);
    prefs.end();
  }
}
#else
bool loadWifi(char* ssid, size_t, char*, size_t) { ssid[0] = '\0'; return false; }
void saveWifi(const char*, const char*) {}
bool loadParams(fc::Params&) { return false; }
bool saveParams(const fc::Params&) { return false; }
void eraseParams() {}
uint8_t loadMission(uint8_t fallback) { return fallback; }
void saveMission(uint8_t) {}
#endif

// ---------------------------------------------------------------------------
// Flight log
// ---------------------------------------------------------------------------
#if HAS_FLASH_LOG
namespace {
StreamBufferHandle_t gStream = nullptr;
volatile bool gOpenRequest = false;
volatile bool gCloseRequest = false;
char gNextName[24];
const size_t kBufBytes = 24 * 1024;
const int kMaxLogs = 20;

int highestLogNumber() {
  int best = 0;
  File root = LittleFS.open("/");
  if (!root) return 0;
  File f = root.openNextFile();
  while (f) {
    esp_task_wdt_reset();  // long flash work: keep the watchdog fed
    const char* n = f.name();
    if (n[0] == '/') ++n;
    if (strncmp(n, "log", 3) == 0) {
      const int v = atoi(n + 3);
      if (v > best) best = v;
    }
    f = root.openNextFile();
  }
  return best;
}

void writerTask(void*) {
  File file;
  static char chunk[512];
  uint32_t lastFlush = millis();
  for (;;) {
    if (gOpenRequest) {
      if (file) file.close();
      file = LittleFS.open(gNextName, FILE_WRITE);
      gOpenRequest = false;
    }
    const size_t n = xStreamBufferReceive(gStream, chunk, sizeof(chunk),
                                          pdMS_TO_TICKS(50));
    if (n > 0 && file) file.write(reinterpret_cast<uint8_t*>(chunk), n);
    if (file && millis() - lastFlush > 1000) {
      file.flush();
      lastFlush = millis();
    }
    if (gCloseRequest && xStreamBufferIsEmpty(gStream)) {
      if (file) file.close();
      gCloseRequest = false;
    }
  }
}
}  // namespace

bool FlightLog::begin() {
  ok_ = LittleFS.begin(true);  // formats on first use
  if (!ok_) return false;
  gStream = xStreamBufferCreate(kBufBytes, 1);
  if (!gStream) {
    ok_ = false;
    return false;
  }
  // Run the writer on the other core (where available) at low priority.
#if CONFIG_FREERTOS_UNICORE
  xTaskCreate(writerTask, "fclog", 4096, nullptr, 1, nullptr);
#else
  xTaskCreatePinnedToCore(writerTask, "fclog", 4096, nullptr, 1, nullptr, 0);
#endif
  return true;
}

void FlightLog::startFlight() {
  if (!ok_) return;
  int n = highestLogNumber() + 1;
  // Keep the newest kMaxLogs files and at least 25 % free space.
  for (int old = n - kMaxLogs; old > 0; --old) {
    esp_task_wdt_reset();
    char name[24];
    snprintf(name, sizeof(name), "/log%03d.csv", old);
    if (LittleFS.exists(name)) LittleFS.remove(name);
  }
  if (LittleFS.totalBytes() > 0 &&
      LittleFS.usedBytes() > LittleFS.totalBytes() * 3 / 4) {
    for (int old = 1; old < n; ++old) {
      esp_task_wdt_reset();
      char name[24];
      snprintf(name, sizeof(name), "/log%03d.csv", old);
      if (LittleFS.exists(name)) {
        LittleFS.remove(name);
        if (LittleFS.usedBytes() < LittleFS.totalBytes() / 2) break;
      }
    }
  }
  snprintf(gNextName, sizeof(gNextName), "/log%03d.csv", n);
  gOpenRequest = true;
  active_ = true;
}

void FlightLog::endFlight() {
  if (!ok_ || !active_) return;
  gCloseRequest = true;
  active_ = false;
}

void FlightLog::line(const char* text) {
  if (!ok_ || !active_ || !gStream) return;
  const size_t len = strlen(text);
  if (xStreamBufferSpacesAvailable(gStream) < len + 1) {
    ++dropped_;
    return;
  }
  xStreamBufferSend(gStream, text, len, 0);
  xStreamBufferSend(gStream, "\n", 1, 0);
}

void FlightLog::list(Print& out) {
  if (!ok_) {
    out.println(F("flash log not available"));
    return;
  }
  File root = LittleFS.open("/");
  File f = root.openNextFile();
  while (f) {
    esp_task_wdt_reset();  // long flash work: keep the watchdog fed
    out.print(f.name());
    out.print(F("  "));
    out.print(static_cast<unsigned long>(f.size()));
    out.println(F(" bytes"));
    f = root.openNextFile();
  }
  out.print(F("used "));
  out.print(static_cast<unsigned long>(LittleFS.usedBytes()));
  out.print(F(" of "));
  out.println(static_cast<unsigned long>(LittleFS.totalBytes()));
}

void FlightLog::dump(Print& out, int index) {
  if (!ok_) return;
  char name[24];
  snprintf(name, sizeof(name), "/log%03d.csv", index);
  File f = LittleFS.open(name, FILE_READ);
  if (!f) {
    out.println(F("no such log"));
    return;
  }
  uint8_t buf[256];
  while (f.available()) {
    esp_task_wdt_reset();
    const size_t n = f.read(buf, sizeof(buf));
    out.write(buf, n);
  }
  f.close();
  out.println(F("--- end of log ---"));
}

void FlightLog::eraseAll(Print& out) {
  if (!ok_ || active_) {
    out.println(F("cannot erase now"));
    return;
  }
  // Collect names first: deleting while iterating is not safe.
  char names[kMaxLogs + 12][24];
  int count = 0;
  File root = LittleFS.open("/");
  File f = root.openNextFile();
  while (f && count < kMaxLogs + 12) {
    const char* n = f.name();
    snprintf(names[count++], sizeof(names[0]), "/%s", n[0] == '/' ? n + 1 : n);
    f = root.openNextFile();
  }
  root.close();
  for (int i = 0; i < count; ++i) {
    esp_task_wdt_reset();
    LittleFS.remove(names[i]);
  }
  out.println(F("logs erased"));
}
#else
bool FlightLog::begin() { return false; }
void FlightLog::startFlight() {}
void FlightLog::endFlight() {}
void FlightLog::line(const char*) {}
void FlightLog::list(Print& out) { out.println(F("no flash log on this board")); }
void FlightLog::dump(Print&, int) {}
void FlightLog::eraseAll(Print&) {}
#endif

}  // namespace hal
