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
#include <esp_heap_caps.h>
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

// A length and a version of its own: a changed structure is not read.
const uint8_t kEcoVersion = 1;

bool loadEco(fc::EcoLearned& l) {
  Preferences prefs;
  if (!prefs.begin("eco", true)) return false;
  const bool ok = prefs.getUChar("ver", 0) == kEcoVersion && prefs.getBytesLength("l") == sizeof(l) &&
                  prefs.getBytes("l", &l, sizeof(l)) == sizeof(l);
  prefs.end();
  return ok;   // (EcoSpeed::load checks the values)
}

bool saveEco(const fc::EcoLearned& l) {
  Preferences prefs;
  if (!prefs.begin("eco", false)) return false;
  const bool ok = prefs.putBytes("l", &l, sizeof(l)) == sizeof(l) && prefs.putUChar("ver", kEcoVersion) == 1;
  prefs.end();
  return ok;
}

void eraseEco() {
  Preferences prefs;
  if (prefs.begin("eco", false)) {
    prefs.clear();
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
bool loadEco(fc::EcoLearned&) { return false; }
bool saveEco(const fc::EcoLearned&) { return false; }
void eraseEco() {}
uint8_t loadMission(uint8_t fallback) { return fallback; }
void saveMission(uint8_t) {}
#endif

// ---------------------------------------------------------------------------
// Flight log
// ---------------------------------------------------------------------------
#if HAS_FLASH_LOG
// The log is held in RAM during the flight and written to flash only once
// the plane is disarmed. Writing or erasing flash pauses code running from
// flash on BOTH cores (the caches are switched off), and a 4 KB sector
// erase takes ~45 ms: written as it came, the 25 Hz log would freeze the
// control loop for about 9 cycles every second or so.
//
// The RAM buffer is in PSRAM where the board has it (the Nano ESP32 has
// 8 MB; 4 MB holds about 18 minutes). Without PSRAM a 48 KB internal buffer
// keeps the first ~13 s of each flight; later lines are counted as dropped.
namespace {
StreamBufferHandle_t gStream = nullptr;
StaticStreamBuffer_t gStreamStruct;
TaskHandle_t gWriter = nullptr;
volatile bool gFlashAllowed = true;  // false from arming to disarm
volatile bool gIdle = true;          // writer has nothing left to write
int gNextNumber = 1;
size_t gBufBytes = 0;
bool gPsram = false;
const size_t kPsramBytes = 4u * 1024u * 1024u;
const size_t kInternalBytes = 48u * 1024u;
const int kMaxLogs = 20;
const char kMarker = '\x01';  // "\x01/log007.csv\n" in the stream: start a new file

int highestLogNumber() {
  int best = 0;
  File root = LittleFS.open("/");
  if (!root) return 0;
  File f = root.openNextFile();
  while (f) {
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

// Keeps the newest kMaxLogs files and at least 25 % free space. Runs in the
// writer task, only while disarmed.
void pruneLogs(int newest) {
  for (int old = newest - kMaxLogs; old > 0; --old) {
    char name[24];
    snprintf(name, sizeof(name), "/log%03d.csv", old);
    if (LittleFS.exists(name)) LittleFS.remove(name);
  }
  if (LittleFS.totalBytes() > 0 && LittleFS.usedBytes() > LittleFS.totalBytes() * 3 / 4) {
    for (int old = 1; old < newest; ++old) {
      char name[24];
      snprintf(name, sizeof(name), "/log%03d.csv", old);
      if (LittleFS.exists(name)) {
        LittleFS.remove(name);
        if (LittleFS.usedBytes() < LittleFS.totalBytes() / 2) break;
      }
    }
  }
}

void writerTask(void*) {
  File file;
  static char chunk[1024];
  size_t have = 0, at = 0;  // chunk[at..have) still to write
  char name[24];
  size_t nameLen = 0;
  bool inMarker = false;
  for (;;) {
    // Nothing touches flash while armed: sleep until disarm wakes us.
    if (!gFlashAllowed) {
      ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
      continue;
    }
    if (at == have) {
      // Event-driven: block until there is something to write. The short
      // timeout only lets an open file be closed once the buffer is empty.
      have = xStreamBufferReceive(gStream, chunk, sizeof(chunk), file ? pdMS_TO_TICKS(200) : portMAX_DELAY);
      at = 0;
      if (have == 0) {
        if (file) file.close();  // flushes
        gIdle = true;
        continue;
      }
      gIdle = false;
    }
    if (!gFlashAllowed) continue;  // armed again while we waited: keep the chunk
    // Split the chunk at file markers.
    while (at < have && gFlashAllowed) {
      if (inMarker) {
        const char c = chunk[at++];
        if (c == '\n') {
          name[nameLen] = '\0';
          inMarker = false;
          if (file) file.close();
          pruneLogs(atoi(name + 4));
          file = LittleFS.open(name, FILE_WRITE);
        } else if (nameLen + 1 < sizeof(name)) {
          name[nameLen++] = c;
        }
        continue;
      }
      size_t end = at;
      while (end < have && chunk[end] != kMarker) ++end;
      if (end > at && file) file.write(reinterpret_cast<uint8_t*>(chunk + at), end - at);
      at = end;
      if (at < have && chunk[at] == kMarker) {
        ++at;
        inMarker = true;
        nameLen = 0;
      }
    }
  }
}

// LittleFS on the board's data partition: "spiffs" on most ESP32 boards,
// "ffat" on the Nano ESP32's default layout (app3M_fat9M_16MB).
bool mountFs() {
  if (LittleFS.begin(true)) return true;
  return LittleFS.begin(true, "/littlefs", 10, "ffat");
}
}  // namespace

bool FlightLog::begin() {
  ok_ = mountFs();
  if (!ok_) return false;
  gNextNumber = highestLogNumber() + 1;
  uint8_t* storage = nullptr;
#if defined(BOARD_HAS_PSRAM) || defined(CONFIG_SPIRAM)
  if (psramFound()) {
    storage = static_cast<uint8_t*>(heap_caps_malloc(kPsramBytes + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (storage) {
      gBufBytes = kPsramBytes;
      gPsram = true;
    }
  }
#endif
  if (!storage) {
    storage = static_cast<uint8_t*>(heap_caps_malloc(kInternalBytes + 1, MALLOC_CAP_8BIT));
    gBufBytes = kInternalBytes;
  }
  if (storage) gStream = xStreamBufferCreateStatic(gBufBytes, 1, storage, &gStreamStruct);
  if (!gStream) {
    ok_ = false;
    return false;
  }
#if CONFIG_FREERTOS_UNICORE
  xTaskCreate(writerTask, "fclog", 4096, nullptr, 1, &gWriter);
#else
  xTaskCreatePinnedToCore(writerTask, "fclog", 4096, nullptr, 1, &gWriter, 0);
#endif
  return true;
}

void FlightLog::startFlight() {
  if (!ok_) return;
  gFlashAllowed = false;  // from now until disarm, RAM only
  char marker[24];
  const int len = snprintf(marker, sizeof(marker), "%c/log%03d.csv\n", kMarker, gNextNumber++);
  if (xStreamBufferSpacesAvailable(gStream) >= static_cast<size_t>(len)) {
    xStreamBufferSend(gStream, marker, len, 0);
    active_ = true;
  } else {
    ++dropped_;  // still writing an earlier flight and the buffer is full
  }
}

void FlightLog::endFlight() {
  if (!ok_) return;
  active_ = false;
  gFlashAllowed = true;
  if (gWriter) xTaskNotifyGive(gWriter);  // write the flight to flash now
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

size_t FlightLog::pending() const { return gStream ? xStreamBufferBytesAvailable(gStream) : 0; }
size_t FlightLog::capacity() const { return gBufBytes; }
bool FlightLog::inPsram() const { return gPsram; }
bool FlightLog::busy() const { return !gIdle || pending() > 0; }

void FlightLog::list(Print& out) {
  if (!ok_) {
    out.println(F("flash log not available"));
    return;
  }
  out.print(F("buffer "));
  out.print(static_cast<unsigned long>(gBufBytes / 1024));
  out.print(gPsram ? F(" KB in PSRAM, ") : F(" KB internal (no PSRAM), "));
  out.print(static_cast<unsigned long>(pending()));
  out.print(F(" bytes waiting, dropped "));
  out.println(static_cast<unsigned long>(dropped_));
  if (active_ || busy()) {
    out.println(F("(files are listed once the plane is disarmed and the log is written)"));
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
  if (active_ || busy()) {
    out.println(F("log busy: disarm and wait for the write to finish"));
    return;
  }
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
  if (!ok_ || active_ || busy()) {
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
size_t FlightLog::pending() const { return 0; }
size_t FlightLog::capacity() const { return 0; }
bool FlightLog::inPsram() const { return false; }
bool FlightLog::busy() const { return false; }
#endif

}  // namespace hal
