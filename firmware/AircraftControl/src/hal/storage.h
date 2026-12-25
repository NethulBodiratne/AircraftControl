// storage.h - Persistent parameters (ESP32 NVS) and the on-board flight log
// (ESP32 LittleFS, written by a background task so flash erases never stall
// the control loop). On AVR these compile to no-ops.
#ifndef HAL_STORAGE_H
#define HAL_STORAGE_H

#include <Arduino.h>

#include "../core/eco_speed.h"
#include "../core/params.h"

namespace hal {

// --- parameters ---
bool loadParams(fc::Params& p);         // false if nothing (valid) stored
bool saveParams(const fc::Params& p);
void eraseParams();
// What flights taught the plane about its best range speed (core/eco_speed.h).
// Not a setting: "defaults" and new settings leave it alone.
bool loadEco(fc::EcoLearned& l);
bool saveEco(const fc::EcoLearned& l);
void eraseEco();
uint8_t loadMission(uint8_t fallback);  // for boards without DIP switches
void saveMission(uint8_t mission);
// Wi-Fi network for TELEM_UART 2 (empty SSID = the plane is the access point).
bool loadWifi(char* ssid, size_t ssidCap, char* pass, size_t passCap);
void saveWifi(const char* ssid, const char* pass);

// --- flight log ---
class FlightLog {
 public:
  bool begin();
  // Start a new numbered CSV file (called at arming).
  void startFlight();
  void endFlight();
  // Queue one text line (newline added). Never blocks; drops if full.
  // Lines stay in RAM until endFlight(): flash is never written while armed.
  void line(const char* text);
  bool active() const { return active_; }
  uint32_t dropped() const { return dropped_; }
  size_t pending() const;   // bytes in RAM not yet written to flash
  size_t capacity() const;  // RAM buffer size
  bool inPsram() const;
  bool busy() const;        // still writing to flash (after disarm)

  // Console helpers
  void list(Print& out);
  void dump(Print& out, int index);
  void eraseAll(Print& out);

 private:
  bool ok_ = false;
  bool active_ = false;
  uint32_t dropped_ = 0;
};

}  // namespace hal

#endif  // HAL_STORAGE_H
