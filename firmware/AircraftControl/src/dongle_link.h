// Plane side of the radio link to the ground dongle (docs/radio-link.md).
//
// Built with TELEM_UART 2 and GS_DONGLE 1 on an ESP32 with FTM (S2, S3, C3,
// C6): the plane joins the dongle's access point "AircraftControl-GS" as a
// station on a fixed channel; telemetry keeps flowing over UDP (the dongle
// passes it to the laptop over USB). On top of that this module:
//   * tracks link quality (RSSI median, heartbeat loss) and picks the
//     link tier: good / weak / slim / lost (radio::LinkQuality);
//   * switches the telemetry profile by tier (slim set when weak);
//   * switches the station to long-range (LR) mode when the link stays
//     slim, back to normal rates when it is good again;
//   * sends the slim frames over ESP-NOW while not associated (the dongle
//     forwards them), and takes ground frames arriving over ESP-NOW;
//   * runs FTM sessions to the dongle, choosing frames and period before
//     each session (radio::FtmController), and hands the ranges and the RSSI
//     medians to the navigation filter;
//   * asks the dongle for a 40 MHz channel when the link is strong and FTM
//     is no worse there, and drops back to 20 MHz when it weakens
//     (radio::BandwidthController); FTM pauses across a change and a session
//     that overlapped one is thrown away.
// All of it is pure glue: the decisions live in link/radio_link.* (tested on
// the host and in the simulator).
#pragma once

#include "board_config.h"

#ifndef GS_DONGLE
#define GS_DONGLE 0
#endif

#if GS_DONGLE && TELEM_UART == 2 && defined(ARDUINO_ARCH_ESP32)
#define HAS_DONGLE_LINK 1
#include <stddef.h>
#include <stdint.h>
#include "core/flight_controller.h"
#include "link/dongle_glue.h"
#include "link/radio_link.h"
#include "link/telemetry.h"

namespace dongle {

// The dongle's access point (fixed channel: FTM and ESP-NOW need it).
constexpr const char* kSsid = "AircraftControl-GS";
constexpr uint8_t kChannel = 6;

void begin(const char* pass);
// Every ground frame received over UDP (RSSI of the access point).
void onGcsFrame(uint32_t nowMs, bool heartbeat, uint32_t seq);
// Every cycle: tiers, LR switching, FTM, ranges to the navigation. Returns
// the telemetry profile to use (base when the link is good).
tlm::Profile service(uint32_t nowMs, fc::FlightController& fc, tlm::Profile base, bool powerSave,
                     bool cmdPending);
// For arming (core/readiness.h): 1 lost, 2 heard but slim or long range, 3
// good enough to start on.
uint8_t linkState();
// Frames that must also go out over ESP-NOW (while not associated).
bool wantEspNow();
void sendEspNow(const char* buf, size_t len);
// A ground line that arrived over ESP-NOW, or nullptr.
const char* nextLine();
// Lines from the dongle itself ("$BWACK,40,seq"): true when consumed.
bool handleLine(const char* line, uint32_t nowMs);
// A line for the dongle ("$BW,40,seq"), sent at once by the app; nullptr
// when there is none.
const char* takeCtl();
// Every telemetry line sent on the radio (airtime accounting), and the NAV
// interval the link allows now (0 = the profile's own).
void noteTlm(uint32_t nowMs, size_t bytes, bool nav);
uint16_t navInterval(uint32_t nowMs, tlm::Profile p);
void fillLnk(tlm::LnkInfo& li, const fc::NavOutput& nav, uint32_t nowMs);
void status();  // console

}  // namespace dongle
#else
#define HAS_DONGLE_LINK 0
#endif
