// Plane side of the radio link to the ground dongle: see dongle_link.h and
// docs/radio-link.md. Compiled only with GS_DONGLE 1 and TELEM_UART 2.
#include "dongle_link.h"

#if HAS_DONGLE_LINK
#include <Arduino.h>
#include <WiFi.h>
#include <esp_idf_version.h>
#include <esp_now.h>
#include <esp_wifi.h>
// Channel widths: HT20 / HT40 (ESP-IDF renamed the constants WIFI_BW20 /
// WIFI_BW40 in 5.x; both mean 1 and 2).
static const wifi_bandwidth_t kBw20 = static_cast<wifi_bandwidth_t>(1);
static const wifi_bandwidth_t kBw40 = static_cast<wifi_bandwidth_t>(2);
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if __has_include(<soc/soc_caps.h>)
#include <soc/soc_caps.h>
#endif
#if defined(SOC_WIFI_FTM_SUPPORT) && SOC_WIFI_FTM_SUPPORT
#define DONGLE_FTM 1
#else
#define DONGLE_FTM 0  // classic ESP32: no FTM, RSSI only
#endif

namespace dongle {
namespace {

radio::LinkQuality gLq;
radio::FtmController gFtm;
radio::BandwidthController gBw;
radio::AcquireTimer gAcq;
uint8_t gSessBw = 0;
uint32_t gBwKeepMs = 0;
char gCtl[32];
bool gCtlPending = false;

void queueBw(int bw) {
  // Station capability first when going up; at once when going down.
  esp_wifi_set_bandwidth(WIFI_IF_STA, bw ? kBw40 : kBw20);
  snprintf(gCtl, sizeof(gCtl), "$BW,%d,%u\n", bw ? 40 : 20, static_cast<unsigned>(gBw.seq()));
  gCtlPending = true;
}
radio::FtmChoice gChoice = {false, 32, 2, radio::FTM_R_OFF, 0.0f, 0.0f};
radio::AirtimeMeter gAir;
bool gLrOn = false;           // station in LR-only mode
uint32_t gLrChangeMs = 0;
uint32_t gNextRssiMs = 0;
const uint8_t kBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
bool gNowOk = false;

// FTM session in flight (results arrive on the Wi-Fi task).
volatile bool gSessRun = false;
volatile bool gSessDone = false;
volatile uint32_t gSessStartMs = 0, gSessEndMs = 0;
volatile int32_t gSessDistCm = 0;
volatile uint8_t gSessValid = 0, gSessStatus = 0;
float gLastValidPct = NAN, gLastScatter = NAN;
uint8_t gSessFrames = 0;
float gPrevRange = NAN;  // spread between sessions stands in for the per-frame spread

// Ground lines that came over ESP-NOW: a small ring, filled on the Wi-Fi
// task, read in the loop.
constexpr int kRing = 4;
char gRing[kRing][tlm::kMaxLine];
volatile uint8_t gRingHead = 0, gRingTail = 0;
volatile int8_t gNowRssi = -127;

void pushLine(const uint8_t* data, int len) {
  const uint8_t next = static_cast<uint8_t>((gRingHead + 1) % kRing);
  if (next == gRingTail) return;  // full: drop (the next heartbeat follows soon)
  const int n = len < static_cast<int>(tlm::kMaxLine) - 1 ? len : static_cast<int>(tlm::kMaxLine) - 1;
  memcpy(gRing[gRingHead], data, n);
  gRing[gRingHead][n] = '\0';
  gRingHead = next;
}

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
void onNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (info && info->rx_ctrl) gNowRssi = static_cast<int8_t>(info->rx_ctrl->rssi);
  pushLine(data, len);
}
#else
void onNowRecv(const uint8_t* mac, const uint8_t* data, int len) {
  (void)mac;
  pushLine(data, len);
}
#endif

#if DONGLE_FTM
void onFtmReport(arduino_event_id_t event, arduino_event_info_t info) {
  (void)event;
  const wifi_event_ftm_report_t& r = info.wifi_ftm_report;
  gSessStatus = static_cast<uint8_t>(r.status);
  gSessDistCm = static_cast<int32_t>(r.dist_est);
  gSessValid = r.ftm_report_num_entries;
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 2, 0)
  free(r.ftm_report_data);  // older IDF hands the per-frame table to the app
#endif
  gSessEndMs = millis();
  gSessDone = true;
}
#endif

void setLongRange(bool on, uint32_t nowMs) {
  if (on == gLrOn) return;
  // LR-only drops the normal association; the dongle's access point has
  // LR in its bitmap, so the station joins again at the LR rates.
  esp_wifi_set_protocol(WIFI_IF_STA, on ? WIFI_PROTOCOL_LR
                                        : (WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N |
                                           WIFI_PROTOCOL_LR));
  gLrOn = on;
  gLrChangeMs = nowMs;
}

}  // namespace

void begin(const char* pass) {
  WiFi.persistent(false);
  WiFi.setSleep(false);
  WiFi.mode(WIFI_STA);
  esp_wifi_set_protocol(WIFI_IF_STA,
                        WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N | WIFI_PROTOCOL_LR);
  // Both ends start at 20 MHz (the ESP32-S3's default is 40); 40 MHz is
  // asked for only when the link and FTM allow it.
  esp_wifi_set_bandwidth(WIFI_IF_STA, kBw20);
  WiFi.setAutoReconnect(true);
  // A fixed channel: reconnecting never scans away from ESP-NOW.
  WiFi.begin(kSsid, pass && pass[0] ? pass : "flyplane1", kChannel);
  gNowOk = esp_now_init() == ESP_OK;
  if (gNowOk) {
    esp_now_register_recv_cb(onNowRecv);
    esp_now_peer_info_t peer;
    memset(&peer, 0, sizeof(peer));
    memcpy(peer.peer_addr, kBroadcast, 6);
    peer.channel = kChannel;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    esp_now_add_peer(&peer);
  }
#if DONGLE_FTM
  WiFi.onEvent(onFtmReport, ARDUINO_EVENT_WIFI_FTM_REPORT);
#endif
}

void onGcsFrame(uint32_t nowMs, bool heartbeat, uint32_t seq) {
  const int rssi = WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : gNowRssi;
  gLq.onRx(nowMs, static_cast<int8_t>(rssi < -127 ? -127 : rssi));
  if (heartbeat) gLq.onHeartbeat(nowMs, seq);
}

tlm::Profile service(uint32_t nowMs, fc::FlightController& fc, tlm::Profile base, bool powerSave,
                     bool cmdPending) {
  gLq.update(nowMs);
  const fc::Params& p = fc.params();
  // Channel width: the controller's request, or every 3 s the width in use
  // (the dongle falls back to 20 MHz on its own when it stops hearing us,
  // and follows this line otherwise).
  {
    radio::BwContext bc;
    radio::fillBwContext(bc, fc, nowMs, gLq, WiFi.status() == WL_CONNECTED);
    int req = gBw.update(bc, gFtm);
    if (req < 0 && !gBw.switching() && static_cast<int32_t>(nowMs - gBwKeepMs) >= 0) {
      gBwKeepMs = nowMs + 3000;
      if (WiFi.status() == WL_CONNECTED) req = gBw.bw();
    }
    if (req >= 0) queueBw(req);
  }
  // Long-range mode follows the link quality's own (hysteresis) decision.
  if (nowMs - gLrChangeMs > 3000) setLongRange(gLq.longRange(), nowMs);

  // RSSI medians to the navigation every 0.5 s (it ignores them while FTM
  // ranges are fresh); with the link lost, the least range instead.
  if (static_cast<int32_t>(nowMs - gNextRssiMs) >= 0) {
    gNextRssiMs = nowMs + 500;
    fc::RangeMeas m;
    memset(&m, 0, sizeof(m));
    if (gLq.tier() == radio::TIER_LOST) {
      m.kind = 3;
      m.t_us = nowMs * 1000u;
      m.range = radio::lostLinkMinRange(p.rssi_p0_dbm, p.rssi_exp, gLrOn);
      fc.pushRange(m);
    } else {
      const int med = gLq.rssi(nowMs);
      if (med != 127) {
        m.kind = 2;
        m.t_us = (nowMs - radio::kRssiMedianLagMs) * 1000u;
        m.rssi = static_cast<float>(med);
        m.edgeDbm = radio::rssiEdgeDbm(gLrOn);
        fc.pushRange(m);
      }
    }
  }

#if DONGLE_FTM
  if (gSessDone) {
    gSessDone = false;
    gSessRun = false;
    const bool ok = gSessStatus == FTM_STATUS_SUCCESS && gSessDistCm > 0;
    float scatter = NAN;
    // A session that overlapped a change of channel width is thrown away.
    if (gBw.tainted(gSessStartMs, gSessEndMs)) {
      gPrevRange = NAN;
    } else {
      if (ok) {
        const float range = gSessDistCm * 0.01f;
        // Without the per-frame table (newer IDF), the change between
        // sessions bounds the spread from above (it includes the movement).
        if (gPrevRange == gPrevRange) scatter = fabsf(range - gPrevRange) * 0.5f;
        gPrevRange = range;
        const radio::FtmRange fr = radio::ftmToRange(gSessStartMs, gSessEndMs, static_cast<float>(gSessDistCm),
                                                     gSessValid, scatter == scatter && scatter < 5.0f ? scatter : 2.0f);
        const fc::RangeMeas fm = radio::ftmMeas(p, fr, gSessBw);
        fc.pushRange(fm);
        fc.ftmSession(true, fm.range, true);
        gLastValidPct = gSessFrames ? 100.0f * gSessValid / gSessFrames : NAN;
        gLastScatter = scatter;
      }
      // A failure says the plane may be out of FTM's reach only if the link
      // itself is fine (dongle heard, not long range).
      if (!ok) fc.ftmSession(false, 0.0f, gLq.heardWithin(nowMs, 500) && !gLrOn);
      gFtm.report(nowMs, ok, gSessFrames, ok ? gSessValid : 0, gSessEndMs - gSessStartMs, scatter, gSessBw);
    }
  }
  if (!gSessRun) {
    radio::FtmContext c;
    radio::fillFtmContext(c, fc, nowMs, gLq.tier(), gLrOn, WiFi.status() == WL_CONNECTED, cmdPending, powerSave,
                          gAcq, gBw.pauseFtm(nowMs));
    gChoice = gFtm.next(c);
    if (gChoice.run) {
      gSessBw = gBw.bw();
      gSessFrames = gChoice.frames;
      gSessStartMs = nowMs;
      gSessRun = WiFi.initiateFTM(gChoice.frames, gChoice.period100ms);
      if (!gSessRun) gFtm.report(nowMs, false, gChoice.frames, 0, 0, NAN);
    }
  } else if (nowMs - gSessStartMs > 15000) {
    gSessRun = false;  // no report: count it as a failure
    gFtm.report(nowMs, false, gSessFrames, 0, 0, NAN);
  }
#else
  (void)cmdPending;
#endif
  return radio::profileFor(gLq.tier(), base, powerSave);
}

uint8_t linkState() {
  if (gLq.tier() == radio::TIER_LOST) return 1;
  return (gLq.tier() == radio::TIER_SLIM || gLrOn) ? 2 : 3;
}

bool wantEspNow() { return gNowOk && WiFi.status() != WL_CONNECTED; }

void sendEspNow(const char* buf, size_t len) {
  if (!gNowOk) return;
  // ESP-NOW carries at most 250 bytes; telemetry frames are shorter.
  if (len > 250) len = 250;
  esp_now_send(kBroadcast, reinterpret_cast<const uint8_t*>(buf), len);
}

bool handleLine(const char* line, uint32_t nowMs) {
  if (strncmp(line, "$BWACK,", 7) != 0) return false;
  const int bw = atoi(line + 7);
  gBw.onAck(nowMs, bw >= 40 ? radio::BW_40 : radio::BW_20);
  return true;
}

const char* takeCtl() {
  if (!gCtlPending) return nullptr;
  gCtlPending = false;
  return gCtl;
}

const char* nextLine() {
  static char line[tlm::kMaxLine];
  if (gRingTail == gRingHead) return nullptr;
  memcpy(line, gRing[gRingTail], sizeof(line));
  gRingTail = static_cast<uint8_t>((gRingTail + 1) % kRing);
  return line;  // counted by onGcsFrame (with the ESP-NOW RSSI) once parsed
}

void fillLnk(tlm::LnkInfo& li, const fc::NavOutput& nav, uint32_t nowMs) {
  li.tier = gLq.tier();
  li.rssi = static_cast<int16_t>(gLq.rssi(nowMs));
  li.lossPct = gLq.loss() * 100.0f;
  li.longRange = gLrOn ? 1 : 0;
  li.ftmRun = gSessRun ? 1 : 0;
  li.ftmFrames = gChoice.frames;
  li.ftmPeriodMs = static_cast<uint16_t>(gChoice.period100ms * 100);
  li.ftmReason = gChoice.reason;
  li.ftmValidPct = gLastValidPct;
  li.ftmScatter = gLastScatter;
  // The latest measured range (used by the navigation or not).
  li.range = nav.measRange;
  li.rangeSrc = nav.measSrc;
  li.rangeAgeMs = nav.measAgeMs;
  li.bw = gBw.bw() ? 40 : 20;
  li.bwReason = gBw.reason();
  li.bwSwitching = gBw.switching() ? 1 : 0;
  tlm::fillDongle(li, nav);
}

void status() {
  static const char* const kTier[4] = {"good", "weak", "slim", "lost"};
  const uint32_t ms = millis();
  Serial.print(F("dongle: '"));
  Serial.print(kSsid);
  Serial.print(WiFi.status() == WL_CONNECTED ? F("' joined") : F("' not joined"));
  Serial.print(F(", tier "));
  Serial.print(kTier[gLq.tier() & 3]);
  Serial.print(F(", signal "));
  Serial.print(gLq.rssi(ms));
  Serial.print(F(" dBm, loss "));
  Serial.print(gLq.loss() * 100.0f, 0);
  Serial.print(gLrOn ? F(" %, long range") : F(" %"));
  Serial.print(F(", ESP-NOW "));
  Serial.print(gNowOk ? F("ok") : F("FAILED"));
#if DONGLE_FTM
  Serial.print(gBw.bw() ? F(", 40 MHz") : F(", 20 MHz"));
  Serial.print(F(", FTM "));
  Serial.print(gChoice.frames);
  Serial.print(F(" frames / "));
  Serial.print(gChoice.period100ms * 100);
  Serial.print(F(" ms, reason "));
  Serial.println(gChoice.reason);
#else
  Serial.println(F(", no FTM on this chip"));
#endif
}

void noteTlm(uint32_t nowMs, size_t bytes, bool nav) { gAir.onFrame(nowMs, bytes, nav, gBw.bw() == radio::BW_40); }

uint16_t navInterval(uint32_t nowMs, tlm::Profile p) {
  const float ftm = gChoice.run ? gChoice.airtimePct : 0.0f;
  return radio::navIntervalMs(gLq.tier(), p, gAir.pct(nowMs, true), ftm, gAir.navFrameMs(), 20.0f);
}

}  // namespace dongle
#endif
