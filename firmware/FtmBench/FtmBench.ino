// Bench test: FTM ranging and telemetry sharing one radio (docs/radio-link.md).
//
// Flash firmware/Dongle on one ESP32-S3 (the ground side) and this sketch on
// the plane's ESP32-S3. Put them a measured distance apart (tape: 2, 5, 10,
// 20, 50 m...), open this board's serial monitor at 115200 and type the
// distance in metres ("d 10"), then "run". It cycles through FTM settings
// while sending telemetry-sized UDP packets at the normal rate, and prints
// one CSV line per FTM session:
//
//   ftm,dist_m,bw_mhz,frames_req,period_ms,status,session_ms,dist_est_m,rtt_ns,entries,ping_ms_max,airtime_pct,frame_sd_m,free_heap
//
// and every 10 s a summary of the UDP round trip ("$PING" -> dongle -> back):
//
//   tlm,dist_m,bw_mhz,frames_req,period_ms,pings,lost,rtt_ms_median,rtt_ms_max
//
// Channel width (the dongle follows the same "$BW,40,seq" line the plane
// sends in flight): "bw 40" / "bw 20" switch both ends; run the cycle at
// each width. "bwtime" switches 20 <-> 40 ten times and prints per change
//
//   bw,from_mhz,to_mhz,ack_ms,stayed_joined,ping_gap_ms_max,sta_reports
//
// i.e. how long the dongle took to answer, whether the plane stayed joined
// (it should: the station re-negotiates), and the longest gap in pings
// around the change (the link blip the plane's controller must allow for).
//
// What it answers:
//   * how long a session really takes for each frames x period;
//   * how many frames come back valid (entries), and the per-session spread
//     at a fixed distance (run each setting ~20 times: the spread of dist_est);
//   * the offset to calibrate (dist_est - tape distance);
//   * whether 8 frames and burst periods below 200 ms or above 1 s are
//     accepted by this core's ESP-IDF (status / initiateFTM refusing);
//   * how much FTM delays telemetry (ping times with and without sessions);
//   * at 20 and at 40 MHz: offset and spread (ftm_off20_m / ftm_off40_m,
//     ftm_sd20_m / ftm_sd40_m), valid frames, and the cost of a width change.
// Copy the serial output into a file and keep it with the flight logs.
#include <WiFi.h>
#include <math.h>
#include <stdlib.h>
#include <WiFiUdp.h>
#include <esp_idf_version.h>
#include <esp_wifi.h>
// Channel widths: HT20 / HT40 (ESP-IDF renamed the constants WIFI_BW20 /
// WIFI_BW40 in 5.x; both mean 1 and 2).
static const wifi_bandwidth_t kBw20 = static_cast<wifi_bandwidth_t>(1);
static const wifi_bandwidth_t kBw40 = static_cast<wifi_bandwidth_t>(2);

static const char* kSsid = "AircraftControl-GS";
static const char* kPass = "flyplane1";
static const uint8_t kChannel = 6;

// Settings tried, in order; 0 frames = telemetry only (the baseline).
static const uint8_t kFrames[] = {0, 8, 16, 24, 32, 64};
static const uint16_t kPeriodsMs[] = {100, 200, 300, 500, 1000, 2000};
static const int kSessionsEach = 20;

WiFiUDP gUdp;
float gDistM = 0.0f;
bool gRun = false;
int gFi = 0, gPi = 0, gDone = 0;

volatile bool gReport = false;
volatile uint8_t gStatus = 0, gEntries = 0;
volatile float gFrameSd = NAN;  // spread of the frames within the session, m (stand still)
volatile uint32_t gDistCm = 0, gRttPs = 0, gEndMs = 0;
uint32_t gStartMs = 0;
bool gInSession = false;

// Telemetry stand-in: ~10 frames of 80 bytes every 100 ms (the USB profile's
// size), plus a ping every 200 ms.
uint32_t gNextTlmMs = 0, gNextPingMs = 0, gPingSeq = 0;
uint32_t gPingSentMs[64];
float gPingMs[256];
int gPingN = 0, gPingLost = 0;
float gPingMaxSession = 0.0f;
uint32_t gNextSummaryMs = 0;
// Channel width
uint8_t gBw = 20;
uint32_t gBwSeq = 0, gBwReqMs = 0, gBwAckMs = 0, gLastPingRxMs = 0, gBwGapMax = 0;
uint8_t gBwFrom = 20, gBwTo = 20;
bool gBwWaiting = false, gBwJoinedAll = true;
int gBwTimeLeft = 0;  // "bwtime": changes still to do
uint32_t gBwNextMs = 0;

static void onFtm(arduino_event_id_t event, arduino_event_info_t info) {
  (void)event;
  const wifi_event_ftm_report_t& r = info.wifi_ftm_report;
  gStatus = static_cast<uint8_t>(r.status);
  gDistCm = r.dist_est;
  gRttPs = r.rtt_est;
  gEntries = r.ftm_report_num_entries;
  // Every frame's own round trip. Fetching also frees the driver's copy, so
  // it is done after failed sessions too (watch free_heap).
  float sd = NAN;
  const int n = gEntries > 64 ? 64 : gEntries;
  wifi_ftm_report_entry_t* e =
      n > 1 ? static_cast<wifi_ftm_report_entry_t*>(malloc(n * sizeof(wifi_ftm_report_entry_t))) : nullptr;
  if (e && esp_wifi_ftm_get_report(e, static_cast<uint8_t>(n)) == ESP_OK) {
    float m = 0.0f, m2 = 0.0f;
    int k = 0;
    for (int i = 0; i < n; ++i) {
      if (e[i].rtt == 0xFFFFFFFFu) continue;
      const float d = static_cast<float>(static_cast<int32_t>(e[i].rtt)) * 1.49896e-4f;
      ++k;
      const float dm = d - m;
      m += dm / k;
      m2 += dm * (d - m);
    }
    if (k > 1) sd = sqrtf(m2 / (k - 1));
  } else {
    esp_wifi_ftm_get_report(nullptr, 0);
  }
  free(e);
  gFrameSd = sd;
  gEndMs = millis();
  gReport = true;
}

static uint8_t frames() { return kFrames[gFi]; }
static uint16_t periodMs() { return kPeriodsMs[gPi]; }

static void next() {
  if (++gDone < kSessionsEach) return;
  gDone = 0;
  if (++gPi >= static_cast<int>(sizeof(kPeriodsMs) / sizeof(kPeriodsMs[0]))) {
    gPi = 0;
    if (++gFi >= static_cast<int>(sizeof(kFrames))) {
      gFi = 0;
      gRun = false;
      Serial.println(F("# done"));
    }
  }
}

static void requestBw(uint8_t mhz, uint32_t ms) {
  gBwFrom = gBw;
  gBwTo = mhz;
  esp_wifi_set_bandwidth(WIFI_IF_STA, mhz == 40 ? kBw40 : kBw20);
  char p[32];
  const int n = snprintf(p, sizeof(p), "$BW,%u,%lu\n", mhz, static_cast<unsigned long>(++gBwSeq));
  gUdp.beginPacket(IPAddress(192, 168, 4, 1), 14560);
  gUdp.write(reinterpret_cast<const uint8_t*>(p), n);
  gUdp.endPacket();
  gBwReqMs = ms;
  gBwWaiting = true;
  gBwJoinedAll = true;
  gBwGapMax = 0;
}

static void bwReport(uint32_t ms) {
  // Reported 3 s after the request (to see the whole blip).
  if (!gBwWaiting || ms - gBwReqMs < 3000) return;
  gBwWaiting = false;
  wifi_bandwidth_t now = kBw20;
  esp_wifi_get_bandwidth(WIFI_IF_STA, &now);
  Serial.printf("bw,%u,%u,%ld,%d,%lu,%s\n", gBwFrom, gBwTo, gBwAckMs ? static_cast<long>(gBwAckMs - gBwReqMs) : -1L,
                gBwJoinedAll ? 1 : 0, static_cast<unsigned long>(gBwGapMax), now == kBw40 ? "HT40" : "HT20");
  if (gBwAckMs) gBw = gBwTo;
  gBwAckMs = 0;
}

static void sendTelemetry(uint32_t ms) {
  if (ms < gNextTlmMs) return;
  gNextTlmMs = ms + 100;
  static char pkt[800];
  memset(pkt, 'x', sizeof(pkt));
  for (int i = 79; i < static_cast<int>(sizeof(pkt)); i += 80) pkt[i] = '\n';
  gUdp.beginPacket(IPAddress(192, 168, 4, 1), 14560);
  gUdp.write(reinterpret_cast<const uint8_t*>(pkt), sizeof(pkt));
  gUdp.endPacket();
  if (ms >= gNextPingMs) {
    gNextPingMs = ms + 200;
    char p[32];
    const int n = snprintf(p, sizeof(p), "$PING,%lu\n", static_cast<unsigned long>(gPingSeq));
    gPingSentMs[gPingSeq % 64] = ms;
    ++gPingSeq;
    gUdp.beginPacket(IPAddress(192, 168, 4, 1), 14560);
    gUdp.write(reinterpret_cast<const uint8_t*>(p), n);
    gUdp.endPacket();
  }
}

static void readPings(uint32_t ms) {
  int n = gUdp.parsePacket();
  while (n > 0) {
    char buf[64];
    const int got = gUdp.read(reinterpret_cast<uint8_t*>(buf), sizeof(buf) - 1);
    if (got > 0) {
      buf[got] = '\0';
      unsigned long seq;
      unsigned bw;
      if (sscanf(buf, "$BWACK,%u,%lu", &bw, &seq) == 2) {
        if (gBwWaiting && seq == gBwSeq && !gBwAckMs) gBwAckMs = ms;
      } else if (sscanf(buf, "$PING,%lu", &seq) == 1 && seq + 64 > gPingSeq) {
        if (gBwWaiting && gLastPingRxMs && ms - gLastPingRxMs > gBwGapMax) gBwGapMax = ms - gLastPingRxMs;
        gLastPingRxMs = ms;
        const float rtt = static_cast<float>(ms - gPingSentMs[seq % 64]);
        if (gPingN < 256) gPingMs[gPingN++] = rtt;
        if (gInSession && rtt > gPingMaxSession) gPingMaxSession = rtt;
      }
    }
    n = gUdp.parsePacket();
  }
}

static void summary(uint32_t ms) {
  if (ms < gNextSummaryMs) return;
  gNextSummaryMs = ms + 10000;
  const uint32_t sent = 10000 / 200;
  gPingLost = static_cast<int>(sent) - gPingN;
  // median and max (simple sort)
  for (int i = 1; i < gPingN; ++i)
    for (int j = i; j > 0 && gPingMs[j - 1] > gPingMs[j]; --j) {
      const float t = gPingMs[j];
      gPingMs[j] = gPingMs[j - 1];
      gPingMs[j - 1] = t;
    }
  Serial.printf("tlm,%.1f,%u,%u,%u,%d,%d,%.1f,%.1f\n", gDistM, gBw, frames(), periodMs(), gPingN, gPingLost < 0 ? 0 : gPingLost,
                gPingN ? gPingMs[gPingN / 2] : -1.0f, gPingN ? gPingMs[gPingN - 1] : -1.0f);
  gPingN = 0;
}

void setup() {
  Serial.begin(115200);
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  esp_wifi_set_bandwidth(WIFI_IF_STA, kBw20);  // the dongle starts at 20 MHz too
  WiFi.onEvent(onFtm, ARDUINO_EVENT_WIFI_FTM_REPORT);
  WiFi.begin(kSsid, kPass, kChannel);
  gUdp.begin(14561);
  Serial.println(F("# FTM bench: 'd METRES' sets the tape distance, 'run' starts, 'stop' stops,"));
  Serial.println(F("# 'bw 20' / 'bw 40' sets the channel width (both ends), 'bwtime' times 10 width changes"));
  Serial.println(F("ftm,dist_m,bw_mhz,frames_req,period_ms,status,session_ms,dist_est_m,rtt_ns,entries,ping_ms_max,airtime_pct,frame_sd_m,free_heap"));
}

void loop() {
  const uint32_t ms = millis();
  if (Serial.available()) {
    static char cmd[32];
    static int n = 0;
    const char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      cmd[n] = '\0';
      if (cmd[0] == 'd' && cmd[1] == ' ') gDistM = atof(cmd + 2);
      else if (!strcmp(cmd, "run")) { gRun = true; gFi = gPi = gDone = 0; }
      else if (!strcmp(cmd, "stop")) gRun = false;
      else if (!strcmp(cmd, "bw 40")) requestBw(40, millis());
      else if (!strcmp(cmd, "bw 20")) requestBw(20, millis());
      else if (!strcmp(cmd, "bwtime")) { gRun = false; gBwTimeLeft = 10; gBwNextMs = millis(); }
      n = 0;
    } else if (n < 31) {
      cmd[n++] = c;
    }
  }
  if (WiFi.status() != WL_CONNECTED) {
    if (gBwWaiting) gBwJoinedAll = false;
    bwReport(ms);
    return;
  }
  sendTelemetry(ms);
  readPings(ms);
  bwReport(ms);
  if (gBwTimeLeft > 0 && !gBwWaiting && static_cast<int32_t>(ms - gBwNextMs) >= 0) {
    --gBwTimeLeft;
    gBwNextMs = ms + 5000;
    requestBw(gBw == 40 ? 20 : 40, ms);
  }
  if (gBwWaiting) return;  // no FTM across a change
  if (!gRun) return;
  summary(ms);
  if (gInSession) {
    if (gReport) {
      gReport = false;
      gInSession = false;
      const uint32_t sms = gEndMs - gStartMs;
      Serial.printf("ftm,%.1f,%u,%u,%u,%u,%lu,%.2f,%.1f,%u,%.0f,%.2f,%.2f,%lu\n", gDistM, gBw, frames(), periodMs(), gStatus,
                    static_cast<unsigned long>(sms), gDistCm * 0.01f, gRttPs * 0.001f, gEntries, gPingMaxSession,
                    sms ? frames() * 0.3f / sms * 100.0f : 0.0f, gFrameSd,
                    static_cast<unsigned long>(ESP.getFreeHeap()));
      next();
    } else if (ms - gStartMs > 20000) {
      gInSession = false;
      Serial.printf("ftm,%.1f,%u,%u,%u,timeout,,,,,,,,\n", gDistM, gBw, frames(), periodMs());
      next();
    }
    return;
  }
  if (frames() == 0) {  // baseline: telemetry only, 10 s per "session"
    static uint32_t since = 0;
    if (!since) since = ms;
    if (ms - since > 10000) { since = 0; gDone = kSessionsEach - 1; next(); }
    return;
  }
  gPingMaxSession = 0.0f;
  gStartMs = ms;
  // burst period in units of 100 ms
  if (WiFi.initiateFTM(frames(), periodMs() / 100)) {
    gInSession = true;
  } else {
    Serial.printf("ftm,%.1f,%u,%u,%u,refused,,,,,,,,\n", gDistM, gBw, frames(), periodMs());
    gDone = kSessionsEach - 1;
    next();
  }
}
