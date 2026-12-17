// Ground dongle: an ESP32-S3 (e.g. Seeed XIAO ESP32S3) on the laptop's USB.
// See docs/radio-link.md.
//
//  * Wi-Fi access point "AircraftControl-GS" on a fixed channel, with
//    long-range (LR) mode allowed and the FTM responder on: the plane joins
//    it as a station and measures its distance to it.
//  * Telemetry from the plane (UDP port 14560, or ESP-NOW at the edge of
//    range) goes out on the USB serial port as text lines, exactly as the
//    plane's own USB port would send them: the ground station connects to
//    this serial port like any serial link (ground/gcs.py --serial ...).
//  * Lines from the ground station on the USB serial port go to the plane:
//    UDP port 14561 while it is joined, ESP-NOW broadcast while it is not.
//  * "$PING" lines from the plane are sent straight back (bench timing).
//  * Channel width: starts at 20 MHz. "$BW,40,seq" / "$BW,20,seq" from the
//    plane set the access point's width and are answered "$BWACK,40,seq"
//    (not passed to the laptop). With no frame from the plane for 1.5 s it
//    goes back to 20 MHz by itself, so both ends always meet at 20 MHz
//    after trouble. Whether the plane re-negotiates without dropping the
//    link is one of the things the bench test measures (FtmBench).
//
// It takes its power from the laptop's USB, not the plane's battery, and the
// laptop only reads a serial port: nothing runs on the laptop for it.
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_idf_version.h>
#include <esp_now.h>
#include <esp_wifi.h>
// Channel widths: HT20 / HT40 (ESP-IDF renamed the constants WIFI_BW20 /
// WIFI_BW40 in 5.x; both mean 1 and 2).
static const wifi_bandwidth_t kBw20 = static_cast<wifi_bandwidth_t>(1);
static const wifi_bandwidth_t kBw40 = static_cast<wifi_bandwidth_t>(2);

static const char* kSsid = "AircraftControl-GS";
static const char* kPass = "flyplane1";  // change it, and on the plane ("wifi ap PASSWORD")
static const uint8_t kChannel = 6;       // the plane's dongle_link.h uses the same
static const uint16_t kUdpGcsPort = 14560, kUdpAircraftPort = 14561;
static const uint8_t kBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

WiFiUDP gUdp;
uint8_t gBw = 20;              // channel width now, MHz
uint32_t gLastPlaneMs = 0;     // last frame from the plane
IPAddress gPlaneIp;
bool gPlaneKnown = false;
bool gNowOk = false;

// ESP-NOW frames arrive on the Wi-Fi task: a small ring, written out in loop().
const int kRing = 8;
char gRing[kRing][252];
volatile uint8_t gHead = 0, gTail = 0;

static void pushNow(const uint8_t* data, int len) {
  const uint8_t next = (gHead + 1) % kRing;
  if (next == gTail || len <= 0) return;
  if (len > 250) len = 250;
  memcpy(gRing[gHead], data, len);
  gRing[gHead][len] = '\0';
  gHead = next;
}

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
static void onNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  (void)info;
  pushNow(data, len);
}
#else
static void onNowRecv(const uint8_t* mac, const uint8_t* data, int len) {
  (void)mac;
  pushNow(data, len);
}
#endif

static bool planeJoined() { return WiFi.softAPgetStationNum() > 0; }

static void toPlane(const char* line, size_t len) {
  if (planeJoined() && gPlaneKnown) {
    gUdp.beginPacket(gPlaneIp, kUdpAircraftPort);
    gUdp.write(reinterpret_cast<const uint8_t*>(line), len);
    gUdp.endPacket();
  } else if (gNowOk) {
    esp_now_send(kBroadcast, reinterpret_cast<const uint8_t*>(line), len > 250 ? 250 : len);
  }
}

static void toLaptop(const char* text, size_t len) {
  Serial.write(reinterpret_cast<const uint8_t*>(text), len);
  if (len && text[len - 1] != '\n') Serial.write('\n');
}

static void setWidth(uint8_t mhz, const char* why) {
  if (mhz == gBw) return;
  esp_wifi_set_bandwidth(WIFI_IF_AP, mhz == 40 ? kBw40 : kBw20);
  wifi_bandwidth_t now = kBw20;
  esp_wifi_get_bandwidth(WIFI_IF_AP, &now);
  gBw = mhz;
  Serial.printf("# dongle: channel width %u MHz (%s), driver reports %s\n", mhz, why,
                now == kBw40 ? "HT40" : "HT20");
}

// "$BW,40,seq" from the plane: set the width, answer. True when handled.
static bool planeControl(const char* line, size_t len) {
  if (len < 4 || strncmp(line, "$BW,", 4) != 0) return false;
  const int mhz = atoi(line + 4);
  const char* comma = strchr(line + 4, ',');
  const unsigned seq = comma ? static_cast<unsigned>(atoi(comma + 1)) : 0;
  setWidth(mhz >= 40 ? 40 : 20, "plane asked");
  char ack[32];
  const int n = snprintf(ack, sizeof(ack), "$BWACK,%u,%u\n", gBw, seq);
  toPlane(ack, static_cast<size_t>(n));
  return true;
}

void setup() {
  Serial.setTxBufferSize(4096);
  Serial.begin(115200);  // USB CDC: the baud rate is ignored
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  esp_wifi_set_protocol(WIFI_IF_AP, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N | WIFI_PROTOCOL_LR);
  // channel, visible, at most 2 stations (the plane and a phone), FTM responder on
  WiFi.softAP(kSsid, kPass, kChannel, 0, 2, true);
  // 20 MHz to start with (the ESP32-S3 defaults to 40): the plane asks for
  // 40 MHz only when the link and FTM allow it.
  esp_wifi_set_bandwidth(WIFI_IF_AP, kBw20);
  WiFi.setSleep(false);
  gUdp.begin(kUdpGcsPort);
  gNowOk = esp_now_init() == ESP_OK;
  if (gNowOk) {
    esp_now_register_recv_cb(onNowRecv);
    esp_now_peer_info_t peer;
    memset(&peer, 0, sizeof(peer));
    memcpy(peer.peer_addr, kBroadcast, 6);
    peer.channel = kChannel;
    peer.ifidx = WIFI_IF_AP;
    esp_now_add_peer(&peer);
  }
  Serial.printf("# dongle: AP '%s' channel %u, LR allowed, FTM responder on, ESP-NOW %s, %s\n", kSsid, kChannel,
                gNowOk ? "ok" : "FAILED", WiFi.softAPIP().toString().c_str());
}

void loop() {
  // Plane -> laptop over UDP (several lines per packet).
  int n = gUdp.parsePacket();
  while (n > 0) {
    gPlaneIp = gUdp.remoteIP();
    gPlaneKnown = true;
    static char buf[1500];
    const int got = gUdp.read(reinterpret_cast<uint8_t*>(buf), sizeof(buf) - 1);
    if (got > 0) {
      buf[got] = '\0';
      gLastPlaneMs = millis();
      if (planeControl(buf, got)) { n = gUdp.parsePacket(); continue; }
      if (!strncmp(buf, "$PING", 5)) toPlane(buf, got);  // bench timing: straight back
      toLaptop(buf, got);
    }
    n = gUdp.parsePacket();
  }
  // Plane -> laptop over ESP-NOW.
  while (gTail != gHead) {
    const char* line = gRing[gTail];
    const size_t len = strlen(line);
    gLastPlaneMs = millis();
    if (!planeControl(line, len)) {
      if (!strncmp(line, "$PING", 5)) toPlane(line, len);
      toLaptop(line, len);
    }
    gTail = (gTail + 1) % kRing;
  }
  // Not hearing the plane at 40 MHz: back to 20 MHz, where it will look.
  if (gBw == 40 && millis() - gLastPlaneMs > 1500) setWidth(20, "plane not heard");
  // Laptop -> plane, one line at a time.
  static char line[256];
  static size_t len = 0;
  while (Serial.available()) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r') continue;
    if (c == '\n') {
      if (len) {
        line[len++] = '\n';
        toPlane(line, len);
      }
      len = 0;
    } else if (len < sizeof(line) - 2) {
      line[len++] = c;
    }
  }
}
