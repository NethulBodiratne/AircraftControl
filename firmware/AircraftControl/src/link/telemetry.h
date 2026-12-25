// telemetry.h - Ground-station link: text telemetry frames and GCS commands.
//
// Plain C++ with no Arduino dependency, so the same code is unit-tested on
// the PC (tests/test_main.cpp) and the Python ground station can be checked
// against it. The wire format is documented in docs/telemetry-protocol.md.
//
// Frame format (NMEA style, readable in any serial monitor):
//
//     $TYPE,field1,field2,...*HH\r\n
//
// HH is the XOR of every character between '$' and '*', as two upper-case
// hex digits. Lines that do not start with '$' are ordinary console text.
#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include "../core/fc_types.h"
#include "../core/inflight_cal.h"
#include "../core/sensor_manager.h"
#include "../core/flight_controller.h"

namespace tlm {

const size_t kMaxLine = 128;

// XOR checksum of n characters.
uint8_t checksum(const char* s, size_t n);

// Builds one frame into a caller-owned buffer. Never overflows: if the frame
// does not fit, ok() turns false and finish() returns 0.
class FrameWriter {
 public:
  FrameWriter(char* buf, size_t cap);
  void begin(const char* type);
  void addInt(int32_t v);
  void addUInt(uint32_t v);
  void addFloat(float v, uint8_t decimals);  // non-finite -> "nan"
  void addHex(uint32_t v);
  void addStr(const char* s);                // ',' and '*' are replaced
  size_t finish();                           // appends *HH\r\n, returns length
  // Plain CSV (flight log): no '$' type, no checksum, no line end.
  void beginPlain();
  size_t finishPlain();                      // NUL-terminates, returns length
  bool ok() const { return ok_; }

 private:
  friend size_t encodeLogEvent(char*, size_t, uint32_t, const char*, const char*, float);
  void put(char c);
  void sep();
  char* buf_;
  size_t cap_, len_;
  bool ok_;
  bool first_;
};

// Extra numbers that the flight-core structs do not carry.
struct LinkInfo {
  float batt_warn_v;
  float batt_crit_v;
  uint8_t gcs_manual;  // 1 while the ground station is flying manually
  float cpu_pct;       // control-loop work time / period (NaN = unknown)
  uint8_t power_save;  // 1 = power-saving rates in use
};

// One flight-log CSV line (header: kLogHeader). Integer formatting only: no
// printf("%f"), which goes through software double maths on the ESP32.
extern const char kLogHeader[];
size_t encodeLogLine(char* buf, size_t cap, const FcStatus& s, const FcOutputs& out);
// "#EVENT,t_ms,text value" (value with 3 decimals, or a word such as a phase name)
size_t encodeLogEvent(char* buf, size_t cap, uint32_t t_ms, const char* text, const char* word, float value);

// The gyro and accelerometer between two frames: the control loop reads them 200
// times a second, a frame goes out 5-25 times. One reading picked out of that
// shows the motor's vibration as if the plane shook; the mean shows its motion,
// and the vibration is sent as a number of its own.
class ImuMean {
 public:
  void add(const FcSensorFrame& f) {  // every control cycle
    if (!f.imu_ok) return;
    for (int i = 0; i < 3; ++i) { g_[i] += f.gyro[i]; a_[i] += f.accel[i]; }
    if (n_) { const float d = f.accel[2] - last_; dd_ += d * d; }
    last_ = f.accel[2];
    ++n_;
  }
  // f with the means since the last call; vib: m/s2 rms, vertical. (From one
  // reading to the next, so that a turn or a pull-up is not counted.)
  FcSensorFrame take(const FcSensorFrame& f, float* vib) {
    FcSensorFrame r = f;
    if (n_ && f.imu_ok)
      for (int i = 0; i < 3; ++i) { r.gyro[i] = g_[i] / static_cast<float>(n_); r.accel[i] = a_[i] / static_cast<float>(n_); }
    if (vib) *vib = n_ > 1 ? sqrtf(0.5f * dd_ / static_cast<float>(n_ - 1)) : 0.0f;
    *this = ImuMean();
    return r;
  }

 private:
  float g_[3] = {0.0f, 0.0f, 0.0f}, a_[3] = {0.0f, 0.0f, 0.0f}, dd_ = 0.0f, last_ = 0.0f;
  uint32_t n_ = 0;
};

// One encoder per message type. Each returns the frame length (0 = error).
size_t encodeAtt(char* buf, size_t cap, const FcStatus& s, const FcSensorFrame& f);
size_t encodeImu(char* buf, size_t cap, const FcStatus& s, const FcSensorFrame& f, float vib = 0.0f);
size_t encodeAlt(char* buf, size_t cap, const FcStatus& s, const FcSensorFrame& f);
size_t encodeSen(char* buf, size_t cap, const FcStatus& s, const FcSensorFrame& f);
size_t encodeOut(char* buf, size_t cap, const FcStatus& s, const FcOutputs& o);
size_t encodeSys(char* buf, size_t cap, const FcStatus& s, const FcOutputs& o,
                 const FcSensorFrame& f, const LinkInfo& li);
size_t encodeRc(char* buf, size_t cap, const FcStatus& s, const FcSensorFrame& f);
size_t encodeCal(char* buf, size_t cap, const FcStatus& s, const fc::CalStatus& c);
// Cruise-speed sweep: measured airspeed / power points and the result.
size_t encodeSpd(char* buf, size_t cap, const FcStatus& s, const fc::CalStatus& c,
                 float cruiseObj, float cruiseSpeed);
// Redundant sensors: which one is in use, health, cross-checks, compass
// calibration progress.
size_t encodeRed(char* buf, size_t cap, const FcStatus& s,
                 const fc::RedundancyStatus& r, float asSrc);
// Take-off speeds, roll progress, landing gear, fly-by-wire state.
size_t encodeTko(char* buf, size_t cap, const FcStatus& s,
                 const fc::FlightController::TakeoffInfo& t, float runwayM,
                 float fbwMode);
#if FC_NAV
// Visual-inertial navigation: mode, position, velocity, wind, VIO link.
size_t encodeNav(char* buf, size_t cap, const FcStatus& s, const fc::NavOutput& n);
#endif
// The Pi Zero (VIO computer): alive, load, temperature, clock, lag.
size_t encodePi(char* buf, size_t cap, const FcStatus& s, const pilink::Health& h, bool alive,
                uint8_t vioReq);
// The radio link to the ground dongle: quality tier, signal, losses,
// long-range mode, FTM ranging settings and the last range.
struct LnkInfo {
  uint8_t tier;        // radio::Tier
  int16_t rssi;        // dBm median, 127 = unknown
  float lossPct;       // heartbeat loss, %
  uint8_t longRange;   // 1 = long-range mode
  uint8_t ftmRun;      // 1 = ranging
  uint8_t ftmFrames;
  uint16_t ftmPeriodMs;
  uint8_t ftmReason;   // radio::FtmReason
  float ftmValidPct;   // valid frames / requested, %
  float ftmScatter;    // m, per-frame spread (NaN = unknown)
  float range;         // m, last range used by the navigation (0 = none)
  uint8_t rangeSrc;    // 0 none, 1 FTM, 2 RSSI, 3 RSSI/link-loss lower bound
  uint32_t rangeAgeMs;
  // Channel width (radio::BandwidthController)
  uint8_t bw;          // 20 or 40 MHz
  uint8_t bwReason;    // radio::BwReason
  uint8_t bwSwitching; // 1 = a change is under way (FTM paused)
  // The ground dongle, found again every flight (nav_filter.h, DongleState)
  uint8_t dlState;     // 0 none, 1 ground ring, 2 acquiring bearing, 3 located
  float dlN, dlE, dlSd;// m from the take-off point; 1-sigma
  float dlR0;          // m, ground ring radius (0 = none)
  uint8_t dlCands, dlClusters;
  float dlLeadPct;     // weight of the leading cluster, %
  uint8_t dlRechecks;
  uint8_t dlCheck;     // 1 = located, the lock being checked (sent as bit 2 of reachState)
  // Staying within FTM's reach (ftm_reach.h)
  float reach;         // m, FTM reach now
  float reachRange;    // m, the range judged against it (0 = none)
  uint8_t reachState;  // bit 0 turning back, bit 1 out of reach
};
// Copies the navigation's dongle fields into an LnkInfo.
template <class Nav>
inline void fillDongle(LnkInfo& li, const Nav& n) {
  li.dlState = n.dlState;
  li.dlN = n.dlN;
  li.dlE = n.dlE;
  li.dlSd = n.dlSd;
  li.dlR0 = n.dlR0;
  li.dlCands = n.dlCands;
  li.dlClusters = n.dlClusters;
  li.dlLeadPct = n.dlLeadW * 100.0f;
  li.dlRechecks = n.dlRechecks;
  li.dlCheck = n.dlCheck;
}
// Copies the flight controller's FTM-reach fields into an LnkInfo.
template <class Fc>
inline void fillReach(LnkInfo& li, const Fc& fc) {
  const auto ri = fc.reachInfo();
  li.reach = ri.reach;
  li.reachRange = ri.range;
  li.reachState = ri.state;
}
// Candidate dongle positions while the bearing is unresolved (DLC
// message): up to kDlcMax, strongest first.
constexpr int kDlcMax = 12;
struct DlcInfo {
  uint8_t n;
  float cN[kDlcMax], cE[kDlcMax];
  uint8_t wPct[kDlcMax];
};
size_t encodeDlc(char* buf, size_t cap, const FcStatus& s, const DlcInfo& d);
// The newest radio ranges as the navigation saw them (RNG message), for the
// rings on the map: sequence number, kind * 10 + status (kind 1 FTM, 2
// signal strength, 3 at least; status 0 used, 1 rejected, 2 not used), the
// plane's estimate when measured (north, east), the horizontal range and
// its likely spread. Two per message to stay inside kMaxLine; the ground
// station drops repeats by sequence number.
constexpr int kRngMax = 2;
struct RngInfo {
  uint8_t n;
  uint16_t seq[kRngMax];
  uint8_t code[kRngMax];
  float cN[kRngMax], cE[kRngMax], r[kRngMax], lo[kRngMax], hi[kRngMax];
};
size_t encodeRng(char* buf, size_t cap, const FcStatus& s, const RngInfo& d);
// Where the FTM rings cross (DFT message, core/ring_fit.h), while the
// dongle is not located: the fit's position, its 1-sigma error ellipse
// (semi-axes, direction of the major axis from north, deg), the chi-square
// the mirror image adds (999 = unambiguous), the common range offset, the
// rings used, and whether the lock came from the fit.
struct DftInfo {
  uint8_t ok;
  float n, e, major, minor, angDeg, mirror, bias;
  uint8_t used, locked;
  uint8_t check;  // after the lock: 1 = the fit agrees with the located dongle, 2 = it disagrees
};
size_t encodeDft(char* buf, size_t cap, const FcStatus& s, const DftInfo& d);
size_t encodeLnk(char* buf, size_t cap, const FcStatus& s, const LnkInfo& l);
// Waiting for a take-off (core/readiness.h) and the Pi's power.
struct RdyInfo {
  uint8_t stage, unmet, skipped;
  float leftS;
  uint8_t piPower;   // 0 off, 1 on, 2 shutting down, 3 no power switch
  uint32_t piHoldS;  // s a chosen mission / "prepare" still keeps it on
};
size_t encodeRdy(char* buf, size_t cap, const FcStatus& s, const RdyInfo& r);
#if FC_NAV
// Where the plane lands and what it knows of the runway named by the ground
// station (FlightController::RunwayInfo), while armed.
// Glide range: height in hand and needed, the path to the best landing in reach.
size_t encodeGld(char* buf, size_t cap, const FcStatus& s, const fc::FlightController& f);
// The same path as points (t_ms, count, then north, east each), m.
size_t encodeGlp(char* buf, size_t cap, const FcStatus& s, const fc::FlightController& f);
size_t encodeRwy(char* buf, size_t cap, const FcStatus& s, const fc::FlightController::RunwayInfo& r);
// The flight plan on the plane and how far it has got (core/flight_plan.h).
size_t encodeFpl(char* buf, size_t cap, const FcStatus& s, const fc::FlightController::PlanInfo& p);
size_t encodeNfz(char* buf, size_t cap, const FcStatus& s, const fc::FlightController::NoFlyInfo& z);
// The self-tuned speed (core/eco_speed.h).
size_t encodeEco(char* buf, size_t cap, const FcStatus& s, const fc::FlightController& f);
// The "runway" command: "here", or "DN DE HDG [ok]" (m from the dongle, deg).
bool runwayCommand(fc::FlightController& f, const char* a, const char* b, const char* c, const char* d);
#endif
size_t encodeEvt(char* buf, size_t cap, uint32_t timeMs, uint8_t level,
                 const char* text);
size_t encodeAck(char* buf, size_t cap, const char* cmd, bool ok, const char* text);

// Telemetry messages in priority order (the scheduler favours earlier ones
// when several are due at once).
enum MsgId { MSG_SYS = 0, MSG_ATT, MSG_ALT, MSG_OUT, MSG_IMU, MSG_RC, MSG_SEN, MSG_CAL, MSG_SPD, MSG_RED, MSG_TKO,
             MSG_NAV, MSG_PI, MSG_LNK, MSG_DLC, MSG_RNG, MSG_DFT, MSG_RDY, MSG_RWY, MSG_GLD, MSG_GLP, MSG_FPL, MSG_NFZ, MSG_ECO, MSG_COUNT };

// Rate profiles: a 57600-baud telemetry radio carries ~5.7 kB/s, USB much
// more. "Radio" uses about 2 kB/s so commands and events always fit.
// "Save" is the power-saving profile: every message at its slowest useful
// rate (about 0.6 kB/s), so the radio transmits as little as possible.
// "Slim" is for a weak or long-range link (radio_link.h): attitude, height,
// speed, battery, phase and the link itself, about 0.3 kB/s; everything
// else stops until the link is better (events and ACKs are always sent).
enum Profile { PROFILE_RADIO = 0, PROFILE_USB = 1, PROFILE_SAVE = 2, PROFILE_SLIM = 3 };

// Picks at most one message per call so a slow port never stalls the
// control loop.
class Scheduler {
 public:
  Scheduler();
  void setProfile(Profile p);
  // Returns the most overdue MsgId, or -1 when nothing is due.
  int due(uint32_t nowMs);
  // Call after the message was actually sent.
  void sent(int id, uint32_t nowMs);
  uint16_t intervalMs(int id) const { return interval_[id]; }
  // Overrides one message's interval until the next setProfile (0 = keep).
  void setInterval(int id, uint16_t ms) {
    if (id >= 0 && id < MSG_COUNT && ms) interval_[id] = ms;
  }

 private:
  uint16_t interval_[MSG_COUNT];
  uint32_t next_[MSG_COUNT];
};

// ----------------------------------------------------------------------------
// Ground station -> aircraft
// ----------------------------------------------------------------------------
// GCS_COMMAND_REPEAT: a command whose "#id" was already executed (the ground
// station re-sent it because the ACK was lost): answer with ACK again, but
// do not execute it twice.
enum GcsKind { GCS_NONE = 0, GCS_HEARTBEAT, GCS_MANUAL, GCS_COMMAND, GCS_COMMAND_REPEAT };

struct GcsMessage {
  GcsKind kind;
  uint32_t seq;          // heartbeat sequence number
  uint8_t manual_enable; // MAN: 1 = ground station is flying
  float roll, pitch, yaw;// MAN: pilot-style efforts -1..1 (roll right, nose up, nose right)
  float throttle;        // MAN: 0..1
  char command[64];      // CMD: console command text, e.g. "mission 3"
};

// Accumulates bytes into lines. Returns true when a complete line is ready.
class LineAssembler {
 public:
  LineAssembler() : len_(0), overflow_(false) { buf_[0] = '\0'; }
  bool feed(char c);
  const char* line() const { return buf_; }
  size_t length() const { return len_; }

 private:
  char buf_[kMaxLine];
  size_t len_;
  bool overflow_;
};

// Parses one "$..." line (with or without the trailing CR/LF). Returns false
// when the line is not a valid ground-station frame (bad checksum, unknown
// type, wrong field count, out-of-range values).
bool parseGcsLine(const char* line, GcsMessage& out);

// Converts a manual-control message into RC pulse widths that the flight
// core already understands (the same path a real RC receiver uses).
void manualToRc(const GcsMessage& m, uint16_t rc_us[FC_RC_CHANNELS]);

// Link state shared by the firmware and the simulators: heartbeat, manual
// control and its safety timeouts (docs/telemetry-protocol.md).
const uint32_t kGcsLinkTimeoutMs = 1000;  // no frames -> link lost
const uint32_t kGcsManTimeoutMs = 500;    // no stick frames -> back to auto

class GcsLink {
 public:
  GcsLink() : lastRxMs_(0), lastManMs_(0), seen_(false), active_(false), idPos_(0) {
    for (int i = 0; i < kIds; ++i) ids_[i] = -1;
    ackCmd_[0] = '\0';
    man_.kind = GCS_NONE;
    man_.manual_enable = 0;
    man_.roll = man_.pitch = man_.yaw = man_.throttle = 0.0f;
    man_.command[0] = '\0';
  }
  // Feeds one "$..." line. Returns its kind (GCS_NONE = invalid); for a
  // command, copies its text into cmd without the optional "#id " prefix.
  // A command whose id was seen among the last 16 returns GCS_COMMAND_REPEAT.
  GcsKind onLine(const char* line, uint32_t nowMs, char* cmd, size_t cmdCap);
  // The command text to put in the ACK, with its "#id " prefix, so the
  // ground station can match the ACK to what it sent.
  const char* ackCmd() const { return ackCmd_; }
  // Manual control enters through the RC fields:
  //  * a real RC receiver with signal (f.rc_ok already 1) has priority;
  //  * nothing is injected until the ground station first takes control;
  //  * stick frames older than 0.5 s -> mode switch AUTO;
  //  * no frames for 1 s -> RC lost (failsafe landing if it was flying).
  // Returns true while the ground station is flying.
  bool applyToFrame(FcSensorFrame& f, uint32_t nowMs);
  bool heard(uint32_t nowMs, uint32_t withinMs) const {
    return lastRxMs_ != 0 && (nowMs - lastRxMs_) < withinMs;
  }
  bool manualActive() const { return active_; }
  // Sequence number of the last heartbeat (link-loss counting), 0 = none.
  uint32_t lastHeartbeatSeq() const { return hbSeq_; }

 private:
  uint32_t hbSeq_ = 0;
  uint32_t lastRxMs_, lastManMs_;
  GcsMessage man_;
  bool seen_, active_;
  static const int kIds = 16;
  long ids_[kIds];
  int idPos_;
  char ackCmd_[64];
};

}  // namespace tlm

#endif  // TELEMETRY_H
