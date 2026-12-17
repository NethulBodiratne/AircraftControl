// radio_link.h - Link quality, slim telemetry and FTM ranging decisions for
// the plane's radio link to the ground dongle (docs/radio-link.md).
//
// Plain C++ with no Arduino dependency: unit-tested on the PC
// (tests/test_main.cpp) and used by the firmware (app.cpp) and the
// simulators. The radio itself (ESP-NOW, Wi-Fi long-range mode, FTM
// sessions) is driven by app.cpp; this file only decides.
#ifndef RADIO_LINK_H
#define RADIO_LINK_H

#include <stdint.h>

#include "telemetry.h"

namespace radio {

// ---------------------------------------------------------------------------
// Signal strength: median of the last samples (one bad packet, a reflection
// or a moment with the antennas turned away does not move it).
// ---------------------------------------------------------------------------
constexpr uint32_t kRssiMedianLagMs = 750;

class RssiMedian {
 public:
  static const int kN = 15;
  RssiMedian() : n_(0), head_(0) {}
  void add(int8_t rssi, uint32_t nowMs);
  // Median of the samples from the last windowMs, or 127 if fewer than 3.
  // With 15 samples at the 10 Hz heartbeat it describes the moment about
  // kRssiMedianLagMs ago (the middle of its window).
  int median(uint32_t nowMs, uint32_t windowMs = 3000) const;
  int count(uint32_t nowMs, uint32_t windowMs = 3000) const;

 private:
  int8_t v_[kN];
  uint32_t t_[kN];
  int n_, head_;
};

// ---------------------------------------------------------------------------
// Link quality tiers, worst last. What is sent drops in this order:
// video (the Pi's own Wi-Fi) first, then full telemetry (WEAK -> radio
// rates), then all but the essentials (SLIM), and the plane's own
// link-loss step only when nothing arrives at all (LOST).
// ---------------------------------------------------------------------------
enum Tier : uint8_t { TIER_GOOD = 0, TIER_WEAK = 1, TIER_SLIM = 2, TIER_LOST = 3 };

struct LinkThresholds {
  int weakDbm = -75;   // below: WEAK
  int slimDbm = -85;   // below: SLIM (and long-range mode)
  float weakLoss = 0.10f;  // heartbeat loss above: WEAK
  float slimLoss = 0.35f;  // above: SLIM
  uint32_t lostMs = 1000;  // nothing heard: LOST (tlm::kGcsLinkTimeoutMs)
  uint32_t upgradeMs = 3000;  // a better tier must hold this long
};

class LinkQuality {
 public:
  LinkQuality();
  // Every frame received from the ground station (heartbeats carry a
  // sequence number, so losses can be counted).
  void onRx(uint32_t nowMs, int8_t rssi);
  void onHeartbeat(uint32_t nowMs, uint32_t seq);
  // Re-evaluates the tier; call every cycle or at least every 100 ms.
  Tier update(uint32_t nowMs);
  Tier tier() const { return tier_; }
  int rssi(uint32_t nowMs) const { return rssi_.median(nowMs); }
  float loss() const { return loss_; }
  bool longRange() const { return lr_; }
  const RssiMedian& rssiMedian() const { return rssi_; }
  LinkThresholds th;

 private:
  Tier raw(uint32_t nowMs) const;
  RssiMedian rssi_;
  bool heard_;
  uint32_t lastRxMs_;
  // heartbeat loss over the last ~2 s
  uint32_t hbFirstSeq_, hbLastSeq_, hbGot_, hbWinStartMs_;
  bool hbAny_;
  float loss_;
  Tier tier_, pending_;
  uint32_t pendingSinceMs_;
  bool lr_, lrTiming_;
  uint32_t lrSinceMs_;
};

// Telemetry rates for a tier: GOOD keeps the base profile, WEAK caps it at
// the radio profile, SLIM and LOST send only the essentials.
tlm::Profile profileFor(Tier t, tlm::Profile base, bool powerSave);

// ---------------------------------------------------------------------------
// FTM ranging: chooses the frame count and burst period before every
// session (a session = 16-64 frames in 4 or 8 bursts, 0.8-8 s), or pauses.
// ---------------------------------------------------------------------------
struct FtmContext {
  uint32_t nowMs;
  uint8_t mode;          // ftm_mode: 0 off, 1 adaptive, 2 fixed
  uint8_t fixedFrames;   // ftm_frames (fixed mode)
  uint16_t fixedPeriodMs;// ftm_period_ms (fixed mode)
  float airtimePct;      // ftm_airtime_pct: budget on a good link
  Tier tier;
  bool longRange;        // the link is in long-range mode: no FTM
  bool connected;        // joined the dongle's access point
  bool cmdPending;       // a command waits for its acknowledgement
  bool powerSave;        // power_save or low battery
  bool armed;
  // What the navigation needs
  bool vioOk;            // VIO tracking (little need for ranges)
  float posSd;           // m, navigation position uncertainty
  float horiz;           // m, estimated horizontal distance to the dongle
  float height;          // m, height above the dongle's antenna
};

enum FtmReason : uint8_t {
  FTM_R_OFF = 0,        // ftm_mode 0
  FTM_R_NOLINK,         // not connected, link SLIM/LOST or long-range mode
  FTM_R_COMMAND,        // a command is waiting for its ACK
  FTM_R_BACKOFF,        // sessions failing: waiting before trying again
  FTM_R_FIXED,          // fixed settings
  FTM_R_NEED_HIGH,      // dead reckoning / large uncertainty: most data
  FTM_R_NEED_LOW,       // VIO tracking well: slow and cheap
  FTM_R_OVERHEAD,       // nearly overhead: ranges say little about position
  FTM_R_WEAK,           // weak link: smallest airtime
  FTM_R_SAVE,           // power saving
  FTM_R_QUALITY,        // poor sessions: more frames
  FTM_R_GROUND          // on the ground (disarmed): occasional check
};

struct FtmChoice {
  bool run;
  uint8_t frames;        // 16, 24, 32 or 64
  uint8_t period100ms;   // burst period, units of 100 ms (2..10)
  uint8_t reason;        // FtmReason
  float airtimePct;      // estimated FTM airtime of this choice
  float framesPerS;      // estimated valid frames per second
};

class FtmController {
 public:
  FtmController();
  // Decide the next session. Call when the previous one has finished.
  FtmChoice next(const FtmContext& c);
  // Report of the session just finished: ok, valid frames, how long it took,
  // and the spread of its per-frame distances (m, NaN if unknown).
  void report(uint32_t nowMs, bool ok, uint8_t requested, uint8_t valid, uint32_t durationMs, float scatterM);
  float validFrac() const { return validFrac_; }
  float scatter() const { return scatter_; }
  uint32_t sessionMs(uint8_t frames, uint8_t period100ms) const;
  const FtmChoice& last() const { return last_; }

  static const float kExchangeMs;  // airtime of one FTM frame + ACK (estimate)

 private:
  float validFrac_;      // smoothed valid / requested
  float scatter_;        // smoothed per-frame spread, m
  float msPerBurst_;     // learned: measured session length / (bursts x period)
  uint8_t fails_;
  uint32_t backoffUntilMs_;
  FtmChoice last_;
  FtmChoice cand_;       // a change waits for a second identical decision
  bool candSet_;
};

// One finished FTM session as a navigation measurement: the time it
// represents (middle of the session), range and its 1-sigma.
struct FtmRange {
  uint32_t tMidMs;
  float range;
  float sd;
};
// distCm: the session's distance estimate; valid frames; per-frame scatter
// (NaN if unknown). sd: scatter / sqrt(valid), never below 0.3 m here (the
// navigation adds its own floor for reflections and calibration).
FtmRange ftmToRange(uint32_t startMs, uint32_t endMs, float distCm, uint8_t valid, float scatterM);

// With the link lost the plane is at least as far as where the signal
// falls to the receiver's sensitivity (kSens*Dbm below), from
// P0 - 10 n log10(range). Returns m.
float lostLinkMinRange(float p0Dbm, float n, bool longRange);
// Where half the packets still arrive (assumed until the bench test
// measures it; long-range mode is ~6 dB better).
constexpr float kSensNormalDbm = -90.0f;
constexpr float kSensLongRangeDbm = -96.0f;
// RSSI medians weaker than this (8 dB above that) are biased strong and
// used only as a lower bound on the range.
inline float rssiEdgeDbm(bool longRange) {
  return (longRange ? kSensLongRangeDbm : kSensNormalDbm) + 8.0f;
}

}  // namespace radio

#endif  // RADIO_LINK_H
