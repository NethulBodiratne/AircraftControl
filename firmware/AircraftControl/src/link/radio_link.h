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
  // Heard anything from the dongle within the last ms milliseconds.
  bool heardWithin(uint32_t nowMs, uint32_t ms) const { return heard_ && nowMs - lastRxMs_ < ms; }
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
// Telemetry airtime on the radio (one Wi-Fi frame per telemetry line) and
// how often the position (NAV) can go out within the channel budget.
// ---------------------------------------------------------------------------
// One frame's airtime, ms: preamble, ACK and spacing (about 0.2 ms) plus the
// bytes at the slowest HT rate (MCS0: 6.5 Mbit/s at 20 MHz, 13.5 at 40), so
// the estimate errs on the high side.
float frameAirtimeMs(size_t bytes, bool bw40);

class AirtimeMeter {
 public:
  AirtimeMeter();
  void onFrame(uint32_t nowMs, size_t bytes, bool nav, bool bw40);
  // Share of the channel over the last second, %; withoutNav leaves the NAV
  // frames out.
  float pct(uint32_t nowMs, bool withoutNav) const;
  float navFrameMs() const { return navFrameMs_; }

 private:
  static const int kSlots = 4;  // 250 ms each
  float ms_[kSlots], navMs_[kSlots];
  uint32_t slot_[kSlots];       // which 250 ms slot each holds
  float navFrameMs_;
};

// NAV interval, ms, or 0 to leave the profile's own. USB: 100 (10 Hz). A
// GOOD radio link: 100-500, as fast as the budget (% of the channel for
// telemetry and FTM together) leaves room for. WEAK: 500. SLIM and power
// saving: the profile's own.
uint16_t navIntervalMs(Tier t, tlm::Profile p, float tlmPctNoNav, float ftmPct, float navFrameMs,
                       float budgetPct);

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
  float horiz;           // m, estimated horizontal distance to the dongle (<0 = unknown)
  float height;          // m, height above the dongle's antenna
  bool acquire;
  uint8_t acqPeriod100ms; // burst period while acquiring (ftm_acq_period_ms), 0 = 200 ms          // the dongle's bearing is not resolved yet: fastest sessions
  bool bwPause;          // the channel width is changing: no session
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
  FTM_R_GROUND,         // on the ground (disarmed): ring to the dongle, slow
  FTM_R_ACQUIRE,        // finding the dongle's bearing: short sessions, often
  FTM_R_BWSWITCH        // channel width changing: paused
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
  // bw: 0 = 20 MHz, 1 = 40 MHz (statistics are kept per channel width).
  void report(uint32_t nowMs, bool ok, uint8_t requested, uint8_t valid, uint32_t durationMs, float scatterM,
              uint8_t bw);  // (no default: a failure left without its width once counted against 20 MHz)
  float validFrac() const { return validFrac_; }
  float scatter() const { return scatter_; }
  // Per channel width: smoothed valid fraction, spread (NaN = unknown) and
  // sessions seen.
  float validFracBw(int bw) const { return validBw_[bw & 1]; }
  float scatterBw(int bw) const { return scatBw_[bw & 1]; }
  uint16_t sessionsBw(int bw) const { return nBw_[bw & 1]; }
  uint32_t sessionMs(uint8_t frames, uint8_t period100ms) const;
  // Longest wait for the session just chosen: twice its expected length, at
  // least 5 s. Without a result by then it counts as failed (FtmSession).
  uint32_t timeoutMs() const;
  const FtmChoice& last() const { return last_; }

  static const float kExchangeMs;  // airtime of one FTM frame + ACK (estimate)

 private:
  float validBw_[2], scatBw_[2];
  uint16_t nBw_[2];
  float validFrac_;      // smoothed valid / requested
  float scatter_;        // smoothed per-frame spread, m
  float msPerBurst_;     // learned: measured session length / (bursts x period)
  uint8_t fails_;
  uint32_t backoffUntilMs_;
  FtmChoice last_;
  FtmChoice cand_;       // a change waits for a second identical decision
  bool candSet_;
};

// ---------------------------------------------------------------------------
// Channel width of the dongle link: 20 MHz (HT20) or 40 MHz (HT40).
//
// 40 MHz doubles the raw rate and, in principle, halves FTM's timing error;
// Espressif's own FTM example recommends 20 MHz for accuracy on its chips,
// so 40 MHz has to earn its place: it is tried only on a strong, clean link,
// kept only while its FTM sessions are no worse than at 20 MHz, and dropped
// at once when the link weakens. The dongle (the access point) sets the
// width; the plane asks for it ("$BW,40,seq"), the dongle answers
// ("$BWACK,40,seq") and falls back to 20 MHz on its own whenever it stops
// hearing the plane. Both sides start at 20 MHz. FTM pauses from the
// request until a second after the answer, and a session that overlapped
// the change is thrown away.
// ---------------------------------------------------------------------------
enum Bw : uint8_t { BW_20 = 0, BW_40 = 1 };

enum BwReason : uint8_t {
  BW_R_OFF = 0,        // radio_bw 0: 20 MHz only
  BW_R_WAIT,           // 20 MHz: link not (yet) strong enough for long enough
  BW_R_UP,             // 40 MHz: strong, clean link
  BW_R_WEAK,           // back to 20: signal below the down threshold
  BW_R_LOSS,           // back to 20: packets lost
  BW_R_LINK,           // back to 20: link tier, long-range mode, not joined
  BW_R_FTM,            // back to 20 (and held there): FTM worse at 40 MHz
  BW_R_NOACK,          // the dongle did not answer the change
  BW_R_BACKOFF,        // 20 MHz: waiting after a fall-back
  BW_R_MANUAL          // 20 MHz: hand-flown, no change that could drop frames
};

struct BwContext {
  uint32_t nowMs;
  uint8_t mode;        // radio_bw: 0 20 only, 1 auto (FTM must be no worse), 2 auto (link only)
  Tier tier;
  int rssi;            // dBm median, 127 = unknown
  float loss;          // heartbeat loss 0..1
  bool longRange;
  bool connected;
  bool handFlown;      // a pilot is flying: never switch up
};

struct BwThresholds {
  int upDbm = -65;         // 40 MHz needs at least this ...
  float upLoss = 0.03f;    // ... and at most this loss ...
  uint32_t upHoldMs = 10000;  // ... for this long
  int downDbm = -72;       // back to 20 below this
  float downLoss = 0.08f;  // or above this loss
  uint32_t ackTimeoutMs = 2000;
  uint32_t settleMs = 1000;   // FTM waits this long after the answer
  uint32_t backoffMs = 30000; // after a fall-back; doubles if it keeps happening
  uint32_t backoffMaxMs = 240000;
  float ftmWorse = 1.3f;   // 40 MHz spread more than this x the 20 MHz spread: worse
  // After a change of width settles, packet loss and the link tier are not
  // judged for this long: the change itself blanks the link for up to ~1 s,
  // which shows as loss for two 2 s loss windows, and a better tier must then
  // hold 3 s. Judged on that blip, every 40 MHz trial fell back within 2 s,
  // before FTM at 40 MHz was ever measured. Weak signal, a lost link and FTM
  // still count at once.
  uint32_t graceMs = 7000;
};

class BandwidthController {
 public:
  BandwidthController();
  // Every cycle. Returns a width to request from the dongle now (BW_20 or
  // BW_40), or -1 for nothing to send.
  int update(const BwContext& c, const FtmController& ftm);
  // The dongle's answer.
  void onAck(uint32_t nowMs, uint8_t bw);
  Bw bw() const { return cur_; }              // width both sides agree on
  bool switching() const { return state_ != 0; }
  bool pauseFtm(uint32_t nowMs) const;        // no FTM session now
  // A session that ran from startMs to endMs overlapped a change: discard.
  bool tainted(uint32_t startMs, uint32_t endMs) const;
  uint8_t reason() const { return reason_; }
  uint16_t switches() const { return switches_; }
  uint16_t fallbacks() const { return fallbacks_; }
  uint8_t seq() const { return seq_; }
  BwThresholds th;

 private:
  int request(uint32_t nowMs, Bw to);
  Bw cur_, target_;
  uint8_t state_;          // 0 steady, 1 waiting for the answer, 2 settling
  uint32_t reqMs_, settleUntilMs_, lastChangeStartMs_, lastChangeEndMs_;
  uint32_t goodSinceMs_, upMs_, blockUntilMs_, backoffMs_;
  bool goodTiming_;
  uint8_t reason_, seq_;
  uint16_t switches_, fallbacks_;
};

// The session in progress: one at a time, given up after its time limit.
// The driver's report carries no session number, so a result that comes
// after the limit must not be booked on the next session: no new one starts
// for kQuietMs after giving up, and a report without a session is dropped.
class FtmSession {
 public:
  static const uint32_t kQuietMs = 1000;
  bool running() const { return run_; }
  uint32_t startMs() const { return startMs_; }
  bool canStart(uint32_t nowMs) const { return !run_ && (!quiet_ || static_cast<int32_t>(nowMs - quietMs_) >= 0); }
  void start(uint32_t nowMs, uint32_t limitMs) { run_ = true; quiet_ = false; startMs_ = nowMs; limitMs_ = limitMs; }
  // A report arrived: true = it belongs to the running session (now over).
  bool finish() { const bool mine = run_; run_ = false; return mine; }
  // True once, when the session is given up: end it in the driver, count a failure.
  bool expired(uint32_t nowMs) {
    if (!run_ || nowMs - startMs_ <= limitMs_) return false;
    run_ = false;
    quiet_ = true;
    quietMs_ = nowMs + kQuietMs;
    return true;
  }

 private:
  bool run_ = false, quiet_ = false;
  uint32_t startMs_ = 0, limitMs_ = 0, quietMs_ = 0;
};

// Spread of one session's frames, m: tS = when each was measured (s), dM =
// its distance (m). A straight line is taken off first, so the plane's own
// movement during the session does not count, and frames far off the line
// (reflections) barely do: 1.48 x the median distance from the line. NaN
// with fewer than 6 frames. n <= 64.
float ftmFrameSpread(const float* tS, const float* dM, int n);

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
