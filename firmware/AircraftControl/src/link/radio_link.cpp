#include "radio_link.h"

#include <math.h>

namespace radio {

// ---------------------------------------------------------------------------
void RssiMedian::add(int8_t rssi, uint32_t nowMs) {
  v_[head_] = rssi;
  t_[head_] = nowMs;
  head_ = (head_ + 1) % kN;
  if (n_ < kN) ++n_;
}

int RssiMedian::count(uint32_t nowMs, uint32_t windowMs) const {
  int c = 0;
  for (int i = 0; i < n_; ++i)
    if (nowMs - t_[i] <= windowMs) ++c;
  return c;
}

int RssiMedian::median(uint32_t nowMs, uint32_t windowMs) const {
  int8_t s[kN];
  int c = 0;
  for (int i = 0; i < n_; ++i)
    if (nowMs - t_[i] <= windowMs) s[c++] = v_[i];
  if (c < 3) return 127;
  // insertion sort: at most 15 values
  for (int i = 1; i < c; ++i) {
    const int8_t x = s[i];
    int j = i - 1;
    while (j >= 0 && s[j] > x) {
      s[j + 1] = s[j];
      --j;
    }
    s[j + 1] = x;
  }
  return (c & 1) ? s[c / 2] : (s[c / 2 - 1] + s[c / 2]) / 2;
}

// ---------------------------------------------------------------------------
LinkQuality::LinkQuality()
    : heard_(false), lastRxMs_(0), hbFirstSeq_(0), hbLastSeq_(0), hbGot_(0), hbWinStartMs_(0), hbAny_(false),
      loss_(0.0f), tier_(TIER_LOST), pending_(TIER_LOST), pendingSinceMs_(0), lr_(false), lrTiming_(false), lrSinceMs_(0) {}

void LinkQuality::onRx(uint32_t nowMs, int8_t rssi) {
  heard_ = true;
  lastRxMs_ = nowMs;
  if (rssi < 0) rssi_.add(rssi, nowMs);
}

void LinkQuality::onHeartbeat(uint32_t nowMs, uint32_t seq) {
  // Windows of ~2 s: loss = 1 - received / expected (by sequence numbers).
  if (!hbAny_ || seq < hbFirstSeq_ || seq - hbFirstSeq_ > 1000) {
    hbAny_ = true;
    hbFirstSeq_ = hbLastSeq_ = seq;
    hbGot_ = 1;
    hbWinStartMs_ = nowMs;
    return;
  }
  if (seq > hbLastSeq_) hbLastSeq_ = seq;
  ++hbGot_;
  if (nowMs - hbWinStartMs_ >= 2000) {
    const uint32_t expected = hbLastSeq_ - hbFirstSeq_ + 1;
    const float l = expected > 0 ? 1.0f - static_cast<float>(hbGot_) / static_cast<float>(expected) : 0.0f;
    loss_ = l < 0.0f ? 0.0f : l;
    hbFirstSeq_ = hbLastSeq_ = seq;
    hbGot_ = 1;
    hbWinStartMs_ = nowMs;
  }
}

Tier LinkQuality::raw(uint32_t nowMs) const {
  if (!heard_ || nowMs - lastRxMs_ >= th.lostMs) return TIER_LOST;
  const int r = rssi_.median(nowMs);
  Tier t = TIER_GOOD;
  if ((r != 127 && r < th.weakDbm) || loss_ > th.weakLoss) t = TIER_WEAK;
  if ((r != 127 && r < th.slimDbm) || loss_ > th.slimLoss) t = TIER_SLIM;
  return t;
}

Tier LinkQuality::update(uint32_t nowMs) {
  const Tier r = raw(nowMs);
  if (r > tier_) {
    tier_ = r;  // worse: at once
    pending_ = r;
    pendingSinceMs_ = nowMs;
  } else if (r < tier_) {
    // better: only once it has held for upgradeMs (no flapping)
    if (r != pending_) {
      pending_ = r;
      pendingSinceMs_ = nowMs;
    } else if (nowMs - pendingSinceMs_ >= th.upgradeMs) {
      tier_ = r;
    }
  } else {
    pending_ = r;
    pendingSinceMs_ = nowMs;
  }
  // Long-range mode (lower data rate, ~2x the range between ESP32s): on
  // after 2 s of a SLIM or lost link (once the ground station has been
  // heard at all), off again after 5 s of a GOOD or WEAK one.
  if (r >= TIER_SLIM && heard_) {
    if (!lr_) {
      if (!lrTiming_) { lrTiming_ = true; lrSinceMs_ = nowMs; }
      if (nowMs - lrSinceMs_ >= 2000) { lr_ = true; lrTiming_ = false; }
    } else {
      lrTiming_ = false;
    }
  } else {
    if (lr_) {
      if (!lrTiming_) { lrTiming_ = true; lrSinceMs_ = nowMs; }
      if (nowMs - lrSinceMs_ >= 5000) { lr_ = false; lrTiming_ = false; }
    } else {
      lrTiming_ = false;
    }
  }
  return tier_;
}

tlm::Profile profileFor(Tier t, tlm::Profile base, bool powerSave) {
  if (t >= TIER_SLIM) return tlm::PROFILE_SLIM;
  if (powerSave) return tlm::PROFILE_SAVE;
  if (t == TIER_WEAK && base == tlm::PROFILE_USB) return tlm::PROFILE_RADIO;
  return base;
}

// ---------------------------------------------------------------------------
float frameAirtimeMs(size_t bytes, bool bw40) {
  return 0.2f + static_cast<float>(bytes) * 8.0f / (bw40 ? 13500.0f : 6500.0f);
}

AirtimeMeter::AirtimeMeter() : navFrameMs_(frameAirtimeMs(110, false)) {
  for (int i = 0; i < kSlots; ++i) {
    ms_[i] = navMs_[i] = 0.0f;
    slot_[i] = 0xFFFFFFFFu;
  }
}

void AirtimeMeter::onFrame(uint32_t nowMs, size_t bytes, bool nav, bool bw40) {
  const uint32_t s = nowMs / 250u;
  const int i = static_cast<int>(s % kSlots);
  if (slot_[i] != s) {
    slot_[i] = s;
    ms_[i] = navMs_[i] = 0.0f;
  }
  const float a = frameAirtimeMs(bytes, bw40);
  ms_[i] += a;
  if (nav) {
    navMs_[i] += a;
    navFrameMs_ = a;
  }
}

float AirtimeMeter::pct(uint32_t nowMs, bool withoutNav) const {
  const uint32_t s = nowMs / 250u;
  float sum = 0.0f;
  for (int i = 0; i < kSlots; ++i)
    if (slot_[i] != 0xFFFFFFFFu && s - slot_[i] < static_cast<uint32_t>(kSlots))
      sum += ms_[i] - (withoutNav ? navMs_[i] : 0.0f);
  return sum / 1000.0f * 100.0f;  // ms per second -> %
}

uint16_t navIntervalMs(Tier t, tlm::Profile p, float tlmPctNoNav, float ftmPct, float navFrameMs,
                       float budgetPct) {
  if (p == tlm::PROFILE_USB) return 100;
  if (p != tlm::PROFILE_RADIO) return 0;
  if (t != TIER_GOOD) return 500;
  const float spare = budgetPct - tlmPctNoNav - ftmPct;   // % of the channel
  if (spare <= 0.0f) return 500;
  const float ms = navFrameMs / (spare / 100.0f);        // NAV interval that fills the spare
  return static_cast<uint16_t>(ms < 100.0f ? 100.0f : ms > 500.0f ? 500.0f : ms);
}

// ---------------------------------------------------------------------------
const float FtmController::kExchangeMs = 0.3f;

FtmController::FtmController()
    : validFrac_(0.8f), scatter_(NAN), msPerBurst_(1.0f), fails_(0), backoffUntilMs_(0), candSet_(false) {
  validBw_[0] = validBw_[1] = 0.8f;
  scatBw_[0] = scatBw_[1] = NAN;
  nBw_[0] = nBw_[1] = 0;
  last_.run = false;
  last_.frames = 32;
  last_.period100ms = 2;
  last_.reason = FTM_R_OFF;
  last_.airtimePct = 0.0f;
  last_.framesPerS = 0.0f;
  cand_ = last_;
}

// ESP-IDF requests frames "in terms of 4 or 8 bursts"; until the bench says
// otherwise: 16 and 24 frames in 4 bursts, 32 and 64 in 8. msPerBurst_
// scales this by what the sessions really took.
uint32_t FtmController::sessionMs(uint8_t frames, uint8_t period100ms) const {
  const float bursts = frames <= 24 ? 4.0f : 8.0f;
  return static_cast<uint32_t>(bursts * period100ms * 100.0f * msPerBurst_);
}

uint32_t FtmController::timeoutMs() const {
  const uint32_t t = 2u * sessionMs(last_.frames, last_.period100ms);
  return t < 5000u ? 5000u : t;
}

void FtmController::report(uint32_t nowMs, bool ok, uint8_t requested, uint8_t valid, uint32_t durationMs,
                           float scatterM, uint8_t bw) {
  const int b = bw & 1;
  if (nBw_[b] < 65535) ++nBw_[b];
  if (!ok || valid == 0) {
    validBw_[b] += (0.0f - validBw_[b]) * 0.3f;
    ++fails_;
    // Step down at once (the next decision uses fewer frames), and after
    // three failures in a row wait 5 s before trying again.
    if (fails_ >= 3) {
      backoffUntilMs_ = nowMs + 5000;
      fails_ = 0;
    }
    validFrac_ += (0.0f - validFrac_) * 0.3f;
    candSet_ = false;
    return;
  }
  fails_ = 0;
  if (requested > 0) {
    validFrac_ += (static_cast<float>(valid) / requested - validFrac_) * 0.3f;
    validBw_[b] += (static_cast<float>(valid) / requested - validBw_[b]) * 0.3f;
  }
  if (scatterM == scatterM && scatterM >= 0.0f)
    scatBw_[b] = (scatBw_[b] == scatBw_[b]) ? scatBw_[b] + (scatterM - scatBw_[b]) * 0.3f : scatterM;
  if (scatterM == scatterM && scatterM >= 0.0f) scatter_ = (scatter_ == scatter_) ? scatter_ + (scatterM - scatter_) * 0.3f : scatterM;
  // Learn the real session length relative to the model.
  const uint32_t model = sessionMs(last_.frames, last_.period100ms);
  if (durationMs > 0 && model > 0) {
    const float ratio = static_cast<float>(durationMs) / static_cast<float>(model) * msPerBurst_;
    if (ratio > 0.2f && ratio < 5.0f) msPerBurst_ += (ratio - msPerBurst_) * 0.3f;
  }
}

FtmChoice FtmController::next(const FtmContext& c) {
  static const uint8_t kFrames[4] = {16, 24, 32, 64};
  FtmChoice ch;
  ch.run = false;
  ch.frames = last_.frames;
  ch.period100ms = last_.period100ms;
  ch.airtimePct = 0.0f;
  ch.framesPerS = 0.0f;
  ch.reason = FTM_R_OFF;
  if (c.mode == 0) { last_ = ch; return ch; }
  if (!c.connected || c.longRange || c.tier >= TIER_SLIM) { ch.reason = FTM_R_NOLINK; last_ = ch; return ch; }
  if (c.cmdPending) { ch.reason = FTM_R_COMMAND; last_ = ch; return ch; }
  if (c.bwPause) { ch.reason = FTM_R_BWSWITCH; last_ = ch; return ch; }
  if (static_cast<int32_t>(c.nowMs - backoffUntilMs_) < 0) { ch.reason = FTM_R_BACKOFF; last_ = ch; return ch; }

  uint8_t frames;
  uint8_t period;
  uint8_t reason;
  if (c.mode == 2) {
    frames = c.fixedFrames <= 16 ? 16 : c.fixedFrames <= 24 ? 24 : c.fixedFrames <= 32 ? 32 : 64;
    period = static_cast<uint8_t>(c.fixedPeriodMs / 100);
    if (period < 2) period = 2;
    if (period > 20) period = 20;
    reason = FTM_R_FIXED;
  } else {
    // Airtime budget and how much the navigation needs a range.
    float budget = c.airtimePct;
    reason = FTM_R_NEED_HIGH;
    uint8_t wantPeriod = 2;  // 200 ms between bursts: freshest data
    // On the ground: long sessions (64 frames, 4 s) for the ring to the
    // dongle. Finding the dongle's bearing: short sessions, back to back.
    if (!c.armed) { budget = 0.5f; wantPeriod = 5; reason = FTM_R_GROUND; }
    else if (c.acquire) { wantPeriod = c.acqPeriod100ms >= 2 ? c.acqPeriod100ms : 2; reason = FTM_R_ACQUIRE; }
    else if (c.vioOk && c.posSd < 5.0f) { wantPeriod = 5; reason = FTM_R_NEED_LOW; }
    if (c.armed && c.height > 3.0f && c.horiz >= 0.0f && c.horiz < 0.7f * c.height) {
      // Nearly overhead: a range says little about horizontal position.
      wantPeriod = 10;
      reason = FTM_R_OVERHEAD;
    }
    // A weak link cuts FTM to 1 % airtime - except while finding the dongle,
    // which keeps its short sessions within the usual budget: at 1 % the
    // search got one range every 3-4 s beyond ~100 m.
    if (c.tier == TIER_WEAK && !(c.acquire && reason == FTM_R_ACQUIRE)) {
      budget = budget < 1.0f ? budget : 1.0f;
      reason = FTM_R_WEAK;
    }
    // (Power saving does not slow the search either: it doubled the time to
    // find the dongle, and that costs far more motor energy than it saves.)
    if (c.powerSave && reason != FTM_R_ACQUIRE) { budget = budget < 1.0f ? budget : 1.0f; if (wantPeriod < 5) wantPeriod = 5; reason = FTM_R_SAVE; }
    period = wantPeriod;
    // Frames: the most that fit the budget at this period. Poor sessions
    // (many invalid frames or a wide spread) want more frames; good ones
    // are fine with fewer (less airtime, same information per second).
    int target = 2;  // 32
    if (validFrac_ < 0.6f || (scatter_ == scatter_ && scatter_ > 3.0f)) { target = 3; if (reason == FTM_R_NEED_HIGH) reason = FTM_R_QUALITY; }
    else if (reason == FTM_R_GROUND) target = 3;
    else if (reason == FTM_R_NEED_LOW || reason == FTM_R_OVERHEAD || reason == FTM_R_ACQUIRE) target = 0;
    int k = target;
    for (; k > 0; --k) {
      const float pct = kFrames[k] * kExchangeMs / static_cast<float>(sessionMs(kFrames[k], period)) * 100.0f;
      if (pct <= budget) break;
    }
    // Still over budget with 16 frames: stretch the period.
    frames = kFrames[k];
    while (period < 10 && frames * kExchangeMs / static_cast<float>(sessionMs(frames, period)) * 100.0f > budget) ++period;
    // A failure just happened: one step down straight away.
    if (validFrac_ < 0.3f && k > 0) frames = kFrames[k - 1];
  }
  ch.run = true;
  ch.frames = frames;
  ch.period100ms = period;
  ch.reason = reason;
  const float sMs = static_cast<float>(sessionMs(frames, period));
  ch.airtimePct = frames * kExchangeMs / sMs * 100.0f;
  ch.framesPerS = frames * validFrac_ / (sMs * 0.001f);
  // Hysteresis: a change of settings needs the same decision twice in a row
  // (about two sessions), except stepping down after a failure or into a
  // pause/weak link, which happens at once.
  const bool down = ch.frames < last_.frames || ch.period100ms > last_.period100ms;
  // Starting the search (take-off) switches at once: the first seconds,
  // close to the ground station, are the best for ranges.
  const bool urgent = ((reason == FTM_R_WEAK || reason == FTM_R_SAVE) && down) ||
                      (reason == FTM_R_ACQUIRE && last_.reason != FTM_R_ACQUIRE);
  if (last_.run && (ch.frames != last_.frames || ch.period100ms != last_.period100ms) && !urgent &&
      !(validFrac_ < 0.3f && down)) {
    if (!candSet_ || cand_.frames != ch.frames || cand_.period100ms != ch.period100ms) {
      cand_ = ch;
      candSet_ = true;
      FtmChoice keep = last_;
      keep.run = true;
      keep.reason = reason;
      last_ = keep;
      return keep;
    }
  }
  candSet_ = false;
  last_ = ch;
  return ch;
}

// ---------------------------------------------------------------------------
BandwidthController::BandwidthController()
    : cur_(BW_20), target_(BW_20), state_(0), reqMs_(0), settleUntilMs_(0), lastChangeStartMs_(0),
      lastChangeEndMs_(0), goodSinceMs_(0), upMs_(0), blockUntilMs_(0), backoffMs_(0), goodTiming_(false),
      reason_(BW_R_WAIT), seq_(0), switches_(0), fallbacks_(0) {}

int BandwidthController::request(uint32_t nowMs, Bw to) {
  target_ = to;
  state_ = 1;
  reqMs_ = nowMs;
  lastChangeStartMs_ = nowMs;
  lastChangeEndMs_ = nowMs + th.ackTimeoutMs + th.settleMs;
  ++seq_;
  return to;
}

void BandwidthController::onAck(uint32_t nowMs, uint8_t bw) {
  if (state_ != 1 || (bw & 1) != target_) return;
  if (cur_ != target_) ++switches_;
  cur_ = target_;
  state_ = 2;
  settleUntilMs_ = nowMs + th.settleMs;
  lastChangeEndMs_ = settleUntilMs_;
  if (cur_ == BW_40) upMs_ = nowMs;
}

bool BandwidthController::pauseFtm(uint32_t nowMs) const {
  if (state_ == 1) return true;
  return state_ == 2 && static_cast<int32_t>(nowMs - settleUntilMs_) < 0;
}

bool BandwidthController::tainted(uint32_t startMs, uint32_t endMs) const {
  if (lastChangeStartMs_ == 0) return false;
  return static_cast<int32_t>(endMs - lastChangeStartMs_) >= 0 &&
         static_cast<int32_t>(startMs - lastChangeEndMs_) <= 0;
}

int BandwidthController::update(const BwContext& c, const FtmController& ftm) {
  const uint32_t now = c.nowMs;
  if (state_ == 2 && static_cast<int32_t>(now - settleUntilMs_) >= 0) state_ = 0;
  if (state_ == 1) {
    if (now - reqMs_ < th.ackTimeoutMs) return -1;
    // No answer. Going up: give up and go back to 20 MHz (the dongle falls
    // back by itself when it stops hearing us). Going down: assume done.
    state_ = 2;
    settleUntilMs_ = now + th.settleMs;
    lastChangeEndMs_ = settleUntilMs_;
    if (target_ == BW_40 || cur_ == BW_40) {
      reason_ = BW_R_NOACK;
      ++fallbacks_;
      backoffMs_ = backoffMs_ ? (backoffMs_ * 2 > th.backoffMaxMs ? th.backoffMaxMs : backoffMs_ * 2) : th.backoffMs;
      blockUntilMs_ = now + backoffMs_;
      cur_ = BW_20;
      target_ = BW_20;
      return BW_20;  // say it once more; harmless if already there
    }
    cur_ = BW_20;
    return -1;
  }
  const bool linkOk = c.connected && !c.longRange && c.tier == TIER_GOOD;
  // FTM at 40 MHz no better than at 20 (mode 1 only): enough sessions at
  // both widths, and more spread or many invalid frames at 40.
  bool ftm40Poor = false;
  if (c.mode == 1 && ftm.sessionsBw(1) >= 3) {
    if (ftm.validFracBw(1) < 0.5f) ftm40Poor = true;
    const float s20 = ftm.scatterBw(0), s40 = ftm.scatterBw(1);
    if (ftm.sessionsBw(0) >= 3 && s20 == s20 && s40 == s40 && s40 > th.ftmWorse * s20) ftm40Poor = true;
  }
  if (cur_ == BW_40) {
    if (state_ != 0) return -1;
    const bool grace = static_cast<int32_t>(now - lastChangeEndMs_) < static_cast<int32_t>(th.graceMs);
    const bool linkHeld = c.connected && !c.longRange && c.tier != TIER_LOST;
    uint8_t why = 0;
    if (c.mode == 0) why = BW_R_OFF;
    else if (grace ? !linkHeld : !linkOk) why = BW_R_LINK;
    else if (c.rssi != 127 && c.rssi < th.downDbm) why = BW_R_WEAK;
    else if (!grace && c.loss > th.downLoss) why = BW_R_LOSS;
    else if (ftm40Poor) why = BW_R_FTM;
    if (!why) { reason_ = BW_R_UP; return -1; }
    reason_ = why;
    if (why != BW_R_OFF) {
      ++fallbacks_;
      // Fell back soon after going up: wait longer next time.
      const bool soon = now - upMs_ < 60000u;
      backoffMs_ = (soon && backoffMs_) ? (backoffMs_ * 2 > th.backoffMaxMs ? th.backoffMaxMs : backoffMs_ * 2)
                                        : th.backoffMs;
      blockUntilMs_ = now + (why == BW_R_FTM ? th.backoffMaxMs : backoffMs_);
    }
    goodTiming_ = false;
    return request(now, BW_20);
  }
  // At 20 MHz: go up only on a strong, clean link held for upHoldMs.
  if (state_ != 0) return -1;
  if (c.mode == 0) { reason_ = BW_R_OFF; goodTiming_ = false; return -1; }
  if (c.handFlown) { reason_ = BW_R_MANUAL; goodTiming_ = false; return -1; }
  // (In mode 1 not before three FTM sessions at 20 MHz: without them the
  // 40 MHz trial has nothing to compare with, and FTM worse at 40 MHz was
  // never noticed.)
  const bool base20 = c.mode != 1 || ftm.sessionsBw(0) >= 3;
  const bool strong = linkOk && c.rssi != 127 && c.rssi >= th.upDbm && c.loss <= th.upLoss && !ftm40Poor && base20;
  if (!strong) {
    goodTiming_ = false;
    if (reason_ == BW_R_UP || reason_ == BW_R_OFF || reason_ == BW_R_MANUAL) reason_ = BW_R_WAIT;
    return -1;
  }
  if (static_cast<int32_t>(now - blockUntilMs_) < 0 && blockUntilMs_ != 0) { reason_ = BW_R_BACKOFF; return -1; }
  if (!goodTiming_) { goodTiming_ = true; goodSinceMs_ = now; }
  if (now - goodSinceMs_ < th.upHoldMs) { reason_ = BW_R_WAIT; return -1; }
  goodTiming_ = false;
  reason_ = BW_R_UP;
  // A long, quiet stretch at 40 MHz earlier resets the back-off.
  if (upMs_ && now - upMs_ > 300000u) backoffMs_ = 0;
  return request(now, BW_40);
}

float lostLinkMinRange(float p0Dbm, float n, bool longRange) {
  const float sens = longRange ? kSensLongRangeDbm : kSensNormalDbm;
  if (n < 0.5f) n = 2.2f;
  // 0.7: the path-loss exponent and P0 are rough; stay on the safe side.
  return 0.7f * powf(10.0f, (p0Dbm - sens) / (10.0f * n));
}

static float medianOf(float* v, int n) {
  for (int i = 1; i < n; ++i) {  // insertion sort: n <= 64
    const float x = v[i];
    int j = i - 1;
    for (; j >= 0 && v[j] > x; --j) v[j + 1] = v[j];
    v[j + 1] = x;
  }
  return n & 1 ? v[n / 2] : 0.5f * (v[n / 2 - 1] + v[n / 2]);
}

float ftmFrameSpread(const float* tS, const float* dM, int n) {
  if (n < 6) return NAN;
  if (n > 64) n = 64;
  float r[64];
  float spread = NAN, a = 0.0f, b = 0.0f;
  // Fit a line, leave out what is far from it, fit again.
  for (int pass = 0; pass < 3; ++pass) {
    float sw = 0.0f, st = 0.0f, sd = 0.0f;
    const float lim = pass == 0 ? 1e9f : 3.0f * (spread > 0.05f ? spread : 0.05f);
    for (int i = 0; i < n; ++i) {
      if (pass > 0 && fabsf(dM[i] - a - b * tS[i]) > lim) continue;
      sw += 1.0f; st += tS[i]; sd += dM[i];
    }
    if (sw < 3.0f) break;
    const float mt = st / sw, md = sd / sw;
    float stt = 0.0f, std = 0.0f;
    for (int i = 0; i < n; ++i) {
      if (pass > 0 && fabsf(dM[i] - a - b * tS[i]) > lim) continue;
      stt += (tS[i] - mt) * (tS[i] - mt);
      std += (tS[i] - mt) * (dM[i] - md);
    }
    b = stt > 1e-6f ? std / stt : 0.0f;
    a = md - b * mt;
    for (int i = 0; i < n; ++i) r[i] = fabsf(dM[i] - a - b * tS[i]);
    spread = 1.4826f * medianOf(r, n);
  }
  return spread;
}

FtmRange ftmToRange(uint32_t startMs, uint32_t endMs, float distCm, uint8_t valid, float scatterM) {
  FtmRange r;
  r.tMidMs = startMs + (endMs - startMs) / 2;
  r.range = distCm * 0.01f;
  float sd = 1.0f;
  if (scatterM == scatterM && valid > 0) sd = scatterM / sqrtf(static_cast<float>(valid));
  r.sd = sd < 0.3f ? 0.3f : sd;
  return r;
}

}  // namespace radio
