// dongle_glue.h - The parts of the plane's dongle link that are the same on
// the plane (dongle_link.cpp) and in the simulators (sim/common/radio_sim.h):
// what the FTM and channel-width decisions are told, and how a finished FTM
// session becomes a navigation range. Header-only, no Arduino dependency.
#ifndef DONGLE_GLUE_H
#define DONGLE_GLUE_H

#include <math.h>
#include <string.h>

#include "../core/flight_controller.h"
#include "radio_link.h"

namespace radio {

// "Acquire" lasts at most ftm_acquire_s from the moment the dongle's
// bearing became unresolved in the air (take-off, or a re-check).
struct AcquireTimer {
  bool active = false;
  uint32_t sinceMs = 0;
  bool on(uint32_t nowMs, bool unresolvedInAir, float limitS) {
    if (!unresolvedInAir) { active = false; return false; }
    if (!active) { active = true; sinceMs = nowMs; }
    return limitS > 0.0f && static_cast<float>(nowMs - sinceMs) < limitS * 1000.0f;
  }
};

inline bool handFlown(const FcStatus& st) {
  return st.phase == FC_PHASE_MANUAL || st.phase == FC_PHASE_LINK_RECOVER;
}

inline void fillFtmContext(FtmContext& c, fc::FlightController& fc, uint32_t nowMs, Tier tier, bool longRange,
                           bool connected, bool cmdPending, bool powerSave, AcquireTimer& acq, bool bwPause) {
  const fc::Params& p = fc.params();
  const fc::NavOutput& n = fc.nav();
  const FcStatus& st = fc.status();
  memset(&c, 0, sizeof(c));
  c.nowMs = nowMs;
  c.mode = static_cast<uint8_t>(p.ftm_mode + 0.5f);
  c.fixedFrames = static_cast<uint8_t>(p.ftm_frames);
  c.fixedPeriodMs = static_cast<uint16_t>(p.ftm_period_ms);
  c.airtimePct = p.ftm_airtime_pct;
  c.tier = tier;
  c.longRange = longRange;
  c.connected = connected;
  c.cmdPending = cmdPending;
  c.powerSave = powerSave;
  c.armed = st.phase >= FC_PHASE_ARMING && st.phase != FC_PHASE_LANDED &&
            st.phase != FC_PHASE_WAIT_READY;
  c.vioOk = n.mode == fc::NAV_VIO;
  c.posSd = n.posSd;
  c.horiz = n.dlHoriz;  // -1 while unknown
  c.height = st.altitude_m - p.anchor_up_m;
  // From the take-off roll on (not only once airborne): the first seconds,
  // close to the ground station, are the best for ranges.
  c.acquire = acq.on(nowMs, (st.airborne || st.phase == FC_PHASE_TAKEOFF_ROLL) && (n.dlState == fc::DL_ACQUIRE || n.dlCheck),
                     p.ftm_acquire_s);
  c.acqPeriod100ms = static_cast<uint8_t>(p.ftm_acq_period_ms / 100.0f + 0.5f);
  c.bwPause = bwPause;
}

inline void fillBwContext(BwContext& b, fc::FlightController& fc, uint32_t nowMs, const LinkQuality& lq,
                          bool connected) {
  memset(&b, 0, sizeof(b));
  b.nowMs = nowMs;
  b.mode = static_cast<uint8_t>(fc.params().radio_bw + 0.5f);
  b.tier = lq.tier();
  b.rssi = lq.rssi(nowMs);
  b.loss = lq.loss();
  b.longRange = lq.longRange();
  b.connected = connected;
  b.handFlown = handFlown(fc.status());
}

// A finished session as a navigation range: the bench offset for the
// channel width subtracted, and its error floor attached.
inline fc::RangeMeas ftmMeas(const fc::Params& p, const FtmRange& fr, uint8_t bw) {
  fc::RangeMeas m;
  memset(&m, 0, sizeof(m));
  m.kind = 1;
  m.t_us = fr.tMidMs * 1000u;
  m.range = fr.range - (bw ? p.ftm_off40_m : p.ftm_off20_m);
  m.sd = fr.sd;
  m.sdFloor = bw ? p.ftm_sd40_m : p.ftm_sd20_m;
  return m;
}

// Candidate dongle positions for the DLC message (strongest first; none
// once located or before any candidate exists).
inline void fillDlc(tlm::DlcInfo& d, const fc::FlightController& fc) {
  memset(&d, 0, sizeof(d));
#if FC_NAV
  const fc::NavOutput& n = fc.nav();
  if (n.dlState != fc::DL_ACQUIRE) return;
  const fc::DongleLocator& loc = fc.navFilter().locator();
  const int cnt = loc.count();
  bool used[fc::DongleLocator::kMax];
  memset(used, 0, sizeof(used));
  for (int k = 0; k < cnt && d.n < tlm::kDlcMax; ++k) {
    int b = -1;
    for (int i = 0; i < cnt; ++i)
      if (!used[i] && (b < 0 || loc.cand(i).logw > loc.cand(b).logw)) b = i;
    used[b] = true;
    const float w = loc.weight(b) * 100.0f;
    d.cN[d.n] = loc.cand(b).aN;
    d.cE[d.n] = loc.cand(b).aE;
    d.wPct[d.n] = static_cast<uint8_t>(w > 100.0f ? 100.0f : w + 0.5f);
    ++d.n;
  }
#else
  (void)fc;
#endif
}

// The FTM ring fit for the DFT message: while the dongle is being found,
// and after the lock while the re-check has a verdict.
inline void fillDft(tlm::DftInfo& d, const fc::FlightController& fc) {
  memset(&d, 0, sizeof(d));
#if FC_NAV
  const fc::NavOutput& n = fc.nav();
  d.locked = n.fitLocked;
  const bool locked = n.dlState == fc::DL_LOCKED;
  if (!n.fitOk || !(n.dlState == fc::DL_ACQUIRE || (locked && n.fitCheck))) return;
  d.check = locked ? n.fitCheck : 0;
  d.ok = 1;
  d.n = n.fitN;
  d.e = n.fitE;
  // Ellipse from the covariance: eigenvalues and the major axis' direction.
  const float a = n.fitCNN, b = n.fitCNE, c = n.fitCEE;
  const float tr = 0.5f * (a + c), dd = sqrtf(fmaxf(0.25f * (a - c) * (a - c) + b * b, 0.0f));
  d.major = sqrtf(fmaxf(tr + dd, 0.0f));
  d.minor = sqrtf(fmaxf(tr - dd, 0.0f));
  d.angDeg = 0.5f * atan2f(2.0f * b, a - c) * 57.29578f;  // from north toward east
  d.mirror = n.fitMirror;
  d.bias = n.fitBias;
  d.used = n.fitUsed;
#else
  (void)fc;
#endif
}

// The two newest ranges for the RNG message (newest first).
inline void fillRng(tlm::RngInfo& d, const fc::FlightController& fc) {
  memset(&d, 0, sizeof(d));
#if FC_NAV
  fc::RangeRec rec[tlm::kRngMax];
  const int n = fc.navFilter().rangeLog(rec, tlm::kRngMax);
  for (int i = 0; i < n; ++i) {
    d.seq[i] = rec[i].seq;
    d.code[i] = static_cast<uint8_t>(rec[i].kind * 10 + rec[i].status);
    d.cN[i] = rec[i].cN;
    d.cE[i] = rec[i].cE;
    d.r[i] = rec[i].r;
    d.lo[i] = rec[i].lo;
    d.hi[i] = rec[i].hi;
  }
  d.n = static_cast<uint8_t>(n);
#else
  (void)fc;
#endif
}

}  // namespace radio

#endif  // DONGLE_GLUE_H
