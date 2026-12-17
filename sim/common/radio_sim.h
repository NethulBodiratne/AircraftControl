// radio_sim.h - simulated radio link to the ground dongle, shared by the PC
// simulator (sim/native/sil_api.cpp) and the browser simulator
// (sim/wasm/wasm_api.cpp). It runs the firmware's own LinkQuality and
// FtmController (link/radio_link.*) with a path-loss and FTM error model in
// place of the radio, and hands ranges to the flight core exactly as
// dongle_link.cpp does on the plane. See docs/radio-link.md.
#pragma once

#include <math.h>
#include <string.h>

#include "core/flight_controller.h"
#include "link/radio_link.h"
#include "link/telemetry.h"

namespace radiosim {

struct RadioSim {
  bool on = false;
  radio::LinkQuality lq;
  radio::FtmController ftm;
  // FTM session in progress
  bool sess = false;
  uint32_t sessStart = 0, sessEnd = 0, sessMid = 0;
  float sessTruth = 0.0f;   // slant range at the middle of the session
  bool midTaken = false;
  radio::FtmChoice ch;
  // error model
  uint32_t seed = 4242;
  float bias = 0.0f;        // slowly wandering offset (reflections, calibration)
  uint32_t nextHbMs = 0, nextRssiMs = 0, hbSeq = 0, lastHeardMs = 0;
  bool heardEver = false;
  float ftmMaxRange = 150.0f;
  float lastValidPct = 0.0f, lastScatter = NAN;
  uint32_t sessions = 0, sessionsOk = 0;
  float gauss() {
    float a = 0.0f;
    for (int i = 0; i < 6; ++i) {
      seed = seed * 1664525u + 1013904223u;
      a += static_cast<float>(seed >> 8) / 16777216.0f;
    }
    return (a - 3.0f) * 1.414f;
  }
  float uni() {
    seed = seed * 1664525u + 1013904223u;
    return static_cast<float>(seed >> 8) / 16777216.0f;
  }
};


// One control step with the truth: slant range to the dongle, the mean
// signal strength there, the bank angle (antennas turn away) and whether a
// command waits for its ACK. Heartbeats arrive at 10 Hz when the packet
// survives; FTM sessions run as the controller chooses, their ranges go to
// the navigation; RSSI medians every 0.5 s. Returns 1 while the ground
// station has been heard within 0.5 s; *lr = long-range mode.
inline int step(RadioSim& r, fc::FlightController& fc, uint32_t now_ms, float slant_m, float rssi_mean_dbm,
                float roll_rad, bool cmd_pending, int* lr) {
  if (!r.on) return 0;
  const bool lrOn = r.lq.longRange();
  // Signal of one packet: mean path loss, fading (+-4 dB), antennas turned
  // away in a bank (up to ~6 dB at 30 deg).
  const float bankLoss = 6.0f * fminf(fabsf(roll_rad) / 0.52f, 1.5f);
  if (now_ms >= r.nextHbMs) {
    r.nextHbMs = now_ms + 100;
    const float rssi = rssi_mean_dbm - bankLoss + 4.0f * r.gauss();
    // Packet survives: sure above -85 dBm, never below -95 (long-range mode
    // gains about 6 dB of sensitivity).
    const float margin = rssi + (lrOn ? 6.0f : 0.0f);
    // Half the packets arrive at the sensitivity, none 5 dB below it.
    const float p = fminf(fmaxf((margin - radio::kSensNormalDbm + 5.0f) / 10.0f, 0.0f), 1.0f);
    if (r.uni() < p) {
      r.lq.onRx(now_ms, static_cast<int8_t>(fmaxf(fminf(rssi, -1.0f), -127.0f)));
      r.lq.onHeartbeat(now_ms, r.hbSeq);
      r.lastHeardMs = now_ms;
      r.heardEver = true;
    }
    ++r.hbSeq;
  }
  r.lq.update(now_ms);
  if (lr) *lr = r.lq.longRange() ? 1 : 0;
  // RSSI medians to the navigation (it ignores them while FTM is fresh).
  if (now_ms >= r.nextRssiMs) {
    r.nextRssiMs = now_ms + 500;
    const int med = r.lq.rssi(now_ms);
    if (r.lq.tier() == radio::TIER_LOST && r.heardEver) {
      // Nothing heard: at least as far as the edge of the link.
      const fc::Params& pp = fc.params();
      fc::RangeMeas m;
      memset(&m, 0, sizeof(m));
      m.kind = 3;
      m.t_us = now_ms * 1000u;
      m.range = radio::lostLinkMinRange(pp.rssi_p0_dbm, pp.rssi_exp, r.lq.longRange());
      fc.pushRange(m);
    } else if (med != 127) {
      fc::RangeMeas m;
      memset(&m, 0, sizeof(m));
      m.kind = 2;
      m.t_us = (now_ms - radio::kRssiMedianLagMs) * 1000u;
      m.rssi = static_cast<float>(med) + bankLoss;
      m.edgeDbm = radio::rssiEdgeDbm(r.lq.longRange());  // the median includes the bank loss; nav adds its own sd
      fc.pushRange(m);
    }
  }
  // FTM sessions.
  r.bias += (0.0f - r.bias) * 0.002f + 0.03f * r.gauss();  // ~1 m, wandering over tens of seconds
  if (r.sess) {
    if (!r.midTaken && now_ms >= r.sessMid) {
      r.sessTruth = slant_m;
      r.midTaken = true;
    }
    if (now_ms >= r.sessEnd) {
      r.sess = false;
      ++r.sessions;
      const bool ok = r.heardEver && (now_ms - r.lastHeardMs) < 500 && r.sessTruth < r.ftmMaxRange && !r.lq.longRange();
      uint8_t valid = 0;
      float scatter = NAN;
      if (ok) {
        const float vf = fminf(fmaxf(0.84f + 0.08f * r.gauss(), 0.3f), 1.0f);
        valid = static_cast<uint8_t>(r.ch.frames * vf);
        scatter = 2.0f * (0.8f + 0.2f * r.uni());  // per-frame spread, m
        const radio::FtmRange fr = radio::ftmToRange(r.sessStart, now_ms,
                                                     (r.sessTruth + r.bias + scatter / sqrtf(fmaxf(valid, 1)) * r.gauss()) * 100.0f,
                                                     valid, scatter);
        fc::RangeMeas m;
        memset(&m, 0, sizeof(m));
        m.kind = 1;
        m.t_us = fr.tMidMs * 1000u;
        m.range = fr.range;
        m.sd = fr.sd;
        fc.pushRange(m);
        ++r.sessionsOk;
        r.lastValidPct = 100.0f * valid / r.ch.frames;
        r.lastScatter = scatter;
      }
      r.ftm.report(now_ms, ok, r.ch.frames, valid, now_ms - r.sessStart, scatter);
    }
  }
  if (!r.sess) {
    const fc::Params& p = fc.params();
    const fc::NavOutput& n = fc.nav();
    const FcStatus& st = fc.status();
    radio::FtmContext c;
    memset(&c, 0, sizeof(c));
    c.nowMs = now_ms;
    c.mode = static_cast<uint8_t>(p.ftm_mode + 0.5f);
    c.fixedFrames = static_cast<uint8_t>(p.ftm_frames);
    c.fixedPeriodMs = static_cast<uint16_t>(p.ftm_period_ms);
    c.airtimePct = p.ftm_airtime_pct;
    c.tier = r.lq.tier();
    c.longRange = r.lq.longRange();
    c.connected = r.heardEver && (now_ms - r.lastHeardMs) < 1000;
    c.cmdPending = cmd_pending;
    c.powerSave = p.power_save > 0.5f;
    c.armed = st.phase >= FC_PHASE_ARMING && st.phase != FC_PHASE_LANDED;
    c.vioOk = n.mode == fc::NAV_VIO;
    c.posSd = n.posSd;
    c.horiz = sqrtf((n.pN - p.anchor_n_m) * (n.pN - p.anchor_n_m) + (n.pE - p.anchor_e_m) * (n.pE - p.anchor_e_m));
    c.height = st.altitude_m - p.anchor_up_m;
    r.ch = r.ftm.next(c);
    if (r.ch.run) {
      r.sess = true;
      r.midTaken = false;
      r.sessStart = now_ms;
      const uint32_t dur = (r.ch.frames <= 24 ? 4u : 8u) * r.ch.period100ms * 100u;
      r.sessEnd = now_ms + dur;
      r.sessMid = now_ms + dur / 2;
    }
  }
  return (r.heardEver && (now_ms - r.lastHeardMs) < 500) ? 1 : 0;
}

// The plane's LNK telemetry for this link.
inline void lnkInfo(const RadioSim& r, fc::FlightController& fc, uint32_t now, tlm::LnkInfo& li) {
  li.tier = r.lq.tier();
  li.rssi = static_cast<int16_t>(r.lq.rssi(now));
  li.lossPct = r.lq.loss() * 100.0f;
  li.longRange = r.lq.longRange() ? 1 : 0;
  li.ftmRun = r.sess ? 1 : 0;
  li.ftmFrames = r.ch.frames;
  li.ftmPeriodMs = static_cast<uint16_t>(r.ch.period100ms * 100);
  li.ftmReason = r.ch.reason;
  li.ftmValidPct = r.lastValidPct;
  li.ftmScatter = r.lastScatter;
  const fc::NavOutput& n = fc.nav();
  li.range = n.range;
  li.rangeSrc = n.rangeSrc;
  li.rangeAgeMs = n.rangeAgeMs;
}

}  // namespace radiosim
