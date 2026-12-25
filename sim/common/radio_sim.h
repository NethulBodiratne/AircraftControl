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
#include "link/dongle_glue.h"
#include "link/radio_link.h"
#include "link/telemetry.h"

namespace radiosim {

struct RadioSim {
  bool on = false;
  radio::LinkQuality lq;
  radio::FtmController ftm;
  // FTM session in progress
  bool sess = false;
  uint32_t sessStart = 0, sessEnd = 0;
  // Its frames, measured one by one as on the plane: 4 or 8 bursts spread
  // evenly over the session, the true range at each burst.
  float frT[64], frD[64];
  int frN = 0, burst = 0;   // valid frames so far, bursts done
  float trueSum = 0.0f;     // of the true range at each burst
  float sessValid = 0.84f;  // chance of a frame coming back valid
  float sessNoise = 2.0f;   // per-frame spread, m
  radio::FtmChoice ch;
  // error model
  uint32_t seed = 4242;
  float bias = 0.0f;        // slowly wandering offset (reflections, calibration)
  uint32_t nextHbMs = 0, nextRssiMs = 0, hbSeq = 0, lastHeardMs = 0;
  bool heardEver = false;
  float ftmMaxRange = 150.0f;
  float lastValidPct = 0.0f, lastScatter = NAN;
  uint32_t sessions = 0, sessionsOk = 0, sessionsTainted = 0;
  // Channel width: the plane's controller and the dongle (access point).
  radio::BandwidthController bwc;
  radio::AcquireTimer acq;
  uint8_t apBw = 0;            // the dongle's width
  bool apPending = false;      // a change is being applied on the dongle
  uint8_t apReq = 0;
  bool apAck = false;          // answer the plane once applied
  uint32_t apApplyMs = 0, outageUntilMs = 0, keepMs = 0;
  uint8_t sessBw = 0;
  radio::AirtimeMeter air;     // telemetry airtime (adaptive NAV rate)
  uint32_t lastMs = 0;         // time of the last step
  // Error model options (radio_config)
  float mpAmp = 0.0f;          // ground reflections: extra range at low elevation, m
  float outlierPct = 0.0f;     // sessions far too long (a reflection taken for the direct path), %
  float ftm40Gain = 0.6f;      // FTM noise at 40 MHz relative to 20 MHz
  float bias40 = 0.5f;         // offset at 40 MHz (uncalibrated)
  uint32_t swMinMs = 150, swMaxMs = 900;  // dongle's width change: link blip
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
  r.lastMs = now_ms;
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
    // 40 MHz spreads the power: ~3 dB less margin.
    const bool wide = r.apBw && r.bwc.bw() == radio::BW_40;
    const float margin = rssi + (lrOn ? 6.0f : 0.0f) - (wide ? 3.0f : 0.0f);
    // Half the packets arrive at the sensitivity, none 5 dB below it.
    const float p = fminf(fmaxf((margin - radio::kSensNormalDbm + 5.0f) / 10.0f, 0.0f), 1.0f);
    if (now_ms >= r.outageUntilMs && r.uni() < p) {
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
  // Channel width. The plane decides; a request reaches the dongle only
  // while the link holds; the dongle applies it after a short blip and
  // answers. The dongle drops back to 20 MHz on its own when it stops
  // hearing the plane; the plane repeats its width every 3 s.
  const bool linkUp = r.heardEver && (now_ms - r.lastHeardMs) < 500;
  {
    radio::BwContext bc;
    radio::fillBwContext(bc, fc, now_ms, r.lq, r.heardEver && (now_ms - r.lastHeardMs) < 1000);
    int req = r.bwc.update(bc, r.ftm);
    if (req < 0 && !r.bwc.switching() && now_ms >= r.keepMs) {
      r.keepMs = now_ms + 3000;
      if (r.apBw != r.bwc.bw()) req = r.bwc.bw();
    }
    if (req >= 0 && linkUp && !r.apPending) {
      r.apPending = true;
      r.apReq = static_cast<uint8_t>(req);
      r.apAck = r.bwc.switching();
      const uint32_t d = r.swMinMs + static_cast<uint32_t>(r.uni() * (r.swMaxMs - r.swMinMs));
      r.apApplyMs = now_ms + d;
      if (r.apReq != r.apBw) r.outageUntilMs = now_ms + d;  // renegotiation
    }
    if (r.apPending && now_ms >= r.apApplyMs) {
      r.apPending = false;
      r.apBw = r.apReq;
      if (r.apAck && now_ms >= r.outageUntilMs) r.bwc.onAck(now_ms, r.apBw);
    }
    if (r.apBw && r.heardEver && now_ms - r.lastHeardMs > 1500) r.apBw = 0;  // dongle's own fall-back
  }
  // FTM sessions.
  r.bias += (0.0f - r.bias) * 0.002f + 0.03f * r.gauss();  // ~1 m, wandering over tens of seconds
  if (r.sess) {
    const int bursts = r.ch.frames <= 24 ? 4 : 8;
    const uint32_t periodMs = r.ch.period100ms * 100u;
    while (r.burst < bursts && now_ms >= r.sessStart + r.burst * periodMs + periodMs / 2) {
      for (int k = 0; k < r.ch.frames / bursts; ++k)
        if (r.uni() < r.sessValid && r.frN < 64) {
          r.frT[r.frN] = (now_ms - r.sessStart) * 0.001f;
          r.frD[r.frN++] = slant_m + r.sessNoise * r.gauss();
        }
      r.trueSum += slant_m;
      ++r.burst;
    }
    if (now_ms >= r.sessEnd) {
      r.sess = false;
      ++r.sessions;
      // A session that overlapped a change of width is thrown away.
      if (r.bwc.tainted(r.sessStart, now_ms)) {
        ++r.sessionsTainted;
      } else {
        const float truth = r.burst ? r.trueSum / r.burst : slant_m;  // within reach or not: the real range
        float mean = 0.0f;
        for (int k = 0; k < r.frN; ++k) mean += r.frD[k] / r.frN;
        const bool ok = r.heardEver && (now_ms - r.lastHeardMs) < 500 && r.frN > 0 && truth < r.ftmMaxRange &&
                        !r.lq.longRange() && r.apBw == r.sessBw;
        uint8_t valid = 0;
        float scatter = NAN;
        if (ok) {
          const bool w = r.sessBw != 0;
          valid = static_cast<uint8_t>(r.frN);
          scatter = radio::ftmFrameSpread(r.frT, r.frD, r.frN);  // as on the plane
          // Ground reflections lengthen the measured path most at low
          // elevation, varying with range (the bounce goes in and out of
          // phase); 40 MHz separates them a little better.
          const fc::Params& pp = fc.params();
          const float dz = fc.status().altitude_m - pp.anchor_up_m;
          const float el = asinf(fminf(fmaxf(dz / fmaxf(truth, 1.0f), -1.0f), 1.0f)) * 57.29578f;
          const float mp = r.mpAmp * expf(-fabsf(el) / 8.0f) * (0.6f + 0.4f * sinf(truth / 7.0f)) * (w ? 0.7f : 1.0f);
          float meas = mean + r.bias + (w ? r.bias40 : 0.0f) + mp;
          if (r.outlierPct > 0.0f && r.uni() * 100.0f < r.outlierPct) meas += 5.0f + 10.0f * r.uni();
          const radio::FtmRange fr = radio::ftmToRange(r.sessStart, now_ms, meas * 100.0f, valid, scatter);
          const fc::RangeMeas fm = radio::ftmMeas(pp, fr, r.sessBw);
          fc.pushRange(fm);
          fc.ftmSession(true, fm.range, true);
          ++r.sessionsOk;
          r.lastValidPct = 100.0f * valid / r.ch.frames;
          r.lastScatter = scatter;
        }
        // A failure says the plane may be out of FTM's reach only if the
        // link itself is fine (heard, not long range, same width).
        if (!ok)
          fc.ftmSession(false, 0.0f, r.heardEver && (now_ms - r.lastHeardMs) < 500 && !r.lq.longRange() &&
                                         r.apBw == r.sessBw);
        r.ftm.report(now_ms, ok, r.ch.frames, valid, now_ms - r.sessStart, scatter, r.sessBw);
      }
    }
  }
  if (!r.sess) {
    radio::FtmContext c;
    radio::fillFtmContext(c, fc, now_ms, r.lq.tier(), r.lq.longRange(),
                          r.heardEver && (now_ms - r.lastHeardMs) < 1000, cmd_pending,
                          fc.params().power_save > 0.5f, r.acq, r.bwc.pauseFtm(now_ms));
    r.ch = r.ftm.next(c);
    if (r.ch.run) {
      r.sess = true;
      r.sessBw = r.bwc.bw();
      r.frN = r.burst = 0;
      r.trueSum = 0.0f;
      r.sessValid = fminf(fmaxf(0.84f + 0.08f * r.gauss(), 0.3f), 1.0f);
      r.sessNoise = 2.0f * (0.8f + 0.2f * r.uni()) * (r.sessBw ? r.ftm40Gain : 1.0f);
      r.sessStart = now_ms;
      const uint32_t dur = (r.ch.frames <= 24 ? 4u : 8u) * r.ch.period100ms * 100u;
      r.sessEnd = now_ms + dur;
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
  // The latest measured range (used by the navigation or not).
  li.range = n.measRange;
  li.rangeSrc = n.measSrc;
  li.rangeAgeMs = n.measAgeMs;
  li.bw = r.bwc.bw() ? 40 : 20;
  li.bwReason = r.bwc.reason();
  li.bwSwitching = r.bwc.switching() ? 1 : 0;
  tlm::fillDongle(li, n);
  tlm::fillReach(li, fc);
}

}  // namespace radiosim
