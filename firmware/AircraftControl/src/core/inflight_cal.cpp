// inflight_cal.cpp - see inflight_cal.h
#include "inflight_cal.h"

#include <string.h>

#include "fc_math.h"

namespace fc {

namespace {
const float kSteadyBeforeLearnS = 0.7f;   // ignore the first moments after a gust
const float kTrimLearnS = 8.0f;           // steady time needed for the trims
const float kTrimMax = 0.3f;              // trims never exceed 30 % effort
const float kThrWindowS = 4.0f;           // one throttle adjustment per window
const uint8_t kThrMaxIter = 7;
const float kThrPitchTolDeg = 1.0f;
const float kTestMinAglM = 5.0f;          // no doublets close to the ground
const float kTestGapS = 1.5f;             // time between doublets
const uint8_t kTestsPerAxis = 3;
const float kRollAmp = 0.25f, kRollPulseS = 0.30f;
const float kPitchAmp = 0.15f, kPitchPulseS = 0.25f;
const float kSettleS = 1.0f;
const float kAbortRollDeg = 25.0f, kAbortPitchDeg = 20.0f;
const float kRatioMin = 0.4f, kRatioMax = 2.5f;

uint8_t pct(float a, float b) {
  const float v = b > 0.0f ? 100.0f * a / b : 0.0f;
  return static_cast<uint8_t>(clampf(v, 0.0f, 100.0f));
}
}  // namespace

InflightCal::InflightCal() {
  Params p;
  loadDefaultParams(p);
  reset(0, p);
}

void InflightCal::reset(uint8_t mask, const Params& p) {
  memset(&st_, 0, sizeof(st_));
  st_.mask = mask & CAL_ALL;
  st_.trim_roll = p.trim_roll;
  st_.trim_pitch = p.trim_pitch;
  st_.thr_cruise = p.thr_cruise;
  thrStart_ = p.thr_cruise;
  st_.roll_ratio = st_.pitch_ratio = 1.0f;
  steadyS_ = 0.0f;
  trimT_ = trimSumR_ = trimSumP_ = 0.0f;
  thrT_ = thrSumPitch_ = 0.0f;
  thrIter_ = thrStable_ = 0;
  test_ = TEST_NONE;
  stage_ = ST_PULSE1;
  stageT_ = 0.0f;
  hold_ = rate0_ = rate1_ = 0.0f;
  sumK_[0] = sumK_[1] = 0.0f;
  nK_[0] = nK_[1] = 0;
  effLp_[0] = effLp_[1] = 0.0f;
  sinceTestS_ = 0.0f;
}

void InflightCal::finishGain(bool roll, Params& p) {
  const int i = roll ? 0 : 1;
  const float k = nK_[i] ? sumK_[i] / nK_[i] : 0.0f;
  const float ref = roll ? p.ref_roll_eff : p.ref_pitch_eff;
  float ratio = 1.0f;
  if (k > 1e-3f) ratio = clampf(ref / k, kRatioMin, kRatioMax);
  if (roll) {
    st_.roll_eff = k;
    st_.roll_ratio = ratio;
    p.roll_kp = clampf(p.roll_kp * ratio, 0.0f, 10.0f);
    p.roll_ki = clampf(p.roll_ki * ratio, 0.0f, 5.0f);
    p.roll_kd = clampf(p.roll_kd * ratio, 0.0f, 2.0f);
    st_.done |= CAL_ROLL_GAIN;
  } else {
    st_.pitch_eff = k;
    st_.pitch_ratio = ratio;
    p.pitch_kp = clampf(p.pitch_kp * ratio, 0.0f, 10.0f);
    p.pitch_ki = clampf(p.pitch_ki * ratio, 0.0f, 5.0f);
    p.pitch_kd = clampf(p.pitch_kd * ratio, 0.0f, 2.0f);
    st_.done |= CAL_PITCH_GAIN;
  }
}

uint8_t InflightCal::update(const CalInput& in, Params& p, Efforts& e,
                            Pid& rollPid, Pid& pitchPid) {
  if (!st_.mask) return 0;
  const uint8_t doneBefore = st_.done;
  const float dt = in.dt;

  // ---- a doublet in progress overrides the controller output ----
  if (test_ != TEST_NONE) {
    const bool roll = test_ == TEST_ROLL;
    const float amp = roll ? kRollAmp : kPitchAmp;
    const float pulse = roll ? kRollPulseS : kPitchPulseS;
    const float rate = roll ? in.p : in.q;
    const bool tooFar = roll ? absf(in.roll) * kRadToDeg > kAbortRollDeg
                             : absf(in.pitch) * kRadToDeg > kAbortPitchDeg;
    stageT_ += dt;
    if (tooFar || in.agl < kTestMinAglM - 1.0f) {
      test_ = TEST_NONE;  // abort, the controllers take over at once
      sinceTestS_ = 0.0f;
      st_.test = 0;
      return 0;
    }
    if (stage_ == ST_PULSE1) {
      if (roll) e.roll = hold_ + amp; else e.pitch = hold_ + amp;
      if (stageT_ >= pulse) {
        rate1_ = rate;
        stage_ = ST_PULSE2;
        stageT_ = 0.0f;
      }
    } else if (stage_ == ST_PULSE2) {
      if (roll) e.roll = hold_ - amp; else e.pitch = hold_ - amp;
      if (stageT_ >= pulse) {
        const float rate2 = rate;
        // Effectiveness from both edges of the doublet (+A, then a 2A step).
        const float k1 = (rate1_ - rate0_) / amp;
        const float k2 = (rate1_ - rate2) / (2.0f * amp);
        const float k = 0.5f * (k1 + k2);
        const int i = roll ? 0 : 1;
        if (k > 0.0f) {
          sumK_[i] += k;
          ++nK_[i];
        }
        stage_ = ST_SETTLE;
        stageT_ = 0.0f;
      }
    } else {  // settle: controllers fly again
      if (stageT_ >= kSettleS) {
        const int i = roll ? 0 : 1;
        if (nK_[i] >= kTestsPerAxis) finishGain(roll, p);
        st_.progress[roll ? 2 : 3] = pct(nK_[i], kTestsPerAxis);
        test_ = TEST_NONE;
        st_.test = 0;
        sinceTestS_ = 0.0f;
        steadyS_ = 0.0f;
      }
    }
    return st_.done & ~doneBefore;
  }

  // ---- steady flight detection ----
  // (Loose enough for light turbulence; the averages take care of noise.)
  const bool steady = in.straight && absf(in.roll) < 8.0f * kDegToRad &&
                      absf(in.p) < 0.35f && absf(in.q) < 0.35f &&
                      absf(in.r) < 0.35f && absf(in.vz - in.vzSp) < 1.0f &&
                      absf(in.altErr) < 3.0f;
  steadyS_ = steady ? steadyS_ + dt : 0.0f;
  const float a = clampf(dt / 0.5f, 0.0f, 1.0f);
  effLp_[0] += (e.roll - effLp_[0]) * a;
  effLp_[1] += (e.pitch - effLp_[1]) * a;
  if (steadyS_ < kSteadyBeforeLearnS) return 0;
  sinceTestS_ += dt;

  // ---- trims ----
  if ((st_.mask & CAL_TRIM) && !(st_.done & CAL_TRIM)) {
    trimT_ += dt;
    trimSumR_ += e.roll * dt;
    trimSumP_ += e.pitch * dt;
    st_.progress[0] = pct(trimT_, kTrimLearnS);
    if (trimT_ >= kTrimLearnS) {
      const float newR = clampf(trimSumR_ / trimT_, -kTrimMax, kTrimMax);
      const float newP = clampf(trimSumP_ / trimT_, -kTrimMax, kTrimMax);
      // Bumpless: what the trim now provides, the integrators give back.
      rollPid.setIntegrator(rollPid.integrator() - (newR - p.trim_roll));
      pitchPid.setIntegrator(pitchPid.integrator() - (newP - p.trim_pitch));
      p.trim_roll = newR;
      p.trim_pitch = newP;
      st_.trim_roll = newR;
      st_.trim_pitch = newP;
      st_.done |= CAL_TRIM;
      st_.progress[0] = 100;
    }
  }

  // ---- cruise throttle (only when no airspeed loop) ----
  // Runs after the gain tests: with untuned gains the altitude hold is not
  // trustworthy enough to judge the attitude.
  const uint8_t gainsWanted = st_.mask & (CAL_ROLL_GAIN | CAL_PITCH_GAIN);
  const bool gainsPending = (st_.done & gainsWanted) != gainsWanted;
  if ((st_.mask & CAL_THROTTLE) && !(st_.done & CAL_THROTTLE) && !gainsPending) {
    if (in.speedLoop) {
      st_.done |= CAL_THROTTLE;  // the pitot loop already holds speed
      st_.progress[1] = 100;
    } else {
      thrT_ += dt;
      thrSumPitch_ += in.pitch * dt;
      if (thrT_ >= kThrWindowS) {
        const float errDeg = thrSumPitch_ / thrT_ * kRadToDeg - p.pitch_trim_deg;
        thrT_ = thrSumPitch_ = 0.0f;
        ++thrIter_;
        if (absf(errDeg) < kThrPitchTolDeg) {
          ++thrStable_;
        } else {
          thrStable_ = 0;
          // Never take away much power: a little too fast is harmless, too
          // slow is close to the stall.
          p.thr_cruise = clampf(p.thr_cruise + clampf(0.015f * errDeg, -0.03f, 0.06f),
                                maxf(0.15f, thrStart_ - 0.05f), p.thr_climb - 0.05f);
        }
        st_.thr_cruise = p.thr_cruise;
        st_.progress[1] = thrStable_ >= 2 ? 100 : pct(thrIter_, kThrMaxIter);
        if (thrStable_ >= 2 || thrIter_ >= kThrMaxIter) {
          st_.done |= CAL_THROTTLE;
          st_.progress[1] = 100;
        }
      }
    }
  }

  // ---- start a doublet? (after the trims, so the hold effort is clean) ----
  const bool trimPending = (st_.mask & CAL_TRIM) && !(st_.done & CAL_TRIM);
  if (!trimPending && in.agl >= kTestMinAglM && sinceTestS_ >= kTestGapS &&
      steadyS_ >= 1.2f) {
    Test next = TEST_NONE;
    if ((st_.mask & CAL_ROLL_GAIN) && !(st_.done & CAL_ROLL_GAIN))
      next = TEST_ROLL;
    else if ((st_.mask & CAL_PITCH_GAIN) && !(st_.done & CAL_PITCH_GAIN))
      next = TEST_PITCH;
    if (next != TEST_NONE) {
      test_ = next;
      st_.test = static_cast<uint8_t>(next);
      stage_ = ST_PULSE1;
      stageT_ = 0.0f;
      hold_ = next == TEST_ROLL ? effLp_[0] : effLp_[1];
      rate0_ = next == TEST_ROLL ? in.p : in.q;
    }
  }
  return st_.done & ~doneBefore;
}

}  // namespace fc
