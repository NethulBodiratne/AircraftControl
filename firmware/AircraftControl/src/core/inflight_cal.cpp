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
const float kSpdSettleS = 3.0f;           // after a speed change, before averaging
const float kSpdAvgS = 5.0f;              // averaging time per sweep point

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
  spdIdx_ = 0;
  spdBase_ = p.cruise_speed_mps;
  spdLo_ = p.cruise_speed_mps * p.cal_spd_lo;
  spdHi_ = p.cruise_speed_mps * p.cal_spd_hi;
  // never sweep below 1.15 x the rotate speed (close to the stall)
  if (spdLo_ < p.rotate_speed_mps * 1.2f) spdLo_ = p.rotate_speed_mps * 1.2f;
  if (spdHi_ < spdLo_ + 1.0f) spdHi_ = spdLo_ + 1.0f;
  spdSettleS_ = spdT_ = spdSumV_ = spdSumP_ = 0.0f;
  speedTarget_ = 0.0f;
}

float InflightCal::bestSpeed(const float* v, const float* pw, int n, bool endurance) {
  // Least-squares parabola through the points.
  double s0 = 0, s1 = 0, s2 = 0, s3 = 0, s4 = 0, t0 = 0, t1 = 0, t2 = 0;
  float vmin = 1e9f, vmax = -1e9f;
  int best = 0;
  float bestObj = 1e30f;
  for (int i = 0; i < n; ++i) {
    const double x = v[i], y = pw[i];
    s0 += 1; s1 += x; s2 += x * x; s3 += x * x * x; s4 += x * x * x * x;
    t0 += y; t1 += x * y; t2 += x * x * y;
    vmin = minf(vmin, v[i]);
    vmax = maxf(vmax, v[i]);
    const float obj = endurance ? pw[i] : pw[i] / maxf(v[i], 0.1f);
    if (obj < bestObj) { bestObj = obj; best = i; }
  }
  if (n < 3) return n ? v[best] : 0.0f;
  // Solve [s0 s1 s2; s1 s2 s3; s2 s3 s4] [a b c] = [t0 t1 t2] (Cramer).
  const double d = s0 * (s2 * s4 - s3 * s3) - s1 * (s1 * s4 - s3 * s2) + s2 * (s1 * s3 - s2 * s2);
  if ((d < 0.0 ? -d : d) < 1e-9) return v[best];
  const double a = (t0 * (s2 * s4 - s3 * s3) - s1 * (t1 * s4 - s3 * t2) + s2 * (t1 * s3 - s2 * t2)) / d;
  const double b = (s0 * (t1 * s4 - t2 * s3) - t0 * (s1 * s4 - s3 * s2) + s2 * (s1 * t2 - t1 * s2)) / d;
  const double c = (s0 * (s2 * t2 - s3 * t1) - s1 * (s1 * t2 - s2 * t1) + t0 * (s1 * s3 - s2 * s2)) / d;
  double vs;
  if (c <= 0.0) return v[best];          // no minimum inside: take the best point
  if (endurance) vs = -b / (2.0 * c);      // d(P)/dv = 0
  else if (a > 0.0) vs = sqrtf(static_cast<float>(a / c));  // d(P/v)/dv = 0
  else return v[best];
  return clampf(static_cast<float>(vs), vmin, vmax);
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

  // ---- best cruise speed: level flight at five airspeeds ----
  // After the trims and gain tests (so the doublets do not disturb the
  // averages), on straight legs of the calibration racetrack only.
  const bool trimWaiting = (st_.mask & CAL_TRIM) && !(st_.done & CAL_TRIM);
  if ((st_.mask & CAL_SPEED) && !(st_.done & CAL_SPEED) && !gainsPending &&
      !trimWaiting) {
    const bool throttleWaiting = (st_.mask & CAL_THROTTLE) && !(st_.done & CAL_THROTTLE);
    if (!in.speedLoop && !in.speedEst) {
      // No airspeed: the sweep is impossible; cruise throttle (item 2) is
      // what can be learned instead.
      st_.done |= CAL_SPEED;
      st_.progress[4] = 100;
      speedTarget_ = 0.0f;
    } else if (!in.speedLoop && (throttleWaiting || !in.speedEstOk)) {
      speedTarget_ = 0.0f;   // fixed throttle until the airspeed is known
      spdT_ = spdSumV_ = spdSumP_ = spdSettleS_ = 0.0f;
    } else if (in.sweepOk) {
      if (!in.speedLoop && spdIdx_ == 0 && speedTarget_ <= 0.0f) {
        const float width = maxf(spdHi_ - spdLo_, 3.0f);
        spdLo_ = maxf(spdLo_, in.speedFloor + 0.2f);
        spdHi_ = spdLo_ + minf(width, 5.0f);
      }
      // Three speeds without a pitot: the tuner learns the curve from every
      // second of it, and finding the airspeed took the first minute.
      const int pts = in.speedLoop ? kSpdPts : 3;
      speedTarget_ = spdLo_ + (spdHi_ - spdLo_) * spdIdx_ / (pts - 1);
      spdSettleS_ += dt;
      if (spdSettleS_ >= kSpdSettleS && absf(in.airspeed - speedTarget_) < 1.5f) {
        spdT_ += dt;
        spdSumV_ += in.airspeed * dt;
        spdSumP_ += in.power * dt;
        if (spdT_ >= kSpdAvgS) {
          st_.spd_v[spdIdx_] = spdSumV_ / spdT_;
          st_.spd_p[spdIdx_] = spdSumP_ / spdT_;
          st_.power_measured = in.powerMeasured ? 1 : 0;
          ++spdIdx_;
          st_.speed_n = spdIdx_;
          spdT_ = spdSumV_ = spdSumP_ = spdSettleS_ = 0.0f;
          if (spdIdx_ >= pts) {
            const float vs = bestSpeed(st_.spd_v, st_.spd_p, pts, p.cruise_obj > 0.5f);
            // Never cruise closer to the stall than 1.2 x the rotate speed:
            // when the best point is the slowest one tested, the true
            // optimum may be slower still, but the margin matters more.
            if (in.speedLoop) {
              p.cruise_speed_mps = clampf(maxf(vs, p.rotate_speed_mps * 1.2f), 5.0f, 30.0f);
              st_.speed_best = p.cruise_speed_mps;
            } else {
              st_.speed_best = maxf(in.speedBest, in.speedFloor);
            }
            st_.done |= CAL_SPEED;
            speedTarget_ = 0.0f;
          }
        }
      }
      st_.progress[4] = static_cast<uint8_t>(clampf(
          100.0f * (spdIdx_ + spdT_ / kSpdAvgS) / pts, 0.0f, 100.0f));
      if (st_.done & CAL_SPEED) st_.progress[4] = 100;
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
