// eco_speed.cpp - see eco_speed.h
#include "eco_speed.h"

#include <math.h>
#include <string.h>

#include "fc_math.h"

namespace fc {

namespace {
const float kG = 9.80665f;
const float kDeg = 0.0174533f;
const float kOswald = 0.8f;          // as in nav_filter.cpp
const float kEff = 0.5f;             // battery to thrust, until learned
const float kAngleSd = 0.8f * kDeg;  // nose angle less climb angle, smoothed
const float kNavSd = 1.3f;           // m/s, navigation airspeed held by the camera
const float kLearnCorr = 8.0f;       // neighbouring seconds share their error
const float kSettleS = 8.0f;         // after lift-off
const float kLevelS = 12.0f;         // level before the nose angle is learned from: the attitude
                                     // estimate was 3 deg off for 10 s after a climb
const float kTrustSd = 1.0f, kDistrustSd = 1.4f;  // m/s
const float kBlindS = 5.0f;          // without camera and pitot
const float kWindowS = 4.0f;         // one power sample
const float kSpeedKp = 0.035f, kSpeedKi = 0.008f; // throttle per m/s (and s)
const float kProbeUp = 1.5f;         // m/s faster, to see the curve's shape
const float kProbeEveryS = 45.0f, kProbeS = 14.0f;
const uint8_t kProbes = 3, kProbesKnown = 1;  // per flight; once the curve is known

float lift(const EcoInputs& in, float v, float n) {
  return 2.0f * in.mass * kG * n / maxf(in.rho * in.wingArea * v * v, 1e-3f);
}
// How far off the navigation's airspeed is taken to be: its own figure knows
// nothing of gusts (0.2-0.5 m/s rms in the simulator, up to 2.8 for seconds).
float navSdFor(const EcoInputs& in) {
  return !in.navOk ? 99.0f : maxf(in.navSd, in.navVio ? kNavSd : 4.0f);
}
}  // namespace

EcoSpeed::EcoSpeed() {
  memset(&l_, 0, sizeof(l_));
  l_.a0 = -2.5f * kDeg;
  l_.slope = 0.2f;     // a wing of high aspect ratio: about 5 per radian
  reset();
}

void EcoSpeed::load(const EcoLearned& l) {
  // Anything outside what a plane can be is not taken.
  const bool aOk = l.aKnown && l.a0 > -12.0f * kDeg && l.a0 < 8.0f * kDeg && l.slope > 0.12f && l.slope < 0.35f;
  const bool pOk = l.pKnown && l.p[0] >= 0.0f && l.p[0] < 60.0f && l.p[1] > 0.0f && l.p[1] < 200.0f &&
                   l.p[2] > 0.0f && l.p[2] < 100.0f;
  if (aOk) { l_.a0 = l.a0; l_.slope = l.slope; l_.aKnown = 1; }
  if (pOk) { memcpy(l_.p, l.p, sizeof(l_.p)); l_.pKnown = 1; l_.mass = l.mass; }
  reset();
}

void EcoSpeed::forget() { *this = EcoSpeed(); }

void EcoSpeed::reset() {
  seeded_ = ok_ = low_ = changed_ = false;
  v_ = vL_ = 0.0f;
  vSd_ = vLSd_ = 99.0f;
  aLp_ = 0.0f;
  nLp_ = nFast_ = 1.0f;
  nGust_ = 0.0f;
  learnT_ = airT_ = levelT_ = okT_ = lowT_ = clearT_ = 0.0f;
  wT_ = wP_ = wV_ = wN_ = wVz_ = wV0_ = 0.0f;
  nP_ = 0;
  target_ = floor_ = best_ = thr_ = integ_ = 0.0f;
  nHold_ = 1.0f;
  probeT_ = 0.0f;
  blindT_ = 0.0f;
  seen_ = false;
  probes_ = 0;
  maxProbes_ = l_.pKnown ? kProbesKnown : kProbes;
  bestMs_ = 0;
  // Known from an earlier flight: nearly right (the board may have been moved).
  const float s0 = (l_.aKnown ? 0.5f : 4.0f) * kDeg, s1 = l_.aKnown ? 0.012f : 0.03f;
  memset(pa_, 0, sizeof(pa_));
  pa_[0][0] = s0 * s0;
  pa_[1][1] = s1 * s1;
  memset(pp_, 0, sizeof(pp_));
}

float EcoSpeed::bankThrottle(float roll) {
  const float c = maxf(cosf(roll), 0.7f);
  return minf(0.15f * (1.0f / (c * c) - 1.0f), 0.08f);
}

float EcoSpeed::powerAt(float v, float n) const {
  return l_.p[0] + l_.p[1] * v * v * v * 0.001f + l_.p[2] * 10.0f * n * n / maxf(v, 1.0f);
}

void EcoSpeed::priorPower(const EcoInputs& in) {
  const float ar = in.wingSpan > 0.0f ? in.wingSpan * in.wingSpan / in.wingArea : 8.0f;
  const float k = 1.0f / (3.14159265f * kOswald * ar), w = in.mass * kG;
  if (!l_.pKnown) {
    l_.p[0] = 5.0f;
    l_.p[1] = 0.5f * in.rho * in.wingArea * in.cd0 / kEff * 1000.0f;
    l_.p[2] = 2.0f * k * w * w / (in.rho * in.wingArea) / kEff * 0.1f;
  }
  // Another mass since (a bigger battery): the lift's drag goes with its square.
  if (l_.pKnown && l_.mass > 0.1f) l_.p[2] = clampf(l_.p[2] * sqf(in.mass / l_.mass), 0.2f, 60.0f);
  l_.mass = in.mass;
  const float f = l_.pKnown ? 0.15f : 0.5f;
  pp_[0][0] = l_.pKnown ? sqf(1.0f) : sqf(3.0f);
  pp_[1][1] = sqf(f * l_.p[1]);
  pp_[2][2] = sqf(f * l_.p[2]);
}

// The airspeed from navigation and lift, and how good it is.
void EcoSpeed::estimate(const EcoInputs& in) {
  const float k1 = clampf(in.dt / 1.0f, 0.0f, 1.0f);
  const float vg = v_ > 4.0f ? v_ : maxf(in.navVa, in.vs);
  const float climb = asinf(clampf(in.vz / vg, -0.5f, 0.5f));
  // In a bank the nose rises by only part of the wing's angle to the air.
  const float a = (in.pitch - climb) / maxf(cosf(in.roll), 0.6f);
  if (!seeded_) { aLp_ = a; nLp_ = in.nz; nFast_ = in.nz; }
  aLp_ += (a - aLp_) * k1;
  nLp_ += (clampf(in.nz, 0.2f, 3.0f) - nLp_) * k1;
  // Gusts: how much the load on the wing varies about the turn's own load
  // (0.2 s smoothing leaves the propeller's vibration out).
  nFast_ += (in.nz - nFast_) * clampf(in.dt / 0.2f, 0.0f, 1.0f);
  nGust_ += (sqf(nFast_ - nLp_) - nGust_) * clampf(in.dt / 8.0f, 0.0f, 1.0f);

  const float cl = clampf((aLp_ - l_.a0) / l_.slope, 0.12f, 1.6f);
  vL_ = sqrtf(2.0f * in.mass * kG * maxf(nLp_, 0.3f) / (in.rho * in.wingArea * cl));
  const float varA = sqf(kAngleSd) + pa_[0][0] + 2.0f * cl * pa_[0][1] + cl * cl * pa_[1][1];
  vLSd_ = 0.3f + vL_ * sqrtf(maxf(varA, 0.0f)) / (l_.slope * 2.0f * cl);

  float v, sd;
  if (in.pitotOk) {
    v = in.pitot;
    sd = 0.4f;
  } else {
    const float sN = navSdFor(in);
    const float wN = 1.0f / sqf(sN), wL = 1.0f / sqf(vLSd_);
    v = (in.navVa * wN + vL_ * wL) / (wN + wL);
    sd = 1.0f / sqrtf(wN + wL);
  }
  if (!seeded_) v_ = v;
  v_ += (v - v_) * clampf(in.dt / (in.pitotOk ? 0.3f : 0.6f), 0.0f, 1.0f);
  vSd_ = sd;
  seeded_ = true;
}

// Nose angle against lift, a straight line: two numbers, a small Kalman filter.
void EcoSpeed::learnLift(const EcoInputs& in) {
  learnT_ += in.dt;
  if (learnT_ < 1.0f) return;
  learnT_ = 0.0f;
  const bool src = in.pitotOk || (in.navOk && in.navVio && in.navSd < 2.5f);
  const float v = in.pitotOk ? in.pitot : in.navVa;
  if (!src || levelT_ < kLevelS || absf(in.roll) > 0.7f || v < 1.05f * in.vs) return;
  const float cl = lift(in, v, nLp_);
  if (cl < 0.1f || cl > 1.3f) return;
  const float sv = in.pitotOk ? 0.5f : maxf(in.navSd, 1.0f);
  const float r = (sqf(kAngleSd) + sqf(l_.slope * 2.0f * cl * sv / v)) * kLearnCorr;
  const float h0 = pa_[0][0] + pa_[0][1] * cl, h1 = pa_[1][0] + pa_[1][1] * cl;
  const float s = h0 + h1 * cl + r, e = aLp_ - (l_.a0 + l_.slope * cl);
  // Far off what is known: a manoeuvre or a wrong airspeed. Taken only a little.
  const float lim = 3.0f * sqrtf(s), ec = clampf(e, -lim, lim);
  const float g0 = h0 / s, g1 = h1 / s;
  l_.a0 = clampf(l_.a0 + g0 * ec, -12.0f * kDeg, 8.0f * kDeg);
  l_.slope = clampf(l_.slope + g1 * ec, 0.12f, 0.35f);
  const float p01 = pa_[0][1];
  pa_[0][0] = maxf(pa_[0][0] - g0 * h0, sqf(0.2f * kDeg));
  pa_[0][1] = pa_[1][0] = p01 - g0 * h1;
  pa_[1][1] = maxf(pa_[1][1] - g1 * h1, sqf(0.004f));
  if (pa_[0][0] < sqf(1.0f * kDeg)) {
    if (!l_.aKnown) changed_ = true;
    l_.aKnown = 1;
  }
}

// One sample of the power curve from kWindowS of steady flight.
void EcoSpeed::learnPower(const EcoInputs& in) {
  const bool steady = in.power >= 0.0f && ok_ && absf(in.vz) < 0.6f && absf(in.roll) < 0.65f && airT_ > kSettleS;
  if (!steady) { wT_ = 0.0f; return; }
  if (wT_ <= 0.0f) { wP_ = wV_ = wN_ = wVz_ = 0.0f; wV0_ = v_; }
  wT_ += in.dt;
  wP_ += in.power * in.dt;
  wV_ += v_ * in.dt;
  wN_ += nLp_ * in.dt;
  wVz_ += in.vz * in.dt;
  if (wT_ < kWindowS) return;
  const float t = wT_, v = wV_ / t, n = wN_ / t, vz = wVz_ / t, dv = v_ - wV0_;
  const float w = in.mass * kG;
  // Height and speed gained were paid for too.
  const float y = wP_ / t - (w * vz + in.mass * v * dv / t) / kEff;
  wT_ = 0.0f;
  if (absf(dv) > 1.2f || v < 4.0f) return;
  const float h[3] = {1.0f, v * v * v * 0.001f, 10.0f * n * n / v};
  float ph[3], s, e = y;
  const float slopeP = 3.0f * l_.p[1] * v * v * 0.001f - l_.p[2] * 10.0f / (v * v);
  s = (sqf(1.5f) + sqf(slopeP * vSd_)) * 3.0f;
  for (int i = 0; i < 3; ++i) {
    ph[i] = pp_[i][0] * h[0] + pp_[i][1] * h[1] + pp_[i][2] * h[2];
    e -= h[i] * l_.p[i];
  }
  for (int i = 0; i < 3; ++i) s += h[i] * ph[i];
  const float lim = 3.0f * sqrtf(s);
  e = clampf(e, -lim, lim);
  static const float lo[3] = {0.5f, 0.5f, 0.2f}, hi[3] = {40.0f, 150.0f, 60.0f};
  for (int i = 0; i < 3; ++i) l_.p[i] = clampf(l_.p[i] + ph[i] / s * e, lo[i], hi[i]);
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) pp_[i][j] -= ph[i] * ph[j] / s;
  // The plane changes slowly (battery, dirt, a new propeller): never quite sure.
  pp_[0][0] += 1e-3f;
  pp_[1][1] += sqf(0.004f * l_.p[1]);
  pp_[2][2] += sqf(0.004f * l_.p[2]);
  if (nP_ < 65535) ++nP_;
  if (nP_ >= 8) {
    l_.pKnown = 1;
    changed_ = true;
  }
}

void EcoSpeed::step(const EcoInputs& in) {
  if (!in.airborne || !(in.mass > 0.0f && in.wingArea > 0.0f && in.rho > 0.0f && in.vs > 0.0f)) {
    if (airT_ > 0.0f && !in.airborne) { airT_ = levelT_ = 0.0f; ok_ = low_ = false; seeded_ = false; }
    return;
  }
  if (airT_ <= 0.0f) priorPower(in);
  airT_ += in.dt;
  levelT_ = absf(in.vz) > 1.2f ? 0.0f : levelT_ + in.dt;
  estimate(in);
  learnLift(in);
  learnPower(in);

  // Trust, with some delay both ways. (The lift must be known at the speed
  // that is going to be flown, not at today's.)
  const float clF = lift(in, in.margin * in.vs, 1.0f);
  const float varF = sqf(kAngleSd) + pa_[0][0] + 2.0f * clF * pa_[0][1] + clF * clF * pa_[1][1];
  const float sdL = 0.3f + in.margin * in.vs * sqrtf(maxf(varF, 0.0f)) / (l_.slope * 2.0f * clF), sdN = navSdFor(in);
  const float sdF = in.pitotOk ? 0.4f : sdL * sdN / sqrtf(sqf(sdL) + sqf(sdN));
  // Without the camera or a pitot the pitch angle itself is too poor to read
  // the lift from (simulator: down to 0.97 x the stall speed and one crash).
  blindT_ = in.pitotOk || in.navVio ? maxf(blindT_ - 2.0f * in.dt, 0.0f) : minf(blindT_ + in.dt, kBlindS);
  if (blindT_ >= kBlindS) seen_ = false;
  if (blindT_ <= 0.0f) seen_ = true;
  const bool good = seen_ && airT_ > kSettleS && sdF < (ok_ ? kDistrustSd : kTrustSd) && in.thrust0 > 0.0f && in.propSpeed > 0.0f;
  okT_ = good ? minf(okT_ + in.dt, 2.0f) : maxf(okT_ - in.dt, 0.0f);
  if (okT_ >= 2.0f) ok_ = true;
  if (okT_ <= 0.0f) ok_ = false;

  // The floor: the stall speed in the bank flown or asked for, whichever is
  // steeper, at once on the way up and slowly on the way down.
  const float bank = maxf(absf(in.roll), absf(in.rollSp));
  const float n = minf(1.0f / maxf(cosf(bank), 0.6f), 1.6f);
  nHold_ = n > nHold_ ? n : nHold_ + (n - nHold_) * clampf(in.dt / 2.0f, 0.0f, 1.0f);
  const float gust = sqrtf(1.0f + 1.5f * minf(sqrtf(maxf(nGust_, 0.0f)), 0.5f));
  floor_ = in.margin * in.vs * sqrtf(nHold_) * gust + maxf(0.0f, (in.pitotOk ? 0.4f : sdF) - 0.6f);

  // The best speed, once a second: least energy per metre over the ground.
  const float vMax = 2.2f * in.vs;
  if (bestMs_ == 0 || in.nowMs - bestMs_ >= 1000u) {
    bestMs_ = in.nowMs ? in.nowMs : 1;
    const float tail = clampf(in.tail, -0.5f * floor_, 0.7f * floor_);
    float bc = 1e30f, bv = floor_;
    for (float v = 0.9f * in.vs; v <= vMax; v += 0.1f) {
      const float p = powerAt(v, nHold_), c = in.endurance ? p : p / maxf(v + tail, 1.0f);
      if (c < bc) { bc = c; bv = v; }
    }
    best_ = bv;
  }

  // A look at a faster speed now and then: without it the curve is known at
  // one point only.
  float want = in.slowest ? floor_ : maxf(best_, floor_);
  if (in.force > 0.0f) {
    want = maxf(in.force, floor_);
  } else if (in.active && ok_ && !in.slowest && in.power >= 0.0f && probes_ < maxProbes_) {
    probeT_ += in.dt;
    if (probeT_ > kProbeEveryS) want += kProbeUp;
    if (probeT_ > kProbeEveryS + kProbeS) { probeT_ = 0.0f; ++probes_; }
  }
  want = clampf(want, floor_, maxf(vMax, floor_));
  if (!in.active || !ok_) {
    target_ = maxf(v_, floor_);     // starts from the speed it has
    integ_ = 0.0f;
  } else {
    // (Never below the floor, which rises at once with the bank.)
    // Slowing down: briskly from the climb's speed (still fast in the first
    // turn it swung 70 m wider), gently for the last 2.5 m/s.
    const float down = clampf(0.35f + 0.3f * (target_ - want - 2.5f), 0.35f, 1.0f);
    target_ = maxf(target_ + clampf(want - target_, -down * in.dt, 1.5f * in.dt), floor_);
  }

  // Too slow, by the best estimate there is.
  const float vStall = in.vs * sqrtf(maxf(nHold_, nLp_));
  lowT_ = v_ < 1.12f * vStall ? lowT_ + in.dt : 0.0f;
  if (lowT_ > 0.25f) { low_ = true; clearT_ = 0.0f; }
  if (low_) {
    clearT_ = v_ > 1.25f * vStall ? clearT_ + in.dt : 0.0f;
    if (clearT_ > 0.5f) low_ = false;
  }

  // Throttle: thrust = drag at the target speed in this bank, plus the climb.
  const float ar = in.wingSpan > 0.0f ? in.wingSpan * in.wingSpan / in.wingArea : 8.0f;
  const float qS = 0.5f * in.rho * target_ * target_ * in.wingArea, w = in.mass * kG;
  const float need = qS * in.cd0 + sqf(nHold_ * w) / (3.14159265f * kOswald * ar * qS) +
                     w * clampf(in.vzSp, -1.0f, 3.0f) / target_;
  const float j = target_ / maxf(in.propSpeed, 1.0f);
  const float r = 0.5f * (j + sqrtf(j * j + 4.0f * maxf(need, 0.0f) / maxf(in.thrust0, 0.1f)));
  const float ff = r * (in.thrRef > 0.05f ? in.thrRef : 1.0f);
  const float err = target_ - v_;
  const float t = ff + kSpeedKp * err + integ_;
  // (Not wound down while the target itself is still coming down: the speed then
  // fell 1-1.5 m/s below it.)
  const bool slowing = target_ > want + 0.3f && err < 0.0f;
  if (in.active && ok_ && !slowing && !((t > in.thrMax && err > 0.0f) || (t < 0.15f && err < 0.0f)))
    integ_ = clampf(integ_ + kSpeedKi * err * in.dt, -0.15f, 0.2f);
  thr_ = low_ ? in.thrMax : clampf(t, 0.15f, in.thrMax);
}

}  // namespace fc
