// nav_filter.cpp - see nav_filter.h.
#include "nav_filter.h"

#include <math.h>
#include <string.h>

#include "fc_math.h"

#if FC_NAV

namespace fc {

namespace {
const float kDeg = 0.017453292f;
// Process noise (per square-root second).
const float kQVa = 0.35f;      // airspeed changes, m/s
const float kQWind = 0.08f;    // wind changes, m/s
const float kQAngle = 0.0006f; // VIO heading drift, rad (about 2 deg/min)
const float kQScale = 0.0015f; // VIO scale drift
const float kQPos = 0.3f;      // sideslip, heading error, m/s
// Smallest variance each state may have (keeps P positive definite in
// float over a long flight): 1 cm, 1 cm/s, 1 cm/s, 0.01 deg, 1e-5 scale.
const float kPFloor[NavFilter::N] = {1e-4f, 1e-4f, 1e-4f, 1e-4f, 1e-4f, 3e-8f, 1e-10f};
const uint32_t kNever = 0xFFFFFFFFu;

inline int32_t tdiff(uint32_t a, uint32_t b) { return static_cast<int32_t>(a - b); }
}  // namespace

NavFilter::NavFilter() { reset(); }

void NavFilter::reset() {
  memset(x_, 0, sizeof(x_));
  memset(P_, 0, sizeof(P_));
  x_[S] = 1.0f;
  air_ = false;
  flown_ = false;
  lastVioT_ = 0;
  aInit_ = false;
  vioSeq_ = 0xFF;
  oN_ = oE_ = oH_ = 0.0f;
  lastUs_ = 0;
  first_ = true;
  lastVioMs_ = kNever;
  lastYawUpdUs_ = 0;
  consecRejects_ = 0;
  histHead_ = histCount_ = 0;
  vioN_ = 0;
  fixPending_ = false;
  haveLast_ = false;
  memset(&last_, 0, sizeof(last_));
  memset(&out_, 0, sizeof(out_));
  out_.s = 1.0f;
  out_.vioAgeMs = kNever;
}

void NavFilter::addVio(const pilink::Vio& m) {
  if (vioN_ < kQ) {
    vioQ_[vioN_++] = m;
  } else {  // keep the newest
    for (int i = 1; i < kQ; ++i) vioQ_[i - 1] = vioQ_[i];
    vioQ_[kQ - 1] = m;
  }
}

void NavFilter::addFix(const pilink::Fix& m) {
  fixQ_ = m;
  fixPending_ = true;
}

void NavFilter::groundVel(float heading, float pitch, float* vN, float* vE) const {
  const float c = cosf(pitch);
  *vN = x_[VA] * c * cosf(heading) + x_[WN];
  *vE = x_[VA] * c * sinf(heading) + x_[WE];
}

void NavFilter::startAir(const NavInputs& in) {
  air_ = true;
  for (int i = 0; i < N; ++i)
    for (int j = 0; j < N; ++j) P_[i][j] = 0.0f;
  P_[PN][PN] = P_[PE][PE] = sqf(2.0f);
  if (in.airspeedOk && in.airspeed > 2.0f) {
    x_[VA] = in.airspeed;
    P_[VA][VA] = sqf(1.0f);
  } else {
    x_[VA] = maxf(in.rollSpeed, 5.0f);
    P_[VA][VA] = sqf(3.0f);
  }
  x_[WN] = x_[WE] = 0.0f;
  P_[WN][WN] = P_[WE][WE] = sqf(4.0f);
  P_[A][A] = aInit_ ? sqf(5.0f * kDeg) : sqf(3.0f);
  P_[S][S] = sqf(0.15f);
}

void NavFilter::predict(const NavInputs& in, float dt) {
  const float c = cosf(in.pitch);
  const float cN = c * cosf(in.heading), cE = c * sinf(in.heading);
  const float vN = x_[VA] * cN + x_[WN];
  const float vE = x_[VA] * cE + x_[WE];
  x_[PN] += vN * dt;
  x_[PE] += vE * dt;
  if (x_[VA] < 0.0f) x_[VA] = 0.0f;

  // P = F P F^T + Q with F = I + G (G nonzero only in the position rows).
  float FP[N][N];
  for (int j = 0; j < N; ++j) {
    for (int i = 0; i < N; ++i) FP[i][j] = P_[i][j];
    FP[PN][j] += dt * (cN * P_[VA][j] + P_[WN][j]);
    FP[PE][j] += dt * (cE * P_[VA][j] + P_[WE][j]);
  }
  for (int i = 0; i < N; ++i) {
    for (int j = 0; j < N; ++j) P_[i][j] = FP[i][j];
    P_[i][PN] += dt * (cN * FP[i][VA] + FP[i][WN]);
    P_[i][PE] += dt * (cE * FP[i][VA] + FP[i][WE]);
  }
  const float qPos = sqf(kQPos + 0.03f * x_[VA]);
  P_[PN][PN] += qPos * dt;
  P_[PE][PE] += qPos * dt;
  P_[VA][VA] += sqf(kQVa) * dt;
  P_[WN][WN] += sqf(kQWind) * dt;
  P_[WE][WE] += sqf(kQWind) * dt;
  P_[A][A] += sqf(kQAngle) * dt;
  P_[S][S] += sqf(kQScale) * dt;
  conditionP();
}

// Float rounding slowly breaks the covariance's symmetry and can push a
// variance to zero or a correlation past 1 over a long flight. Restore all
// three after every predict and update: P = (P + P^T) / 2, a floor under
// each variance, and |Pij| <= 0.999 sqrt(Pii Pjj).
void NavFilter::conditionP() {
  float sd[N];
  for (int i = 0; i < N; ++i) {
    if (!(P_[i][i] >= kPFloor[i])) P_[i][i] = kPFloor[i];  // also catches NaN
    sd[i] = sqrtf(P_[i][i]);
  }
  for (int i = 0; i < N; ++i)
    for (int j = i + 1; j < N; ++j) {
      float v = 0.5f * (P_[i][j] + P_[j][i]);
      const float lim = 0.999f * sd[i] * sd[j];
      if (v > lim) v = lim;
      else if (v < -lim) v = -lim;
      else if (v != v) v = 0.0f;
      P_[i][j] = P_[j][i] = v;
    }
}

bool NavFilter::histAt(uint32_t t, Hist* h) const {
  if (histCount_ == 0) return false;
  int best = -1;
  int32_t bestAbs = 0x7FFFFFFF;
  for (int k = 0; k < histCount_; ++k) {
    const int i = (histHead_ - 1 - k + kHist) % kHist;
    int32_t d = tdiff(t, hist_[i].t);
    if (d < 0) d = -d;
    if (d < bestAbs) { bestAbs = d; best = i; }
  }
  if (best < 0 || bestAbs > 40000) return false;  // older than the history, or far in the future
  *h = hist_[best];
  return true;
}

bool NavFilter::update(int m, const float* z, const float* hx, const float (*H)[N], const float* R,
                       float gate, int angleRow) {
  float y[2];
  for (int r = 0; r < m; ++r) {
    y[r] = z[r] - hx[r];
    if (r == angleRow) y[r] = wrapPi(y[r]);
  }
  float PHt[N][2];
  for (int i = 0; i < N; ++i)
    for (int r = 0; r < m; ++r) {
      float acc = 0.0f;
      for (int k = 0; k < N; ++k) acc += P_[i][k] * H[r][k];
      PHt[i][r] = acc;
    }
  float Sm[2][2];
  for (int r = 0; r < m; ++r)
    for (int q = 0; q < m; ++q) {
      float acc = (r == q) ? R[r] : 0.0f;
      for (int k = 0; k < N; ++k) acc += H[r][k] * PHt[k][q];
      Sm[r][q] = acc;
    }
  float Si[2][2];
  if (m == 1) {
    if (Sm[0][0] <= 1e-12f) return false;
    Si[0][0] = 1.0f / Sm[0][0];
  } else {
    const float det = Sm[0][0] * Sm[1][1] - Sm[0][1] * Sm[1][0];
    if (fabsf(det) < 1e-18f) return false;
    const float inv = 1.0f / det;  // one division, four multiplies
    Si[0][0] = Sm[1][1] * inv;
    Si[1][1] = Sm[0][0] * inv;
    Si[0][1] = -Sm[0][1] * inv;
    Si[1][0] = -Sm[1][0] * inv;
  }
  float nis = 0.0f;
  for (int r = 0; r < m; ++r)
    for (int q = 0; q < m; ++q) nis += y[r] * Si[r][q] * y[q];
  if (gate > 0.0f && nis > gate) return false;
  float K[N][2];
  for (int i = 0; i < N; ++i)
    for (int r = 0; r < m; ++r) {
      float acc = 0.0f;
      for (int q = 0; q < m; ++q) acc += PHt[i][q] * Si[q][r];
      K[i][r] = acc;
    }
  for (int i = 0; i < N; ++i)
    for (int r = 0; r < m; ++r) x_[i] += K[i][r] * y[r];
  x_[A] = wrapPi(x_[A]);
  // P = P - K (H P) ; H P = (P H^T)^T since P is symmetric.
  float Pn[N][N];
  for (int i = 0; i < N; ++i)
    for (int j = 0; j < N; ++j) {
      float acc = 0.0f;
      for (int r = 0; r < m; ++r) acc += K[i][r] * PHt[j][r];
      Pn[i][j] = P_[i][j] - acc;
    }
  for (int i = 0; i < N; ++i)
    for (int j = 0; j < N; ++j) P_[i][j] = Pn[i][j];
  conditionP();
  return true;
}

void NavFilter::processVio(const pilink::Vio& v, const NavInputs& in) {
  last_ = v;
  haveLast_ = true;
  const bool tracking = (v.status == pilink::VIO_ST_OK || v.status == pilink::VIO_ST_DEGRADED) &&
                        static_cast<float>(v.features) >= in.minFeatures;
  if (!tracking) return;
  // A new V frame (VIO restarted): new origin, unknown axes.
  if (v.reset_seq != vioSeq_) {
    vioSeq_ = v.reset_seq;
    oN_ = x_[PN];
    oE_ = x_[PE];
    oH_ = out_.heightOk ? out_.height : 0.0f;
    if (!in.airborne) { oN_ = oE_ = 0.0f; oH_ = 0.0f; }
    aInit_ = false;
  }
  Hist h;
  if (!histAt(v.t_us, &h)) return;  // too old for the history
  if (!aInit_) {
    x_[A] = wrapPi(h.heading - v.yaw_rad);
    for (int i = 0; i < N; ++i) P_[A][i] = P_[i][A] = 0.0f;
    P_[A][A] = sqf(5.0f * kDeg);
    aInit_ = true;
  }
  if (!air_) {  // on the ground
    if (flown_ && aInit_) {
      // Roll-out after landing: follow VIO's own velocity.
      const float dtv = lastVioT_ ? clampf(static_cast<float>(tdiff(v.t_us, lastVioT_)) * 1e-6f, 0.0f, 0.2f) : 0.0f;
      const float c = cosf(x_[A]), sn = sinf(x_[A]), sc = x_[S] > 0.3f ? x_[S] : 1.0f;
      x_[PN] += (c * v.vel[0] - sn * v.vel[1]) / sc * dtv;
      x_[PE] += (sn * v.vel[0] + c * v.vel[1]) / sc * dtv;
    }
    lastVioT_ = v.t_us;
    lastVioMs_ = in.nowUs / 1000u;
    return;
  }
  lastVioT_ = v.t_us;

  // Velocity at the frame time: the current airspeed and wind (already
  // corrected by earlier updates) with the heading of that moment.
  const float ca = cosf(x_[A]), sa = sinf(x_[A]), s = x_[S];
  const float vN = x_[VA] * h.cN + x_[WN], vE = x_[VA] * h.cE + x_[WE];
  float H[2][N];
  memset(H, 0, sizeof(H));
  float hx[2];
  hx[0] = s * (ca * vN + sa * vE);
  hx[1] = s * (-sa * vN + ca * vE);
  H[0][VA] = s * (ca * h.cN + sa * h.cE);
  H[1][VA] = s * (-sa * h.cN + ca * h.cE);
  H[0][WN] = s * ca;
  H[0][WE] = s * sa;
  H[1][WN] = -s * sa;
  H[1][WE] = s * ca;
  H[0][A] = s * (-sa * vN + ca * vE);
  H[1][A] = s * (-ca * vN - sa * vE);
  H[0][S] = ca * vN + sa * vE;
  H[1][S] = -sa * vN + ca * vE;
  float sd = maxf(v.vel_sd, 0.2f);
  if (v.status == pilink::VIO_ST_DEGRADED) sd *= 2.0f;
  const float R[2] = {sd * sd, sd * sd};
  const float z[2] = {v.vel[0], v.vel[1]};
  if (update(2, z, hx, H, R, 16.0f)) {
    lastVioMs_ = in.nowUs / 1000u;
    consecRejects_ = 0;
  } else {
    ++out_.rejects;
    if (++consecRejects_ > 25) {
      // VIO and the filter disagree for over a second: trust neither the
      // heading link nor the speeds; let the next frames re-learn them.
      consecRejects_ = 0;
      aInit_ = false;
      P_[VA][VA] += sqf(2.0f);
      P_[WN][WN] += sqf(3.0f);
      P_[WE][WE] += sqf(3.0f);
      P_[S][S] += sqf(0.1f);
    }
    return;
  }

  // Heading link: the attitude heading (compass-referenced when a compass
  // is fitted) pulls the V-frame angle slowly, about 1 update per second.
  if (tdiff(in.nowUs, lastYawUpdUs_) > 1000000 || lastYawUpdUs_ == 0) {
    lastYawUpdUs_ = in.nowUs;
    float Hy[1][N];
    memset(Hy, 0, sizeof(Hy));
    Hy[0][A] = 1.0f;
    const float base = (in.magOk ? 4.0f : 10.0f) * kDeg;
    const float sdy = base * sqrtf(maxf(in.magBlendTauS, 1.0f));
    const float Ry[1] = {sdy * sdy};
    const float zy[1] = {wrapPi(h.heading - v.yaw_rad)};
    const float hy[1] = {x_[A]};
    update(1, zy, hy, Hy, Ry, 0.0f, 0);
  }

  // Scale from the barometric climb rate (only while really climbing or
  // descending, where the ratio is well defined).
  if (h.baroOk && fabsf(h.climb) > 0.7f) {
    float Hs[1][N];
    memset(Hs, 0, sizeof(Hs));
    Hs[0][S] = h.climb;
    const float Rs[1] = {sqf(0.35f)};
    const float zs[1] = {-v.vel[2]};
    const float hs[1] = {x_[S] * h.climb};
    update(1, zs, hs, Hs, Rs, 9.0f);
  }
}

void NavFilter::processFix(const pilink::Fix& f, const NavInputs& in) {
  if (!air_) return;
  // Position at the fix time: the current estimate minus the distance
  // flown since (so corrections made since then are not counted twice).
  Hist h;
  float pN = x_[PN], pE = x_[PE];
  if (histAt(f.t_us, &h) && histCount_ > 0) {
    const Hist& latest = hist_[(histHead_ - 1 + kHist) % kHist];
    pN -= latest.pN - h.pN;
    pE -= latest.pE - h.pE;
  }
  // Runway frame T: x along the runway heading, y to its right; VIO metres.
  const float ca = cosf(in.runwayHeading), sa = sinf(in.runwayHeading), s = x_[S];
  float H[2][N];
  memset(H, 0, sizeof(H));
  float hx[2] = {s * (ca * pN + sa * pE), s * (-sa * pN + ca * pE)};
  H[0][PN] = s * ca;  H[0][PE] = s * sa;
  H[1][PN] = -s * sa; H[1][PE] = s * ca;
  // (The scale is not corrected from fixes: far from the take-off point a
  // small scale change would otherwise soak up the whole correction.)
  const float sd = maxf(f.sd, 0.5f);
  const float R[2] = {sd * sd, sd * sd};
  const float z[2] = {f.pos[0], f.pos[1]};
  update(2, z, hx, H, R, 0.0f);
}

void NavFilter::step(const NavInputs& in) {
  if (!in.armed) {
    // Keep the last VIO frame for display, forget the rest.
    bool keep = haveLast_;
    pilink::Vio lastCopy = last_;
    if (vioN_ > 0) { lastCopy = vioQ_[vioN_ - 1]; keep = true; }
    reset();
    lastUs_ = in.nowUs;
    first_ = false;
    if (keep) { last_ = lastCopy; haveLast_ = true; }
    fillOut(in);
    return;
  }
  float dt = 0.0f;
  if (first_) first_ = false;
  else dt = clampf(static_cast<float>(tdiff(in.nowUs, lastUs_)) * 1e-6f, 0.0f, 0.2f);
  lastUs_ = in.nowUs;

  if (!in.airborne && flown_) {
    // Landed: the air model no longer applies (the wind does not move a
    // plane on its wheels). The position follows VIO's velocity on the
    // roll-out (processVio) and otherwise stays where it is.
    air_ = false;
  } else if (!in.airborne) {
    // The take-off roll is the position; no air model on the ground.
    air_ = false;
    x_[PN] = in.rollDist * cosf(in.runwayHeading);
    x_[PE] = in.rollDist * sinf(in.runwayHeading);
    x_[VA] = in.rollSpeed;
  } else {
    if (!air_) startAir(in);
    flown_ = true;
    predict(in, dt);
    // Without an absolute speed reference (pitot or barometric climb rate)
    // VIO's scale cannot be told apart from airspeed and wind: take VIO's
    // scale as it is rather than let the estimate wander.
    if (!in.airspeedOk && !in.baroOk) {
      for (int i = 0; i < N; ++i) P_[S][i] = P_[i][S] = 0.0f;
      P_[S][S] = kPFloor[S];
    }
  }

  Hist& h = hist_[histHead_];
  h.t = in.nowUs;
  h.pN = x_[PN];
  h.pE = x_[PE];
  const float c = cosf(in.pitch);
  h.cN = c * cosf(in.heading);
  h.cE = c * sinf(in.heading);
  if (air_) {
    h.vN = x_[VA] * h.cN + x_[WN];
    h.vE = x_[VA] * h.cE + x_[WE];
  } else {
    h.vN = in.rollSpeed * cosf(in.runwayHeading);
    h.vE = in.rollSpeed * sinf(in.runwayHeading);
  }
  h.heading = in.heading;
  h.climb = in.climbRate;
  h.baroOk = in.baroOk;
  histHead_ = (histHead_ + 1) % kHist;
  if (histCount_ < kHist) ++histCount_;

  for (int i = 0; i < vioN_; ++i) processVio(vioQ_[i], in);
  vioN_ = 0;
  if (fixPending_) {
    fixPending_ = false;
    processFix(fixQ_, in);
  }
  if (air_ && in.airspeedOk && in.airspeed > 2.0f) {
    float H[1][N];
    memset(H, 0, sizeof(H));
    H[0][VA] = 1.0f;
    const float R[1] = {sqf(0.8f)};
    const float z[1] = {in.airspeed};
    const float hx[1] = {x_[VA]};
    update(1, z, hx, H, R, 25.0f);
  }
  fillOut(in);
}

void NavFilter::fillOut(const NavInputs& in) {
  const uint32_t nowMs = in.nowUs / 1000u;
  out_.pN = x_[PN];
  out_.pE = x_[PE];
  if (air_) {
    groundVel(in.heading, in.pitch, &out_.vN, &out_.vE);
  } else if (flown_ && haveLast_ && aInit_) {
    const float c = cosf(x_[A]), sn = sinf(x_[A]), sc = x_[S] > 0.3f ? x_[S] : 1.0f;
    out_.vN = (c * last_.vel[0] - sn * last_.vel[1]) / sc;
    out_.vE = (sn * last_.vel[0] + c * last_.vel[1]) / sc;
  } else {
    out_.vN = in.armed ? in.rollSpeed * cosf(in.runwayHeading) : 0.0f;
    out_.vE = in.armed ? in.rollSpeed * sinf(in.runwayHeading) : 0.0f;
  }
  out_.wN = x_[WN];
  out_.wE = x_[WE];
  out_.va = x_[VA];
  out_.a = x_[A];
  out_.s = x_[S];
  out_.posSd = (air_ || flown_) ? sqrtf(P_[PN][PN] + P_[PE][PE]) : 0.0f;
  out_.vioAgeMs = (lastVioMs_ == kNever) ? kNever : nowMs - lastVioMs_;
  const bool fresh = lastVioMs_ != kNever && static_cast<float>(nowMs - lastVioMs_) < in.timeoutMs;
  if (haveLast_) {
    out_.features = last_.features;
    out_.vioStatus = last_.status;
    out_.heightOk = fresh && x_[S] > 0.3f;
    if (out_.heightOk) out_.height = oH_ + (-last_.pos[2]) / x_[S];
  } else {
    out_.features = 0;
    out_.vioStatus = pilink::VIO_ST_OFF;
    out_.heightOk = false;
  }
  if (!in.armed) out_.mode = NAV_OFF;
  else if (!air_ && !flown_) out_.mode = fresh ? NAV_VIO : NAV_OFF;
  else if (!air_) out_.mode = fresh ? NAV_VIO : NAV_DEADRECKON;
  else if (out_.posSd > in.maxPosSd) out_.mode = NAV_LOST;
  else out_.mode = fresh ? NAV_VIO : NAV_DEADRECKON;
}

}  // namespace fc

#endif  // FC_NAV
