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
const float kQWind = 0.16f;    // wind changes, m/s (gusts last for seconds)
const float kQAngle = 0.0006f; // VIO heading drift, rad (about 2 deg/min)
const float kQScale = 0.0015f; // VIO scale drift
// VIO speeds come 20 times a second and their errors (and the gusts the
// airspeed model knows nothing of) last for seconds, so one is worth far less
// than its own figure: with that the filter was sure to 0.013 of a scale it
// had wrong by 0.2, and the airspeed with it by 2-5 m/s in wind.
const float kVioCorr = 3.0f;
const float kDragTauS = 30.0f; // learning the drag (15 s: drag and airspeed chased each other)
const float kQPos = 0.3f;      // sideslip, heading error, m/s
// Smallest variance each state may have (keeps P positive definite in
// float over a long flight): 1 cm, 1 cm/s, 1 cm/s, 0.01 deg, 1e-5 scale.
const float kPFloor[NavFilter::N] = {1e-4f, 1e-4f, 1e-4f, 1e-4f, 1e-4f, 3e-8f, 1e-10f, 1e-2f, 1e-2f};
const uint32_t kNever = 0xFFFFFFFFu;
const float kG = 9.80665f;
const float kOswald = 0.8f;    // span efficiency of a straight, tapered wing

inline int32_t tdiff(uint32_t a, uint32_t b) { return static_cast<int32_t>(a - b); }

// FTM error floor, widened at low elevation: there the ground reflection
// arrives almost with the direct path and lengthens the measured range
// (always the same way, so averaging does not remove it): up to +1 m.
float ftmSd(const RangeMeas& r, float dz) {
  const float base = maxf(r.sd, r.sdFloor > 0.0f ? r.sdFloor : 1.5f);
  const float horiz = sqrtf(maxf(sqf(r.range) - dz * dz, 1.0f));
  const float elDeg = atan2f(fabsf(dz), horiz) * 57.29578f;
  return sqrtf(base * base + sqf(expf(-elDeg / 8.0f)));
}
}  // namespace

NavFilter::NavFilter()
    : cdLearned_(0.0f), ringN_(0), lastMoveUs_(0), moveSeen_(false), recN_(0), recHead_(0), recSeq_(0), prevThr_(0.0f) {
  reset();
}

int NavFilter::rangeLog(RangeRec* out, int max) const {
  int n = 0;
  for (int k = 0; k < recN_ && n < max; ++k) out[n++] = rec_[(recHead_ - 1 - k + 2 * kRec) % kRec];
  return n;
}

// Horizontal range at the dongle's height for a slant range (m).
static float horizOf(float slant, float dz) { return sqrtf(slant * slant > dz * dz ? slant * slant - dz * dz : 0.0f); }

void NavFilter::logRange(const RangeMeas& q, const NavInputs& in, uint8_t status, float cN, float cE, float dz) {
  RangeRec& e = rec_[recHead_];
  e.seq = recSeq_++;
  e.status = status;
  e.cN = cN;
  e.cE = cE;
  const float n = in.rssiExp > 0.5f ? in.rssiExp : 2.2f;
  if (q.kind == 1) {
    const float sd = ftmSd(q, dz);
    e.kind = 1;
    e.r = horizOf(q.range, dz);
    e.lo = horizOf(q.range > sd ? q.range - sd : 0.0f, dz);
    e.hi = horizOf(q.range + sd, dz);
  } else if (q.kind == 2 && !(q.edgeDbm < 0.0f && q.rssi < q.edgeDbm)) {
    // About +-5 dB, worse in a bank: the same spread the filter uses.
    const float slant = powf(10.0f, (in.rssiP0 - q.rssi) / (10.0f * n));
    const float k = powf(10.0f, 5.0f * (1.0f + fabsf(in.roll) / 0.5f) / (10.0f * n));
    e.kind = 2;
    e.r = horizOf(slant, dz);
    e.lo = horizOf(slant / k, dz);
    e.hi = horizOf(slant * k, dz);
  } else {
    // Weak signal near the receiver's edge, or the link lost: at least this far.
    const float least = q.kind == 3 ? q.range : 0.8f * powf(10.0f, (in.rssiP0 - q.rssi) / (10.0f * n));
    e.kind = 3;
    e.r = e.lo = e.hi = horizOf(least, dz);
  }
  recHead_ = (recHead_ + 1) % kRec;
  if (recN_ < kRec) ++recN_;
}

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
  hist2Head_ = hist2Count_ = 0;
  hist2LastUs_ = 0;
  rangeN_ = 0;
  lastFtmMs_ = lastRangeMs_ = kNever;
  rangeRejectRun_[0] = rangeRejectRun_[1] = 0;
  // The learned drag survives a reset (disarm): it belongs to the plane.
  prevVa_ = 0.0f;
  dvF_ = 0.0f;
  memset(&out_, 0, sizeof(out_));
  out_.s = 1.0f;
  out_.vioAgeMs = kNever;
  out_.rangeAgeMs = kNever;
  out_.measAgeMs = kNever;
  lastMeasMs_ = kNever;
  lastFtmMeasMs_ = kNever;
  out_.cdAir = cdLearned_;
  // The dongle is found again on every flight (nothing about it is kept).
  // The ground ring (ringN_ ...) is not cleared here: it is being measured
  // while the plane sits disarmed, and is cleared when the plane moves.
  loc_.reset();
  fit_.reset();
  fitPN_ = fitPE_ = fitHoriz_ = 0.0f;
  fitDisMs_ = 0;
  fitReopens_ = 0;
  out_.fitOk = 0;
  out_.fitLocked = 0;
  out_.fitCheck = 0;
  out_.fitReopens = 0;
  dlState_ = DL_NONE;
  r0_ = sd0_ = 0.0f;
  softMs_ = 0;
  stage1Ms_ = 0;
  nisEw_ = 1.0f;
  sinceStage_ = 0;
  rechecks_ = 0;
  checking_ = false;
  dlMovedNow_ = false;
  checkMs_ = 0;
  fitRun_ = 0;
  offN_ = offE_ = 0.0f;
  chkNN_ = chkNE_ = chkEE_ = 0.0f;
  dzLast_ = 0.0f;
  flown_m_ = 0.0f;
  besideLock_ = false;
  out_.dlHoriz = -1.0f;
}

void NavFilter::setDongleForTest(float n, float e, float sd) {
  loc_.reset();
  for (int i = 0; i < N; ++i) P_[AN][i] = P_[i][AN] = P_[AE][i] = P_[i][AE] = 0.0f;
  x_[AN] = n;
  x_[AE] = e;
  P_[AN][AN] = P_[AE][AE] = sqf(maxf(sd, 0.1f));
  dlState_ = DL_LOCKED;
}

void NavFilter::addRange(const RangeMeas& m) {
  if (rangeN_ < 4) {
    rangeQ_[rangeN_++] = m;
  } else {
    for (int i = 1; i < 4; ++i) rangeQ_[i - 1] = rangeQ_[i];
    rangeQ_[3] = m;
  }
}

// Along-path acceleration of the airspeed: thrust - drag - gravity, divided
// by the mass. dAdV = its derivative with respect to the airspeed (for the
// covariance). 0 when the model's parameters are not set.
float NavFilter::airAccel(const NavInputs& in, float va, float* dAdV) const {
  *dAdV = 0.0f;
  if (!(in.massKg > 0.0f && in.wingArea > 0.0f && in.staticThrust > 0.0f && in.rho > 0.0f &&
        in.propSpeed > 0.0f))
    return 0.0f;
  // A plane in the air flies at least near its stall speed (lift at a
  // high CL ~1.2): below that the formulas run away (induced drag and the
  // climb term both grow as the speed falls).
  const float vMin = sqrtf(2.0f * in.massKg * kG / (in.rho * in.wingArea * 1.2f));
  const float v = maxf(va, vMin);
  const float r = clampf(in.thrRef > 0.05f ? in.throttle / in.thrRef : in.throttle, 0.0f, 1.5f);
  // Thrust grows with the square of the propeller speed (~ throttle) and
  // falls to zero at the speed where the blades stop pulling, which itself
  // scales with the propeller speed.
  const float vp = in.propSpeed * maxf(r, 0.05f);
  const float thrust = in.staticThrust * r * r * maxf(0.0f, 1.0f - v / vp);
  const float dT = (v < vp) ? -in.staticThrust * r * r / vp : 0.0f;
  const float qS = 0.5f * in.rho * v * v * in.wingArea;
  const float cd0 = cdLearned_ > 0.0f ? cdLearned_ : (in.cd0Air > 0.0f ? in.cd0Air : 0.04f);
  const float ar = in.wingSpan > 0.0f ? in.wingSpan * in.wingSpan / in.wingArea : 8.0f;
  const float k = 1.0f / (3.14159265f * kOswald * ar);
  const float n = 1.0f / maxf(cosf(clampf(in.roll, -1.2f, 1.2f)), 0.35f);  // load factor in a turn
  const float lift = in.massKg * kG * n;
  const float dInd = k * lift * lift / qS;
  const float drag = qS * cd0 + dInd;
  const float dD = in.rho * v * in.wingArea * cd0 - 2.0f * dInd / v;
  float a = (thrust - drag) / in.massKg;
  float d = (dT - dD) / in.massKg;
  if (in.baroOk) {
    a -= kG * in.climbRate / v;   // climbing trades speed for height
    d += kG * in.climbRate / (v * v);
  }
  *dAdV = d;
  return clampf(a, -6.0f, 6.0f);
}

// While VIO holds the airspeed (straight flight, not climbing or diving
// hard), the drag coefficient that balances thrust, speed change and climb
// is learned.
void NavFilter::learnDrag(const NavInputs& in, float dt) {
  const float va = x_[VA];
  // Speed change smoothed over about a second (VIO updates move it in
  // small steps).
  if (dt > 0.0f) dvF_ += ((va - prevVa_) / dt - dvF_) * clampf(dt / 1.0f, 0.0f, 1.0f);
  prevVa_ = va;
  const float dv = dvF_;
  if (!(in.massKg > 0.0f && in.wingArea > 0.0f && in.staticThrust > 0.0f && in.rho > 0.0f)) return;
  const uint32_t nowMs = in.nowUs / 1000u;
  const bool vioFresh = lastVioMs_ != kNever && nowMs - lastVioMs_ < 1000u;
  if (!vioFresh || P_[VA][VA] > sqf(1.5f) || fabsf(in.roll) > 0.26f || fabsf(dv) > 1.0f || va < 5.0f) return;
  if (in.baroOk && fabsf(in.climbRate) > 0.4f) return;
  const float r = clampf(in.thrRef > 0.05f ? in.throttle / in.thrRef : in.throttle, 0.0f, 1.5f);
  const float vp = in.propSpeed * maxf(r, 0.05f);
  const float thrust = in.staticThrust * r * r * maxf(0.0f, 1.0f - va / vp);
  const float qS = 0.5f * in.rho * va * va * in.wingArea;
  const float ar = in.wingSpan > 0.0f ? in.wingSpan * in.wingSpan / in.wingArea : 8.0f;
  const float k = 1.0f / (3.14159265f * kOswald * ar);
  const float lift = in.massKg * kG;
  const float climbF = in.baroOk ? in.massKg * kG * in.climbRate / va : 0.0f;
  // thrust - drag = m dV/dt + m g climb / V
  const float cd = clampf((thrust - climbF - in.massKg * dv - k * lift * lift / qS) / qS, 0.01f, 0.25f);
  if (cdLearned_ <= 0.0f) cdLearned_ = in.cd0Air > 0.0f ? in.cd0Air : cd;
  cdLearned_ += (cd - cdLearned_) * clampf(dt / kDragTauS, 0.0f, 1.0f);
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
  const float aNN = P_[AN][AN], aNE = P_[AN][AE], aEE = P_[AE][AE];
  for (int i = 0; i < N; ++i)
    for (int j = 0; j < N; ++j) P_[i][j] = 0.0f;
  P_[AN][AN] = aNN;
  P_[AN][AE] = P_[AE][AN] = aNE;
  P_[AE][AE] = aEE;
  // Started without a ground ring being seeded (a hand launch with no
  // motion before it): seed now from whatever ring there is.
  if (!loc_.seeded() && dlState_ != DL_LOCKED) seedFromRing(in.anchorUp);
  P_[PN][PN] = P_[PE][PE] = sqf(2.0f);
  if (in.airspeedOk && in.airspeed > 2.0f) {
    x_[VA] = in.airspeed;
    P_[VA][VA] = sqf(1.0f);
  } else {
    // The speed tracked along the take-off roll (in.rollSpeed is already 0 in
    // the first airborne step). Starting too slow would be blamed on wind.
    x_[VA] = maxf(maxf(in.rollSpeed, x_[VA]), 5.0f);
    P_[VA][VA] = sqf(3.0f);
  }
  x_[WN] = x_[WE] = 0.0f;
  P_[WN][WN] = P_[WE][WE] = sqf(4.0f);
  P_[A][A] = aInit_ ? sqf(5.0f * kDeg) : sqf(3.0f);
  P_[S][S] = sqf(0.10f);
}

void NavFilter::predict(const NavInputs& in, float dt) {
  // Airspeed model: thrust - drag - gravity (no-op without its parameters).
  float dAdV = 0.0f;
  const float acc = airAccel(in, x_[VA], &dAdV);
  out_.vaDot = acc;
  out_.vaDotOk = acc != 0.0f || dAdV != 0.0f;
  if (acc != 0.0f || dAdV != 0.0f) {
    x_[VA] += acc * dt;
    // Never below ~80% of the stall speed while flying.
    const float vMin = sqrtf(2.0f * in.massKg * kG / (in.rho * in.wingArea * 1.2f));
    x_[VA] = maxf(x_[VA], 0.8f * vMin);
    const float f = 1.0f + dt * clampf(dAdV, -2.0f, 0.5f);
    for (int j = 0; j < N; ++j) {
      P_[VA][j] *= f;
      if (j != VA) P_[j][VA] *= f;
    }
  }
  const float c = cosf(in.pitch);
  const float cN = c * cosf(in.heading), cE = c * sinf(in.heading);
  const float vN = x_[VA] * cN + x_[WN];
  const float vE = x_[VA] * cE + x_[WE];
  x_[PN] += vN * dt;
  x_[PE] += vE * dt;
  flown_m_ += sqrtf(vN * vN + vE * vE) * dt;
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
  // nav_exp bit 1: the thrust-drag model knows nothing of steep banks,
  // pull-ups and throttle slams: let the airspeed wander there.
  if (in.navExp & 1) {
    const float bank = clampf((fabsf(in.roll) - 0.35f) / 0.35f, 0.0f, 1.0f);
    const float pull = clampf((fabsf(in.climbRate) - 2.0f) / 2.0f, 0.0f, 1.0f);
    const float slam = clampf(fabsf(in.throttle - prevThr_) / (dt > 1e-3f ? dt : 1e-3f) / 2.0f, 0.0f, 1.0f);
    const float m = maxf(bank, maxf(pull, slam));
    P_[VA][VA] += sqf(2.0f) * m * dt;
  }
  prevThr_ = in.throttle;
  P_[WN][WN] += sqf(kQWind) * dt;
  P_[WE][WE] += sqf(kQWind) * dt;
  P_[A][A] += sqf(kQAngle) * dt;
  P_[S][S] += sqf(kQScale) * dt;
  // nav_exp bit 2: VIO's scale and heading offset are never known better
  // than about 3 % and 2 deg (honest growth of the position uncertainty).
  if (in.navExp & 2) {
    if (P_[S][S] < sqf(0.03f)) P_[S][S] = sqf(0.03f);
    if (P_[A][A] < sqf(2.0f * kDeg)) P_[A][A] = sqf(2.0f * kDeg);
  }
  conditionP();
}

// Float rounding slowly breaks the covariance's symmetry and can push a
// variance to zero or a correlation past 1 over a long flight. Restore all
// three after every predict and update: P = (P + P^T) / 2, a floor under
// each variance, and |Pij| <= 0.999 sqrt(Pii Pjj).
// True if P is positive definite (Cholesky in float; fine for 9 states).
static bool choleskyOkF(const float P[NavFilter::N][NavFilter::N]) {
  const int n = NavFilter::N;
  float L[NavFilter::N][NavFilter::N];
  for (int i = 0; i < n; ++i)
    for (int j = 0; j <= i; ++j) {
      float acc = P[i][j];
      for (int k = 0; k < j; ++k) acc -= L[i][k] * L[j][k];
      if (i == j) {
        if (!(acc > 0.0f)) return false;
        L[i][i] = sqrtf(acc);
      } else {
        L[i][j] = acc / L[j][j];
      }
    }
  return true;
}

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
  // Still not a valid covariance (strongly linked states such as airspeed
  // and wind, which VIO sees only as their sum, round to a matrix with a
  // negative direction): add a little to the diagonal until it is.
  for (int k = 0; k < 6 && !choleskyOkF(P_); ++k)
    for (int i = 0; i < N; ++i) P_[i][i] += P_[i][i] * 1e-3f * static_cast<float>(1 << (2 * k)) + kPFloor[i];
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
                       float gate, int angleRow, uint16_t only) {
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
  // The innovation covariance must be positive definite. If it is not, P
  // has stopped being a valid covariance (rounding in float): the update
  // would be nonsense and the gate (which only catches large positive
  // values) would let it through, so refuse it.
  float Si[2][2];
  if (m == 1) {
    if (!(Sm[0][0] > 1e-12f)) return false;
    Si[0][0] = 1.0f / Sm[0][0];
  } else {
    const float det = Sm[0][0] * Sm[1][1] - Sm[0][1] * Sm[1][0];
    if (!(Sm[0][0] > 1e-12f) || !(Sm[1][1] > 1e-12f) || !(det > 1e-18f)) return false;
    const float inv = 1.0f / det;  // one division, four multiplies
    Si[0][0] = Sm[1][1] * inv;
    Si[1][1] = Sm[0][0] * inv;
    Si[0][1] = -Sm[0][1] * inv;
    Si[1][0] = -Sm[1][0] * inv;
  }
  float nis = 0.0f;
  for (int r = 0; r < m; ++r)
    for (int q = 0; q < m; ++q) nis += y[r] * Si[r][q] * y[q];
  if (!(nis >= 0.0f)) return false;
  if (gate > 0.0f && nis > gate) return false;
  float K[N][2];
  for (int i = 0; i < N; ++i)
    for (int r = 0; r < m; ++r) {
      float acc = 0.0f;
      for (int q = 0; q < m; ++q) acc += PHt[i][q] * Si[q][r];
      K[i][r] = (only & (1u << i)) ? acc : 0.0f;
    }
  for (int i = 0; i < N; ++i)
    for (int r = 0; r < m; ++r) x_[i] += K[i][r] * y[r];
  x_[A] = wrapPi(x_[A]);
  // Joseph form: P = (I - K H) P (I - K H)^T + K R K^T. It keeps P a valid
  // covariance in float where the short form P - K H P does not.
  float Am[N][N];
  for (int i = 0; i < N; ++i)
    for (int j = 0; j < N; ++j) {
      float acc = (i == j) ? 1.0f : 0.0f;
      for (int r = 0; r < m; ++r) acc -= K[i][r] * H[r][j];
      Am[i][j] = acc;
    }
  float AP[N][N];
  for (int i = 0; i < N; ++i)
    for (int j = 0; j < N; ++j) {
      float acc = 0.0f;
      for (int k = 0; k < N; ++k) acc += Am[i][k] * P_[k][j];
      AP[i][j] = acc;
    }
  for (int i = 0; i < N; ++i)
    for (int j = i; j < N; ++j) {
      float acc = 0.0f;
      for (int k = 0; k < N; ++k) acc += AP[i][k] * Am[j][k];
      for (int r = 0; r < m; ++r) acc += K[i][r] * R[r] * K[j][r];
      P_[i][j] = P_[j][i] = acc;
    }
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
  sd *= kVioCorr;
  const float R[2] = {sd * sd, sd * sd};
  const float z[2] = {v.vel[0], v.vel[1]};
  // The scale is counted as uncertain here but not moved: the camera's speed
  // against a thrust and drag model that is itself being learned says nothing
  // about it. Climbs (barometer) and ranges to the dongle do.
  if (update(2, z, hx, H, R, 16.0f, -1, static_cast<uint16_t>(0xFFFFu & ~(1u << S)))) {
    lastVioMs_ = in.nowUs / 1000u;
    consecRejects_ = 0;
  } else {
    ++out_.rejects;
    if (++consecRejects_ > 25) {
      // VIO and the filter disagree for over a second: trust neither the
      // heading link nor the speeds; let the next frames re-learn them.
      consecRejects_ = 0;
      ++out_.relearns;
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
  const float sx = maxf(f.sd, 0.15f), sy = maxf(f.sd_y, 0.1f);
  const float R[2] = {sx * sx, sy * sy};
  const float z[2] = {f.pos[0], f.pos[1]};
  // One fix after another makes the filter far too sure of itself: their
  // errors are alike, and shrink as the runway comes nearer. So the position
  // is never taken as known better than the fix in hand: the last ones, the
  // best, count most.
  const float u[2][2] = {{ca, sa}, {-sa, ca}};
  for (int k = 0; k < 2; ++k) {
    const float a = u[k][0], b = u[k][1], have = a * a * P_[PN][PN] + 2.0f * a * b * P_[PN][PE] + b * b * P_[PE][PE];
    const float add = 3.0f * R[k] - have;
    if (add <= 0.0f) continue;
    P_[PN][PN] += add * a * a;
    P_[PN][PE] += add * a * b;
    P_[PE][PN] += add * a * b;
    P_[PE][PE] += add * b * b;
  }
  const float wasN = x_[PN], wasE = x_[PE];
  update(2, z, hx, H, R, 0.0f);
  // The stored track moves along: a fix taken before this one arrived, still
  // on its way, must not be answered with the same correction again.
  const float cN = x_[PN] - wasN, cE = x_[PE] - wasE;
  for (int k = 0; k < histCount_; ++k) {
    Hist& q = hist_[(histHead_ - 1 - k + kHist) % kHist];
    q.pN += cN;
    q.pE += cE;
  }
}

// Where the plane was at time t (for a late measurement): the stored
// position then, moved by any correction made since it was stored.
bool NavFilter::posAt(uint32_t t, float* pN, float* pE, float* h) const {
  if (histCount_ == 0) return false;
  const Hist& latest = hist_[(histHead_ - 1 + kHist) % kHist];
  const float cN = x_[PN] - latest.pN, cE = x_[PE] - latest.pE;
  Hist hf;
  if (tdiff(t, latest.t) >= 0) {
    *pN = x_[PN];
    *pE = x_[PE];
    *h = -1e9f;
    return true;
  }
  if (histAt(t, &hf) && tdiff(t, hist_[(histHead_ - histCount_ + kHist) % kHist].t) >= 0) {
    *pN = hf.pN + cN;
    *pE = hf.pE + cE;
    *h = -1e9f;  // caller uses the current height (less than 0.7 s ago)
    return true;
  }
  int best = -1;
  int32_t bestAbs = 0x7FFFFFFF;
  for (int k = 0; k < hist2Count_; ++k) {
    const int i = (hist2Head_ - 1 - k + kHist2) % kHist2;
    int32_t d = tdiff(t, hist2_[i].t);
    if (d < 0) d = -d;
    if (d < bestAbs) { bestAbs = d; best = i; }
  }
  if (best < 0 || bestAbs > 150000) return false;
  *pN = hist2_[best].pN + cN;
  *pE = hist2_[best].pE + cE;
  *h = hist2_[best].h;
  return true;
}

uint8_t NavFilter::processRange(const RangeMeas& r, const NavInputs& in, float* cN, float* cE, float* dzOut) {
  // On the ground: FTM goes into the ground ring while it is being measured.
  if (!air_) return (r.kind == 1 && dlState_ == DL_GROUND) ? REC_USED : REC_UNUSED;
  const int32_t age = tdiff(in.nowUs, r.t_us);
  if (age > 12000000 || age < -200000) return REC_UNUSED;
  float pN, pE, h;
  if (!posAt(r.t_us, &pN, &pE, &h)) return REC_UNUSED;
  if (h < -1e8f) h = in.height;
  *cN = pN;
  *cE = pE;
  *dzOut = in.heightOk ? h - in.anchorUp : 0.0f;
  // Not located yet: the ranges go to the candidate dongle positions.
  if (dlState_ != DL_LOCKED) {
    bankRange(r, in, pN, pE, h);
    return REC_USED;
  }
  const float dN = pN - x_[AN], dE = pE - x_[AE];
  // Height of the plane above the dongle's antenna: the barometer's height
  // above take-off minus the antenna height. Without it, assume level with a
  // wide uncertainty.
  const float dz = in.heightOk ? h - in.anchorUp : 0.0f;
  const float dzVar = in.heightOk ? sqf(0.6f) : sqf(6.0f);
  const float rs = maxf(sqrtf(dN * dN + dE * dE + dz * dz), 0.5f);
  dzLast_ = dz;
  float H[1][N];
  memset(H, 0, sizeof(H));
  float z[1], hx[1], Rv[1];
  const float n = in.rssiExp > 0.5f ? in.rssiExp : 2.2f;
  // A weak RSSI or a lost link says only "at least this far": a one-sided
  // update, made only when the estimate is closer than that.
  float atLeast = -1.0f;
  if (r.kind == 3) atLeast = r.range;
  else if (r.kind == 2 && r.edgeDbm < 0.0f && r.rssi < r.edgeDbm)
    atLeast = 0.8f * powf(10.0f, (in.rssiP0 - r.rssi) / (10.0f * n));
  if (atLeast > 0.0f) {
    if (rs >= atLeast) return REC_USED;   // already at least that far: agrees
    z[0] = atLeast;
    hx[0] = rs;
    H[0][PN] = dN / rs;
    H[0][PE] = dE / rs;
    H[0][AN] = -dN / rs;
    H[0][AE] = -dE / rs;
    Rv[0] = sqf(0.2f * atLeast);
    // Position (and the dongle) only: a bound says where the plane is not,
    // nothing about the wind or the airspeed. Letting it move the wind once
    // turned a wrong bearing into a 15 m/s "wind" that froze the estimate
    // while the plane flew away from home.
    const float wasN = x_[PN], wasE = x_[PE];
    const bool took = update(1, z, hx, H, Rv, 0.0f, -1, (1u << PN) | (1u << PE) | (1u << AN) | (1u << AE));
    offN_ += x_[PN] - wasN;
    offE_ += x_[PE] - wasE;
    if (took) {
      lastRangeMs_ = in.nowUs / 1000u;
      out_.range = atLeast;
      out_.rangeSrc = 3;
      return REC_USED;
    }
    return REC_REJECTED;
  }
  if (r.kind == 1) {
    dlMovedNow_ = false;
    if (checking_) checkRange(r, in, pN - offN_, pE - offE_, dz, dzVar);
    if (dlMovedNow_) {
      // The check just moved the dongle: this range has been used.
      lastRangeMs_ = lastFtmMs_ = in.nowUs / 1000u;
      return REC_USED;
    }
    // The re-check fit (VIO only: without VIO the path itself is what drifts).
    if (!checking_) {
      const uint32_t nowMs = in.nowUs / 1000u;
      if (in.dlFit >= 1 && !besideLock_ && lastVioMs_ != kNever && nowMs - lastVioMs_ < 2000u) {
        const float pathVar = sqf(0.015f * sqrtf(pN * pN + pE * pE));
        ringFitStep(in, r.t_us * 1e-6f, pN, pE, dz, r.range,
                    sqrtf(sqf(ftmSd(r, dz)) + 0.5f * (P_[PN][PN] + P_[PE][PE]) + pathVar),
                    sqrtf(maxf(sqf(r.range) - dz * dz, 0.0f)));
      }
    }
    z[0] = r.range;
    hx[0] = rs;
    H[0][PN] = dN / rs;
    H[0][PE] = dE / rs;
    H[0][AN] = -dN / rs;
    H[0][AE] = -dE / rs;
    // nav_exp bit 4: the path from the take-off point scales with VIO's
    // scale, so a range also says something about it.
    if ((in.navExp & 4) && x_[S] > 0.3f) H[0][S] = (dN * pN + dE * pE) / (rs * x_[S]);
    // The FTM noise has a floor (reflections, calibration: measured per
    // channel width on the bench) that averaging does not remove; near
    // overhead the height error shows up in the range.
    Rv[0] = sqf(ftmSd(r, dz)) + sqf(dz / rs) * dzVar;
  } else {
    // RSSI = P0 - 10 n log10(range): about +-5 dB, worse in a bank (the
    // antennas turn away from each other).
    z[0] = r.rssi;
    hx[0] = in.rssiP0 - 10.0f * n * log10f(rs);
    const float dh = -10.0f * n / (2.302585f * rs);
    H[0][PN] = dh * dN / rs;
    H[0][PE] = dh * dE / rs;
    H[0][AN] = -dh * dN / rs;
    H[0][AE] = -dh * dE / rs;
    const float sdDb = 5.0f * (1.0f + fabsf(in.roll) / 0.5f);
    // The median spans ~1.5 s of flight: +-0.75 s of movement, which close
    // in is many dB.
    const float moveDb = dh * maxf(x_[VA], 5.0f) * 0.75f;
    Rv[0] = sdDb * sdDb + moveDb * moveDb;
  }
  // Normalised residual of an FTM range (for the re-check).
  float nis = 0.0f;
  if (r.kind == 1) {
    float S = Rv[0];
    for (int i = 0; i < N; ++i)
      for (int j = 0; j < N; ++j) S += H[0][i] * P_[i][j] * H[0][j];
    nis = S > 1e-9f ? sqf(z[0] - hx[0]) / S : 0.0f;
  }
  const float wasN = x_[PN], wasE = x_[PE];
  const bool took = update(1, z, hx, H, Rv, 9.0f);
  offN_ += x_[PN] - wasN;
  offE_ += x_[PE] - wasE;
  if (took) {
    rangeRejectRun_[r.kind == 1 ? 0 : 1] = 0;
    if (r.kind == 1) {
      // Ranges accepted but fitting badly for a while: the same re-check
      // as a run of rejections.
      // (With VIO only: the path is measured, so ranges that keep fitting
      // badly mean the lock is wrong. Without VIO loose fits are normal
      // dead reckoning, handled by the rejections below.)
      nisEw_ += (minf(nis, 25.0f) - nisEw_) * 0.2f;
      if (fitRun_ < 255) ++fitRun_;
      if (sinceStage_ < 255) ++sinceStage_;
      const uint32_t nowMs = in.nowUs / 1000u;
      const bool vioGood = lastVioMs_ != kNever && nowMs - lastVioMs_ < 2000u;
      if (vioGood && sinceStage_ >= 10 && nisEw_ > 6.0f) {
        nisEw_ = 1.0f;
        sinceStage_ = 0;
        // (Located from a ring beside the take-off point: the dongle was
        // measured; the rejections below handle the plane's own drift.)
        if (!besideLock_ && !checking_) {
          startCheck(pN, pE, sqrtf(maxf(sqf(r.range) - dz * dz, 0.0f)));
          offN_ = x_[PN] - wasN;  // (this range has already moved the plane)
          offE_ = x_[PE] - wasE;
        }
      }
    }
    lastRangeMs_ = in.nowUs / 1000u;
    if (r.kind == 1) lastFtmMs_ = lastRangeMs_;
    out_.range = r.kind == 1 ? r.range : powf(10.0f, (in.rssiP0 - r.rssi) / (10.0f * n));
    out_.rangeSrc = r.kind;
    return REC_USED;
  }
  ++out_.rangeRejects;
  if (r.kind == 1) fitRun_ = 0;
  // Several in a row: the estimate has drifted further than it believes
  // (long dead reckoning). Widen the position uncertainty to the size of
  // the disagreement and take the measurement.
  uint8_t& run = rangeRejectRun_[r.kind == 1 ? 0 : 1];
  if (++run >= (r.kind == 1 ? 4 : 8)) {
    run = 0;
    const float y = (r.kind == 1) ? (z[0] - hx[0]) : (z[0] - hx[0]) / maxf(fabsf(H[0][PN]) + fabsf(H[0][PE]), 1e-3f);
    // Either the plane's own estimate has drifted further than it believes
    // (dead reckoning, VIO scale or heading, wind) or the lock is wrong.
    // The plane is corrected (widened below, and the range taken) and the
    // lock kept; a second search behind it says which it was. Without VIO
    // that search starts the second time within a minute: loose fits are
    // normal dead reckoning.
    if (r.kind == 1) {
      const uint32_t nowMs = in.nowUs / 1000u;
      const bool vioGood = lastVioMs_ != kNever && nowMs - lastVioMs_ < 2000u;
      if (!besideLock_ && (vioGood || (stage1Ms_ != 0 && nowMs - stage1Ms_ < 60000u)))
        startCheck(pN, pE, sqrtf(maxf(sqf(r.range) - dz * dz, 0.0f)));
      stage1Ms_ = nowMs ? nowMs : 1;
      sinceStage_ = 0;
    }
    // Widen along the line of sight only: a range says nothing about the
    // other direction, and widening that too lets a range taken near the
    // dongle swing the estimate sideways.
    {
      const float hN = dN, hE = dE, hh = sqrtf(hN * hN + hE * hE);
      const float uN = hh > 1.0f ? hN / hh : 0.7071f, uE = hh > 1.0f ? hE / hh : 0.7071f;
      P_[PN][PN] += y * y * uN * uN + 1.0f;
      P_[PE][PE] += y * y * uE * uE + 1.0f;
      P_[PN][PE] += y * y * uN * uE;
      P_[PE][PN] = P_[PN][PE];
    }
    conditionP();
    const bool took2 = update(1, z, hx, H, Rv, 0.0f);
    offN_ += x_[PN] - wasN;
    offE_ += x_[PE] - wasE;
    if (took2) {
      lastRangeMs_ = in.nowUs / 1000u;
      if (r.kind == 1) lastFtmMs_ = lastRangeMs_;
      out_.range = r.kind == 1 ? r.range : powf(10.0f, (in.rssiP0 - r.rssi) / (10.0f * n));
      out_.rangeSrc = r.kind;
      return REC_USED;
    }
  }
  return REC_REJECTED;
}

// The FTM ring fit (ring_fit.h): every FTM ring before the lock goes in;
// the fit starts from the locator's leading cluster. With dl_fit 2 and VIO
// it locks the dongle early when the geometry is good and the locator
// agrees: error under max(dl_fit_sd_m, dl_fit_frac x range), the mirror
// ruled out by dl_fit_mirror, residuals consistent (chi2/dof <= 3), and the
// leading cluster (>= 60 % of the weight) within the fit's 3 sigma + 5 m.
// The lock itself is the leading cluster's, as with the usual rule.
// After the lock (with VIO) the fit goes on with fresh rings, starting
// from the located dongle: a re-check. A fit that passes the same tests but
// lies more than its 3 sigma + 10 m from the located dongle for 10 s in a
// row (dl_fit 2) starts a check of the lock (startCheck).
// The solve is split over two control cycles (~1 ms each on the ESP32-S3
// with 40 rings): begin() here, finish() at the start of the next step().
void NavFilter::ringFitStep(const NavInputs& in, float tS, float pN, float pE, float dz, float range, float sd,
                            float horiz) {
  if (fit_.pending()) {
    // Two FTM ranges in one cycle (rare): finish the first now.
    const bool was = searching();
    ringFitFinish(in);
    if (searching() != was) return;
  }
  fit_.add(tS, pN, pE, dz, range, sd);
  fitPN_ = pN;
  fitPE_ = pE;
  fitHoriz_ = horiz;
  if (!searching()) {
    fit_.begin(x_[AN], x_[AE]);
  } else {
    const DongleLocator::Summary s = loc_.summary();
    fit_.begin(s.mN, s.mE);
  }
}

void NavFilter::ringFitFinish(const NavInputs& in) {
  const RingFit::Result f = fit_.finish();
  const uint32_t nowMs = in.nowUs / 1000u;
  const bool vioNow = lastVioMs_ != kNever && nowMs - lastVioMs_ < 2000u;
  const bool locked = !searching();
  if (!f.ok) {
    if (locked) {
      out_.fitCheck = 0;
      fitDisMs_ = 0;
    }
    return;
  }
  out_.fitOk = 1;
  out_.fitN = f.aN;
  out_.fitE = f.aE;
  out_.fitCNN = f.cNN;
  out_.fitCNE = f.cNE;
  out_.fitCEE = f.cEE;
  out_.fitSd = f.sdMax;
  out_.fitMirror = f.mirror;
  out_.fitBias = f.bias;
  out_.fitPathW = f.pathWidth;
  out_.fitUsed = f.used;
  const float lim = maxf(in.dlFitSd, in.dlFitFrac * fitHoriz_);
  const bool good = f.sdMax <= lim && f.mirror >= in.dlFitMirror && f.chi2 <= 3.0f * maxf(f.dof, 1.0f);
  if (locked) {
    // The re-check.
    if (!good || !vioNow) {
      out_.fitCheck = 0;
      fitDisMs_ = 0;
      return;
    }
    const float d = sqrtf(sqf(f.aN - x_[AN]) + sqf(f.aE - x_[AE]));
    if (d <= 3.0f * f.sdMax + 10.0f) {
      out_.fitCheck = 1;
      fitDisMs_ = 0;
      return;
    }
    out_.fitCheck = 2;
    if (fitDisMs_ == 0) fitDisMs_ = nowMs ? nowMs : 1;
    if (in.dlFit >= 2 && !besideLock_ && nowMs - fitDisMs_ >= 10000u) {
      if (fitReopens_ < 255) ++fitReopens_;
      out_.fitReopens = fitReopens_;
      startCheck(fitPN_, fitPE_, fitHoriz_);
    }
    return;
  }
  if (in.dlFit < 2 || !vioNow || !good) return;
  const DongleLocator::Summary s = loc_.summary();
  if (s.leadW < 0.6f) return;
  if (sqrtf(sqf(s.mN - f.aN) + sqf(s.mE - f.aE)) > 3.0f * f.sdMax + 5.0f) return;
  float m[4], C[4][4];
  loc_.clusterMoment(m, C);
  const bool first = !checking_;
  settle(m, C, in.nowUs * 1e-6f - loc_.seedT());
  if (first) out_.fitLocked = 1;
  fit_.reset();
}

// Without VIO a lock can take the mirror image of the dongle across the
// path: the candidates carry their own wind, and a wrong wind with the
// mirrored dongle fits the same ranges. The ring fit (on the dead-reckoned
// path, no wind) is a second opinion: when it is clear (error <= 10 m) and
// puts the dongle on the other side, more than its 3 sigma + 30 m from the
// leading cluster (both relative to the plane, the cluster's after its wind
// correction), the lock waits.
bool NavFilter::fitVetoes(const float m[4], float tau, float pN, float pE, bool vioNow) const {
  if (vioNow || !out_.fitOk || out_.fitSd > 10.0f) return false;
  tau = maxf(tau, 0.0f);
  const float lN = m[0] - (pN + m[2] * tau), lE = m[1] - (pE + m[3] * tau);
  const float fN = out_.fitN - pN, fE = out_.fitE - pE;
  return sqrtf(sqf(lN - fN) + sqf(lE - fE)) > 3.0f * out_.fitSd + 30.0f;
}

// Candidate dongle positions (before the lock): FTM ranges update and
// weigh them; weak-signal bounds and RSSI only nudge the weights, at most
// every 2 s and by a capped amount.
void NavFilter::bankRange(const RangeMeas& r, const NavInputs& in, float pN, float pE, float h) {
  const uint32_t nowMs = in.nowUs / 1000u;
  const float dz = in.heightOk ? h - in.anchorUp : 0.0f;
  const float dzVar = in.heightOk ? sqf(0.6f) : sqf(6.0f);
  dzLast_ = dz;
  const float n = in.rssiExp > 0.5f ? in.rssiExp : 2.2f;
  const float tS = r.t_us * 1e-6f;
  // The plane's position uncertainty along the line of sight. Without VIO
  // most of the filter's own uncertainty is the wind, which the candidates
  // carry themselves: at most 3 m of it. With VIO all of it. Either way
  // plus the path's shape error, 1.5 % of the distance from the take-off
  // point (VIO scale, heading reference): ranges taken far out, where the
  // path is least sure, count for less.
  const bool vioNow = lastVioMs_ != kNever && nowMs - lastVioMs_ < 2000u;
  const float pmax = maxf(P_[PN][PN], P_[PE][PE]);
  const float f = (!vioNow && pmax > 9.0f) ? 9.0f / pmax : 1.0f;
  const float pathVar = sqf(0.015f * sqrtf(pN * pN + pE * pE));
  const float windSd = sqrtf(maxf(P_[WN][WN], P_[WE][WE]));
  if (r.kind == 1) {
    const float sdr = ftmSd(r, dz);
    const float horiz = sqrtf(maxf(sqf(r.range) - dz * dz, 0.0f));
    if (!loc_.seeded()) {
      // No ground ring: a ring round where the plane is now.
      loc_.seedRing(pN, pE, horiz, maxf(sdr, 2.0f) + sqrtf(f * (P_[PN][PN] + P_[PE][PE])), windSd, tS);
      dlState_ = DL_ACQUIRE;
      flown_m_ = 0.0f;
      fit_.reset();
    }
    if (vioNow) loc_.windHint(0.5f);
    loc_.ftm(tS, pN, pE, f * P_[PN][PN] + pathVar, f * P_[PN][PE], f * P_[PE][PE] + pathVar, dz, dzVar, r.range, sdr,
             vioNow ? 0.98f : 1.0f);
    if (loc_.allInconsistent()) {
      // Every candidate disagrees: seed again round the plane.
      loc_.seedRing(pN, pE, horiz, maxf(sdr, 3.0f), windSd, tS);
      flown_m_ = 0.0f;
      fit_.reset();
      loc_.ringPrior(r0_, sqrtf(sqf(sd0_) + P_[PN][PN] + P_[PE][PE]));
      if (rechecks_ < 255) ++rechecks_;
    }
    float m[4], C[4][4];
    if (loc_.lockable(horiz, m, C) && !fitVetoes(m, in.nowUs * 1e-6f - loc_.seedT(), pN, pE, vioNow)) {
      lockDongle(m, C, in.nowUs * 1e-6f - loc_.seedT());
      fit_.reset();
      return;
    }
    if (in.dlFit >= 1) ringFitStep(in, tS, pN, pE, dz, r.range, sqrtf(sqf(sdr) + 0.5f * f * (P_[PN][PN] + P_[PE][PE]) + pathVar),
                                   horiz);
    return;
  }
  if (!loc_.seeded()) return;
  if (in.rssiBank == 0) {
    if (softMs_ != 0 && nowMs - softMs_ < 2000u) return;
    softMs_ = nowMs ? nowMs : 1;
  }
  const bool full = in.rssiBank >= 2;
  float least = -1.0f;
  if (r.kind == 3) least = r.range;
  else if (r.kind == 2 && r.edgeDbm < 0.0f && r.rssi < r.edgeDbm)
    least = 0.8f * powf(10.0f, (in.rssiP0 - r.rssi) / (10.0f * n));
  if (least > 0.0f) {
    loc_.atLeast(tS, pN, pE, dz, least);
  } else if (r.kind == 2) {
    const float range = powf(10.0f, (in.rssiP0 - r.rssi) / (10.0f * n));
    const float sdDb = 5.0f * (1.0f + fabsf(in.roll) / 0.5f);
    loc_.rssi(tS, pN, pE, dz, range, sdDb * 2.302585f / (10.0f * n), full);
  }
}

// Located: the dongle becomes two states, and the wind correction found
// with it moves the wind and the position (the path drifted by that wind
// for tau seconds since the candidates were seeded).
void NavFilter::lockDongle(const float m[4], const float C[4][4], float tau) {
  tau = maxf(tau, 0.0f);
  const bool vioGood = lastVioMs_ != kNever && lastUs_ / 1000u - lastVioMs_ < 2000u;
  if (vioGood) {
    // VIO measured the path: only the dongle is new.
    for (int i = 0; i < N; ++i) P_[AN][i] = P_[i][AN] = P_[AE][i] = P_[i][AE] = 0.0f;
    x_[AN] = m[0];
    x_[AE] = m[1];
    P_[AN][AN] = 1.5f * C[0][0] + 1.0f;
    P_[AE][AE] = 1.5f * C[1][1] + 1.0f;
    P_[AN][AE] = P_[AE][AN] = 1.5f * C[0][1];
  } else {
    const float ppN = minf(P_[PN][PN], 64.0f), ppE = minf(P_[PE][PE], 64.0f);
    const int idx[4] = {AN, AE, WN, WE};
    for (int k = 0; k < 4; ++k)
      for (int i = 0; i < N; ++i) P_[idx[k]][i] = P_[i][idx[k]] = 0.0f;
    for (int i = 0; i < N; ++i) P_[PN][i] = P_[i][PN] = P_[PE][i] = P_[i][PE] = 0.0f;
    x_[AN] = m[0];
    x_[AE] = m[1];
    x_[WN] += m[2];
    x_[WE] += m[3];
    x_[PN] += m[2] * tau;
    x_[PE] += m[3] * tau;
    // A little wider than the cluster: its link to the plane's own estimate
    // (the same path was used to find it) is not carried over in full.
    float Cw[4][4];
    for (int r = 0; r < 4; ++r)
      for (int q = 0; q < 4; ++q) Cw[r][q] = 1.5f * C[r][q];
    Cw[0][0] += 1.0f;
    Cw[1][1] += 1.0f;
    Cw[2][2] += 0.01f;
    Cw[3][3] += 0.01f;
    for (int r = 0; r < 4; ++r)
      for (int q = 0; q < 4; ++q) P_[idx[r]][idx[q]] = Cw[r][q];
    // p = p_nav + w tau: its covariance and its link to the dongle and wind.
    const int pos[2] = {PN, PE};
    for (int a = 0; a < 2; ++a) {
      for (int b = 0; b < 2; ++b) P_[pos[a]][pos[b]] = tau * tau * Cw[2 + a][2 + b];
      for (int k = 0; k < 4; ++k) P_[pos[a]][idx[k]] = P_[idx[k]][pos[a]] = tau * Cw[2 + a][k];
    }
    P_[PN][PN] += ppN;
    P_[PE][PE] += ppE;
  }
  dlState_ = DL_LOCKED;
  fitDisMs_ = 0;
  out_.fitCheck = 0;
  stage1Ms_ = 0;
  nisEw_ = 1.0f;
  sinceStage_ = 0;
  rangeRejectRun_[0] = rangeRejectRun_[1] = 0;
  conditionP();
}

// The lock is doubted: a second search behind it, on candidates round the
// plane at the measured distance, the old lock among them, weighed against
// the ground ring. The lock stays in use meanwhile and goes on correcting
// the plane. The search must not see those corrections (with a wrong lock
// they bend the path it relies on), so it works on the path without them:
// (pN, pE) is the plane's estimate less what the ranges have moved it since
// (offN_, offE_).
void NavFilter::startCheck(float pN, float pE, float horiz) {
  if (checking_) return;
  checking_ = true;
  checkMs_ = lastUs_ / 1000u;
  fitRun_ = 0;
  offN_ = offE_ = 0.0f;
  chkNN_ = P_[PN][PN];
  chkNE_ = P_[PN][PE];
  chkEE_ = P_[PE][PE];
  fit_.reset();
  out_.fitOk = 0;
  out_.fitCheck = 0;
  fitDisMs_ = 0;
  loc_.seedRing(pN, pE, horiz, 3.0f + sqrtf(chkNN_ + chkEE_), sqrtf(maxf(P_[WN][WN], P_[WE][WE])), lastUs_ * 1e-6f);
  flown_m_ = 0.0f;
  // Without VIO the lock stays the favourite (x3: the plane's own estimate
  // is as likely to be wrong); with VIO it is just one candidate.
  const bool vioGood = lastVioMs_ != kNever && lastUs_ / 1000u - lastVioMs_ < 2000u;
  loc_.addCandidate(x_[AN], x_[AE], maxf(sqrtf(P_[AN][AN] + P_[AE][AE]), 3.0f), vioGood ? 0.0f : 1.1f);
  loc_.ringPrior(r0_, sqrtf(sqf(sd0_) + chkNN_ + chkEE_));
  if (rechecks_ < 255) ++rechecks_;
}

void NavFilter::endCheck() {
  checking_ = false;
  offN_ = offE_ = 0.0f;
  loc_.reset();
  fit_.reset();
  out_.fitOk = 0;
  out_.fitCheck = 0;
  fitDisMs_ = 0;
  nisEw_ = 1.0f;
  sinceStage_ = 0;
}

// One FTM range for the search behind the lock, the plane at (pN, pE) on
// the path without the lock's corrections.
void NavFilter::checkRange(const RangeMeas& r, const NavInputs& in, float pN, float pE, float dz, float dzVar) {
  const uint32_t nowMs = in.nowUs / 1000u;
  const float tS = r.t_us * 1e-6f;
  const bool vioNow = lastVioMs_ != kNever && nowMs - lastVioMs_ < 2000u;
  const float pmax = maxf(chkNN_, chkEE_);
  const float f = (!vioNow && pmax > 9.0f) ? 9.0f / pmax : 1.0f;
  const float pathVar = sqf(0.015f * sqrtf(pN * pN + pE * pE));
  const float sdr = ftmSd(r, dz);
  const float horiz = sqrtf(maxf(sqf(r.range) - dz * dz, 0.0f));
  if (vioNow) loc_.windHint(0.5f);
  loc_.ftm(tS, pN, pE, f * chkNN_ + pathVar, f * chkNE_, f * chkEE_ + pathVar, dz, dzVar, r.range, sdr,
           vioNow ? 0.98f : 1.0f);
  if (loc_.allInconsistent()) {
    loc_.seedRing(pN, pE, horiz, maxf(sdr, 3.0f), sqrtf(maxf(P_[WN][WN], P_[WE][WE])), tS);
    fit_.reset();
    loc_.ringPrior(r0_, sqrtf(sqf(sd0_) + chkNN_ + chkEE_));
  }
  if (nowMs - checkMs_ >= kCheckMs && fitRun_ >= kCheckRun && nisEw_ < 2.0f) {
    // Not settled (as a rule no turn to tell the two sides apart), but the
    // corrected plane and the lock have agreed with every range for a while.
    const DongleLocator::Summary s = loc_.summary();
    const float rel = sqrtf(sqf((s.mN - (x_[PN] - offN_)) - (x_[AN] - x_[PN])) + sqf((s.mE - (x_[PE] - offE_)) - (x_[AE] - x_[PE])));
    if (s.leadW < 0.6f || rel <= 2.0f * kCheckRelM) {
      endCheck();
      return;
    }
  }
  float m[4], C[4][4];
  if (loc_.lockable(horiz, m, C) && !fitVetoes(m, in.nowUs * 1e-6f - loc_.seedT(), pN, pE, vioNow)) {
    settle(m, C, in.nowUs * 1e-6f - loc_.seedT());
    return;
  }
  if (in.dlFit >= 1)
    ringFitStep(in, tS, pN, pE, dz, r.range, sqrtf(sqf(sdr) + 0.5f * f * (chkNN_ + chkEE_) + pathVar), horiz);
}

// The search has settled. Before the first lock: that is the lock. Behind a
// lock: compare where each puts the dongle as seen from the plane (what
// flying to it and the no-fly areas depend on), and where on the ground.
// Close enough: the plane had drifted and has been corrected; the lock is
// kept. Clearly different: the lock was wrong; its corrections to the plane
// are taken back and the dongle moves.
void NavFilter::settle(const float m[4], const float C[4][4], float tau) {
  if (!checking_) {
    lockDongle(m, C, tau);
    return;
  }
  const bool vioGood = lastVioMs_ != kNever && lastUs_ / 1000u - lastVioMs_ < 2000u;
  const float t = vioGood ? 0.0f : maxf(tau, 0.0f);
  const float sN = x_[PN] - offN_ + m[2] * t, sE = x_[PE] - offE_ + m[3] * t;
  const float rel = sqrtf(sqf((m[0] - sN) - (x_[AN] - x_[PN])) + sqf((m[1] - sE) - (x_[AE] - x_[PE])));
  const float apart = sqrtf(sqf(m[0] - x_[AN]) + sqf(m[1] - x_[AE]));
  if (rel <= kCheckRelM && apart <= kCheckApartM) {
    endCheck();
    return;
  }
  x_[PN] -= offN_;
  x_[PE] -= offE_;
  P_[PN][PN] = maxf(P_[PN][PN], chkNN_);
  P_[PE][PE] = maxf(P_[PE][PE], chkEE_);
  endCheck();
  lockDongle(m, C, tau);
  dlMovedNow_ = true;
  if (out_.dlMoves < 255) ++out_.dlMoves;
  out_.dlMovedM = apart;
}

namespace {
// Median and robust spread of the ground ranges (horizontal).
bool ringStats(const float* r, int n, float up, float* med, float* sd) {
  if (n <= 0) return false;
  float s[8];
  for (int i = 0; i < n; ++i) s[i] = sqrtf(maxf(r[i] * r[i] - up * up, 0.0f));
  for (int i = 1; i < n; ++i) {
    const float x = s[i];
    int j = i - 1;
    while (j >= 0 && s[j] > x) { s[j + 1] = s[j]; --j; }
    s[j + 1] = x;
  }
  *med = (n & 1) ? s[n / 2] : 0.5f * (s[n / 2 - 1] + s[n / 2]);
  float d[8];
  for (int i = 0; i < n; ++i) d[i] = fabsf(s[i] - *med);
  for (int i = 1; i < n; ++i) {
    const float x = d[i];
    int j = i - 1;
    while (j >= 0 && d[j] > x) { d[j + 1] = d[j]; --j; }
    d[j + 1] = x;
  }
  const float mad = (n & 1) ? d[n / 2] : 0.5f * (d[n / 2 - 1] + d[n / 2]);
  // Ground-level FTM sees strong reflections: never better than 2 m.
  *sd = n >= 3 ? maxf(2.0f, 1.48f * mad) : 3.0f;
  return true;
}
}  // namespace

// While the plane sits still on the ground: FTM ranges give the ring the
// dongle is on, round the take-off point. Anything measured while the plane
// moved (or up to 4.5 s before: a session lasts up to 8 s) is dropped, and
// any movement clears what was gathered.
void NavFilter::groundRing(const NavInputs& in) {
  if (!in.still) {
    ringN_ = 0;
    lastMoveUs_ = in.nowUs;
    moveSeen_ = true;
    return;
  }
  for (int i = 0; i < rangeN_; ++i) {
    const RangeMeas& q = rangeQ_[i];
    if (q.kind != 1 || q.range <= 0.0f) continue;
    if (moveSeen_ && tdiff(q.t_us, lastMoveUs_) < 4500000) continue;
    if (ringN_ == 8) {
      for (int k = 1; k < 8; ++k) { ringT_[k - 1] = ringT_[k]; ringR_[k - 1] = ringR_[k]; }
      --ringN_;
    }
    ringT_[ringN_] = q.t_us * 1e-6f;
    ringR_[ringN_] = q.range;
    ++ringN_;
  }
  // Only the last 90 s.
  const float now = in.nowUs * 1e-6f;
  while (ringN_ > 0 && now - ringT_[0] > 90.0f) {
    for (int k = 1; k < ringN_; ++k) { ringT_[k - 1] = ringT_[k]; ringR_[k - 1] = ringR_[k]; }
    --ringN_;
  }
}

void NavFilter::seedFromRing(float anchorUp) {
  float med, sd;
  if (!ringStats(ringR_, ringN_, anchorUp, &med, &sd)) return;  // first range in the air will seed
  r0_ = med;
  sd0_ = sd;
  // Measured right beside the take-off point (ring + 1 sigma under 6 m):
  // there is no bearing to find; located now, with that uncertainty.
  if (med + sd < 6.0f) {
    loc_.reset();
    for (int i = 0; i < N; ++i) P_[AN][i] = P_[i][AN] = P_[AE][i] = P_[i][AE] = 0.0f;
    x_[AN] = x_[AE] = 0.0f;
    P_[AN][AN] = P_[AE][AE] = sqf(med + sd);
    dlState_ = DL_LOCKED;
    besideLock_ = true;
    ringN_ = 0;
    return;
  }
  // Wind correction allowed: small with VIO (it measures the path), the
  // full unknown wind without.
  const bool vio = lastVioMs_ != kNever && lastUs_ / 1000u - lastVioMs_ < 2000u;
  loc_.seedRing(0.0f, 0.0f, med, sd, vio ? 0.7f : 4.0f, lastUs_ * 1e-6f);
  flown_m_ = 0.0f;
  dlState_ = DL_ACQUIRE;
  ringN_ = 0;  // used for this flight
}

// The latest measured range, used or not (shown on the ground, and the home
// check): FTM first, signal strength only when FTM has been quiet for 3 s.
void NavFilter::noteMeas(const RangeMeas& q, const NavInputs& in, uint32_t nowMs) {
  const float n = in.rssiExp > 0.5f ? in.rssiExp : 2.2f;
  const bool ftmMeasRecent = lastFtmMeasMs_ != kNever && nowMs - lastFtmMeasMs_ < 3000u;
  if (q.kind != 1 && ftmMeasRecent) return;
  out_.measRange = q.kind == 2 ? powf(10.0f, (in.rssiP0 - q.rssi) / (10.0f * n)) : q.range;
  out_.measSrc = (q.kind == 2 && q.edgeDbm < 0.0f && q.rssi < q.edgeDbm) ? 3 : q.kind;
  lastMeasMs_ = nowMs;
  if (q.kind == 1) lastFtmMeasMs_ = nowMs;
}

void NavFilter::step(const NavInputs& in) {
  if (!in.armed) {
    groundRing(in);
    // Ranges on the ground are shown too (kept across the reset below),
    // centred on the plane where it sits (the next take-off point). FTM
    // ranges taken while still go into the ground ring.
    {
      const float dz = in.heightOk ? in.height - in.anchorUp : -in.anchorUp;
      for (int i = 0; i < rangeN_; ++i) {
        const RangeMeas& q = rangeQ_[i];
        noteMeas(q, in, in.nowUs / 1000u);
        const bool ring = q.kind == 1 && q.range > 0.0f && in.still &&
                          !(moveSeen_ && tdiff(q.t_us, lastMoveUs_) < 4500000);
        logRange(q, in, ring ? REC_USED : REC_UNUSED, 0.0f, 0.0f, dz);
      }
    }
    const float keepR = out_.measRange;
    const uint8_t keepS = out_.measSrc;
    const uint32_t keepM = lastMeasMs_, keepF = lastFtmMeasMs_;
    // Keep the last VIO frame for display, forget the rest.
    bool keep = haveLast_;
    pilink::Vio lastCopy = last_;
    if (vioN_ > 0) { lastCopy = vioQ_[vioN_ - 1]; keep = true; }
    reset();
    lastUs_ = in.nowUs;
    first_ = false;
    if (keep) { last_ = lastCopy; haveLast_ = true; }
    dlState_ = ringN_ ? DL_GROUND : DL_NONE;
    out_.measRange = keepR;
    out_.measSrc = keepS;
    lastMeasMs_ = keepM;
    lastFtmMeasMs_ = keepF;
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
    // Armed and still: keep measuring the ring. Moving (the take-off roll,
    // or picked up for a hand launch): the candidates start round it.
    if (dlState_ != DL_LOCKED && !loc_.seeded()) {
      const bool moving = !in.still || in.rollDist > 0.3f || in.rollSpeed > 0.5f;
      if (!moving) {
        groundRing(in);
        dlState_ = ringN_ ? DL_GROUND : DL_NONE;
      } else {
        seedFromRing(in.anchorUp);
      }
    }
    x_[PN] = in.rollDist * cosf(in.runwayHeading);
    x_[PE] = in.rollDist * sinf(in.runwayHeading);
    x_[VA] = in.rollSpeed;
  } else {
    // (Back in the air after a bounce: carry on, the wind is known.)
    if (!air_ && !flown_) startAir(in);
    air_ = true;
    flown_ = true;
    predict(in, dt);
    learnDrag(in, dt);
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
  if (hist2Count_ == 0 || tdiff(in.nowUs, hist2LastUs_) >= 200000) {
    hist2LastUs_ = in.nowUs;
    Hist2& g = hist2_[hist2Head_];
    g.t = in.nowUs;
    g.pN = x_[PN];
    g.pE = x_[PE];
    g.h = in.height;
    hist2Head_ = (hist2Head_ + 1) % kHist2;
    if (hist2Count_ < kHist2) ++hist2Count_;
  }

  for (int i = 0; i < vioN_; ++i) processVio(vioQ_[i], in);
  vioN_ = 0;
  if (fixPending_) {
    fixPending_ = false;
    processFix(fixQ_, in);
  }
  // The second half of a ring-fit solve begun in the previous cycle.
  if (fit_.pending()) ringFitFinish(in);
  {
    const uint32_t nowMs = in.nowUs / 1000u;
    const bool ftmRecent = lastFtmMs_ != kNever && nowMs - lastFtmMs_ < 3000u;
    for (int i = 0; i < rangeN_; ++i) {
      const RangeMeas& q = rangeQ_[i];
      noteMeas(q, in, nowMs);
      float cN = x_[PN], cE = x_[PE], dz = in.heightOk ? in.height - in.anchorUp : 0.0f;
      // RSSI only fills in when FTM has gone quiet (beyond its range).
      const uint8_t st = (q.kind != 1 && ftmRecent) ? static_cast<uint8_t>(REC_UNUSED) : processRange(q, in, &cN, &cE, &dz);
      logRange(q, in, st, cN, cE, dz);
    }
    rangeN_ = 0;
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
  // Without VIO nothing measures the wind directly: an estimate above
  // 10 m/s is the filter explaining something else (a bearing error) and is
  // capped.
  {
    const uint32_t nowMs = in.nowUs / 1000u;
    const bool vioFresh = lastVioMs_ != kNever && nowMs - lastVioMs_ < 2000u;
    const float w = sqrtf(x_[WN] * x_[WN] + x_[WE] * x_[WE]);
    if (!vioFresh && w > kWindCapNoVio) {
      x_[WN] *= kWindCapNoVio / w;
      x_[WE] *= kWindCapNoVio / w;
    }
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
  out_.vaSd = sqrtf(maxf(P_[VA][VA], 0.0f));
  out_.a = x_[A];
  out_.s = x_[S];
  out_.posSd = (air_ || flown_) ? sqrtf(P_[PN][PN] + P_[PE][PE]) : 0.0f;
  out_.vioAgeMs = (lastVioMs_ == kNever) ? kNever : nowMs - lastVioMs_;
  out_.rangeAgeMs = (lastRangeMs_ == kNever) ? kNever : nowMs - lastRangeMs_;
  out_.measAgeMs = (lastMeasMs_ == kNever) ? kNever : nowMs - lastMeasMs_;
  out_.cdAir = cdLearned_;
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
  // Ground dongle
  out_.dlState = dlState_;
  out_.dlRechecks = rechecks_;
  out_.dlCheck = checking_ ? 1 : 0;
  out_.dlR0 = r0_;
  out_.dlCands = static_cast<uint8_t>(loc_.count());
  out_.dlClusters = 0;
  out_.dlLeadW = 0.0f;
  out_.dlAltW = out_.dlAltN = out_.dlAltE = 0.0f;
  out_.dlHoriz = -1.0f;
  if (dlState_ == DL_LOCKED) {
    out_.dlN = x_[AN];
    out_.dlE = x_[AE];
    out_.dlSd = sqrtf(P_[AN][AN] + P_[AE][AE]);
    out_.dlClusters = 1;
    out_.dlLeadW = 1.0f;
    out_.dlHoriz = sqrtf(sqf(x_[PN] - x_[AN]) + sqf(x_[PE] - x_[AE]));
  } else if (loc_.seeded()) {
    const DongleLocator::Summary sm = loc_.summary();
    out_.dlN = sm.mN;
    out_.dlE = sm.mE;
    out_.dlSd = sm.sd;
    out_.dlClusters = sm.clusters;
    out_.dlLeadW = sm.leadW;
    out_.dlAltW = sm.altW;
    out_.dlAltN = sm.altN;
    out_.dlAltE = sm.altE;
  } else {
    out_.dlN = out_.dlE = out_.dlSd = 0.0f;
    float med, sd;
    if (ringStats(ringR_, ringN_, in.anchorUp, &med, &sd)) {
      out_.dlR0 = med;  // the ring measured so far on the ground
      out_.dlSd = sd;
    }
  }
  if (dlState_ != DL_LOCKED && out_.measRange > 0.0f && out_.measAgeMs < 5000u) {
    const float dz = in.heightOk ? in.height - in.anchorUp : 0.0f;
    out_.dlHoriz = sqrtf(maxf(sqf(out_.measRange) - dz * dz, 0.0f));
  }
  if (!in.armed) out_.mode = NAV_OFF;
  else if (!air_ && !flown_) out_.mode = fresh ? NAV_VIO : NAV_OFF;
  else if (!air_) out_.mode = fresh ? NAV_VIO : NAV_DEADRECKON;
  else if (out_.posSd > in.maxPosSd) out_.mode = NAV_LOST;
  else out_.mode = fresh ? NAV_VIO : NAV_DEADRECKON;
}

}  // namespace fc

#endif  // FC_NAV
