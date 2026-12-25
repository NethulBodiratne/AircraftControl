// dongle_locator.cpp - see dongle_locator.h.
#include "dongle_locator.h"

#include <math.h>
#include <string.h>

#include "fc_math.h"
#include "nav_filter.h"

#if FC_NAV

namespace fc {

namespace {
const float kMergeM = 3.0f;     // candidates closer than this become one
const float kClusterM = 15.0f;  // "the same place" when counting clusters
const float kPruneLogW = -12.0f;// e^-12: gone
const float kNisCap = 9.0f;     // one range costs a candidate at most 4.5 nats
const float kSoftCap = 4.0f;    // bounds and RSSI: at most 2 nats each
const float kQWind = 0.0f;      // wind correction: constant over the acquire window (the filter tracks changes after the lock)
const float kQPos = 0.05f;      // dongle position in the plane's slowly drifting frame, m^2/s

void initCand(DongleLocator::Cand& q, float aN, float aE, float pNN, float pNE, float pEE, float windSd) {
  memset(&q, 0, sizeof(q));
  q.aN = aN;
  q.aE = aE;
  q.P[0][0] = pNN;
  q.P[0][1] = q.P[1][0] = pNE;
  q.P[1][1] = pEE;
  q.P[2][2] = q.P[3][3] = sqf(windSd);
  q.nis = 1.0f;
}
}  // namespace

void DongleLocator::reset() {
  memset(c_, 0, sizeof(c_));
  n_ = 0;
  ftm_ = 0;
  t0_ = tLast_ = 0.0f;
  hold_ = 0;
  holdN_ = holdE_ = 0.0f;
}

void DongleLocator::seedRing(float cN, float cE, float r, float sdR, float windSd, float tS) {
  reset();
  t0_ = tLast_ = tS;
  sdR = maxf(sdR, 1.0f);
  windSd = clampf(windSd, 0.2f, 5.0f);
  if (r < 3.0f) {
    initCand(c_[n_++], cN, cE, sqf(r + sdR), 0.0f, sqf(r + sdR), windSd);
    return;
  }
  // One candidate every ~10 m of circumference, 6..24 of them; each covers
  // its share of the ring (tangential sd = 0.6 x the spacing).
  int k = static_cast<int>(ceilf(2.0f * 3.14159265f * r / 10.0f));
  if (k < 6) k = 6;
  if (k > kMax) k = kMax;
  const float spacing = 2.0f * 3.14159265f * r / k;
  const float st = 0.6f * spacing;
  const float rr = sdR * sdR, tt = st * st;
  for (int i = 0; i < k; ++i) {
    const float th = 2.0f * 3.14159265f * i / k;
    const float c = cosf(th), s = sinf(th);
    // R diag(sdR^2, st^2) R^T, radial along (c, s)
    initCand(c_[n_++], cN + r * c, cE + r * s, rr * c * c + tt * s * s, (rr - tt) * c * s, rr * s * s + tt * c * c,
             windSd);
  }
}

void DongleLocator::addCandidate(float aN, float aE, float sd, float logwBonus) {
  float windSd = 0.5f;
  if (n_ > 0) windSd = sqrtf(c_[0].P[2][2]);
  if (n_ >= kMax) {
    int w = 0;
    for (int i = 1; i < n_; ++i)
      if (c_[i].logw < c_[w].logw) w = i;
    c_[w] = c_[--n_];
  }
  Cand& q = c_[n_++];
  initCand(q, aN, aE, sqf(maxf(sd, 1.0f)), 0.0f, sqf(maxf(sd, 1.0f)), windSd);
  q.logw = logwBonus;
  normalise();
}

void DongleLocator::ringPrior(float r0, float sd) {
  if (r0 <= 0.0f) return;
  sd = maxf(sd, 1.0f);
  for (int i = 0; i < n_; ++i) {
    const float d = sqrtf(sqf(c_[i].aN) + sqf(c_[i].aE)) - r0;
    c_[i].logw -= 0.5f * minf(d * d / (sd * sd), 9.0f);
  }
  normalise();
}

void DongleLocator::predict(float tS) {
  const float dt = tS - tLast_;
  if (dt <= 0.0f) return;
  tLast_ = tS;
  const float q = sqf(kQWind) * dt;
  for (int i = 0; i < n_; ++i) {
    c_[i].P[0][0] += kQPos * dt;
    c_[i].P[1][1] += kQPos * dt;
    c_[i].P[2][2] += q;
    c_[i].P[3][3] += q;
  }
}

void DongleLocator::trackBearing(Cand& c, float pN, float pE) {
  const float phi = atan2f(pE - c.aE, pN - c.aN);
  if (c.n == 0) {
    c.phi0 = phi;
    c.dMin = c.dMax = 0.0f;
    return;
  }
  const float d = wrapPi(phi - c.phi0);
  if (d < c.dMin) c.dMin = d;
  if (d > c.dMax) c.dMax = d;
}

void DongleLocator::ftm(float tS, float pN, float pE, float ppNN, float ppNE, float ppEE, float dz, float dzVar,
                        float r, float sd, float fade) {
  if (n_ == 0) return;
  predict(tS);
  const float tau = maxf(tS - t0_, 0.0f);
  if (fade < 1.0f)
    for (int i = 0; i < n_; ++i) c_[i].logw *= fade;
  for (int i = 0; i < n_; ++i) {
    Cand& c = c_[i];
    // The plane where this candidate's wind puts it.
    const float qN = pN + c.wN * tau, qE = pE + c.wE * tau;
    const float dN = qN - c.aN, dE = qE - c.aE;
    const float rs = maxf(sqrtf(dN * dN + dE * dE + dz * dz), 0.5f);
    const float uN = dN / rs, uE = dE / rs;
    const float H[4] = {-uN, -uE, uN * tau, uE * tau};
    const float Rv = sd * sd + (uN * uN * ppNN + 2.0f * uN * uE * ppNE + uE * uE * ppEE) + sqf(dz / rs) * dzVar;
    float PH[4];
    for (int a = 0; a < 4; ++a) {
      float acc = 0.0f;
      for (int b = 0; b < 4; ++b) acc += c.P[a][b] * H[b];
      PH[a] = acc;
    }
    float S = Rv;
    for (int a = 0; a < 4; ++a) S += H[a] * PH[a];
    if (!(S > 1e-6f)) continue;
    const float y = r - rs;
    const float nis = y * y / S;
    c.logw -= 0.5f * (minf(nis, kNisCap) + logf(S));
    c.nis += (minf(nis, 25.0f) - c.nis) * 0.3f;
    trackBearing(c, qN, qE);
    if (c.n < 255) ++c.n;
    if (nis > 25.0f) continue;  // an outlier (a reflection): weight only
    float K[4];
    for (int a = 0; a < 4; ++a) K[a] = PH[a] / S;
    c.aN += K[0] * y;
    c.aE += K[1] * y;
    c.wN += K[2] * y;
    c.wE += K[3] * y;
    for (int a = 0; a < 4; ++a)
      for (int b = 0; b < 4; ++b) c.P[a][b] -= K[a] * PH[b];
    // Keep it a covariance (symmetric, floors, |correlation| < 1).
    const float fl[4] = {0.04f, 0.04f, 1e-4f, 1e-4f};
    for (int a = 0; a < 4; ++a)
      if (!(c.P[a][a] >= fl[a])) c.P[a][a] = fl[a];
    for (int a = 0; a < 4; ++a)
      for (int b = a + 1; b < 4; ++b) {
        const float lim = 0.999f * sqrtf(c.P[a][a] * c.P[b][b]);
        float v = 0.5f * (c.P[a][b] + c.P[b][a]);
        if (v != v) v = 0.0f;
        v = clampf(v, -lim, lim);
        c.P[a][b] = c.P[b][a] = v;
      }
  }
  if (ftm_ < 255) ++ftm_;
  normalise();
  mergeAndPrune();
  // Hysteresis for the lock: the same leading cluster at >= 97 %.
  const Summary sm = summary();
  if (sm.leadW >= 0.97f && (hold_ == 0 || sqf(sm.mN - holdN_) + sqf(sm.mE - holdE_) < kClusterM * kClusterM)) {
    if (hold_ < 255) ++hold_;
  } else {
    hold_ = sm.leadW >= 0.97f ? 1 : 0;
  }
  holdN_ = sm.mN;
  holdE_ = sm.mE;
}

void DongleLocator::windHint(float sd) {
  const float R = sd * sd;
  for (int i = 0; i < n_; ++i) {
    Cand& c = c_[i];
    for (int j = 2; j < 4; ++j) {
      if (c.P[j][j] <= 1.44f * R) continue;
      // Kalman update with the pseudo-measurement "wind correction j = 0".
      const float S = c.P[j][j] + R;
      float K[4];
      for (int a = 0; a < 4; ++a) K[a] = c.P[a][j] / S;
      const float y = 0.0f - (j == 2 ? c.wN : c.wE);
      c.aN += K[0] * y;
      c.aE += K[1] * y;
      c.wN += K[2] * y;
      c.wE += K[3] * y;
      float Pj[4];
      for (int a = 0; a < 4; ++a) Pj[a] = c.P[j][a];
      for (int a = 0; a < 4; ++a)
        for (int b = 0; b < 4; ++b) c.P[a][b] -= K[a] * Pj[b];
    }
  }
}

void DongleLocator::atLeast(float tS, float pN, float pE, float dz, float least) {
  if (n_ == 0 || least <= 0.0f) return;
  const float tau = maxf(tS - t0_, 0.0f);
  for (int i = 0; i < n_; ++i) {
    const float rs = sqrtf(sqf(pN + c_[i].wN * tau - c_[i].aN) + sqf(pE + c_[i].wE * tau - c_[i].aE) + dz * dz);
    if (rs >= least) continue;
    const float x = (least - rs) / (0.2f * least);
    c_[i].logw -= 0.5f * minf(x * x, kSoftCap);
  }
  normalise();
  mergeAndPrune();
}

void DongleLocator::rssi(float tS, float pN, float pE, float dz, float range, float sdLn, bool full) {
  if (n_ == 0 || range <= 0.0f || sdLn <= 0.0f) return;
  const float tau = maxf(tS - t0_, 0.0f);
  for (int i = 0; i < n_; ++i) {
    const float rs = maxf(sqrtf(sqf(pN + c_[i].wN * tau - c_[i].aN) + sqf(pE + c_[i].wE * tau - c_[i].aE) + dz * dz),
                          0.5f);
    const float v = logf(rs) - logf(range);
    const float q = v * v / (sdLn * sdLn);
    c_[i].logw -= 0.5f * (full ? q : minf(q, kSoftCap));
  }
  normalise();
  mergeAndPrune();
}

void DongleLocator::normalise() {
  if (n_ == 0) return;
  float m = c_[0].logw;
  for (int i = 1; i < n_; ++i) m = maxf(m, c_[i].logw);
  for (int i = 0; i < n_; ++i) c_[i].logw -= m;
}

void DongleLocator::mergeAndPrune() {
  // Prune: far less likely than the best (always keep one).
  for (int i = 0; i < n_ && n_ > 1;) {
    if (c_[i].logw < kPruneLogW || c_[i].logw != c_[i].logw) c_[i] = c_[--n_];
    else ++i;
  }
  // Merge neighbours (moment matching over all four states).
  for (int i = 0; i < n_; ++i)
    for (int j = i + 1; j < n_;) {
      const float d2 = sqf(c_[i].aN - c_[j].aN) + sqf(c_[i].aE - c_[j].aE);
      if (d2 > kMergeM * kMergeM) { ++j; continue; }
      const float wi = expf(c_[i].logw), wj = expf(c_[j].logw), w = wi + wj;
      const float fi = wi / w, fj = wj / w;
      Cand& a = c_[i];
      const Cand& b = c_[j];
      const float xa[4] = {a.aN, a.aE, a.wN, a.wE}, xb[4] = {b.aN, b.aE, b.wN, b.wE};
      float m[4];
      for (int k = 0; k < 4; ++k) m[k] = fi * xa[k] + fj * xb[k];
      for (int r = 0; r < 4; ++r)
        for (int q = 0; q < 4; ++q)
          a.P[r][q] = fi * (a.P[r][q] + (xa[r] - m[r]) * (xa[q] - m[q])) + fj * (b.P[r][q] + (xb[r] - m[r]) * (xb[q] - m[q]));
      a.aN = m[0];
      a.aE = m[1];
      a.wN = m[2];
      a.wE = m[3];
      a.nis = fi * a.nis + fj * b.nis;
      if (b.n > a.n) { a.n = b.n; a.phi0 = b.phi0; a.dMin = b.dMin; a.dMax = b.dMax; }
      a.logw = logf(w);
      c_[j] = c_[--n_];
    }
  normalise();
}

float DongleLocator::weight(int i) const {
  float s = 0.0f;
  for (int k = 0; k < n_; ++k) s += expf(c_[k].logw);
  return s > 0.0f ? expf(c_[i].logw) / s : 0.0f;
}

DongleLocator::Summary DongleLocator::summary() const {
  Summary s;
  memset(&s, 0, sizeof(s));
  s.count = static_cast<uint8_t>(n_);
  s.ftm = ftm_;
  if (n_ == 0) return s;
  float tot = 0.0f;
  float w[kMax];
  int best = 0;
  for (int i = 0; i < n_; ++i) {
    w[i] = expf(c_[i].logw);
    tot += w[i];
    if (w[i] > w[best]) best = i;
  }
  // Leading cluster: everything within kClusterM of the best candidate.
  float W = 0.0f, mN = 0.0f, mE = 0.0f;
  for (int i = 0; i < n_; ++i) {
    if (sqf(c_[i].aN - c_[best].aN) + sqf(c_[i].aE - c_[best].aE) > kClusterM * kClusterM) continue;
    W += w[i];
    mN += w[i] * c_[i].aN;
    mE += w[i] * c_[i].aE;
  }
  mN /= W;
  mE /= W;
  float tr = 0.0f;
  for (int i = 0; i < n_; ++i) {
    if (sqf(c_[i].aN - c_[best].aN) + sqf(c_[i].aE - c_[best].aE) > kClusterM * kClusterM) continue;
    tr += w[i] * (c_[i].P[0][0] + c_[i].P[1][1] + sqf(c_[i].aN - mN) + sqf(c_[i].aE - mE));
  }
  s.leadW = W / tot;
  s.mN = mN;
  s.mE = mE;
  s.sd = sqrtf(tr / W);
  s.spanDeg = (c_[best].dMax - c_[best].dMin) * 57.29578f;
  s.nis = c_[best].nis;
  // Clusters: greedy groups of candidates holding > 0.5 % of the weight.
  bool used[kMax];
  memset(used, 0, sizeof(used));
  for (int k = 0; k < n_; ++k) {
    int b = -1;
    for (int i = 0; i < n_; ++i)
      if (!used[i] && w[i] / tot > 0.005f && (b < 0 || w[i] > w[b])) b = i;
    if (b < 0) break;
    ++s.clusters;
    if (s.clusters == 2) {
      float A = 0.0f, aN = 0.0f, aE = 0.0f;
      for (int i = 0; i < n_; ++i)
        if (!used[i] && sqf(c_[i].aN - c_[b].aN) + sqf(c_[i].aE - c_[b].aE) <= kClusterM * kClusterM) {
          A += w[i];
          aN += w[i] * c_[i].aN;
          aE += w[i] * c_[i].aE;
        }
      s.altW = A / tot;
      s.altN = aN / A;
      s.altE = aE / A;
    }
    for (int i = 0; i < n_; ++i)
      if (!used[i] && sqf(c_[i].aN - c_[b].aN) + sqf(c_[i].aE - c_[b].aE) <= kClusterM * kClusterM) used[i] = true;
  }
  return s;
}

bool DongleLocator::allInconsistent() const {
  int seen = 0;
  for (int i = 0; i < n_; ++i) {
    if (c_[i].n < 6) return false;
    if (c_[i].nis < 6.0f) return false;
    ++seen;
  }
  return seen > 0;
}

bool DongleLocator::lockable(float rangeNow, float m[4], float C[4][4]) const {
  if (n_ == 0 || ftm_ < 4) return false;
  const Summary s = summary();
  const float lockSd = maxf(10.0f, 0.10f * rangeNow);
  if (s.leadW < 0.97f || s.sd > lockSd || s.nis > 4.0f || hold_ < 8) return false;
  if (s.spanDeg < 25.0f && s.sd > 4.0f) return false;
  clusterMoment(m, C);
  return true;
}

// Mean and covariance of the leading cluster (moment matched).
void DongleLocator::clusterMoment(float m[4], float C[4][4]) const {
  float w[kMax], tot = 0.0f;
  int best = 0;
  for (int i = 0; i < n_; ++i) {
    w[i] = expf(c_[i].logw);
    if (w[i] > w[best]) best = i;
  }
  bool in[kMax];
  for (int k = 0; k < 4; ++k) m[k] = 0.0f;
  for (int i = 0; i < n_; ++i) {
    in[i] = sqf(c_[i].aN - c_[best].aN) + sqf(c_[i].aE - c_[best].aE) <= kClusterM * kClusterM;
    if (!in[i]) continue;
    m[0] += w[i] * c_[i].aN;
    m[1] += w[i] * c_[i].aE;
    m[2] += w[i] * c_[i].wN;
    m[3] += w[i] * c_[i].wE;
    tot += w[i];
  }
  for (int k = 0; k < 4; ++k) m[k] /= tot;
  for (int r = 0; r < 4; ++r)
    for (int q = 0; q < 4; ++q) C[r][q] = 0.0f;
  for (int i = 0; i < n_; ++i) {
    if (!in[i]) continue;
    const float x[4] = {c_[i].aN - m[0], c_[i].aE - m[1], c_[i].wN - m[2], c_[i].wE - m[3]};
    for (int r = 0; r < 4; ++r)
      for (int q = 0; q < 4; ++q) C[r][q] += w[i] * (c_[i].P[r][q] + x[r] * x[q]) / tot;
  }
}

}  // namespace fc

#endif  // FC_NAV
