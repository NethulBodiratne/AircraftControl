// ring_fit.cpp - see ring_fit.h.
#include "ring_fit.h"

#include <math.h>

#include "nav_filter.h"  // FC_NAV

#if FC_NAV

namespace fc {

void RingFit::add(float tS, float pN, float pE, float dz, float range, float sd) {
  Ring& r = q_[head_];
  r.t = tS;
  r.pN = pN;
  r.pE = pE;
  r.dz = dz;
  r.r = range;
  r.sd = sd > 0.3f ? sd : 0.3f;
  head_ = (head_ + 1) % kMax;
  if (n_ < kMax) ++n_;
  // Keep the last kWindowS seconds.
  while (n_ > 0 && tS - at(0).t > kWindowS) --n_;
}

static bool inv3(const float a[3][3], float o[3][3]) {
  const float c00 = a[1][1] * a[2][2] - a[1][2] * a[2][1];
  const float c01 = a[1][2] * a[2][0] - a[1][0] * a[2][2];
  const float c02 = a[1][0] * a[2][1] - a[1][1] * a[2][0];
  const float det = a[0][0] * c00 + a[0][1] * c01 + a[0][2] * c02;
  if (!(fabsf(det) > 1e-12f)) return false;
  const float id = 1.0f / det;
  o[0][0] = c00 * id;
  o[0][1] = (a[0][2] * a[2][1] - a[0][1] * a[2][2]) * id;
  o[0][2] = (a[0][1] * a[1][2] - a[0][2] * a[1][1]) * id;
  o[1][0] = c01 * id;
  o[1][1] = (a[0][0] * a[2][2] - a[0][2] * a[2][0]) * id;
  o[1][2] = (a[0][2] * a[1][0] - a[0][0] * a[1][2]) * id;
  o[2][0] = c02 * id;
  o[2][1] = (a[0][1] * a[2][0] - a[0][0] * a[2][1]) * id;
  o[2][2] = (a[0][0] * a[1][1] - a[0][1] * a[1][0]) * id;
  return true;
}

float RingFit::fitFrom(const float x0[3], float x[3], float Ninv[3][3], int* used) const {
  for (int k = 0; k < 3; ++k) x[k] = x0[k];
  const float wb = 1.0f / (kBiasSd * kBiasSd);
  float chi2 = 0.0f;
  for (int it = 0; it < 15; ++it) {
    float N[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, wb}};
    float g[3] = {0, 0, -wb * x[2]};
    chi2 = wb * x[2] * x[2];
    int u = 0;
    for (int k = 0; k < n_; ++k) {
      const Ring& r = at(k);
      const float dN = x[0] - r.pN, dE = x[1] - r.pE;
      const float rho = sqrtf(dN * dN + dE * dE + r.dz * r.dz);
      if (rho < 0.5f) continue;
      const float res = r.r - (rho + x[2]);
      // Huber: beyond 3 sigma the weight falls off (outliers, reflections).
      const float z = fabsf(res) / r.sd;
      const float hw = z > 3.0f ? 3.0f / z : 1.0f;
      const float w = hw / (r.sd * r.sd);
      const float J[3] = {dN / rho, dE / rho, 1.0f};
      for (int a = 0; a < 3; ++a) {
        g[a] += w * J[a] * res;
        for (int b = 0; b < 3; ++b) N[a][b] += w * J[a] * J[b];
      }
      chi2 += w * res * res;
      ++u;
    }
    *used = u;
    float Nd[3][3];
    for (int a = 0; a < 3; ++a)
      for (int b = 0; b < 3; ++b) Nd[a][b] = N[a][b] * (a == b ? 1.001f : 1.0f);
    if (!inv3(Nd, Ninv)) return 1e9f;
    float step[3] = {0, 0, 0};
    for (int a = 0; a < 3; ++a)
      for (int b = 0; b < 3; ++b) step[a] += Ninv[a][b] * g[b];
    // At most 40 m a step (far from the answer the linearisation is poor).
    const float sl = sqrtf(step[0] * step[0] + step[1] * step[1]);
    const float sc = sl > 40.0f ? 40.0f / sl : 1.0f;
    for (int a = 0; a < 3; ++a) x[a] += sc * step[a];
    if (sl * sc < 0.05f && fabsf(step[2]) < 0.05f) {
      if (!inv3(N, Ninv)) return 1e9f;
      break;
    }
    if (it == 14 && !inv3(N, Ninv)) return 1e9f;
  }
  return chi2;
}

static RingFit::Result emptyResult(float gN, float gE) {
  RingFit::Result o;
  o.ok = false;
  o.aN = gN;
  o.aE = gE;
  o.bias = 0.0f;
  o.cNN = o.cEE = 1e6f;
  o.cNE = 0.0f;
  o.sdMax = 1e3f;
  o.chi2 = 0.0f;
  o.dof = 0.0f;
  o.mirror = 0.0f;
  o.pathWidth = 0.0f;
  o.used = 0;
  return o;
}

bool RingFit::begin(float gN, float gE) {
  pending_ = false;
  gN_ = gN;
  gE_ = gE;
  if (n_ < 6) return false;
  // The path: mean and principal direction of the ring centres.
  float mN = 0.0f, mE = 0.0f;
  for (int k = 0; k < n_; ++k) {
    mN += at(k).pN;
    mE += at(k).pE;
  }
  mN /= n_;
  mE /= n_;
  float sNN = 0.0f, sNE = 0.0f, sEE = 0.0f;
  for (int k = 0; k < n_; ++k) {
    const float dN = at(k).pN - mN, dE = at(k).pE - mE;
    sNN += dN * dN;
    sNE += dN * dE;
    sEE += dE * dE;
  }
  sNN /= n_;
  sNE /= n_;
  sEE /= n_;
  const float tr = sNN + sEE, disc = sqrtf(fmaxf(0.25f * (sNN - sEE) * (sNN - sEE) + sNE * sNE, 0.0f));
  pathW_ = sqrtf(fmaxf(0.5f * tr - disc, 0.0f));
  const float th = 0.5f * atan2f(2.0f * sNE, sNN - sEE);  // along the path
  const float uN = cosf(th), uE = sinf(th);
  // The guess mirrored across the path's line.
  const float dN = gN - mN, dE = gE - mE;
  const float along = dN * uN + dE * uE;
  const float pN = along * uN, pE = along * uE;
  x0b_[0] = mN + pN - (dN - pN);
  x0b_[1] = mE + pE - (dE - pE);
  x0b_[2] = 0.0f;
  const float x0a[3] = {gN, gE, 0.0f};
  ca_ = fitFrom(x0a, xa_, Na_, &ua_);
  pending_ = true;
  return true;
}

RingFit::Result RingFit::finish() {
  Result o = emptyResult(gN_, gE_);
  if (!pending_) return o;
  pending_ = false;
  o.pathWidth = pathW_;
  float xb[3], Nb[3][3];
  int ub = 0;
  const float cb = fitFrom(x0b_, xb, Nb, &ub);
  const bool aBest = ca_ <= cb;
  const float* x = aBest ? xa_ : xb;
  const float (*Ni)[3] = aBest ? Na_ : Nb;
  const float cBest = aBest ? ca_ : cb, cOther = aBest ? cb : ca_;
  if (cBest >= 1e8f) return o;
  o.used = static_cast<uint8_t>(aBest ? ua_ : ub);
  if (o.used < 6) return o;
  o.dof = static_cast<float>(o.used) - 2.0f;  // (the bias has its prior)
  o.chi2 = cBest;
  const float sepN = xa_[0] - xb[0], sepE = xa_[1] - xb[1];
  o.mirror = (sepN * sepN + sepE * sepE < 9.0f) ? 999.0f : fminf(cOther - cBest, 999.0f);
  // Covariance, inflated by the residuals when they are larger than the
  // stated range errors.
  const float k = fmaxf(1.0f, o.chi2 / fmaxf(o.dof, 1.0f));
  o.aN = x[0];
  o.aE = x[1];
  o.bias = x[2];
  o.cNN = Ni[0][0] * k;
  o.cNE = Ni[0][1] * k;
  o.cEE = Ni[1][1] * k;
  const float t2 = o.cNN + o.cEE, d2 = sqrtf(fmaxf(0.25f * (o.cNN - o.cEE) * (o.cNN - o.cEE) + o.cNE * o.cNE, 0.0f));
  o.sdMax = sqrtf(fmaxf(0.5f * t2 + d2, 0.0f));
  o.ok = true;
  return o;
}

RingFit::Result RingFit::solve(float gN, float gE) {
  if (!begin(gN, gE)) return emptyResult(gN, gE);
  return finish();
}

}  // namespace fc

#endif  // FC_NAV
