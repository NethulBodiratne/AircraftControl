// ring_fit.h - Where the FTM rings cross: a least-squares fit of the
// dongle's position (and a common range offset) to the recent FTM ranges,
// each centred where the navigation says the plane was at the middle of
// its session.
//
// The dongle locator (dongle_locator.h) already weighs every range against
// its candidates; this is a second, geometric opinion that says how good the
// geometry is right now:
//  * the fit's error ellipse (from the rings' spread and the residuals);
//  * a mirror test: on a straight path the same rings fit a dongle on either
//    side equally well. The fit starts from a guess (the locator's leading
//    cluster) and from its mirror across the plane's path; if both end in
//    the same place the geometry is unambiguous, otherwise the worse one's
//    extra chi-square says how clearly the mirror is ruled out;
//  * how wide the path has been across its own direction (an in-line path
//    cannot fix the side).
//
// Model: r_i = |(aN, aE, 0) - (pN_i, pE_i, -dz_i)| + b, weights 1/sd_i^2,
// a weak prior on b (sd 2 m), Huber weights beyond 3 sigma (outliers,
// reflections). The last 30 s of rings, at most 40.
//
// Plain C++, no allocation; unit-tested in tests/test_main.cpp.
#ifndef FC_RING_FIT_H
#define FC_RING_FIT_H

#include <stdint.h>

namespace fc {

class RingFit {
 public:
  static const int kMax = 40;
  static constexpr float kWindowS = 30.0f;
  static constexpr float kBiasSd = 2.0f;

  struct Result {
    bool ok;            // solved with enough rings (>= 6)
    float aN, aE;       // m from the take-off point
    float bias;         // m, common range offset
    float cNN, cNE, cEE;// position covariance, m^2
    float sdMax;        // m, the ellipse's semi-major axis (1 sigma)
    float chi2;         // of the best fit (Huber-weighted)
    float dof;
    float mirror;       // chi-square the mirror solution adds (999 = same place)
    float pathWidth;    // m, 1-sigma spread of the ring centres across the path
    uint8_t used;       // rings in the fit
  };

  RingFit() { reset(); }
  void reset() { n_ = 0; head_ = 0; pending_ = false; }
  int count() const { return n_; }
  // One FTM ring: time (s), the plane's position (m), its height above the
  // dongle's antenna (m), the slant range and its 1-sigma (m).
  void add(float tS, float pN, float pE, float dz, float range, float sd);
  // Fit, starting from the guess (gN, gE) and its mirror across the path.
  Result solve(float gN, float gE);
  // The same in two halves, for two control cycles (each half is ~1 ms on
  // the ESP32-S3 with 40 rings): begin() fits from the guess, finish() from
  // the mirror and combines. begin() returns false with fewer than 6 rings.
  bool begin(float gN, float gE);
  bool pending() const { return pending_; }
  Result finish();

 private:
  struct Ring { float t, pN, pE, dz, r, sd; };
  // Gauss-Newton (Levenberg-damped) from x0; returns chi2, fills x, the
  // inverse normal matrix and the number of rings used.
  float fitFrom(const float x0[3], float x[3], float Ninv[3][3], int* used) const;
  const Ring& at(int k) const { return q_[(head_ - n_ + k + kMax) % kMax]; }
  Ring q_[kMax];
  int n_, head_;
  // between begin() and finish()
  bool pending_;
  float gN_, gE_, pathW_, x0b_[3], xa_[3], Na_[3][3], ca_;
  int ua_;
};

}  // namespace fc

#endif  // FC_RING_FIT_H
