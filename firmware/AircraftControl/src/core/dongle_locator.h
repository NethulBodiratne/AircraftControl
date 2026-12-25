// dongle_locator.h - Where is the ground dongle? Found again on every flight.
//
// The navigation's origin is the take-off point (where the plane was
// armed). The dongle (the one FTM responder on the ground) is somewhere
// near the pilot, and nothing about its place is stored between flights:
// no saved coordinates, no map, no state from the last flight. Each flight
// starts cold:
//
//  1. While the plane sits still on the ground before take-off, FTM sessions
//     give the distance to the dongle: a ring of radius r0 around the
//     take-off point (sessions taken while the plane moved are dropped).
//  2. At the start of the take-off, candidate dongle positions are spread
//     round that ring (one every ~10 m of circumference, 6-24 of them), each
//     a small 2-state Kalman filter with its own weight. Without a ring
//     (no FTM on the ground) the first range in the air seeds a ring around
//     the plane instead.
//  3. Every FTM range in flight updates every candidate against the plane's
//     position at the time (from VIO / dead reckoning, whose path shape is
//     good over a minute or two) and re-weights it. Candidates the ranges
//     disagree with lose weight and are dropped; neighbours merge. Each
//     candidate also carries a wind correction: without VIO the plane's
//     dead-reckoned path drifts with the wind it does not know, by tens of
//     metres a minute, and the dongle and that drift are found together
//     (a turn makes both visible).
//  4. A straight leg leaves a mirror image (the same ranges fit a dongle on
//     either side of the leg): both keep their weight until a turn. Only
//     when one cluster holds >= 97 % of the weight, is small enough and the
//     plane has seen it from a wide enough angle is the dongle "locked";
//     the navigation filter then takes it as two extra states and starts
//     correcting the plane's position with ranges.
//     With VIO the weights fade (they remember about the last 50 ranges),
//     so the choice rests on recent geometry, where the plane's own path
//     has not had time to drift. Without VIO the wind correction is what
//     models the drift, and every range counts.
//     The same cluster must hold that for 8 ranges in a row (a few ranges
//     taken while the plane's own path had drifted cannot flip it).
//  5. "At least this far" information (weak RSSI near the receiver's
//     sensitivity, link lost) and plain RSSI only nudge the weights, by a
//     capped amount and at most every 2 s: a link that drops out cannot
//     collapse the candidates onto a wrong place, and never locks them.
//
// Homing, the home radius and the link-loss wait use the take-off point,
// which is known whatever the dongle's bearing: an unresolved dongle only
// means the ranges cannot correct the position yet.
//
// Plain C++, no allocation: about 2.4 KB (24 candidates of 4 states).
#ifndef FC_DONGLE_LOCATOR_H
#define FC_DONGLE_LOCATOR_H

#include <stdint.h>

namespace fc {

class DongleLocator {
 public:
  static const int kMax = 24;

  struct Cand {
    float aN, aE;          // dongle position, m from the take-off point
    float wN, wE;          // wind correction since seeding, m/s
    float P[4][4];         // covariance of (aN, aE, wN, wE)
    float logw;            // log weight (the best is 0 after normalising)
    float phi0, dMin, dMax;// bearing of the plane seen from here: first, span
    float nis;             // smoothed normalised residual of its FTM updates
    uint8_t n;             // FTM updates absorbed
  };

  struct Summary {
    uint8_t count;         // candidates alive
    uint8_t clusters;      // groups more than 15 m apart holding > 0.5 %
    float leadW;           // weight of the leading cluster, 0..1
    float mN, mE;          // its mean
    float sd;              // its 1-sigma radius (spread + uncertainty), m
    float spanDeg;         // bearing span seen from its best candidate
    float nis;             // that candidate's smoothed residual
    uint8_t ftm;           // FTM ranges absorbed since seeding
    float altW, altN, altE;  // the second cluster (as a rule the mirror image across the path)
  };

  DongleLocator() { reset(); }
  void reset();
  bool seeded() const { return n_ > 0; }

  // Candidates round a ring of horizontal radius r (1-sigma sdR) about
  // (cN, cE), at time tS (s); windSd = 1-sigma of the navigation's wind
  // then. A ring under 3 m is one candidate at the centre.
  void seedRing(float cN, float cE, float r, float sdR, float windSd, float tS);
  // One extra candidate (e.g. the previous lock when re-checking), with a
  // prior log-weight bonus.
  void addCandidate(float aN, float aE, float sd, float logwBonus);
  // Down-weight candidates whose distance from the take-off point disagrees
  // with the ground ring r0 (sd0 plus the plane position's uncertainty).
  void ringPrior(float r0, float sd);

  // FTM slant range r (1-sigma sd) measured at time tS with the plane at
  // (pN, pE) by the navigation, position covariance (ppNN, ppNE, ppEE)
  // without the wind's share, dz m above the dongle's antenna (variance
  // dzVar).
  // fade: weights' memory (1 = all ranges count for ever; with VIO 0.98).
  void ftm(float tS, float pN, float pE, float ppNN, float ppNE, float ppEE, float dz, float dzVar, float r,
           float sd, float fade = 1.0f);
  // VIO is measuring the path: the wind correction is small. Pulls each
  // candidate's wind correction towards 0 (1-sigma sd) while it is wider.
  void windHint(float sd);
  // "At least atLeast m away" (slant): weights only, capped.
  void atLeast(float tS, float pN, float pE, float dz, float atLeast);
  // RSSI-implied slant range: weights only (log-distance, sdLn in ln units), capped.
  void rssi(float tS, float pN, float pE, float dz, float range, float sdLn, bool full = false);

  // All candidates fit badly (the plane's own position has drifted, or the
  // seed was wrong): worth seeding again.
  bool allInconsistent() const;
  // Ready to lock? On true: mean (aN, aE, wN, wE) and covariance of the
  // leading cluster.
  bool lockable(float rangeNow, float m[4], float C[4][4]) const;
  // Mean (aN, aE, wN, wE) and covariance of the leading cluster, whatever
  // the lock tests say (the ring fit's lock, nav_filter.cpp).
  void clusterMoment(float m[4], float C[4][4]) const;
  float seedT() const { return t0_; }

  Summary summary() const;
  int count() const { return n_; }
  const Cand& cand(int i) const { return c_[i]; }
  // Normalised weight of candidate i (0..1).
  float weight(int i) const;

 private:
  void normalise();
  void mergeAndPrune();
  void trackBearing(Cand& c, float pN, float pE);
  void predict(float tS);
  Cand c_[kMax];
  int n_;
  uint8_t ftm_;
  float t0_, tLast_;
  uint8_t hold_;           // FTM ranges in a row with one cluster >= 97 %
  float holdN_, holdE_;    // where that cluster is
};

}  // namespace fc

#endif  // FC_DONGLE_LOCATOR_H
