// nav_filter.h - Horizontal navigation from visual-inertial odometry (VIO).
//
// The Pi Zero runs VIO (camera + this board's IMU) and sends its velocity,
// heading and position in its own frame "V" (see pilink.h). This filter
// turns that into a position relative to the take-off point in the flight
// controller's NED frame, and keeps a usable estimate when VIO drops out.
//
// Model (fixed-wing, no sideslip):  ground velocity = Va * cos(pitch) *
// [cos(heading), sin(heading)] + wind. The heading and pitch come from the
// attitude estimator, so turns are followed even with no VIO at all.
//
// States (9):  pN pE   position from the take-off point, m
//              Va      airspeed, m/s
//              wN wE   wind (the air's velocity over the ground), m/s
//              a       angle from the V frame to NED: heading_NED = yaw_V + a
//              s       VIO scale: distances in V = s * true distances
//              aN aE   the ground dongle's position from the take-off point,
//                      m: unknown at the start of every flight, found by
//                      DongleLocator (dongle_locator.h) and only then a state
//
// Updates, each used only when its source is present and healthy:
//   VIO velocity (required for VIO navigation) -> Va, wind, a, s
//   VIO heading vs the attitude heading        -> a, slowly (time constant
//       mag_blend_tau_s), so the compass (when fitted) bounds VIO's heading
//       drift without passing on its throttle-dependent error
//   pitot airspeed (optional)                  -> Va; with VIO this makes
//       the wind observable on straight legs
//   barometric climb rate (optional)           -> s, from VIO's climb rate
//   position fix from place recognition (Pi)   -> position (and scale)
//   radio range to the ground dongle (FTM)     -> before the dongle is
//       located: the candidate dongle positions (DongleLocator); after:
//       position and dongle position, through the velocity and wind states
//       too (addRange: slant range at the time it was measured, up to 10 s
//       late)
//   signal strength of the dongle (RSSI)       -> position, much more
//       loosely (a log-distance model), only when no FTM range is recent
// Airspeed model (no pitot needed): between updates the airspeed follows
// thrust minus drag and gravity along the flight path,
//   dVa/dt = (T(throttle, Va) - D(Va, bank)) / m - g * climb / Va,
// with the take-off thrust model (static_thrust_n, prop_speed_mps) and a
// drag coefficient that is learned in flight while VIO holds the speed
// (out().cdAir; starts at cd0_air). Without VIO this keeps the airspeed
// right through climbs, dives and throttle changes instead of holding the
// last value.
// Without VIO or ranges the filter dead-reckons on the attitude heading with
// the modelled airspeed and the last wind; its position uncertainty then
// grows until the flight controller stops trusting it.
//
// Height: VIO's own height (divided by the scale) is offered to the flight
// controller, which uses it only when no barometer is available.
//
// Cost: 9x9 matrices, run at 50 Hz (not every 200 Hz cycle) to save power.
#ifndef FC_NAV_FILTER_H
#define FC_NAV_FILTER_H

#include <stdint.h>

#include "dongle_locator.h"
#include "ring_fit.h"
#include "pilink.h"

// About 2 KB of RAM: left out of the 8 KB AVR builds.
#ifndef FC_NAV
#if defined(__AVR__)
#define FC_NAV 0
#else
#define FC_NAV 1
#endif
#endif

namespace fc {

enum NavMode : uint8_t {
  NAV_OFF = 0,        // not running (on the ground, or VIO disabled and never seen)
  NAV_VIO = 1,        // VIO tracking and accepted
  NAV_DEADRECKON = 2, // VIO missing: heading, airspeed and wind only
  NAV_LOST = 3,       // position uncertainty above the limit
};

struct NavInputs {
  uint32_t nowUs;
  float heading;      // rad, attitude estimator yaw (NED frame of the controller)
  float pitch;        // rad
  bool armed;
  bool airborne;
  // On the ground (before lift-off) the position is the take-off roll.
  float rollDist;     // m along the runway heading
  float rollSpeed;    // m/s
  float runwayHeading;// rad
  // Optional sensors (false = absent or unhealthy)
  bool airspeedOk;
  float airspeed;     // m/s, pitot
  bool baroOk;
  float climbRate;    // m/s up, fused baro altitude
  bool magOk;         // heading is compass-referenced
  // Airspeed model (all zero = model off, airspeed held between updates)
  float roll;         // rad
  float throttle;     // 0..1 motor command (reverse counts as 0)
  float thrRef;       // throttle at which static_thrust_n was measured (thr_climb)
  float rho;          // kg/m^3 air density
  float massKg, wingArea, wingSpan, staticThrust, propSpeed, cd0Air;
  // Height above the take-off point (for the slant-range correction)
  bool heightOk;
  float height;       // m
  // The plane is not moving (gyro and accelerometer quiet): ground ranges
  // taken now describe the take-off point.
  bool still;
  // Ground dongle (FTM responder): antenna height above the take-off
  // ground (its position is not given: it is found again every flight);
  // RSSI model.
  float anchorUp;
  float rssiP0;       // dBm at 1 m
  float rssiExp;      // path-loss exponent
  uint8_t rssiBank;   // signal strength in the dongle search (rssi_bank experiment, 0 = as before)
  uint8_t dlFit;      // FTM ring fit: 0 off, 1 shown, 2 may lock (dl_fit)
  float dlFitSd, dlFitFrac, dlFitMirror;  // its lock tests (dl_fit_sd_m, dl_fit_frac, dl_fit_mirror)
  uint8_t navExp;     // nav_exp experiment bits (0 = as before)
  // Parameters
  float magBlendTauS;
  float timeoutMs;
  float minFeatures;
  float maxPosSd;
};

struct NavOutput {
  uint8_t mode;       // NavMode
  float pN, pE;       // m from the take-off point
  float vN, vE;       // m/s ground velocity
  float wN, wE;       // m/s wind
  float va;           // m/s airspeed estimate
  float a;            // rad, V frame to NED
  float s;            // VIO scale
  float posSd;        // m, 1-sigma horizontal
  float height;       // m above the VIO origin (take-off point), VIO only
  bool heightOk;      // VIO height usable
  uint16_t features;  // last VIO frame
  uint8_t vioStatus;  // pilink::VioStatus of the last frame
  uint32_t vioAgeMs;  // since the last accepted VIO update (0xFFFFFFFF = never)
  uint16_t rejects;   // VIO updates rejected by the consistency gate (total)
  uint8_t relearns;   // times over 25 in a row were rejected and the link to VIO was learned anew (total)
  float vaSd;         // m/s, its uncertainty
  float vaDot;        // m/s^2, change of speed the thrust and drag model expects
  bool vaDotOk;       // (its parameters are set)
  float cdAir;        // drag coefficient learned in flight (0 = not yet)
  float range;        // m, last radio range used (FTM, RSSI-implied or lower bound), 0 = none
  uint32_t rangeAgeMs;// since the last radio range used (0xFFFFFFFF = never)
  uint8_t rangeSrc;   // 0 none, 1 FTM, 2 RSSI, 3 RSSI/link-loss lower bound
  uint16_t rangeRejects;
  // The latest radio range as measured (FTM, implied by the RSSI median,
  // or the link-loss lower bound), used or not: the trend check on the way
  // home relies on it.
  float measRange;    // m, 0 = none
  uint32_t measAgeMs; // since it arrived (0xFFFFFFFF = never)
  uint8_t measSrc;    // its source: 1 FTM, 2 RSSI, 3 at least (weak RSSI / link lost)
  // The ground dongle, found again every flight (dongle_locator.h)
  uint8_t dlState;    // DongleState
  float dlN, dlE;     // m from the take-off point: the lock, or the leading candidate cluster
  float dlSd;         // m, 1-sigma (cluster spread while acquiring)
  float dlR0;         // m, distance from the take-off point measured on the ground (0 = none)
  uint8_t dlCands;    // candidates alive
  uint8_t dlClusters; // separate groups (2 = a mirror image not yet resolved)
  float dlLeadW;      // weight of the leading cluster, 0..1
  float dlAltW, dlAltN, dlAltE;  // the second place it could be (weight 0 = none)
  uint8_t dlRechecks; // times the lock was doubted and checked this flight
  uint8_t dlCheck;    // 1 = located, and a second search is checking the lock
  uint8_t dlMoves;    // checks that ended with the dongle somewhere else
  float dlMovedM;     // m, how far the last of those moved it
  // FTM ring fit (ring_fit.h): while the dongle is being found, and after
  // the lock as a re-check (VIO only)
  uint8_t fitOk;      // 1 = a current fit (cleared when a check of the lock starts)
  float fitN, fitE;   // m from the take-off point
  float fitCNN, fitCNE, fitCEE;  // its position covariance, m^2
  float fitSd;        // m, error ellipse semi-major axis
  float fitMirror;    // chi-square the mirror adds (999 = unambiguous)
  float fitBias;      // m, common range offset
  float fitPathW;     // m, how wide the path was across itself
  uint8_t fitUsed;    // rings used
  uint8_t fitLocked;  // 1 = the lock came from the fit
  uint8_t fitCheck;   // after the lock: 0 = no verdict, 1 = the fit agrees, 2 = it disagrees
  uint8_t fitReopens; // times the fit started a check of the lock this flight
  float dlHoriz;      // m, horizontal distance to the dongle (-1 = unknown)
};

enum DongleState : uint8_t {
  DL_NONE = 0,        // no range yet (disarmed, or no FTM)
  DL_GROUND = 1,      // on the ground: measuring the ring
  DL_ACQUIRE = 2,     // candidates round the ring, bearing not resolved
  DL_LOCKED = 3,      // located: ranges correct the position
};

// One radio range to the ground dongle.
struct RangeMeas {
  uint32_t t_us;      // when it was measured (middle of the FTM bursts)
  float range;        // m, slant range (FTM), or the least range (kind 3)
  float sd;           // m (FTM)
  float rssi;         // dBm (RSSI kind: median over a window)
  uint8_t kind;       // 1 FTM, 2 RSSI, 3 at least `range` away (link lost)
  // RSSI kind: below this median it is only a bound (0 = never). Near the
  // receiver's sensitivity only the luckier, stronger packets arrive, so the
  // median of what was heard reads too strong: the plane is at least that
  // far away. radio::rssiEdgeDbm() gives it for the radio mode.
  float edgeDbm;
  // FTM: the calibration floor for this channel width (ftm_sd20_m /
  // ftm_sd40_m), m; 0 = 1.5 m.
  float sdFloor;
};

// One radio range as the navigation saw it, for the map: the dongle lies on
// a circle of radius r round where the plane thought it was (cN, cE) when
// the range was measured, at the dongle's height. Kept across the disarmed
// reset so the ranges measured on the ground show too.
struct RangeRec {
  uint16_t seq;       // counts every range (wraps)
  uint8_t kind;       // 1 FTM, 2 signal strength, 3 at least r away
  uint8_t status;     // REC_USED, REC_REJECTED, REC_UNUSED
  float cN, cE;       // the plane's estimate when measured, m from take-off
  float r;            // horizontal range at the dongle's height, m
  float lo, hi;       // likely spread (about 1 sigma), m
};
enum { REC_USED = 0, REC_REJECTED = 1, REC_UNUSED = 2 };

class NavFilter {
 public:
  NavFilter();
  void reset();

  // Queue a VIO result / position fix (processed in the next step()).
  void addVio(const pilink::Vio& m);
  void addFix(const pilink::Fix& m);
  void addRange(const RangeMeas& m);

  // Advance to in.nowUs and apply the queued measurements.
  void step(const NavInputs& in);

  const NavOutput& out() const { return out_; }
  const DongleLocator& locator() const { return loc_; }
  const RingFit& ringFit() const { return fit_; }
  // The latest logged ranges, newest first; returns how many.
  int rangeLog(RangeRec* out, int max) const;

  // ---- for tests ----
  float state(int i) const { return x_[i]; }
  float cov(int i, int j) const { return P_[i][j]; }

  // Tests and the bench: start this flight with the dongle already located.
  void setDongleForTest(float n, float e, float sd);

  enum { N = 9, PN = 0, PE = 1, VA = 2, WN = 3, WE = 4, A = 5, S = 6, AN = 7, AE = 8 };
  static constexpr float kWindCapNoVio = 10.0f;  // m/s
  // The search behind the lock agrees with it within: seen from the plane,
  // and on the ground (the plane's own drift may be that large).
  static constexpr float kCheckRelM = 15.0f;
  static constexpr float kCheckApartM = 30.0f;
  // A search that has not settled after this long ends, the lock kept, if the
  // last ranges in a row have all agreed with the lock.
  static constexpr uint32_t kCheckMs = 45000u;
  static constexpr int kCheckRun = 20;

 private:
  struct Hist {
    uint32_t t;
    float pN, pE, vN, vE, cN, cE, heading, climb;
    bool baroOk;
  };
  void startAir(const NavInputs& in);
  void predict(const NavInputs& in, float dt);
  void conditionP();
  void groundVel(float heading, float pitch, float* vN, float* vE) const;
  bool histAt(uint32_t t, Hist* h) const;
  // Generic EKF update for 1 or 2 measurements. H is m x N, R diagonal.
  // gate = chi-square limit (0 = no gate). Returns false if rejected.
  // only: bit i set = state i may change (the others' gains are zeroed; the
  // Joseph form keeps P right for any gain).
  bool update(int m, const float* z, const float* hx, const float (*H)[N], const float* R, float gate,
              int angleRow = -1, uint16_t only = 0xFFFF);
  void processVio(const pilink::Vio& v, const NavInputs& in);
  void processFix(const pilink::Fix& f, const NavInputs& in);
  // Returns REC_USED / REC_REJECTED / REC_UNUSED and where the plane was
  // (its estimate at the measurement time) and its height above the dongle.
  uint8_t processRange(const RangeMeas& r, const NavInputs& in, float* cN, float* cE, float* dz);
  void logRange(const RangeMeas& q, const NavInputs& in, uint8_t status, float cN, float cE, float dz);
  float airAccel(const NavInputs& in, float va, float* dAdV) const;
  void learnDrag(const NavInputs& in, float dt);
  bool posAt(uint32_t t, float* pN, float* pE, float* h) const;
  void fillOut(const NavInputs& in);
  void groundRing(const NavInputs& in);
  void noteMeas(const RangeMeas& q, const NavInputs& in, uint32_t nowMs);
  void seedFromRing(float anchorUp);
  void ringFitStep(const NavInputs& in, float tS, float pN, float pE, float dz, float range, float sd, float horiz);
  void ringFitFinish(const NavInputs& in);
  bool fitVetoes(const float m[4], float tau, float pN, float pE, bool vioNow) const;
  void bankRange(const RangeMeas& r, const NavInputs& in, float pN, float pE, float h);
  void lockDongle(const float m[4], const float C[4][4], float tau);
  void startCheck(float pN, float pE, float horiz);
  void endCheck();
  void checkRange(const RangeMeas& r, const NavInputs& in, float pN, float pE, float dz, float dzVar);
  void settle(const float m[4], const float C[4][4], float tau);
  bool searching() const { return dlState_ != DL_LOCKED || checking_; }

  float x_[N];
  float P_[N][N];
  bool air_;          // air model running
  bool flown_;        // has been airborne this flight (landed = roll-out)
  uint32_t lastVioT_; // frame time of the last VIO result used on the roll-out
  bool aInit_;        // V-frame angle initialised from the first VIO frame
  uint8_t vioSeq_;    // reset_seq of the V frame in use
  float oN_, oE_;     // V-frame origin in NED (where that VIO session started)
  float oH_;          // height of that origin above take-off
  uint32_t lastUs_;
  bool first_;
  uint32_t lastVioMs_;
  uint32_t lastYawUpdUs_;
  uint16_t consecRejects_;

  static const int kHist = 32;  // 50 Hz x 32 = 0.64 s of history
  Hist hist_[kHist];
  int histHead_, histCount_;

  // Coarse history for late radio ranges: 5 Hz for 12 s.
  struct Hist2 { uint32_t t; float pN, pE, h; };
  static const int kHist2 = 60;
  Hist2 hist2_[kHist2];
  int hist2Head_, hist2Count_;
  uint32_t hist2LastUs_;
  RangeMeas rangeQ_[4];
  int rangeN_;
  uint32_t lastFtmMs_, lastRangeMs_, lastMeasMs_, lastFtmMeasMs_;
  float cdLearned_, prevVa_, dvF_;
  uint8_t rangeRejectRun_[2];
  float prevThr_;  // consecutive rejects: FTM, RSSI (counted apart)

  static const int kQ = 4;
  pilink::Vio vioQ_[kQ];
  int vioN_;
  pilink::Fix fixQ_;
  bool fixPending_;

  // Ground dongle
  DongleLocator loc_;
  RingFit fit_;                // where the FTM rings cross (shown; may lock early; re-checks the lock)
  float fitPN_, fitPE_, fitHoriz_;  // the newest ring in the fit: centre and horizontal radius
  uint32_t fitDisMs_;          // since when the re-check has disagreed (0 = it does not)
  uint8_t fitReopens_;
  uint8_t dlState_;
  float ringT_[8], ringR_[8];  // FTM ranges taken while still on the ground (s, slant m)
  uint8_t ringN_;
  uint32_t lastMoveUs_;
  bool moveSeen_;
  float r0_, sd0_;             // ground ring of this flight (0 = none)
  uint32_t softMs_;            // last weight-only update of the candidates
  uint32_t stage1Ms_;          // when ranges last made the plane's position wider, after a lock
  float nisEw_;                // smoothed FTM residual after the lock
  uint8_t sinceStage_;
  uint8_t rechecks_;
  // The check behind the lock (startCheck): loc_ searches again while the
  // lock stays in use.
  bool checking_;
  bool dlMovedNow_;            // the check moved the dongle with the range in hand
  uint32_t checkMs_;           // when it started
  uint8_t fitRun_;             // FTM ranges in a row that agreed with the lock
  float offN_, offE_;          // how far ranges have moved the plane's estimate since
  float chkNN_, chkNE_, chkEE_;  // the position's covariance at the start
  float dzLast_;
  float flown_m_;              // distance flown since the candidates were seeded
  bool besideLock_;            // located from a ring beside the take-off point (never checked)

  static const int kRec = 16;
  RangeRec rec_[kRec];
  int recN_, recHead_;
  uint16_t recSeq_;

  NavOutput out_;
  pilink::Vio last_;
  bool haveLast_;
};

}  // namespace fc

#endif  // FC_NAV_FILTER_H
