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
// States (7):  pN pE   position from the take-off point, m
//              Va      airspeed, m/s
//              wN wE   wind (the air's velocity over the ground), m/s
//              a       angle from the V frame to NED: heading_NED = yaw_V + a
//              s       VIO scale: distances in V = s * true distances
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
// Without VIO the filter dead-reckons on the attitude heading with the last
// airspeed and wind; its position uncertainty then grows until the
// flight controller stops trusting it.
//
// Height: VIO's own height (divided by the scale) is offered to the flight
// controller, which uses it only when no barometer is available.
//
// Cost: 7x7 matrices, run at 50 Hz (not every 200 Hz cycle) to save power.
#ifndef FC_NAV_FILTER_H
#define FC_NAV_FILTER_H

#include <stdint.h>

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
};

class NavFilter {
 public:
  NavFilter();
  void reset();

  // Queue a VIO result / position fix (processed in the next step()).
  void addVio(const pilink::Vio& m);
  void addFix(const pilink::Fix& m);

  // Advance to in.nowUs and apply the queued measurements.
  void step(const NavInputs& in);

  const NavOutput& out() const { return out_; }

  // ---- for tests ----
  float state(int i) const { return x_[i]; }
  float cov(int i, int j) const { return P_[i][j]; }

  enum { N = 7, PN = 0, PE = 1, VA = 2, WN = 3, WE = 4, A = 5, S = 6 };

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
  bool update(int m, const float* z, const float* hx, const float (*H)[N], const float* R, float gate,
              int angleRow = -1);
  void processVio(const pilink::Vio& v, const NavInputs& in);
  void processFix(const pilink::Fix& f, const NavInputs& in);
  void fillOut(const NavInputs& in);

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

  static const int kQ = 4;
  pilink::Vio vioQ_[kQ];
  int vioN_;
  pilink::Fix fixQ_;
  bool fixPending_;

  NavOutput out_;
  pilink::Vio last_;
  bool haveLast_;
};

}  // namespace fc

#endif  // FC_NAV_FILTER_H
