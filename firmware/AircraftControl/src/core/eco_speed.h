// eco_speed.h - Finds and flies the speed that goes farthest on the battery.
//
// Four parts:
//
//  1. How fast is it flying? With a pitot: that. Without: two independent
//     estimates weighed by how good each one is. The navigation's airspeed
//     (camera, wind, thrust and drag) is best when fast. The lift is best when
//     slow: the wing's angle to the air (nose angle less climb angle) and the
//     load on the wing give the speed, and near the stall one degree is under
//     half a metre per second. The two numbers that turn the angle into lift
//     (nose angle at zero lift, degrees per lift) are learned while fast,
//     where the navigation's error matters least, and belong to the plane.
//  2. What does each speed cost? Power = p0 + p1 v^3 + p2 n^2 / v (electronics,
//     drag of the shape, drag of the lift; n = load in a turn), learned from
//     the battery's current and voltage on every flight. Starts from the
//     plane's data.
//  3. Which speed is best? The least energy per metre over the ground: a
//     little faster into the wind, a little slower with it. Never below
//     eco_margin x the stall speed in the bank flown, with more on top in
//     gusts and while the speed is not known well.
//  4. The throttle for it: what drag and climb need at that speed and bank,
//     corrected by the speed error.
//
// Not trusted (speed unknown to better than about 1 m/s, or no camera and no
// pitot for 5 s): ok() is false and the caller flies its fixed throttle.
// Pure logic (no Arduino), unit-tested on the PC.
#ifndef FC_ECO_SPEED_H
#define FC_ECO_SPEED_H

#include <stdint.h>

namespace fc {

// What the plane has learned about itself. Kept between flights.
struct EcoLearned {
  float a0;        // rad, nose angle (to the air) at zero lift
  float slope;     // rad per unit of lift coefficient
  float p[3];      // power curve: W, W/(1000 m^3/s^3), W/(0.1 s/m)
  uint8_t aKnown;  // a0 and slope come from a flight
  uint8_t pKnown;  // the power curve comes from a flight
  uint16_t reserved;
  float mass;      // kg the power curve was learned at
};

struct EcoInputs {
  uint32_t nowMs;
  float dt;
  bool airborne;
  bool active;       // this phase flies the tuned speed
  bool pitotOk;
  float pitot;       // m/s
  bool navOk;        // navigation has an airspeed
  bool navVio;       // ... held by the camera (good enough to learn from)
  float navVa, navSd;
  float tail;        // m/s, wind from behind along the way flown (0 = circling or unknown)
  float pitch, roll; // rad
  float rollSp;      // rad, bank asked for
  float vz, vzSp;    // m/s up
  float nz;          // load on the wing: 1 in level flight
  float power;       // W from the battery, < 0 = not measured
  float rho, mass, wingArea, wingSpan;
  float thrust0, propSpeed, thrRef;  // in-flight thrust model (nav_filter.h)
  float cd0;         // drag coefficient (learned by the navigation, or cd0_air)
  float vs;          // m/s, stall speed at 1 g
  float margin;      // eco_margin
  float thrMax;
  bool endurance;    // longest time instead of distance
  bool slowest;      // a leg to be flown slowly: the floor itself
  float force;       // m/s, speed to hold (calibration sweep), 0 = none
};

class EcoSpeed {
 public:
  EcoSpeed();
  // New flight: keeps what belongs to the plane.
  void reset();
  void load(const EcoLearned& l);
  // Forget it all (another propeller, motor or wing, the board moved).
  void forget();
  const EcoLearned& learned() const { return l_; }
  void step(const EcoInputs& in);

  bool ok() const { return ok_; }            // speed known well enough to fly by it
  bool low() const { return low_; }          // too slow: full power, gentle bank
  float throttle() const { return thr_; }    // for the target speed (ok() only)
  float speed() const { return v_; }         // m/s airspeed, best estimate
  float speedSd() const { return vSd_; }
  float target() const { return target_; }
  float floorSpeed() const { return floor_; }
  float best() const { return best_; }       // from the power curve alone
  float powerAt(float v, float n) const;     // W
  bool powerLearned() const { return nP_ >= 3 || l_.pKnown; }
  uint16_t samples() const { return nP_; }
  float liftSpeed() const { return vL_; }
  bool changed() const { return changed_; }  // something worth saving was learned
  void clearChanged() { changed_ = false; }

  // Extra cruise throttle in a bank for a plane flown at a fixed throttle:
  // none in level flight, 0.05 at 30 degrees, growing with the lift needed.
  static float bankThrottle(float roll);

 private:
  void estimate(const EcoInputs& in);
  void learnLift(const EcoInputs& in);
  void learnPower(const EcoInputs& in);
  void priorPower(const EcoInputs& in);

  EcoLearned l_;
  bool seeded_, ok_, low_, changed_;
  float v_, vSd_, vL_, vLSd_;
  float aLp_, nLp_, nGust_, nFast_;       // angle to the air, load, gustiness
  float pa_[2][2];                         // covariance of a0, slope
  float pp_[3][3];                         // covariance of the power curve
  float learnT_;
  float airT_, levelT_, okT_, lowT_, clearT_;
  // power averaging window
  float wT_, wP_, wV_, wN_, wVz_, wV0_;
  uint16_t nP_;
  float target_, floor_, best_, thr_, integ_, nHold_;
  float probeT_, blindT_;
  bool seen_;
  uint8_t probes_, maxProbes_;
  uint32_t bestMs_;
};

}  // namespace fc

#endif  // FC_ECO_SPEED_H
