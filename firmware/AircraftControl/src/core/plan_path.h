// The way a flight plan is flown: the shortest path through all its points for
// a plane that cannot turn tighter than a certain radius (docs/flight-plan.md).
//
// Between two points, with the direction at each given, the shortest such path
// is known (Dubins, 1957): at most three pieces, each a full-bank turn or a
// straight line. Which direction to pass each point in is found from the last
// point back to the first: for 36 directions at every point, the shortest way
// from there to the end. Then the way onward is a look-up from wherever the
// plane is.
//
// The work is done in small steps (step(), one per control cycle), on the ground
// once the plan is there and again when the dongle is found (the wind is known
// then). Until it is done a direction half way between the legs is used, which
// is nearly as good.
//
// The ground station draws the same path with this same code (sim/wasm).
#ifndef FC_PLAN_PATH_H
#define FC_PLAN_PATH_H

#include <stdint.h>

#include "flight_plan.h"

namespace fc {

struct PathPose { float n, e, h; };  // m, rad (direction of travel)

struct PathLeg {
  PathPose from;
  float R;            // m
  float len[3];       // m
  int8_t turn[3];     // 1 right, -1 left, 0 straight
  float length() const { return len[0] + len[1] + len[2]; }
  // The place s metres along (before the start and past the end: straight on);
  // curve: 1/m, + to the right.
  PathPose at(float s, float* curve) const;
};

// The shortest way from a to b turning no tighter than R. From a place back to
// itself in the same direction: once round. Returns its length, 1e9 = none.
float shortestWay(const PathPose& a, const PathPose& b, float R, PathLeg* leg);

struct PathPoint {
  float n, e;        // m from the dongle
  float alt;
  float circle;      // m, 0 = passed; else circled, + clockwise
  float R;           // m, turning radius on the way to it
};

// May the plane be there? (No-fly areas, geofence.)
typedef bool (*PathBlocked)(void* ctx, float n, float e, float alt);

class PlanPath {
 public:
  void clear() { n_ = 0; stage_ = NONE; }
  // near: m the path may stay away from a point where that makes it shorter.
  void begin(const PathPoint* p, uint8_t n, uint8_t laps, float near, PathBlocked blocked, void* ctx);
  bool step();                        // does a little; true once all is done
  bool ready() const { return stage_ == DONE; }
  bool working() const { return stage_ == TABLE || stage_ == TRACE; }

  // The way from a pose to point i in round lap. false: point i is a circle the
  // plane is already inside of.
  bool leg(const PathPose& from, uint8_t lap, uint8_t i, PathLeg* out) const;
  // Direction of the best start at point 0 (for drawing).
  PathPose first() const;
  // Where circle i is left for the next point, about.
  PathPose leaving(uint8_t i) const;
  // Turned inside of, because the swing round the point would lead where the
  // plane may not be; how far off the point the path then passes, m.
  bool inside(uint8_t i) const { return (inside_ >> i) & 1u; }
  float miss(uint8_t lap, uint8_t i) const;
  // Points whose way still leads there.
  uint32_t blockedLegs() const { return left_; }

  static float turnRadius(float airspeed, float wind);
  static const int kDirs = 36;

 private:
  enum Stage { NONE = 0, TABLE, TRACE, DONE };
  bool lastOfAll(uint8_t lap, uint8_t i) const { return i + 1 >= n_ && lap + 1 >= laps_; }
  void aim(uint8_t lap, uint8_t i, float* n, float* e) const;
  float corner(uint8_t i, float* un, float* ue, float* cut) const;
  float target(const PathPose& from, uint8_t lap, uint8_t i, PathLeg* out, float* rest) const;
  float guess(const PathPose& from, uint8_t lap, uint8_t i) const;
  void startTable();
  void traceLeg();

  PathPoint p_[kPlanMax];
  float togo_[2][kPlanMax][kDirs];   // m to the end; [0] in the last round, [1] in the ones before
  uint8_t n_ = 0, laps_ = 1, stage_ = NONE;
  float near_ = 0.0f;
  uint32_t inside_ = 0, left_ = 0;
  PathBlocked blocked_ = nullptr;
  void* ctx_ = nullptr;
  // where the work is
  int8_t pass_ = 0;
  int16_t at_ = 0;
  uint8_t dir_ = 0, again_ = 0;
  bool more_ = false;
  PathPose pose_;
};

}  // namespace fc

#endif  // FC_PLAN_PATH_H
