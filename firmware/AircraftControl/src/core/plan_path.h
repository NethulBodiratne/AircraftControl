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
// Ways that lead where the plane may not be (no-fly areas, geofence) count as
// far longer, so that the next best is taken: a turn the other way, a loop
// round the point. Where a leg passes an area, ways by a place beside either of
// the area's ends are tried as well.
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
  uint8_t n;          // pieces: 3, or 6 by a place in between
  float len[6];       // m
  int8_t turn[6];     // 1 right, -1 left, 0 straight
  float length() const { float s = 0.0f; for (uint8_t k = 0; k < n; ++k) s += len[k]; return s; }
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

// Where the plane may be.
class PathGround {
 public:
  // m from here to the nearest place it may not be; negative: this is one.
  virtual float room(float n, float e, float alt) const = 0;
  // Areas to go round (lines with a distance round them): their ends.
  virtual uint8_t areas() const { return 0; }
  virtual bool area(uint8_t, float, PathPose*, PathPose*) const { return false; }  // false: does not count at this height

 protected:
  ~PathGround() = default;   // (never deleted through this)
};

class PlanPath {
 public:
  // The search for the way to one point, a slice at a time.
  struct Search {
    PathPose from;
    uint8_t lap = 0, i = 0;
    bool vias = false, active = false, second = false;
    int16_t k = 0, by = -1;
    float best = 0.0f, rest = 0.0f;
    PathLeg leg, first;
  };

  void clear() { n_ = 0; stage_ = NONE; }
  // near: m the path may stay away from a point where that makes it shorter.
  void begin(const PathPoint* p, uint8_t n, uint8_t laps, float near, const PathGround* ground);
  bool step();                        // does a little; true once all is done
  bool ready() const { return stage_ == DONE; }
  bool working() const { return stage_ == TABLE || stage_ == TRACE; }

  // The way from a pose to point i in round lap. false: point i is a circle the
  // plane is already inside of.
  bool leg(const PathPose& from, uint8_t lap, uint8_t i, PathLeg* out) const;
  // The same in slices: begin, then search() until it is true; found(): there is a way (s.leg).
  void begin(Search* s, const PathPose& from, uint8_t lap, uint8_t i) const;
  bool search(Search* s) const;
  static bool found(const Search& s) { return s.best < 1e8f; }
  // Other turning radii (the wind is known now): for the ways, the table stays.
  void radius(uint8_t i, float R) { if (i < n_) p_[i].R = R; }
  // How much one slice does; as many area distances (each about 0.2 us on the ESP32-S3).
  void slice(uint16_t n) { slice_ = n; }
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

  static float turnRadius(float airspeed, float wind, float bankDeg);
  static const int kDirs = 36;
  static const int kBeside = 20, kVias = 2 * kBeside;   // places beside an area, passed in one direction; of two areas

 private:
  enum Stage { NONE = 0, TABLE, TRACE, DONE };
  bool lastOfAll(uint8_t lap, uint8_t i) const { return i + 1 >= n_ && lap + 1 >= laps_; }
  void aim(uint8_t lap, uint8_t i, float* n, float* e) const;
  float corner(uint8_t i, float* un, float* ue, float* cut) const;
  float way(const PathPose& a, const PathPose& b, float R, float alt, float limit, PathLeg* out) const;
  bool via(uint8_t i, int u, PathPose* p) const;
  void pickAreas(uint8_t i);
  float guess(const PathPose& from, uint8_t lap, uint8_t i) const;
  void startTable();
  void traceLeg();

  PathPoint p_[kPlanMax];
  float togo_[2][kPlanMax][kDirs];   // m to the end; [0] in the last round, [1] in the ones before
  float viaTogo_[2][kPlanMax][kVias];  // the same from the places beside the areas on the way to a point
  int8_t near2_[kPlanMax][2];        // those areas, -1 = none
  uint8_t n_ = 0, laps_ = 1, stage_ = NONE;
  float near_ = 0.0f;
  uint32_t inside_ = 0, left_ = 0;
  const PathGround* ground_ = nullptr;
  // where the work is
  int8_t pass_ = 0;
  int16_t at_ = 0;
  uint8_t dir_ = 0, again_ = 0;
  bool more_ = false, vias_ = false;
  uint16_t slice_ = 1500;
  mutable uint32_t work_ = 0;
  Search now_;
  PathPose pose_;
};

}  // namespace fc

#endif  // FC_PLAN_PATH_H
