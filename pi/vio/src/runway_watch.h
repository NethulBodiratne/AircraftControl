// runway_watch.h - When to learn the runway, when to look for it and what to
// believe (docs/vio.md, "Runway recognition"). Shared by the Pi and the
// browser simulator.
#pragma once
#include "runway_map.h"

namespace vio {

class RunwayWatch {
 public:
  struct Rates {        // pictures a second compared on the way in
    float far = 2.0f;   // more than 60 m from the edge
    float mid = 4.0f;   // 60 to 20 m
    float near = 8.0f;  // closer
  };
  explicit RunwayWatch(RunwayMap& m) : map_(m) {}
  void setRates(const Rates& r) { rates_ = r; }
  // A new flight: the plane stands lined up, its tail wheel tailM behind the
  // main wheels on the runway's edge.
  void start(float tailM);

  // Is a picture taken now of any use? Cheap: ask before getting one. p: the
  // pose by the odometry (T frame of runway_map.h), t in seconds.
  bool wants(double t, const RunwayPose& p) const;
  // Uses it. true: fix is where the plane was, to be sent.
  bool frame(double t, const uint8_t* img, int stride, const RunwayPose& p, RunwayFix* fix);

  bool ready() const { return outlines_ > 0 && map_.width() > 0.0f; }  // learned: it can be recognised
  bool plain() const { return outlines_ > 1 && map_.width() <= 0.0f; }  // looked at, but it looks like its surroundings
  // The odometry started again: the poses from now on may be off by this much
  // more.
  // Its length by the latest pictures; 0 = its end was not seen.
  float length() const { return map_.length() > 0.0f ? map_.length() + (have_ ? b_.s[RunwayBelief::END] : 0.0f) : 0.0f; }
  const RunwayBelief& belief() const { return b_; }
  // Seconds from the picture last used to the next one wanted: the time there
  // is to work on it.
  float due() const { return due_; }
  void doubt(float sd, float yawSd);
  bool following() const { return have_; }
  // For tests and the status line
  int looks = 0, found = 0, sent = 0;

 private:
  bool ahead(const RunwayPose& p, float* out) const;
  float rate(float out) const;
  void moved(double t, const RunwayPose& p);
  static void turned(RunwayBelief* b, float dx, float dy);
  void cap(int i, float most);
  void fade(const RunwayPose& p, float d);
  RunwayMap& map_;
  Rates rates_;
  float edge_ = -0.65f;
  bool started_ = false, have_ = false;
  double lastLook_ = -1e9;
  float px_ = 0, py_ = 0, way_ = 0;       // odometry position and metres flown
  float flown_ = 0;                       // since the last look
  RunwayBelief b_, before_;               // how the odometry is off; before_: without the first match
  double at_ = -1.0;
  bool low_ = true;                       // the height was the rangefinder's
  float learnAt_ = -1e9f;
  bool wait_ = false;                     // a first match, waiting for a second
  int wrong_ = 0, outlines_ = 0, passes_ = 0;
  float due_ = 0.5f;
};

}  // namespace vio
