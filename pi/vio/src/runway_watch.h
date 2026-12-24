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
    float mid = 2.0f;   // 60 to 20 m
    float near = 4.0f;  // closer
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

  bool ready() const { return extended_ && map_.ready(); }  // enough learned to recognise it
  // For tests and the status line
  int looks = 0, found = 0, sent = 0;

 private:
  bool ahead(const RunwayPose& p, float* out) const;
  void moved(double t, const RunwayPose& p);
  RunwayMap& map_;
  Rates rates_;
  float edge_ = -0.65f;
  bool started_ = false, extended_ = false, have_ = false;
  double lastLearn_ = -1e9, lastLook_ = -1e9;
  float px_ = 0, py_ = 0, way_ = 0;       // odometry position and metres flown
  float ox_ = 0, oy_ = 0, oyaw_ = 0;      // odometry -> map: what the last fix said
  float syaw_ = 0.01f;                    // rad
  double yawAt_ = 0;
  float sx_ = 0.1f, sy_ = 0.1f;           // m, how well that is known
  float learnAt_ = -1e9f, learnX_ = 0;
  bool wait_ = false;                     // a first match, waiting for a second
  float wx_ = 0, wy_ = 0, wsx_ = 0, wsy_ = 0, wayW_ = 0;
  int wrong_ = 0;
};

}  // namespace vio
