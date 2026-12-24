// runway_task.h - Runs the runway recognition (runway_watch.h) on the Pi, on a
// thread of its own, from the camera pictures and the VIO poses.
//
// Always the newest picture: the thread holds the one it works on, and at most
// one waits, replaced as soon as a newer one has its pose. When a comparison
// takes longer than the pictures come, the ones between are skipped, never
// queued. The result carries the time of its own picture; the flight computer
// moves it on to now with the odometry.
//
// All calls come from the main loop; the thread is inside.
#pragma once
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "config.h"
#include "core/pilink.h"
#include "runway_watch.h"
#include "vio_backend.h"

namespace vio {

class RunwayTask {
 public:
  explicit RunwayTask(const Config& cfg) : cfg_(cfg) {}
  ~RunwayTask() { stop(); }
  // rays: the direction each pixel of the w x h picture looks in, body axes;
  // arm: where the camera sits from the IMU, m.
  bool start(const std::vector<float>& rays, int w, int h, const float arm[3]);
  void stop();
  bool running() const { return running_; }

  void state(const pilink::State& s, int64_t tNs);  // from the flight computer, Pi time
  void frame(int64_t tNs, const uint8_t* img);      // w x h, no gaps between rows
  void result(const VioResult& r);                  // the pose of one of those pictures
  void lost();                                      // the VIO starts again: new frame V

  bool fix(int64_t* tNs, RunwayFix* f);  // a new one, once
  bool learned() const;                  // it can be recognised from now on
  bool runway(pilink::Runway* r) const;  // what has been learned, or that nothing was
  // The longest comparison since the last call, ms, and how long it could have
  // taken before the next picture was wanted. 0: there was none.
  void times(int* ms, int* dueMs);
  void counts(int* looks, int* sent, int* skipped, int* msMax);

 private:
  struct Picture { int64_t t = 0; std::vector<uint8_t> img; };
  struct Job { bool full = false, begin = false, doubt = false; float sd = 0, ax = 0, ay = 0; int64_t t = 0; RunwayPose p{}; std::vector<uint8_t> img; };
  void work();
  void anchor(const float pos[3], float x, float y);

  const Config& cfg_;
  bool running_ = false;
  int w_ = 0, h_ = 0;
  float arm_[3] = {0, 0, 0};
  std::unique_ptr<RunwayMap> map_;  // 3 MB
  std::unique_ptr<RunwayWatch> watch_;

  // Main loop only
  static const int kRing = 6;       // pictures waiting for their pose (0.3 s)
  Picture ring_[kRing];
  int ringAt_ = 0;
  pilink::State st_{};
  bool haveState_ = false, rolling_ = false, anchored_ = false, gone_ = false;
  bool begin_ = false;
  float doubt_ = 0;
  float turn_ = 0;                  // V heading minus the flight computer's
  int turnN_ = 0;
  float ox_ = 0, oy_ = 0, axis_ = 0;  // V position of T's origin, V heading of its x axis
  float height_ = 0, heightZ_ = 0;    // camera height with the last STATE, V z then
  int64_t lastT_ = 0, goneNs_ = 0;
  float stand_[3] = {0, 0, 0};
  float lastPos_[3] = {0, 0, 0}, lastVel_[2] = {0, 0}, lastYaw_ = 0;
  float tx_ = 0, ty_ = 0, tvx_ = 0, tvy_ = 0;  // last position and velocity in T

  // Shared with the thread
  mutable std::mutex m_;
  std::condition_variable cv_;
  std::thread th_;
  bool quit_ = false;
  Job next_;
  bool haveFix_ = false, learned_ = false, plain_ = false;
  int64_t fixT_ = 0;
  RunwayFix fix_{};
  pilink::Runway rwy_{};
  int looks_ = 0, sent_ = 0, skipped_ = 0, msMax_ = 0, msNow_ = 0, dueNow_ = 0;
};

}  // namespace vio
