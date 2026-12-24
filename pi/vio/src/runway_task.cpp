#include "runway_task.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "affinity.h"
#include "core/fc_types.h"
#include "frames.h"
#include "system.h"

namespace vio {

namespace {
const uint8_t kPhaseRoll = FC_PHASE_TAKEOFF_ROLL;
float wrap(float a) { return std::atan2(std::sin(a), std::cos(a)); }
}  // namespace

bool RunwayTask::start(const std::vector<float>& rays, int w, int h, const float arm[3]) {
  stop();
  if (!cfg_.runway || rays.size() != static_cast<size_t>(3 * w) * h) return false;
  if (!map_) {
    map_.reset(new RunwayMap());
    watch_.reset(new RunwayWatch(*map_));
  }
  if (!map_->setCamera(rays.data(), w, h, cfg_.runwayMaxDownDeg * 0.0174533f)) return false;
  RunwayWatch::Rates hz;
  hz.far = cfg_.runwayHzFar;
  hz.mid = cfg_.runwayHzMid;
  hz.near = cfg_.runwayHzNear;
  watch_->setRates(hz);
  w_ = w;
  h_ = h;
  std::memcpy(arm_, arm, sizeof(arm_));
  for (Picture& p : ring_) p.t = 0;
  haveState_ = rolling_ = anchored_ = gone_ = begin_ = false;
  turnN_ = 0;
  doubt_ = 0;
  lastT_ = 0;
  quit_ = false;
  next_.full = false;
  haveFix_ = learned_ = plain_ = false;
  looks_ = sent_ = skipped_ = msMax_ = msNow_ = dueNow_ = 0;
  running_ = true;
  th_ = std::thread([this] { work(); });
  return true;
}

void RunwayTask::stop() {
  if (!running_) return;
  {
    std::lock_guard<std::mutex> l(m_);
    quit_ = true;
  }
  cv_.notify_one();
  th_.join();
  running_ = false;
}

void RunwayTask::state(const pilink::State& s, int64_t tNs) {
  if (!running_) return;
  const bool roll = s.armed && s.phase == kPhaseRoll && !(haveState_ && st_.armed && st_.phase == kPhaseRoll);
  st_ = s;
  haveState_ = true;
  height_ = cfg_.camHeightM + (s.agl_m >= 0.0f ? s.agl_m : s.altitude_m);
  heightZ_ = lastPos_[2];
  if (lastT_ && std::llabs(tNs - lastT_) < 90000000LL) {
    // How the two headings differ, averaged until the runway frame is set.
    const float d = wrap(lastYaw_ - s.yaw_rad);
    if (turnN_ == 0) turn_ = d;
    else if (!anchored_) turn_ = wrap(turn_ + wrap(d - turn_) / std::min(turnN_ + 1, 10));
    ++turnN_;
  }
  if (!roll && !rolling_) std::memcpy(stand_, lastPos_, sizeof(stand_));  // where it stands
  if (roll) {                                               // a new flight begins here
    rolling_ = true;
    anchored_ = gone_ = false;
  }
}

void RunwayTask::frame(int64_t tNs, const uint8_t* img) {
  if (!running_ || !rolling_) return;
  Picture& p = ring_[ringAt_];
  ringAt_ = (ringAt_ + 1) % kRing;
  p.t = tNs;
  p.img.assign(img, img + static_cast<size_t>(w_) * h_);
}

// From here on the V frame is tied to the runway frame T: the plane is at
// (x, y) in it now.
void RunwayTask::anchor(const float pos[3], float x, float y) {
  axis_ = wrap(st_.heading_ref_rad + turn_);
  const float c = std::cos(axis_), s = std::sin(axis_);
  ox_ = pos[0] - (c * x - s * y);
  oy_ = pos[1] - (s * x + c * y);
  anchored_ = true;
}

void RunwayTask::result(const VioResult& r) {
  if (!running_) return;
  float pos[3], vel[3];
  worldToV(r.pos, pos);
  worldToV(r.vel, vel);
  const float yaw = yawInV(r.R);
  const int64_t before = lastT_;
  lastT_ = r.tNs;
  if (before == 0) heightZ_ = pos[2];
  std::memcpy(lastPos_, pos, sizeof(pos));
  lastYaw_ = yaw;
  if (!rolling_ || !haveState_ || turnN_ == 0) return;
  if (!anchored_) {
    if (gone_) {                                            // tracking was lost: carry on from the last place
      const float dt = std::min(1e-9f * static_cast<float>(r.tNs - goneNs_), 20.0f);
      anchor(pos, tx_ + tvx_ * dt, ty_ + tvy_ * dt);
      doubt_ = 1.0f + 1.5f * dt;
      gone_ = false;
    } else {
      anchor(stand_, 0.0f, 0.0f);
      begin_ = true;
    }
  }
  const float c = std::cos(axis_), s = std::sin(axis_), dx = pos[0] - ox_, dy = pos[1] - oy_;
  tx_ = c * dx + s * dy;
  ty_ = -s * dx + c * dy;
  tvx_ = c * vel[0] + s * vel[1];
  tvy_ = -s * vel[0] + c * vel[1];
  for (Picture& f : ring_) {
    if (f.t != r.tNs) continue;
    // Body axes in V: V is Basalt's world turned half round about x.
    const double *R = r.R;
    RunwayPose p;
    const float up = -(pos[2] - heightZ_);
    p.pitch = static_cast<float>(std::asin(std::max(-1.0, std::min(1.0, R[6]))));
    p.roll = static_cast<float>(std::atan2(-R[7], -R[8]));
    p.yaw = wrap(yaw - axis_);
    // The camera, not the IMU: arm_ ahead of it.
    const float cx = static_cast<float>(R[0] * arm_[0] + R[1] * arm_[1] + R[2] * arm_[2]);
    const float cy = -static_cast<float>(R[3] * arm_[0] + R[4] * arm_[1] + R[5] * arm_[2]);
    const float ax = c * cx + s * cy, ay = -s * cx + c * cy;
    p.x = tx_ + ax;
    p.y = ty_ + ay;
    p.h = std::max(0.1f, height_ + up);
    {
      std::lock_guard<std::mutex> l(m_);
      if (next_.full) ++skipped_;                           // the newer picture takes its place
      next_.full = true;
      next_.begin |= begin_;
      if (doubt_ > 0.0f) { next_.doubt = true; next_.sd = doubt_; }
      begin_ = false;
      doubt_ = 0.0f;
      next_.t = f.t;
      next_.p = p;
      next_.ax = ax;
      next_.ay = ay;
      next_.img.swap(f.img);
      f.t = 0;
    }
    cv_.notify_one();
    break;
  }
}

void RunwayTask::lost() {
  if (!running_) return;
  if (anchored_) {
    gone_ = true;
    goneNs_ = lastT_;
  }
  anchored_ = false;
  lastT_ = 0;
  turnN_ = 0;
  for (Picture& p : ring_) p.t = 0;
}

void RunwayTask::work() {
  // Beside the main loop and the tracking, behind both.
  if (cfg_.pinThreads && onlineCores() >= 4) pinThisThread({0, 1});
  lowerThisThread();
  Job job;
  for (;;) {
    {
      std::unique_lock<std::mutex> l(m_);
      cv_.wait(l, [this] { return quit_ || next_.full; });
      if (quit_) return;
      std::swap(job, next_);
      next_.full = next_.begin = next_.doubt = false;
    }
    if (job.begin) watch_->start(cfg_.tailEdgeM);
    if (job.doubt) watch_->doubt(job.sd, 0.03f);
    const double t = 1e-9 * static_cast<double>(job.t);
    if (!watch_->wants(t, job.p)) continue;
    const int64_t t0 = monotonicNs();
    RunwayFix f;
    const bool ok = watch_->frame(t, job.img.data(), w_, job.p, &f);
    const int ms = static_cast<int>((monotonicNs() - t0) / 1000000);
    std::lock_guard<std::mutex> l(m_);
    msMax_ = std::max(msMax_, ms);
    const int due = std::max(1, static_cast<int>(1000.0f * watch_->due()));
    if (dueNow_ == 0 || static_cast<long>(ms) * dueNow_ >= static_cast<long>(msNow_) * due) {  // the one nearest its limit
      msNow_ = std::max(ms, 1);
      dueNow_ = due;
    }
    looks_ = watch_->looks;
    sent_ = watch_->sent;
    learned_ = watch_->ready();
    plain_ = watch_->plain();
    rwy_.axis_rad = map_->slope();
    rwy_.centre_m = map_->centre();
    rwy_.width_m = map_->width();
    rwy_.length_m = watch_->length();
    if (ok) {
      haveFix_ = true;
      fixT_ = job.t;
      fix_ = f;
      fix_.x -= job.ax;                                     // of the IMU again
      fix_.y -= job.ay;
    }
  }
}

bool RunwayTask::fix(int64_t* tNs, RunwayFix* f) {
  std::lock_guard<std::mutex> l(m_);
  if (!haveFix_) return false;
  haveFix_ = false;
  *tNs = fixT_;
  *f = fix_;
  return true;
}

bool RunwayTask::learned() const {
  std::lock_guard<std::mutex> l(m_);
  return learned_;
}

bool RunwayTask::runway(pilink::Runway* r) const {
  std::lock_guard<std::mutex> l(m_);
  if (!learned_ && !plain_) return false;
  *r = rwy_;
  return true;
}

void RunwayTask::times(int* ms, int* dueMs) {
  std::lock_guard<std::mutex> l(m_);
  *ms = msNow_;
  *dueMs = dueNow_;
  msNow_ = dueNow_ = 0;
}

void RunwayTask::counts(int* looks, int* sent, int* skipped, int* msMax) {
  std::lock_guard<std::mutex> l(m_);
  *looks = looks_;
  *sent = sent_;
  *skipped = skipped_;
  *msMax = msMax_;
}

}  // namespace vio
