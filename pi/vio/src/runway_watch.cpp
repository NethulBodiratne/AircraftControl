// runway_watch.cpp - see runway_watch.h
#include "runway_watch.h"

#include <math.h>

namespace vio {

namespace {
const float kLearnWay = 130.0f;   // m flown after the start while the odometry is still good
const float kYawDrift = 0.0004f;  // of its heading, rad/s
const float kDrift = 0.03f;       // its drift, m per m flown
inline float minf(float a, float b) { return a < b ? a : b; }
inline float maxf(float a, float b) { return a > b ? a : b; }
inline float absf(float a) { return a < 0 ? -a : a; }
}  // namespace

void RunwayWatch::start(float tailM) {
  map_.clear();
  edge_ = -tailM;
  started_ = true;
  have_ = wait_ = false;
  lastLook_ = -1e9;
  px_ = py_ = way_ = ox_ = oy_ = oyaw_ = 0.0f;
  sx_ = sy_ = 0.1f;
  syaw_ = 0.008f;
  yawAt_ = -1.0;
  learnAt_ = -1e9f;
  wrong_ = outlines_ = passes_ = 0;
  looks = found = sent = 0;
}

// On the way in to the runway, or over it: near enough and looking along it,
// from either end. out: m still to go to its near end.
bool RunwayWatch::ahead(const RunwayPose& p, float* out) const {
  const float x = p.x + ox_, y = p.y + oy_, c = cosf(p.yaw + oyaw_);
  const float d = c > 0.0f ? edge_ - x : x - 20.0f;          // (the far end: about there)
  *out = maxf(d, 0.0f);
  return absf(c) > 0.80f && d < 130.0f && d > -40.0f && absf(y) < 25.0f + 0.4f * maxf(d, 0.0f);
}

bool RunwayWatch::wants(double t, const RunwayPose& p) const {
  if (!started_ || !map_.hasCamera() || absf(p.roll) > 0.6f) return false;
  const float dx = p.x - px_, dy = p.y - py_, way = way_ + sqrtf(dx * dx + dy * dy);
  if (way < kLearnWay && !have_) return way - learnAt_ > (p.h < 1.0f ? 1.0f : 2.0f);
  float out;
  if (!ready() || p.h < 0.6f || !ahead(p, &out)) return false;   // on the wheels the view is too flat to tell
  const float hz = out > 60.0f ? rates_.far : out > 20.0f ? rates_.mid : rates_.near;
  return hz > 0.0f && t - lastLook_ >= 1.0 / hz - 0.01;
}

void RunwayWatch::moved(double t, const RunwayPose& p) {
  (void)t;
  const float dx = p.x - px_, dy = p.y - py_, d = sqrtf(dx * dx + dy * dy);
  px_ = p.x;
  py_ = p.y;
  way_ += d;
  sx_ = minf(sx_ + kDrift * d, 12.0f);
  sy_ = minf(sy_ + kDrift * d, 12.0f);
}

bool RunwayWatch::frame(double t, const uint8_t* img, int stride, const RunwayPose& p, RunwayFix* fix) {
  if (!wants(t, p)) return false;
  if (yawAt_ < 0.0) yawAt_ = t;
  moved(t, p);
  if (way_ < kLearnWay && !have_) {
    learnAt_ = way_;
    map_.learn(img, stride, p);
    // Its shape as soon as the plane is off it, and again with all of the
    // climb-out seen.
    if ((outlines_ == 0 && (p.x > 30.0f || way_ > 45.0f)) || (outlines_ == 1 && way_ > kLearnWay - 25.0f)) {
      ++outlines_;
      map_.outline(edge_);
    }
    return false;
  }
  lastLook_ = t;
  ++looks;
  RunwayPose q = p;
  q.x += ox_;
  q.y += oy_;
  q.yaw += oyaw_;
  const float search = minf(maxf(2.5f * maxf(sx_, sy_), 1.5f), 12.0f);
  const float dt = static_cast<float>(t - yawAt_) * kYawDrift, yawSd = minf(sqrtf(syaw_ * syaw_ + dt * dt), 0.06f);
  RunwayFix f;
  if (!map_.match(img, stride, q, search, &f, yawSd)) return false;
  ++found;
  // Believed only when it fits what is known, and the first one only once a
  // second one says the same.
  const float dx = f.x - q.x, dy = f.y - q.y;
  if (!have_) {
    const float since = 0.03f * (way_ - wayW_) + 0.3f;
    const float ax = dx + 0.0f - wx_, ay = dy - wy_;
    const bool agree = wait_ && absf(ax) < 2.5f * sqrtf(f.sdx * f.sdx + wsx_ * wsx_) + since && absf(ay) < 2.5f * sqrtf(f.sdy * f.sdy + wsy_ * wsy_) + since;
    wait_ = true;
    wx_ = dx;
    wy_ = dy;
    wsx_ = f.sdx;
    wsy_ = f.sdy;
    wayW_ = way_;
    if (!agree) return false;
    have_ = true;
  } else if (absf(dx) > 3.0f * sqrtf(f.sdx * f.sdx + sx_ * sx_) + 0.3f || absf(dy) > 3.0f * sqrtf(f.sdy * f.sdy + sy_ * sy_) + 0.3f) {
    if (++wrong_ >= 4) { have_ = wait_ = false; wrong_ = 0; }  // the same answer again and again: start afresh
    return false;
  }
  wrong_ = 0;
  // Blend into the odometry's offset (a small Kalman filter each way).
  const float kx = sx_ * sx_ / (sx_ * sx_ + f.sdx * f.sdx), ky = sy_ * sy_ / (sy_ * sy_ + f.sdy * f.sdy);
  ox_ += kx * dx;
  oy_ += ky * dy;
  oyaw_ += f.dyaw;
  syaw_ = maxf(f.sdyaw, 0.8f * yawSd);
  yawAt_ = t;
  // (Never as sure as many looks would make it: their errors are alike.)
  sx_ = maxf(sx_ * sqrtf(1.0f - kx), 0.7f * f.sdx);
  sy_ = maxf(sy_ * sqrtf(1.0f - ky), 0.7f * f.sdy);
  *fix = f;
  ++sent;
  // A pass over it shows more: learn that too. If the far end was not seen at
  // take-off it may be now.
  if (sx_ < 1.0f && sy_ < 0.6f) {
    q.x = p.x + ox_;
    q.y = p.y + oy_;
    q.yaw = p.yaw + oyaw_;
    map_.learn(img, stride, q);
    float out;
    if (map_.length() <= 0.0f && q.h > 2.0f && ahead(p, &out) && out <= 0.0f && ++passes_ % 6 == 0) map_.findEnd();
  }
  return true;
}

// Its track was lost and taken up again: more doubt about the position.
void RunwayWatch::doubt(float sd, float yawSd) {
  sx_ = minf(sqrtf(sx_ * sx_ + sd * sd), 12.0f);
  sy_ = minf(sqrtf(sy_ * sy_ + sd * sd), 12.0f);
  syaw_ = minf(sqrtf(syaw_ * syaw_ + yawSd * yawSd), 0.06f);
  wait_ = false;
}

}  // namespace vio
