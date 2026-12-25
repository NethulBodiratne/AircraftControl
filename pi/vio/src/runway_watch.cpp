// runway_watch.cpp - see runway_watch.h
#include "runway_watch.h"

#include <math.h>

namespace vio {

namespace {
const float kLearnWay = 130.0f;   // m flown after the start while the odometry is still good
const float kYawDrift = 0.0004f;  // of its heading, rad/s
const float kDrift = 0.03f;       // its drift, m per m flown: a scale that is off, mostly
const float kWander = 0.05f;      // and what is no scale: m per root m
const float kSay = 3.0f;    // how much a picture says: this many times the share of the way to go flown since the last
const float kFade = 1.5f;   // and how fast what it said is forgotten, the same way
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
  px_ = py_ = way_ = flown_ = 0.0f;
  b_.reset();
  at_ = -1.0;
  low_ = true;
  learnAt_ = -1e9f;
  wrong_ = outlines_ = passes_ = 0;
  looks = found = sent = 0;
}

// On the way in to the runway, or over it: near enough and looking along it,
// from either end. out: m still to go to its near end.
bool RunwayWatch::ahead(const RunwayPose& p, float* out) const {
  const float x = p.x + b_.s[RunwayBelief::X], y = p.y + b_.s[RunwayBelief::Y], c = cosf(p.yaw + b_.s[RunwayBelief::YAW]);
  const float len = map_.length();
  const float d = c > 0.0f ? edge_ - x : x - (len > 0.0f ? edge_ + len : 20.0f);  // (a far end not seen: about there)
  *out = maxf(d, 0.0f);
  return absf(c) > 0.80f && d < 130.0f && d > -40.0f && absf(y) < 25.0f + 0.4f * maxf(d, 0.0f);
}

// Pictures a second, out metres from the runway
float RunwayWatch::rate(float out) const { return out > 60.0f ? rates_.far : out > 20.0f ? rates_.mid : rates_.near; }

bool RunwayWatch::wants(double t, const RunwayPose& p) const {
  if (!started_ || !map_.hasCamera() || absf(p.roll) > 0.6f) return false;
  const float dx = p.x - px_, dy = p.y - py_, way = way_ + sqrtf(dx * dx + dy * dy);
  if (way < kLearnWay && !have_) return way - learnAt_ > (p.h < 1.0f ? 1.0f : 2.0f);
  float out;
  if (!ready() || p.h < 0.42f || !ahead(p, &out)) return false;   // on the wheels the view is too flat to tell
  const float hz = rate(out);
  return hz > 0.0f && t - lastLook_ >= 1.0 / hz - 0.01;
}

// The plane has moved on: how much less sure is that?
void RunwayWatch::moved(double t, const RunwayPose& p) {
  typedef RunwayBelief B;
  const float dx = p.x - px_, dy = p.y - py_, d = sqrtf(dx * dx + dy * dy);
  const float dt = at_ < 0.0 ? 0.0f : static_cast<float>(t - at_);
  px_ = p.x;
  py_ = p.y;
  at_ = t;
  way_ += d;
  flown_ += d;
  if (way_ < kLearnWay && !have_) return;                    // (the map is made with these errors in it)
  // A heading that is off turns the way flown with it.
  if (have_ || wait_) {
    b_.s[B::X] -= b_.s[B::YAW] * dy;
    b_.s[B::Y] += b_.s[B::YAW] * dx;
    turned(&b_, dx, dy);
    fade(p, d);
  }
  const float q = have_ ? kWander * kWander * d + 1e-4f * d * d : kDrift * kDrift * d * d + 2.0f * kDrift * d * b_.sd(B::X);
  b_.P[B::X][B::X] += q;
  b_.P[B::Y][B::Y] += have_ ? 0.5f * q : q;
  cap(B::X, 144.0f);
  cap(B::Y, 144.0f);
  const float turn = kYawDrift * dt;
  b_.P[B::YAW][B::YAW] += have_ ? turn * turn : turn * turn + 2.0f * turn * b_.sd(B::YAW);
  cap(B::YAW, 0.0036f);
  b_.P[B::PITCH][B::PITCH] += 1e-7f * dt;
  b_.P[B::ROLL][B::ROLL] += 1e-7f * dt;
  // The height: from the barometer it is off by the same for many seconds; from
  // the rangefinder (low down) it is as good as right.
  const bool low = p.h < 1.55f;
  const float hs = low ? 0.02f : 0.12f + 0.02f * p.h, keep = low ? (low_ ? 0.5f : 0.0f) : (low_ ? 0.0f : expf(-dt / 15.0f));
  low_ = low;
  for (int k = 0; k < B::N; ++k) {
    b_.P[B::HEIGHT][k] *= keep;
    b_.P[k][B::HEIGHT] *= keep;
  }
  b_.s[B::HEIGHT] *= keep;
  b_.P[B::HEIGHT][B::HEIGHT] += (1.0f - keep * keep) * hs * hs;
}

// Never less sure of error i than this (m2 or rad2), and what is known of how
// it goes with the others kept consistent.
void RunwayWatch::cap(int i, float most) {
  const float over = b_.P[i][i] / most;
  if (over <= 1.0f) return;
  const float f = 1.0f / sqrtf(over);
  for (int k = 0; k < RunwayBelief::N; ++k) {
    b_.P[i][k] *= f;
    b_.P[k][i] *= f;
  }
}

// A heading error of b's turns the way (dx, dy) with it: the position is then
// off along with it.
void RunwayWatch::turned(RunwayBelief* b, float dx, float dy) {
  typedef RunwayBelief B;
  for (int k = 0; k < B::N; ++k) {
    b->P[B::X][k] -= dy * b->P[B::YAW][k];
    b->P[B::Y][k] += dx * b->P[B::YAW][k];
  }
  for (int k = 0; k < B::N; ++k) {
    b->P[k][B::X] -= dy * b->P[k][B::YAW];
    b->P[k][B::Y] += dx * b->P[k][B::YAW];
  }
}

// What the pictures from further away said counts less and less: the same
// blurred blob of grass and runway is in all of them, so all are wrong the
// same way, and a hundred say little more than one. Each time the distance has
// halved, that is mostly over. Never less sure than before the first one.
void RunwayWatch::fade(const RunwayPose& p, float d) {
  typedef RunwayBelief B;
  B first;
  first.reset();
  const float to = maxf(absf(edge_ - p.x), 4.0f), grow = 1.0f + minf(kFade * d / to, 1.0f);
  for (int i = 0; i < B::N; ++i)
    for (int k = 0; k < B::N; ++k) b_.P[i][k] *= grow;
  for (int i = B::SCALE; i < B::N; ++i) {
    if (i == B::HEIGHT || i == B::HALF || i == B::END) first.P[i][i] = b_.P[i][i] / grow;   // (these have rules of their own)
    if (i == B::YAW) first.P[i][i] = 0.0036f;
    cap(i, first.P[i][i]);
  }
}

bool RunwayWatch::frame(double t, const uint8_t* img, int stride, const RunwayPose& p, RunwayFix* fix) {
  if (!wants(t, p)) return false;
  const float since = at_ < 0.0 ? 0.5f : static_cast<float>(t - at_);
  moved(t, p);
  if (way_ < kLearnWay && !have_) {
    due_ = maxf(0.05f, minf(since, 1.0f));                   // by metres flown, not by time
    learnAt_ = way_;
    map_.learn(img, stride, p);
    // Its shape as soon as the plane is off it, and again with all of the
    // climb-out seen.
    if ((outlines_ == 0 && (p.x > 30.0f || way_ > 45.0f)) || (outlines_ == 1 && way_ > kLearnWay - 25.0f)) {
      ++outlines_;
      map_.outline(edge_);
      // how well that is known
      b_.P[RunwayBelief::HALF][RunwayBelief::HALF] = (0.03f + 0.015f * map_.width()) * (0.03f + 0.015f * map_.width());
      b_.P[RunwayBelief::END][RunwayBelief::END] = map_.open() ? 0.0025f : 1.0f;
    }
    return false;
  }
  {
    const float gone = flown_ / maxf(absf(edge_ - p.x), 4.0f);
    map_.setWeight(have_ || wait_ ? maxf(0.05f, minf(1.0f, kSay * gone)) : 1.0f);
  }
  flown_ = 0.0f;
  lastLook_ = t;
  float out;
  ahead(p, &out);
  due_ = 1.0f / maxf(rate(out), 0.01f);
  ++looks;
  // While it is followed only the last bit is fitted; else it is looked for.
  const RunwayBelief was = b_;
  // Not seen since take-off: the heading has crept away meanwhile, and all that
  // was flown is turned with it, round the start.
  if (!have_ && !wait_) turned(&b_, p.x, p.y);
  RunwayFix f;
  bool ok = have_ && wrong_ == 0 && b_.sd(0) < 2.0f && map_.match(img, stride, p, &b_, 0.0f, &f);
  if (!ok) ok = map_.match(img, stride, p, &b_, minf(maxf(2.5f * maxf(b_.sd(0), b_.sd(1)), 1.5f), 12.0f), &f);
  if (!ok) {
    b_ = was;
    // Lost, or the first one was wrong and no second one fits it: afresh.
    if ((have_ || wait_) && ++wrong_ >= 6) {
      const float x = b_.sd(0), y = b_.sd(1);
      if (wait_ && !have_) b_ = before_;
      else b_.reset();
      have_ = wait_ = false;
      wrong_ = 0;
      doubt(maxf(minf(maxf(x, y), 8.0f), 2.0f), 0.02f);
    }
    return false;
  }
  ++found;
  // The first one is believed only once a second one, from what the first
  // says, agrees with it.
  if (!have_) {
    if (!wait_) {
      wait_ = true;
      before_ = was;
      return false;
    }
    float far = 0.0f;
    for (int k = 0; k < 2; ++k) far = maxf(far, absf(b_.s[k] - was.s[k]) / (was.sd(k) + 0.1f));
    if (far > 2.5f) {                                        // it does not: forget the first
      b_ = before_;
      wait_ = false;
      return false;
    }
    have_ = true;
  }
  wrong_ = 0;
  *fix = f;
  ++sent;
  // A pass over it shows more: learn that too. If the far end was not seen at
  // take-off it may be now.
  if (map_.length() <= 0.0f && b_.sd(0) < 1.0f && b_.sd(1) < 0.6f) {
    const RunwayPose q = b_.at(p);
    map_.learn(img, stride, q);
    float out;
    if (q.h > 2.0f && ahead(p, &out) && out <= 0.0f && ++passes_ % 6 == 0) map_.findEnd();
  }
  return true;
}

// Its track was lost and taken up again: more doubt about the position.
void RunwayWatch::doubt(float sd, float yawSd) {
  typedef RunwayBelief B;
  for (int k = 0; k < 2; ++k) {
    b_.P[k][k] += sd * sd;
    cap(k, 144.0f);
  }
  b_.P[B::YAW][B::YAW] += yawSd * yawSd;
  cap(B::YAW, 0.0036f);
  wait_ = false;
}

}  // namespace vio
