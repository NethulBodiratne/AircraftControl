// runway_map.cpp - see runway_map.h
#include "runway_map.h"

#include <math.h>
#include <string.h>

namespace vio {

namespace {
const float kFine = 0.25f, kFineX0 = -40.0f, kFineY0 = -30.0f;  // (as in the header)
const float kCoarse = 1.0f, kCoarseX0 = -220.0f, kCoarseY0 = -160.0f;
const float kMaxRange = 160.0f;
inline float minf(float a, float b) { return a < b ? a : b; }
inline float maxf(float a, float b) { return a > b ? a : b; }
}  // namespace

RunwayMap::RunwayMap() : w_(0), h_(0), sinDown_(0.48f), pix_(0.01f) { clear(); }

void RunwayMap::clear() {
  memset(fine_, 0, sizeof(fine_));
  memset(coarse_, 0, sizeof(coarse_));
  memset(&out_, 0, sizeof(out_));
}

bool RunwayMap::setCamera(const float* dir, int w, int h, float maxDown) {
  if (w > kW || h > kH || w < 40 || h < 24) return false;
  memcpy(dir_, dir, sizeof(float) * 3 * w * h);
  w_ = w;
  h_ = h;
  sinDown_ = sinf(maxDown);
  const float* a = dir_ + 3 * ((h / 2) * w + w / 2);
  const float dx = a[3] - a[0], dy = a[4] - a[1], dz = a[5] - a[2];
  pix_ = sqrtf(dx * dx + dy * dy + dz * dz);
  return pix_ > 1e-4f;
}

// Body axes (forward, right, down) in T (x, y, down): columns of R
void RunwayMap::rot(const RunwayPose& p, float R[9]) {
  const float cr = cosf(p.roll), sr = sinf(p.roll), cp = cosf(p.pitch), sp = sinf(p.pitch), cy = cosf(p.yaw), sy = sinf(p.yaw);
  R[0] = cp * cy; R[1] = sr * sp * cy - cr * sy; R[2] = cr * sp * cy + sr * sy;
  R[3] = cp * sy; R[4] = sr * sp * sy + cr * cy; R[5] = cr * sp * sy - sr * cy;
  R[6] = -sp;     R[7] = sr * cp;                R[8] = cr * cp;
}

bool RunwayMap::ground(int u, int v, const float R[9], const RunwayPose& p, float* x, float* y, float* d) const {
  const float* b = dir_ + 3 * (v * w_ + u);
  if (b[2] > sinDown_) return false;                  // the nose is in the way
  const float dz = R[6] * b[0] + R[7] * b[1] + R[8] * b[2];
  if (dz * kMaxRange < p.h) return false;                   // sky, or too far
  const float t = p.h / dz;
  *x = p.x + t * (R[0] * b[0] + R[1] * b[1] + R[2] * b[2]);
  *y = p.y + t * (R[3] * b[0] + R[4] * b[1] + R[5] * b[2]);
  *d = t;
  return true;
}

int RunwayMap::learn(const uint8_t* img, int stride, const RunwayPose& p) {
  if (w_ == 0 || p.h < 0.1f || p.h > 70.0f) return 0;
  float R[9];
  rot(p, R);
  // Every frame to the same brightness (the camera sets its own exposure):
  // as the ground it shares with the frames before it, or a fixed mean.
  float sum = 0.0f, both = 0.0f, map = 0.0f, q0;
  int n = 0, shared = 0, used = 0;
  for (int v = 0; v < h_; v += 2)
    for (int u = 0; u < w_; u += 2) {
      float x, y, d;
      if (!ground(u, v, R, p, &x, &y, &d)) continue;
      const float g = img[v * stride + u];
      sum += g;
      ++n;
      if (g < 250.0f && d * d * pix_ < 4.0f * p.h && sample(x, y, 0.9f, &q0)) { both += g; map += q0; ++shared; }
    }
  if (n < 60) return 0;
  const float gain = shared > 200 ? map / maxf(both, 1.0f) : 110.0f * static_cast<float>(n) / maxf(sum, 1.0f);
  for (int v = 0; v < h_; ++v)
    for (int u = 0; u < w_; ++u) {
      float x, y, d;
      if (!ground(u, v, R, p, &x, &y, &d)) continue;
      const float across = d * pix_, along = d * d * pix_ / maxf(p.h, 0.05f);  // m on the ground
      if (along > 10.0f) continue;
      const float g = gain * img[v * stride + u], dx = x - p.x, dy = y - p.y, r = maxf(sqrtf(dx * dx + dy * dy), 0.1f);
      const float ax = dx / r, ay = dy / r, w = 1.0f / (along * across + 0.01f);
      ++used;
      for (int layer = 0; layer < 2; ++layer) {
        const float cell = layer ? kCoarse : kFine;
        if (!layer && along > 1.2f) continue;
        const int na = 1 + static_cast<int>(along / cell), nc = 1 + static_cast<int>(across / cell);
        for (int i = 0; i < na; ++i)
          for (int j = 0; j < nc; ++j) {
            const float a = na > 1 ? along * (static_cast<float>(i) / (na - 1) - 0.5f) : 0.0f;
            const float c = nc > 1 ? across * (static_cast<float>(j) / (nc - 1) - 0.5f) : 0.0f;
            const float gx = x + a * ax - c * ay, gy = y + a * ay + c * ax;
            const int ix = static_cast<int>(floorf((gx - (layer ? kCoarseX0 : kFineX0)) / cell));
            const int iy = static_cast<int>(floorf((gy - (layer ? kCoarseY0 : kFineY0)) / cell));
            if (ix < 0 || iy < 0 || ix >= (layer ? kCX : kFX) || iy >= (layer ? kCY : kFY)) continue;
            Cell& q = layer ? coarse_[ix * kCY + iy] : fine_[ix * kFY + iy];
            // Better views replace worse ones; equal ones average.
            const float old = q.foot > 0.0f ? minf(1.0f / (q.foot * q.foot), 6.0f * w) : 0.0f;
            const float W = old + w;
            q.v = (q.v * old + g * w) / W;
            q.foot = 1.0f / sqrtf(W);
          }
      }
    }
  return used;
}

bool RunwayMap::sample(float x, float y, float foot, float* out) const {
  for (int layer = foot > 0.8f ? 1 : 0; layer < 2; ++layer) {
    const float cell = layer ? kCoarse : kFine;
    const float fx = (x - (layer ? kCoarseX0 : kFineX0)) / cell - 0.5f, fy = (y - (layer ? kCoarseY0 : kFineY0)) / cell - 0.5f;
    const int nx = layer ? kCX : kFX, ny = layer ? kCY : kFY, ix = static_cast<int>(floorf(fx)), iy = static_cast<int>(floorf(fy));
    if (ix < 0 || iy < 0 || ix >= nx - 1 || iy >= ny - 1) continue;
    const Cell* q = (layer ? coarse_ : fine_) + ix * ny + iy;
    if (q[0].foot <= 0.0f || q[1].foot <= 0.0f || q[ny].foot <= 0.0f || q[ny + 1].foot <= 0.0f) continue;
    if (q[0].foot > 3.0f * maxf(foot, 0.3f)) continue;      // seen only from much further away
    const float a = fx - ix, b = fy - iy;
    *out = (q[0].v * (1 - b) + q[1].v * b) * (1 - a) + (q[ny].v * (1 - b) + q[ny + 1].v * b) * a;
    return true;
  }
  return false;
}

}  // namespace vio
