// runway_map.cpp - see runway_map.h
#include "runway_map.h"

#include <math.h>
#include <string.h>

namespace vio {

namespace {
const float kFine = 0.25f, kFineX0 = -40.0f, kFineY0 = -30.0f;  // (as kFineCell.. in the header)
const float kCoarse = 1.0f, kCoarseX0 = -220.0f, kCoarseY0 = -160.0f;
const float kMaxRange = 160.0f;
inline float minf(float a, float b) { return a < b ? a : b; }
inline float maxf(float a, float b) { return a > b ? a : b; }

// A x = b, 6 x 6, symmetric positive definite; inv: the inverse's diagonal
bool solve6(float A[6][6], const float b[6], float x[6], float diag[6]) {
  float L[6][6];
  memset(L, 0, sizeof(L));
  for (int i = 0; i < 6; ++i)
    for (int j = 0; j <= i; ++j) {
      float s = A[i][j];
      for (int k = 0; k < j; ++k) s -= L[i][k] * L[j][k];
      if (i == j) {
        if (s <= 0.0f) return false;
        L[i][i] = sqrtf(s);
      } else {
        L[i][j] = s / L[j][j];
      }
    }
  for (int c = -1; c < 6; ++c) {
    float y[6], z[6];
    for (int i = 0; i < 6; ++i) {
      float s = c < 0 ? b[i] : (i == c ? 1.0f : 0.0f);
      for (int k = 0; k < i; ++k) s -= L[i][k] * y[k];
      y[i] = s / L[i][i];
    }
    for (int i = 5; i >= 0; --i) {
      float s = y[i];
      for (int k = i + 1; k < 6; ++k) s -= L[k][i] * z[k];
      z[i] = s / L[i][i];
    }
    if (c < 0) memcpy(x, z, sizeof(z));
    else diag[c] = z[c];
  }
  return true;
}
}  // namespace

RunwayMap::RunwayMap() : w_(0), h_(0), known_(0), maxDown_(0.5f), pix_(0.01f) { clear(); }

void RunwayMap::clear() {
  memset(fine_, 0, sizeof(fine_));
  memset(coarse_, 0, sizeof(coarse_));
  known_ = 0;
  memset(&out_, 0, sizeof(out_));
}

bool RunwayMap::setCamera(const float* dir, int w, int h, float maxDown) {
  if (w > kW || h > kH || w < 40 || h < 24) return false;
  memcpy(dir_, dir, sizeof(float) * 3 * w * h);
  w_ = w;
  h_ = h;
  maxDown_ = maxDown;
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
  if (b[2] > sinf(maxDown_)) return false;                  // the nose is in the way
  const float dz = R[6] * b[0] + R[7] * b[1] + R[8] * b[2];
  if (dz * kMaxRange < p.h) return false;                   // sky, or too far
  const float t = p.h / dz;
  *x = p.x + t * (R[0] * b[0] + R[1] * b[1] + R[2] * b[2]);
  *y = p.y + t * (R[3] * b[0] + R[4] * b[1] + R[5] * b[2]);
  *d = t;
  return true;
}

// A small change f of the direction of pixel (u, v), in pixels
void RunwayMap::pixels(int u, int v, const float f[3], float* du, float* dv) const {
  const float* e = dir_ + 3 * (v * w_ + u);
  const float *u0 = e - 3, *u1 = e + 3, *v0 = e - 3 * w_, *v1 = e + 3 * w_;
  float a[3], b[3];
  for (int i = 0; i < 3; ++i) { a[i] = 0.5f * (u1[i] - u0[i]); b[i] = 0.5f * (v1[i] - v0[i]); }
  const float aa = a[0] * a[0] + a[1] * a[1] + a[2] * a[2], bb = b[0] * b[0] + b[1] * b[1] + b[2] * b[2], ab = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const float p = a[0] * f[0] + a[1] * f[1] + a[2] * f[2], q = b[0] * f[0] + b[1] * f[1] + b[2] * f[2], det = aa * bb - ab * ab;
  *du = (p * bb - q * ab) / det;
  *dv = (q * aa - p * ab) / det;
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
            const float old = q.foot > 0.0f && q.made < 0.5f ? minf(1.0f / (q.foot * q.foot), 6.0f * w) : 0.0f;
            if (layer && q.foot <= 0.0f) ++known_;
            const float W = old + w;
            q.v = (q.v * old + g * w) / W;
            q.foot = 1.0f / sqrtf(W);
            q.made = 0.0f;
          }
      }
    }
  return used;
}

bool RunwayMap::extend(float edge) {
  // The runway across, y from -15 to 15 m, from what the roll showed of it.
  const int kY = 120, y0 = static_cast<int>((-15.0f - kFineY0) / kFine);
  float prof[kY];
  int have = 0;
  for (int j = 0; j < kY; ++j) {
    float s = 0.0f, w = 0.0f;
    for (int i = static_cast<int>((edge + 1.0f - kFineX0) / kFine); i < static_cast<int>((edge + 13.0f - kFineX0) / kFine); ++i) {
      const Cell& q = fine_[i * kFY + y0 + j];
      if (q.foot > 0.0f && !q.made) { const float a = 1.0f / (q.foot * q.foot + 0.05f); s += a * q.v; w += a; }
    }
    prof[j] = w > 0.0f ? s / w : -1.0f;
    if (w > 0.0f) ++have;
  }
  if (have < 20) return false;
  // Its two sides: where the brightness steps, about evenly left and right of
  // the plane. in: mean between them, out: mean of the 5 m outside.
  float bestStep = 0.0f, in = 0.0f, off = 0.0f;
  int bl = 0, br = 0;
  for (int l = kY / 2 - 48; l <= kY / 2 - 3; ++l)
    for (int r = kY / 2 + 3; r <= kY / 2 + 48; ++r) {
      const int c = l + r - kY;
      if (c > 12 || c < -12) continue;                      // off centre by more than 1.5 m
      float a = 0.0f, b = 0.0f, a2 = 0.0f, b2 = 0.0f;
      int na = 0, nb = 0;
      for (int j = l; j < r; ++j) if (prof[j] >= 0.0f) { a += prof[j]; a2 += prof[j] * prof[j]; ++na; }
      for (int j = l - 12; j < r + 12; ++j)
        if ((j < l || j >= r) && j >= 0 && j < kY && prof[j] >= 0.0f) { b += prof[j]; b2 += prof[j] * prof[j]; ++nb; }
      if (na < 4 || nb < 8) continue;
      a /= na; b /= nb;
      const float sd = sqrtf(maxf(a2 / na - a * a, 0.0f) + maxf(b2 / nb - b * b, 0.0f)) + 2.0f, step = (a > b ? a - b : b - a) / sd * sqrtf(static_cast<float>(na < 24 ? na : 24));
      if (step > bestStep) { bestStep = step; bl = l; br = r; in = a; off = b; }
    }
  if (bestStep < 6.0f || (in > off ? in - off : off - in) < 7.0f) return false;  // looks like its surroundings
  // Cells neither layer has seen, marked as made up: any real view replaces
  // them. Each lane fades from the nearest ground seen ahead of it into the
  // mean, so that no seam looks like an edge. Wide, because a piece of the
  // picture counts only when all of it is known.
  const float l = -15.0f + bl * kFine, r = -15.0f + br * kFine;
  for (int layer = 0; layer < 2; ++layer) {
    const float cell = layer ? kCoarse : kFine, X0 = layer ? kCoarseX0 : kFineX0, Y0 = layer ? kCoarseY0 : kFineY0;
    const float before = layer ? 70.0f : 25.0f, wide = layer ? 45.0f : 20.0f, half = 0.5f * cell;
    const int ny = layer ? kCY : kFY, i0 = static_cast<int>((edge - before - X0) / cell), i1 = static_cast<int>((edge + 45.0f - X0) / cell);
    for (int j = static_cast<int>((-wide - Y0) / cell); j < static_cast<int>((wide - Y0) / cell); ++j) {
      const float y = Y0 + (j + 0.5f) * cell, fy = maxf(0.0f, minf(y + half, r) - maxf(y - half, l)) / cell;
      float seen = -1.0f, at = 0.0f;
      for (int i = i1; i >= i0; --i) {
        const float x = X0 + (i + 0.5f) * cell;
        Cell& q = (layer ? coarse_ : fine_)[i * ny + j];
        const Cell* real = q.foot > 0.0f && q.made < 0.5f ? &q : nullptr;
        if (!layer && !real) {
          const Cell& c = coarse_[static_cast<int>((x - kCoarseX0) / kCoarse) * kCY + static_cast<int>((y - kCoarseY0) / kCoarse)];
          if (c.foot > 0.0f) { seen = seen < 0.0f ? c.v : seen + 0.1f * (c.v - seen); at = x; continue; }
        }
        if (real) {
          seen = seen < 0.0f ? real->v : seen + (layer ? 0.4f : 0.1f) * (real->v - seen);
          at = x;
          continue;
        }
        if (seen < 0.0f && x > edge + 13.0f) continue;       // how far the runway goes on is not known
        const float fx = maxf(0.0f, minf(1.0f, (x + half - edge) / cell)), want = off + (in - off) * fy * fx;
        const float lane = off + (in - off) * fy, k = seen < 0.0f ? 0.0f : expf((x - at) / 5.0f);
        q.v = want + k * (seen - lane);
        q.foot = 1.5f;
        q.made = 1.0f;
      }
    }
  }
  return true;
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

// The map as it would look from p, averaged over what each pixel covers.
void RunwayMap::predict(const RunwayPose& p, const float R[9]) {
  for (int v = 0; v < h_; ++v)
    for (int u = 0; u < w_; ++u) {
      float x, y, d, s = 0.0f, q;
      pred_[v * w_ + u] = -1.0f;
      if (!ground(u, v, R, p, &x, &y, &d)) continue;
      const float across = d * pix_, along = d * d * pix_ / maxf(p.h, 0.05f);
      const float dx = x - p.x, dy = y - p.y, r = maxf(sqrtf(dx * dx + dy * dy), 0.1f);
      const int n = along < 0.4f ? 1 : along < 1.5f ? 3 : 5;
      int k = 0;
      for (int i = 0; i < n; ++i) {
        const float a = n > 1 ? along * ((i + 0.5f) / n - 0.5f) / r : 0.0f;
        if (sample(x + a * dx, y + a * dy, maxf(across, along / n), &q)) { s += q; ++k; }
      }
      if (2 * k > n) pred_[v * w_ + u] = s / k;
    }
}

// The piece of the predicted picture round (cu, cv), without its mean.
// Returns its contrast (sum of squares), 0 if it is not whole.
float RunwayMap::piece(int cu, int cv, float* t) const {
  float m = 0.0f, tt = 0.0f;
  for (int j = 0; j < kBv; ++j) {
    const float* q = pred_ + (cv - kBv / 2 + j) * w_ + cu - kBu / 2;
    for (int i = 0; i < kBu; ++i) {
      if (q[i] < 0.0f) return 0.0f;
      t[j * kBu + i] = q[i];
      m += q[i];
    }
  }
  m /= kBu * kBv;
  for (int i = 0; i < kBu * kBv; ++i) { t[i] -= m; tt += t[i] * t[i]; }
  return tt;
}

// Correlation of a piece with the picture round (cu, cv); -1 off the edge
float RunwayMap::fits(const uint8_t* img, int stride, int cu, int cv, const float* t, float tt) const {
  const int u0 = cu - kBu / 2, v0 = cv - kBv / 2;
  if (u0 < 0 || v0 < 0 || u0 + kBu > w_ || v0 + kBv > h_) return -1.0f;
  int s = 0, ss = 0;
  float st = 0.0f;
  for (int j = 0; j < kBv; ++j) {
    const uint8_t* a = img + (v0 + j) * stride + u0;
    const float* b = t + j * kBu;
    for (int i = 0; i < kBu; ++i) {
      s += a[i];
      ss += a[i] * a[i];
      st += a[i] * b[i];
    }
  }
  const float var = static_cast<float>(ss) - static_cast<float>(s) * s / (kBu * kBv);
  return var > 40.0f ? st / sqrtf(var * tt) : 0.0f;
}

bool RunwayMap::match(const uint8_t* raw, int rawStride, const RunwayPose& p0, float search, RunwayFix* out, float yawSd) {
  out->sdyaw = 0.05f;
  out->blocks = out->tried = 0;
  out->x = out->y = out->sdx = out->sdy = out->dyaw = 0.0f;
  if (w_ == 0 || !ready() || p0.h < 0.1f || p0.h > 70.0f) return false;
  // Smoothed a little (1 2 1 both ways): the camera's noise is as strong as
  // the pattern of plain grass.
  for (int v = 0; v < h_; ++v) {
    const uint8_t *a = raw + (v > 0 ? v - 1 : v) * rawStride, *b = raw + v * rawStride, *c = raw + (v < h_ - 1 ? v + 1 : v) * rawStride;
    for (int u = 0; u < w_; ++u) {
      const int l = u > 0 ? u - 1 : u, r = u < w_ - 1 ? u + 1 : u;
      smooth_[v * w_ + u] = static_cast<uint8_t>((a[l] + 2 * a[u] + a[r] + 2 * (b[l] + 2 * b[u] + b[r]) + c[l] + 2 * c[u] + c[r] + 8) >> 4);
    }
  }

  return out_.known ? fitOutline(p0, search, yawSd, out) : matchPieces(p0, search, out);
}

// Without an outline (the runway looks like its surroundings): by the pattern
// of the ground.
bool RunwayMap::matchPieces(const RunwayPose& p0, float search, RunwayFix* out) {
  RunwayPose p = p0;
  float R[9], t[kBu * kBv];
  const uint8_t* img = smooth_;
  const int stride = w_;
  // First: every piece of the predicted picture is compared with the real one
  // over the whole window it may have moved in; then every position in the
  // search range is scored by how well all pieces fit there together. Single
  // pieces of grass look alike in many places, forty of them only in one.
  rot(p, R);
  predict(p, R);
  int nb = 0;
  const float tier[4] = {1e9f, 40.0f, 20.0f, 5.0f};        // contrast (variance): the strongest first, and denser
  for (int pass = 0; pass < 3 && nb < kVote; ++pass) {
    const int sv = pass == 0 ? 3 : 5, su = pass == 0 ? 6 : 15;
    for (int cv = kBv / 2 + 1; cv < h_ - kBv / 2 - 1; cv += sv)
      for (int cu = kBu / 2 + 1 + (cv / sv % 2) * (su / 2); cu < w_ - kBu / 2 - 1; cu += su) {
        if (nb >= kVote) break;
        Vote& b = vote_[nb];
        if (!ground(cu, cv, R, p, &b.x, &b.y, &b.d)) continue;
        const float tt = piece(cu, cv, t), var = tt / (kBu * kBv);
        if (var < tier[pass + 1] || var >= tier[pass]) continue;
        b.u = static_cast<int16_t>(cu);
        b.v = static_cast<int16_t>(cv);
        // only as far as it can have moved: search metres at that distance,
        // and a few degrees of heading and attitude
        const float px = search / maxf(b.d - search, 2.0f) / pix_, reach = px + 0.045f / pix_;
        b.ru = static_cast<int16_t>(reach < kRu ? reach : kRu);
        const float down = px * p.h / maxf(b.d - search, 2.0f) + 0.02f / pix_ + 1.0f;
        b.rv = static_cast<int16_t>(down < kRv ? down : kRv);
        for (int dv = -b.rv; dv <= b.rv; ++dv)
          for (int du = -b.ru; du <= b.ru; ++du) {
            const float c = fits(img, stride, cu + du, cv + dv, t, tt);
            b.sc[(dv + kRv) * (2 * kRu + 1) + du + kRu] = static_cast<int8_t>(c > 0.0f ? c * 100.0f : 0.0f);
          }
        b.w = minf(sqrtf(var), 14.0f);                      // plain ones count less
        ++nb;
      }
  }
  out->tried = nb;
  float wsum = 0.0f;
  for (int i = 0; i < nb; ++i) wsum += vote_[i].w;
  dbg[0] = 0.0f;
  dbg[1] = wsum;
  if (nb < 5 || wsum < 40.0f) return false;
  const int kN = 12;                                        // steps each way
  const float step = search / kN, turn = 0.0087f, tilt = 0.0044f;
  float best = 0.0f, bx = 0.0f, by = 0.0f, byaw = 0.0f, btilt = 0.0f;
  for (int ix = -kN; ix <= kN; ++ix)
    for (int iy = -kN; iy <= kN; ++iy) {
      float& top = score_[(ix + kN) * (2 * kN + 1) + iy + kN];
      top = 0.0f;
      const float gx = ix * step, gy = iy * step;
      if (gx * gx + gy * gy > 1.05f * search * search) continue;
      // where each piece would be seen from there, in pixels from (u, v)
      for (int i = 0; i < nb; ++i) {
        const Vote& b = vote_[i];
        const float dx = b.x - p.x - gx, dy = b.y - p.y - gy, r = sqrtf(dx * dx + dy * dy + p.h * p.h), n = 1.0f / maxf(r, 0.5f);
        float f[3];
        const float* e = dir_ + 3 * (b.v * w_ + b.u);
        for (int k = 0; k < 3; ++k) f[k] = (R[k] * dx + R[3 + k] * dy + R[6 + k] * p.h) * n - e[k];
        pixels(b.u, b.v, f, &shift_[i][0], &shift_[i][1]);
      }
      for (int a = -5; a <= 5; ++a)                         // heading +-2.5 deg
        for (int l = -4; l <= 4; ++l) {                     // pitch (and height) +-1 deg
          const float su = -a * turn / pix_, sv = l * tilt / pix_;
          float s = 0.0f;
          for (int i = 0; i < nb; ++i) {
            const int du = static_cast<int>(shift_[i][0] + su + 100.5f) - 100, dv = static_cast<int>(shift_[i][1] + sv + 100.5f) - 100;
            const int ru = vote_[i].ru, rv = vote_[i].rv;
            if (du < -ru || du > ru || dv < -rv || dv > rv) continue;
            s += vote_[i].w * vote_[i].sc[(dv + kRv) * (2 * kRu + 1) + du + kRu];
          }
          // (the odometry knows heading and attitude to about 1 and 0.5 deg)
          const float q = 0.01f * s / wsum - 0.006f * (0.25f * a * a + 0.25f * l * l);
          if (q > top) top = q;
          if (q > best) { best = q; bx = gx; by = gy; byaw = a * turn; btilt = l * tilt; }
        }
    }
  // How sure that is: the spread of the positions that fit nearly as well.
  // Seen at a flat angle the ground tells sideways from far out, along only
  // from near; two separate good places make it wide and are thrown out.
  float sw = 0.0f, mx = 0.0f, my = 0.0f, xx = 0.0f, yy = 0.0f;
  const float sharp = minf(0.35f * wsum, 90.0f) + 20.0f;
  for (int ix = -kN; ix <= kN; ++ix)
    for (int iy = -kN; iy <= kN; ++iy) {
      const float q = score_[(ix + kN) * (2 * kN + 1) + iy + kN], w = q > 0.0f ? expf((q - best) * sharp) : 0.0f;
      const float gx = ix * step, gy = iy * step;
      sw += w; mx += w * gx; my += w * gy; xx += w * gx * gx; yy += w * gy * gy;
    }
  mx /= sw; my /= sw;
  const float vsx = sqrtf(maxf(xx / sw - mx * mx, 0.0f) + 0.09f * step * step), vsy = sqrtf(maxf(yy / sw - my * my, 0.0f) + 0.09f * step * step);
  dbg[0] = best; dbg[2] = bx; dbg[3] = by; dbg[4] = vsx; dbg[5] = vsy; dbg[6] = static_cast<float>(nb); dbg[7] = 1.0f;
  out->x = p.x + mx;
  out->y = p.y + my;
  out->sdx = 1.5f * vsx + 0.3f;
  out->sdy = 1.5f * vsy + 0.3f;
  out->dyaw = byaw;
  out->blocks = nb;
  if (bx * bx + by * by > 0.72f * search * search) return false;   // at the limit: it may lie beyond
  if (best < 0.40f || out->sdy > 0.30f * search || out->sdy > 2.5f) return false;
  dbg[7] = 2.0f;
  const bool vote = out->sdx < 0.45f * search || out->sdx < 3.0f;  // good enough by itself
  p.x += bx;
  p.y += by;
  p.yaw += byaw;
  p.pitch += btilt;

  // Then twice from there: small shifts, measured to a fraction of a pixel,
  // and the pose that explains them best. What is known of the pose counts
  // too (height 0.7 m, attitude 1 deg, heading 3 deg).
  const float sdPrior[6] = {search, search, 0.7f, 0.0175f, 0.0175f, 0.052f};
  float cx = 0.0f, cy = 0.0f, rms = 1.0f;
  int good = 0;
  for (int round = 0; round < 3; ++round) {
    rot(p, R);
    predict(p, R);
    nb = 0;
    const int ru = round == 0 ? 6 : 3, rv = round == 0 ? 4 : 2;
    for (int cv = kBv / 2 + 1; cv < h_ - kBv / 2 - 1; cv += 4)
      for (int cu = kBu / 2 + 1; cu < w_ - kBu / 2 - 1; cu += 13) {
        if (nb >= kMaxBlocks) break;
        float x, y, d;
        if (!ground(cu, cv, R, p, &x, &y, &d)) continue;
        const float tt = piece(cu, cv, t);
        if (tt < 8.0f * kBu * kBv) continue;
        float top = -2.0f, sc[13][9];
        int bu = 0, bv = 0;
        for (int dv = -rv; dv <= rv; ++dv)
          for (int du = -ru; du <= ru; ++du) {
            const float c = sc[du + 6][dv + 4] = fits(img, stride, cu + du, cv + dv, t, tt);
            if (c > top) { top = c; bu = du; bv = dv; }
          }
        if (top < 0.55f || bu == -ru || bu == ru || bv == -rv || bv == rv) continue;
        const float l = sc[bu + 5][bv + 4], r = sc[bu + 7][bv + 4], a = sc[bu + 6][bv + 3], b = sc[bu + 6][bv + 5];
        z_[nb][0] = bu + 0.5f * (l - r) / minf(l - 2 * top + r, -1e-3f);
        z_[nb][1] = bv + 0.5f * (a - b) / minf(a - 2 * top + b, -1e-3f);
        wt_[nb] = (top - 0.45f) * 2.0f;
        // The same ground point from a pose changed by (x, y, h, roll, pitch,
        // yaw): how its direction turns, in pixels.
        const float* e = dir_ + 3 * (cv * w_ + cu);
        for (int k = 0; k < 6; ++k) {
          float f[3];
          if (k < 3) {
            const float g[3] = {k == 0 ? -1.0f / d : 0.0f, k == 1 ? -1.0f / d : 0.0f, k == 2 ? 1.0f / d : 0.0f};
            for (int i = 0; i < 3; ++i) f[i] = R[i] * g[0] + R[3 + i] * g[1] + R[6 + i] * g[2];
          } else {
            RunwayPose q = p;
            const float eps = 0.004f;
            (k == 3 ? q.roll : k == 4 ? q.pitch : q.yaw) += eps;
            float Q[9], w[3];
            rot(q, Q);
            for (int i = 0; i < 3; ++i) w[i] = R[3 * i] * e[0] + R[3 * i + 1] * e[1] + R[3 * i + 2] * e[2];
            for (int i = 0; i < 3; ++i) f[i] = (Q[i] * w[0] + Q[3 + i] * w[1] + Q[6 + i] * w[2] - e[i]) / eps;
          }
          pixels(cu, cv, f, &J_[nb][0][k], &J_[nb][1][k]);
        }
        ++nb;
      }
    if (nb < 8) return vote;
    const float done[6] = {p.x - p0.x, p.y - p0.y, p.h - p0.h, p.roll - p0.roll, p.pitch - p0.pitch, p.yaw - p0.yaw};
    float x[6] = {0, 0, 0, 0, 0, 0}, diag[6], scale = 3.0f;
    for (int it = 0; it < 10; ++it) {
      float A[6][6], g[6], e2 = 0.0f;
      memset(A, 0, sizeof(A));
      for (int k = 0; k < 6; ++k) {
        A[k][k] = 1.0f / (sdPrior[k] * sdPrior[k]);
        g[k] = -A[k][k] * done[k];
      }
      good = 0;
      for (int i = 0; i < nb; ++i) {
        float rr[2];
        for (int c = 0; c < 2; ++c) {
          rr[c] = z_[i][c];
          for (int k = 0; k < 6; ++k) rr[c] -= J_[i][c][k] * x[k];
        }
        const float e = rr[0] * rr[0] + rr[1] * rr[1], q = 1.0f / (1.0f + e / (scale * scale)), w = wt_[i] * q * q;
        if (e < 1.2f * 1.2f) { ++good; e2 += e; }
        for (int c = 0; c < 2; ++c)
          for (int k = 0; k < 6; ++k) {
            g[k] += w * J_[i][c][k] * z_[i][c];
            for (int l = 0; l < 6; ++l) A[k][l] += w * J_[i][c][k] * J_[i][c][l];
          }
      }
      if (!solve6(A, g, x, diag)) return vote;
      scale = maxf(0.5f, scale * 0.7f);
      rms = sqrtf(0.5f * e2 / maxf(static_cast<float>(good), 1.0f));
    }
    p.x += x[0]; p.y += x[1]; p.h += x[2]; p.roll += x[3]; p.pitch += x[4]; p.yaw += x[5];
    cx = diag[0];
    cy = diag[1];
    const float dx = p.x - p0.x - mx, dy = p.y - p0.y - my;
    if (good < 8 || good * 2 < nb || dx * dx > 9.0f * out->sdx * out->sdx || dy * dy > 9.0f * out->sdy * out->sdy || p.h < 0.1f) return vote;
  }
  // The map itself is off by some 20 cm; neighbouring pieces share errors.
  const float e2 = 4.0f * maxf(rms * rms, 0.04f), sx = sqrtf(0.06f + e2 * cx), sy = sqrtf(0.06f + e2 * cy);
  if (sx < out->sdx) { out->x = p.x; out->sdx = sx; }
  if (sy < out->sdy) { out->y = p.y; out->sdy = sy; }
  out->dyaw = p.yaw - p0.yaw;
  out->blocks = good;
  return vote || out->sdx < 3.0f;
}

}  // namespace vio
