// runway_outline.cpp - The runway as a whole: its two sides, near edge and far
// end, as learned at take-off, laid over the picture (runway_map.h).
//
// From 60 m out a narrow runway is a dozen pixels wide. No piece of it is
// distinctive, but its shape and size are: a light or dark patch of just that
// width and length. The pose that makes the drawn outline cover the patch best
// is the answer, and how sharply that pose is defined is its uncertainty.
#include <math.h>
#include <string.h>

#include "runway_map.h"

namespace vio {

namespace {
inline float minf(float a, float b) { return a < b ? a : b; }
inline float maxf(float a, float b) { return a > b ? a : b; }
inline float absf(float a) { return a < 0 ? -a : a; }
inline float overlap(float a0, float a1, float b0, float b1) { return maxf(0.0f, minf(a1, b1) - maxf(a0, b0)); }

// Into a sorted list of n
inline void insert(float* list, int n, float v) {
  for (; n > 0 && list[n - 1] > v; --n) list[n] = list[n - 1];
  list[n] = v;
}

const int kP = 10, kM = 8;  // x, y, h, roll, pitch, yaw, far end, half width; brightness, contrast
// A x = b, symmetric positive definite; diag: the inverse's diagonal
bool solve(float A[kP][kP], const float* b, float* x, float* diag) {
  float L[kP][kP];
  memset(L, 0, sizeof(L));
  for (int i = 0; i < kP; ++i)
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
  for (int c = -1; c < kP; ++c) {
    float y[kP], z[kP];
    for (int i = 0; i < kP; ++i) {
      float s = c < 0 ? b[i] : (i == c ? 1.0f : 0.0f);
      for (int k = 0; k < i; ++k) s -= L[i][k] * y[k];
      y[i] = s / L[i][i];
    }
    for (int i = kP - 1; i >= 0; --i) {
      float s = y[i];
      for (int k = i + 1; k < kP; ++k) s -= L[k][i] * z[k];
      z[i] = s / L[i][i];
    }
    if (c < 0) memcpy(x, z, sizeof(z));
    else diag[c] = z[c];
  }
  return true;
}
}  // namespace

// Along: as far as the middle differs from both sides.
void RunwayMap::follow(Outline* out, float from) const {
  Outline& o = *out;
  o.end = o.edge + 1.0f;
  // (The end is where most of what lies before it is runway and most beyond
  // it is not: single patches do not count.)
  float sum = 0.0f, most = 0.0f, last = 1e9f, seen[256];
  int len = 0, endAt = 0;
  o.open = true;
  for (float x = from; x < 250.0f; x += 1.0f) {
    const float c = o.centre + o.slope * x;
    float a[7], b[6], q;                                    // (medians: a painted line is not the end)
    int na = 0, nb = 0;
    for (int i = -3; i <= 3; ++i) if (sample(x, c + 0.25f * i * o.half, 0.5f, &q)) insert(a, na++, q);
    for (int i = 1; i <= 3; ++i)
      for (int s = -1; s <= 1; s += 2) if (sample(x, c + s * (o.half + 0.8f * i), 0.5f, &q)) insert(b, nb++, q);
    if (na < 3 || nb < 3) {
      if (x - last > 4.0f) break;                           // not seen further on
      continue;
    }
    const float is = (0.5f * (a[na / 2] + a[(na - 1) / 2]) - 0.5f * (b[nb / 2] + b[(nb - 1) / 2])) / (o.in - o.out);
    sum += maxf(-0.5f, minf(0.5f, is - 0.5f));
    if (len < 256) seen[len++] = is;
    if (sum > most) { most = sum; o.end = x + 0.5f; endAt = len; }
    last = x;
    if (most - sum > 3.0f) { o.open = false; break; }
  }
  // An end that does not show clearly (grass patches as strong as the mowing)
  // counts as not seen.
  if (!o.open) {
    float before = 0.0f, after = 0.0f;
    int nb = 0, na = 0;
    for (int i = endAt - 6; i < endAt; ++i) if (i >= 0) { before += seen[i]; ++nb; }
    for (int i = endAt; i < endAt + 4 && i < len; ++i) { after += seen[i]; ++na; }
    if (nb == 0 || na == 0 || before / nb < 0.7f || before / nb - after / na < 0.7f) o.open = true;
  }
}

void RunwayMap::findEnd() {
  Outline o = out_;
  follow(&o, o.edge + 3.0f);
  if (o.known && !o.open) out_ = o;
}

// Its shape, from what has been seen so far. edge: where it begins.
bool RunwayMap::outline(float edge) {
  // Across: the pair of lines, at a small angle to the take-off heading
  // perhaps, with the clearest step in brightness.
  const int kY = 160;                                       // -20 .. 20 m
  float clearest = 5.0f;
  memset(&out_, 0, sizeof(out_));
  // The start of a real one may be painted, and the sides of a wide one are
  // only seen further on. Believed where it runs on along the runway.
  const float from[5] = {1.0f, 1.0f, 9.0f, 25.0f, 45.0f}, to[5] = {9.0f, 15.0f, 25.0f, 45.0f, 80.0f};
  for (int part = 0; part < 5; ++part) {
  float bestStep = 0.0f;
  Outline o = {false, false, edge, 0, 0, 0, 0, 0, 0};
  for (int k = -12; k <= 12; ++k) {
    const float slope = 0.0175f * k * (k > 6 || k < -6 ? 2.0f : 1.0f);  // to 6 deg by one, to 24 by two
    float prof[kY];
    float sum[kY + 1], sq[kY + 1];
    int cnt[kY + 1];
    sum[0] = sq[0] = 0.0f;
    cnt[0] = 0;
    for (int j = 0; j < kY; ++j) {
      float s = 0.0f, w = 0.0f;
      for (float x = edge + from[part]; x < edge + to[part]; x += part < 3 ? kFineCell : 1.0f) {
        float q;
        if (part >= 3) {
          if (sample(x, -20.0f + (j + 0.5f) * kFineCell + slope * x, 1.0f, &q)) { s += q; w += 1.0f; }
          continue;
        }
        // near: the fine layer alone, or the change to the other looks like a side
        const int ix = static_cast<int>((x - kFineLeft) / kFineCell), iy = static_cast<int>((-20.0f + (j + 0.5f) * kFineCell + slope * x - kFineTop) / kFineCell);
        if (iy < 0 || iy >= kFY) continue;
        const Cell& f = fine_[ix * kFY + iy];
        if (f.foot > 0.0f) { const float a = 1.0f / (f.foot * f.foot + 0.05f); s += a * f.v; w += a; }
      }
      const float m = w > 0.0f ? s / w : 0.0f;
      prof[j] = w > 0.0f ? m : -1.0f;
    }
    // Painted lines and the like (up to 0.5 m) taken out: the median of five
    // lanes.
    for (int j = 0; j < kY; ++j) {
      float five[5], m = 0.0f;
      int n = 0;
      for (int i = j - 2; i <= j + 2; ++i)
        if (i >= 0 && i < kY && prof[i] >= 0.0f) insert(five, n++, prof[i]);
      const bool is = prof[j] >= 0.0f && n > 0;
      if (is) m = five[n / 2];
      sum[j + 1] = sum[j] + m;
      sq[j + 1] = sq[j] + m * m;
      cnt[j + 1] = cnt[j] + (is ? 1 : 0);
    }
    for (int l = kY / 2 - 64; l <= kY / 2 - 2; ++l)
      for (int r = kY / 2 + 2; r <= kY / 2 + 64; ++r) {
        const int c = l + r - kY;
        if (c > 16 || c < -16) continue;                    // off centre by more than 2 m
        const int na = cnt[r] - cnt[l], nb = cnt[r + 12] - cnt[r] + cnt[l] - cnt[l - 12];
        if (na < 4 || cnt[r + 12] - cnt[r] < 5 || cnt[l] - cnt[l - 12] < 5) continue;
        const float a = (sum[r] - sum[l]) / na, b = (sum[r + 12] - sum[r] + sum[l] - sum[l - 12]) / nb;
        if (absf(a - b) < 0.10f * b) continue;                // looks like its surroundings
        const float va = (sq[r] - sq[l]) / na - a * a, vb = (sq[r + 12] - sq[r] + sq[l] - sq[l - 12]) / nb - b * b;
        const float step = absf(a - b) / (sqrtf(maxf(va, 0.0f) + maxf(vb, 0.0f)) + 2.0f) * sqrtf(static_cast<float>(na < 24 ? na : 24)) * (1.0f - 0.03f * (k < 0 ? -k : k));
        if (step > bestStep) {
          bestStep = step;
          o.slope = slope;
          // each side to a fraction of a cell: where the brightness is half way
          float side[2] = {static_cast<float>(l), static_cast<float>(r)};
          for (int e = 0; e < 2; ++e) {
            float area = 0.0f;
            bool all = true;
            for (int j = -3; j < 3; ++j) {
              const float q = prof[(e ? r : l) + j];
              all &= q >= 0.0f;
              area += maxf(0.0f, minf(1.0f, (q - b) / (a - b)));
            }
            if (all && r - l >= 6) side[e] = e ? r - 3 + area : l + 3 - area;
          }
          o.centre = 0.5f * (side[0] + side[1] - kY) * kFineCell;
          o.half = 0.5f * (side[1] - side[0]) * kFineCell;
          o.in = a;
          o.out = b;
        }
      }
  }
  dbg[part] = bestStep;
  if (bestStep <= clearest) continue;
  follow(&o, edge + maxf(from[part], 3.0f));
  if (o.end - edge < 0.5f * (from[part] + to[part])) continue;
  o.known = true;
  out_ = o;
  clearest = bestStep;
  }
  if (!out_.known) return false;
  // Both sides once more, every 2 m along it: a line through their middles
  // gives its direction and centre, their distance its width.
  // Three rounds, each from the line of the one before.
  for (int round = 0; round < 3; ++round) {
  float n = 0.0f, sx = 0.0f, sxx = 0.0f, sc = 0.0f, sxc = 0.0f, sh = 0.0f;
  for (float x = edge + 1.0f; x < out_.end - 1.0f && x < edge + 80.0f; x += 2.0f) {
    const float c = out_.centre + out_.slope * x, reach = minf(1.6f, 0.8f * out_.half);
    float side[2];
    bool ok = true;
    for (int e = 0; e < 2 && ok; ++e) {
      const float dir = e ? 1.0f : -1.0f, at = c + dir * out_.half;
      float area = 0.0f, q, in = 0.0f, off = 0.0f;
      for (int k = 0; k < 4; ++k) {
        ok = ok && sample(x + 0.5f * k, at - dir * reach, 0.3f, &q);
        in += 0.25f * q;
        ok = ok && sample(x + 0.5f * k, at + dir * (reach + 0.4f), 0.3f, &q);
        off += 0.25f * q;
      }
      if (!ok || (in - off) * (out_.in - out_.out) <= 0.0f || absf(in - off) < 0.5f * absf(out_.in - out_.out)) { ok = false; break; }
      for (int k = 0; k < 4 && ok; ++k)
        for (int j = 0; j < 16 && ok; ++j) {
          ok = sample(x + 0.5f * k, at + dir * reach * ((j + 0.5f) / 8.0f - 1.0f), 0.3f, &q);
          area += maxf(0.0f, minf(1.0f, (q - off) / (in - off))) / 64.0f;
        }
      side[e] = at + dir * reach * (2.0f * area - 1.0f);
    }
    if (!ok) continue;
    const float m = 0.5f * (side[0] + side[1]);
    n += 1.0f; sx += x; sxx += x * x; sc += m; sxc += x * m; sh += 0.5f * (side[1] - side[0]);
  }
  const float det = n * sxx - sx * sx;
  dbg[5] = n;
  dbg[6] = det > 1.0f ? (n * sxc - sx * sc) / det : 0.0f;
  if (n > 3.5f && det > 1.0f) {
    const float slope = (n * sxc - sx * sc) / det;
    if (absf(slope) < 0.5f) {
      out_.slope = slope;
      out_.centre = (sc - slope * sx) / n;
      out_.half = sh / n;
    }
  }
  }
  return true;
}

// The pixels used from pose p: the runway and a margin round it. Every
// step-th when there are many.
int RunwayMap::window(const RunwayPose& p, const float R[9], int most) {
  // Every how many rows and columns: from what it was a moment ago.
  int& step = most < kPix ? stepCoarse_ : stepFine_;
  if (step > 1) --step;
  for (;;) {
    int n = 0;
    bool full = false;
    for (int v = 1; v < h_ - 1 && !full; v += step) {
      // Rows of nothing but sky are passed over quickly.
      const float *a = dir_ + 3 * (v * w_ + 1), *b = dir_ + 3 * (v * w_ + w_ - 2);
      if (maxf(R[6] * a[0] + R[7] * a[1] + R[8] * a[2], R[6] * b[0] + R[7] * b[1] + R[8] * b[2]) < 0.0f) continue;
      for (int u = 1 + (v / step % 2) * (step / 2); u < w_ - 1; u += step) {
        float x, y, d;
        if (!ground(u, v, R, p, &x, &y, &d)) continue;
        const float along = d * d * pix_ / maxf(p.h, 0.05f), across = d * pix_;
        if (along > 14.0f) continue;
        const float mx = maxf(3.0f, 3.5f * along), my = maxf(0.6f * out_.half + 1.0f, 5.0f * across);
        if (x < out_.edge - mx || x > (out_.open ? out_.end - 0.5f * along : out_.end + mx)) continue;
        if (absf(y - out_.centre - out_.slope * x) > out_.half + my) continue;
        if (n >= most) { full = true; break; }
        px_[n].u = static_cast<int16_t>(u);
        px_[n].v = static_cast<int16_t>(v);
        ++n;
      }
    }
    if (!full) return n;
    ++step;
  }
}

// How much of what each pixel covers is runway, 0..1. The picture is smoothed
// (1 2 1), which spreads a pixel over 2.6 of them.
void RunwayMap::draw(const RunwayPose& p, float end, float half, int n, float* m) const {
  float R[9];
  rot(p, R);
  for (int i = 0; i < n; ++i) {
    float x, y, d;
    m[i] = 0.0f;
    if (!ground(px_[i].u, px_[i].v, R, p, &x, &y, &d)) continue;
    const float across = 2.6f * d * pix_, along = 2.6f * d * d * pix_ / maxf(p.h, 0.05f);
    const float dx = x - p.x, dy = y - p.y, r = maxf(sqrtf(dx * dx + dy * dy), 0.1f), ax = dx / r, ay = dy / r;
    const int k = along < 0.3f ? 1 : 5;
    const float down = maxf(p.h, 0.05f) / d, wide = 2.6f * pix_;  // it covers more of the ground beyond than before it
    float s = 0.0f;
    for (int j = 0; j < k; ++j) {
      const float s0 = down / maxf(down - wide * (static_cast<float>(j) / k - 0.5f), 0.25f * down), s1 = down / maxf(down - wide * (static_cast<float>(j + 1) / k - 0.5f), 0.25f * down);
      const float a = k > 1 ? (0.5f * (s0 + s1) - 1.0f) * r : 0.0f, part = k > 1 ? (s1 - s0) * r : along;
      const float gx = x + a * ax, c = gx * out_.slope + out_.centre, gy = y + a * ay - c;
      const float wx = maxf(part * absf(ax) + across * absf(ay), 0.02f), wy = maxf(across * absf(ax) + part * absf(ay), 0.02f);
      s += overlap(gx - 0.5f * wx, gx + 0.5f * wx, out_.edge, end) / wx * overlap(gy - 0.5f * wy, gy + 0.5f * wy, -half, half) / wy;
    }
    m[i] = s / k;
  }
}

bool RunwayMap::match(const uint8_t* raw, int rawStride, const RunwayPose& p0, float search, RunwayFix* out, float yawSd) {
  memset(out, 0, sizeof(*out));
  for (int i = 0; i < 8; ++i) dbg[i] = 0.0f;
  if (w_ == 0 || !out_.known || p0.h < 0.1f || p0.h > 70.0f) return false;
  // Smoothed a little (1 2 1 both ways): the camera's noise is as strong as
  // the pattern of plain grass.
  for (int v = 0; v < h_; ++v) {
    const uint8_t *a = raw + (v > 0 ? v - 1 : v) * rawStride, *b = raw + v * rawStride, *c = raw + (v < h_ - 1 ? v + 1 : v) * rawStride;
    for (int u = 0; u < w_; ++u) {
      const int l = u > 0 ? u - 1 : u, r = u < w_ - 1 ? u + 1 : u;
      smooth_[v * w_ + u] = static_cast<uint8_t>((a[l] + 2 * a[u] + a[r] + 2 * (b[l] + 2 * b[u] + b[r]) + c[l] + 2 * c[u] + c[r] + 8) >> 4);
    }
  }
  const uint8_t* img = smooth_;
  const float sign = out_.in > out_.out ? 1.0f : -1.0f;
  float top = -1.0f, second = -1.0f;
  int first = 0, other = 0;
  stepCoarse_ = stepFine_ = 2;

  // Coarse: the outline drawn from every distance in the search range, and
  // moved over the picture sideways (position and heading) and up and down
  // (pitch).
  const int kN = search > 11.0f ? 10 : search < 4.0f ? 3 : static_cast<int>(search * 0.9f);
  const float step = search / kN;
  const int kBins = 81;                                     // the best one at each side offset
  float bin[kBins], binM = 1.0f, bestSide = 0.0f, bestPx = 0.0f;
  Start from[kBins];
  binM = (search + 6.0f) / 40.0f;
  for (int i = 0; i < kBins; ++i) bin[i] = -1.0f;
  for (int ix = -kN; ix <= kN; ++ix) {
      RunwayPose p = p0;
      p.x += ix * step;
      float R[9];
      rot(p, R);
      const int n = window(p, R, 350);
      if (n < 24) continue;
      draw(p, out_.end, out_.half, n, m_);
      float sm = 0.0f, smm = 0.0f;
      for (int i = 0; i < n; ++i) { sm += m_[i]; smm += m_[i] * m_[i]; }
      if (smm - sm * sm / n < 2.5f) continue;               // too little of it, or nothing but it
      float near = 1e9f;                                    // distance of its nearest part in view
      for (int i = 0; i < n; i += 3) {
        float x, y, d;
        if (m_[i] > 0.3f && ground(px_[i].u, px_[i].v, R, p, &x, &y, &d)) near = minf(near, d);
      }
      if (near > 1e8f) continue;
      const float mpx = near * pix_;                        // m sideways per pixel there
      const int ru = static_cast<int>(minf(search / mpx + 0.03f / pix_, 70.0f)), su = 1 + ru / 24, rv = static_cast<int>(0.02f / pix_ + 0.99f);
      for (int dv = -rv; dv <= rv; ++dv)
        for (int du = -ru; du <= ru; du += su) {
          float s = 0.0f, ss = 0.0f, st = 0.0f, a = 0.0f, aa = 0.0f;
          int k = 0;
          for (int i = 0; i < n; ++i) {
            const int u = px_[i].u + du, v = px_[i].v + dv;
            if (u < 0 || v < 0 || u >= w_ || v >= h_) continue;
            const float g = img[v * w_ + u];
            s += g; ss += g * g; st += g * m_[i]; a += m_[i]; aa += m_[i] * m_[i];
            ++k;
          }
          if (k < 24 || 3 * k < 2 * n) continue;
          const float vi = ss - s * s / k, vm = aa - a * a / k;
          if (vm < 2.0f || vi < 1.0f) continue;
          const float tilt = dv * pix_ / 0.010f, off = ix * step / search, side = du * mpx / (search + 0.03f * near);
          const float q = sign * (st - s * a / k) / sqrtf(vi * vm) - 0.02f * (tilt * tilt + off * off + side * side);
          const int k1 = static_cast<int>(maxf(0.0f, minf(kBins - 1.0f, du * mpx / binM + 40.5f)));
          if (q > bin[k1]) {
            bin[k1] = q;
            const float turn = maxf(-0.02f, minf(0.02f, 0.3f * du * pix_));
            Start& g = from[k1];
            g.p = p;
            g.p.yaw = p.yaw - turn;
            g.p.y = p.y - (du * pix_ - turn) * near;
            g.p.pitch = p.pitch + dv * pix_;
            g.near = near;
          }
          if (q > top) { top = q; first = k1; bestSide = du * mpx; bestPx = mpx; }
        }
    }
  for (int i = 0; i < kBins; ++i)
    if (absf((i - 40) * binM - bestSide) > 2.2f * out_.half + 2.0f * bestPx + binM && bin[i] > second) { second = bin[i]; other = i; }
  dbg[0] = top; dbg[1] = second; dbg[2] = from[first].p.x - p0.x; dbg[3] = from[first].p.y - p0.y;
  if (top < 0.55f) return false;
  // When something else looks much the same, both are fitted closely: the
  // runway then stands out, or nothing is said.
  RunwayFix f2 = {0, 0, 0, 0, 0, 0};
  const float fit = refine(p0, from[first], search, yawSd, out);
  const float fit2 = second > top - 0.15f && second > 0.5f ? refine(p0, from[other], search, yawSd, &f2) : 0.0f;
  dbg[4] = fit;
  dbg[5] = fit2;
  const bool same = fit2 > 0.0f && absf(f2.x - out->x) + absf(f2.y - out->y) < 1.0f;
  const float most = maxf(fit, fit2), least = minf(fit, fit2);
  if (fit2 > fit) *out = f2;
  return most > 0.65f && (same || least < most - 0.06f);
}

// Fine: least squares over pose, far end, width, brightness and contrast. What
// is known of the pose counts too. Returns how well the picture agrees, 0 when
// the answer cannot be right.
float RunwayMap::refine(const RunwayPose& p0, const Start& start, float search, float yawSd, RunwayFix* out) {
  const uint8_t* img = smooth_;
  const float sign = out_.in > out_.out ? 1.0f : -1.0f, bestNear = start.near;
  const float prior[kP] = {0.4f * search + 0.7f + 0.01f * bestNear, 0.4f * search + 0.7f + 0.01f * bestNear, minf(0.08f + 0.04f * p0.h, 0.4f), 0.012f, 0.008f, yawSd, out_.open ? 0.05f : 1.0f, 0.03f + 0.03f * out_.half, 1e3f, 1e3f};
  const float eps[kM] = {0.1f, 0.05f, 0.05f, 0.004f, 0.002f, 0.004f, 0.2f, 0.05f};
  RunwayPose p = start.p;
  float end = out_.end, half = out_.half, diag[kP], b = 0.0f, a = 0.0f, fit = 0.0f, rms = 10.0f;
  int n = 0;
  for (int it = 0; it < 7; ++it) {
    float R[9];
    rot(p, R);
    if (it % 2 == 0) n = window(p, R, kPix);
    if (n < 24) return 0.0f;
    draw(p, end, half, n, m_);
    float s = 0.0f, ss = 0.0f, st = 0.0f, sm = 0.0f, smm = 0.0f;
    for (int i = 0; i < n; ++i) {
      const float g = img[px_[i].v * w_ + px_[i].u];
      s += g; ss += g * g; st += g * m_[i]; sm += m_[i]; smm += m_[i] * m_[i];
    }
    const float vm = smm - sm * sm / n, vi = ss - s * s / n, cv = st - s * sm / n;
    if (vm < 2.0f || vi < 1.0f) return 0.0f;
    b = cv / vm;
    a = (s - b * sm) / n;
    fit = sign * cv / sqrtf(vi * vm);
    rms = sqrtf(maxf(vi - b * cv, 0.0f) / n) + 1.0f;
    if (it == 6) break;
    const float at[kM] = {p.x - p0.x, p.y - p0.y, p.h - p0.h, p.roll - p0.roll, p.pitch - p0.pitch, p.yaw - p0.yaw, end - out_.end, half - out_.half};
    for (int k = 0; k < kM; ++k) {
      RunwayPose q = p;
      float e = end, z = half;
      (k == 0 ? q.x : k == 1 ? q.y : k == 2 ? q.h : k == 3 ? q.roll : k == 4 ? q.pitch : k == 5 ? q.yaw : k == 6 ? e : z) += eps[k];
      draw(q, e, z, n, dm_[k]);
    }
    float A[kP][kP], g[kP], x[kP] = {0};
    memset(A, 0, sizeof(A));
    // Neighbouring pixels share the ground's texture: some five of them count
    // as one. And real edges are never as straight as drawn ones.
    const float w0 = 0.2f / (rms * rms + 0.03f * b * b);
    for (int k = 0; k < kP; ++k) {
      A[k][k] = 1.0f / (prior[k] * prior[k]);
      g[k] = k < kM ? -A[k][k] * at[k] : 0.0f;
    }
    for (int i = 0; i < n; ++i) {
      const float r = img[px_[i].v * w_ + px_[i].u] - a - b * m_[i], w = w0 / (1.0f + r * r / (9.0f * rms * rms));
      float J[kP];
      for (int k = 0; k < kM; ++k) J[k] = b * (dm_[k][i] - m_[i]) / eps[k];
      J[kM] = 1.0f;
      J[kM + 1] = m_[i];
      for (int k = 0; k < kP; ++k) {
        g[k] += w * J[k] * r;
        for (int l = 0; l < kP; ++l) A[k][l] += w * J[k] * J[l];
      }
    }
    if (!solve(A, g, x, diag)) return 0.0f;
    const float big = maxf(absf(x[0]) / 4.0f, maxf(absf(x[1]) / 2.0f, 1.0f)), f = 1.0f / big;
    p.x += f * x[0]; p.y += f * x[1]; p.h = maxf(p.h + f * x[2], 0.15f);
    p.roll += f * x[3]; p.pitch += f * x[4]; p.yaw += f * x[5];
    end += f * x[6];
    half = maxf(half + f * x[7], 0.2f);
  }
  // As light or dark against its surroundings as at take-off, within a factor
  const float want = (out_.in - out_.out) / out_.out, is = b / maxf(a, 5.0f), ratio = is / want;
  out->x = p.x;
  out->y = p.y;
  out->sdx = sqrtf(diag[0] + 0.03f + 6e-4f * bestNear * bestNear);
  out->sdy = sqrtf(diag[1] + 0.01f + 2e-4f * bestNear * bestNear);
  out->dyaw = p.yaw - p0.yaw;
  out->sdyaw = sqrtf(diag[5]);
  dbg[6] = static_cast<float>(n);
  dbg[7] = out->sdx;
  const float dx = p.x - p0.x, dy = p.y - p0.y;
  return ratio > 0.4f && ratio < 2.2f && dx * dx + dy * dy < (1.3f * search + 1.5f) * (1.3f * search + 1.5f) && out->sdy < 0.4f * search + 0.5f ? fit : 0.0f;
}

}  // namespace vio
