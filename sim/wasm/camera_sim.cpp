// camera_sim.cpp - The simulated camera picture of the browser simulator
// (ground/web/static/sim/camsim.js, which describes it and has the same thing
// in JavaScript), some ten times faster. Lives in the recognition's module.
#include <math.h>
#include <stdint.h>
#define API extern "C" __attribute__((visibility("default")))

namespace {
const int kM = 181, kK = 720;                 // field.js: height grid of 6 m, kinds of 1.5 m
const float kHalf = 540.0f, kGrid = 6.0f, kKind = 1.5f;
enum { GRASS, RUNWAY, ROAD, PATH, WATER, CROP };
enum { TREE, TOWER, POLE, BUILDING, FENCE, HEDGE };
struct Obj { float n, e, h, r, z, cls, shade, d, dn, de; };
struct Wall { float n1, e1, n2, e2, h, cls, z; };
struct Crop { float n, e, rn, re, rot, shade, rows; };
float gH[kM * kM];
uint8_t gK[kK * kK];
Obj gObj[1200], *gSee[1200];
const int kSlots = 96;                        // what stands in which direction (by the sine off ahead)
uint16_t gSlot[kSlots][64];
uint8_t gIn[kSlots];
Wall gWall[200];
Crop gCrop[64];
int nObj = 0, nWall = 0, nCrop = 0;
bool hilly = false, rough = false;
float gGauss[4096];
bool haveGauss = false;
uint8_t gPic[320 * 240];
uint32_t rs = 1;

inline float minf(float a, float b) { return a < b ? a : b; }
inline float maxf(float a, float b) { return a > b ? a : b; }
inline float absf(float a) { return a < 0 ? -a : a; }
inline float floorF(float a) { const float t = static_cast<float>(static_cast<int>(a)); return t > a ? t - 1.0f : t; }
inline uint32_t rnd() { rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return rs; }
inline float hash(int32_t x, int32_t y) {
  uint32_t h = static_cast<uint32_t>(x) * 374761393u + static_cast<uint32_t>(y) * 668265263u;
  h = (h ^ (h >> 13)) * 1274126177u;
  return static_cast<float>(h ^ (h >> 16)) * (1.0f / 4294967296.0f);
}
inline float vnoise(float x, float y) {
  const float xi = floorF(x), yi = floorF(y), fx = x - xi, fy = y - yi, u = fx * fx * (3 - 2 * fx), v = fy * fy * (3 - 2 * fy);
  const int32_t i = static_cast<int32_t>(xi), j = static_cast<int32_t>(yi);
  const float a = hash(i, j), b = hash(i + 1, j), c = hash(i, j + 1), d = hash(i + 1, j + 1);
  return a + (b - a) * u + (c - a) * v + (a - b - c + d) * u * v;
}
inline float grass(float n, float e, float px) {
  static const float S[3] = {25, 8, 2.5f}, I[3] = {1 / 25.0f, 1 / 8.0f, 0.4f}, A[3] = {26, 22, 16};
  float g = 105.0f;
  for (int k = 0; k < 3; ++k) {
    const float a = A[k] * minf(1.0f, S[k] / (2 * px + 0.01f));
    if (a > 0.4f) g += a * (vnoise(n * I[k] + 17, e * I[k] - 9) - 0.5f);
  }
  return g;
}
inline float height(float n, float e) {
  const float x = (n + kHalf) * (1 / kGrid), y = (e + kHalf) * (1 / kGrid);
  if (!(x >= 0 && y >= 0 && x < kM - 1 && y < kM - 1)) return 0.0f;
  const int i = static_cast<int>(x), j = static_cast<int>(y), k = i * kM + j;
  const float u = x - i, v = y - j;
  return (gH[k] * (1 - v) + gH[k + 1] * v) * (1 - u) + (gH[k + kM] * (1 - v) + gH[k + kM + 1] * v) * u;
}
// Good to 0.001 rad
inline float atan2q(float y, float x) {
  const float ax = absf(x), ay = absf(y), a = minf(ax, ay) / maxf(maxf(ax, ay), 1e-9f), s = a * a;
  float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
  if (ay > ax) r = 1.57079637f - r;
  if (x < 0) r = 3.14159274f - r;
  return y < 0 ? -r : r;
}
inline float skyline(float az) { return 0.012f + 0.05f * vnoise(az * 9 + 40, 3) + 0.03f * vnoise(az * 31 + 11, 7); }

struct Strip { float n0, n1, half; int look; };   // look: 0 none, 1 mown, 2 concrete, 3 asphalt
inline float ground(float n, float e, float px, const Strip& s) {
  const float g = grass(n, e, px);
  if (s.look == 0 || n < s.n0 || n > s.n1 || absf(e) > s.half) return g;
  if (s.look == 1) return g + 14;
  if (s.look == 2) return 158 + 0.25f * (g - 105);
  if (s.half < 3.5f) return 78 + 0.25f * (g - 105);
  const float w = n - s.n0;
  const bool mark = (absf(e) < 0.25f && w - 9 * floorF(w / 9) < 4.5f) || (w < 8 && w > 2 && (static_cast<int>(floorF((e + 50) / 0.45f)) & 1) == 0);
  return mark && px < 1 ? 225 : 78 + 0.25f * (g - 105);
}
}  // namespace

API float* cam_heights() { return gH; }
API uint8_t* cam_kinds() { return gK; }
API float* cam_objects() { return &gObj[0].n; }      // 10 floats each, the first 7 to fill in
API float* cam_walls() { return &gWall[0].n1; }
API float* cam_crops() { return &gCrop[0].n; }
API uint8_t* cam_pic() { return gPic; }
API void cam_field(int hills, int kinds, int objects, int walls, int crops) {
  hilly = hills;
  rough = kinds;
  nObj = objects < 1200 ? objects : 1200;
  nWall = walls < 200 ? walls : 200;
  nCrop = crops < 64 ? crops : 64;
}

// Into out (w x h, grey). R: the camera's axes in NED, row by row. f: focal
// length in pixels. from, to: the rows wanted (above: sky; below: black).
API void cam_render(uint8_t* out, int w, int h, float f, float pn, float pe, float up,
                    float r0, float r1, float r2, float r3, float r4, float r5, float r6, float r7, float r8,
                    float n0, float n1, float half, int look, float ex, float noise, int from, int to, uint32_t seed) {
  rs = seed | 1u;
  if (!haveGauss) {                                    // sums of 12 are normal enough
    for (int i = 0; i < 4096; ++i) {
      float s = -6.0f;
      for (int k = 0; k < 12; ++k) s += static_cast<float>(rnd() >> 8) * (1.0f / 16777216.0f);
      gGauss[i] = s;
    }
    haveGauss = true;
  }
  const Strip strip = {n0, n1, half, look};
  const float zg = height(pn, pe) * (hilly ? 1.0f : 0.0f), eye = maxf(zg + 0.25f, up), hl = sqrtf(r0 * r0 + r1 * r1);
  const float fn = r0 / maxf(hl, 1e-6f), fe = r1 / maxf(hl, 1e-6f);      // ahead
  int n = 0;
  for (int i = 0; i < nObj; ++i) {
    Obj& o = gObj[i];
    o.dn = o.n - pn;
    o.de = o.e - pe;
    o.d = sqrtf(o.dn * o.dn + o.de * o.de);
    if (o.d < o.r + 1 || o.d > 600 || o.r * f < 0.15f * o.d) continue;
    if (o.dn * fn + o.de * fe < 0.31f * o.d && o.d > o.r + 6) continue;
    int k = n++;
    for (; k > 0 && gSee[k - 1]->d > o.d; --k) gSee[k] = gSee[k - 1];
    gSee[k] = &o;
  }
  for (int i = 0; i < kSlots; ++i) gIn[i] = 0;
  for (int i = 0; i < n; ++i) {
    const Obj& o = *gSee[i];
    const float c = (fn * o.de - fe * o.dn) / o.d, m = o.r / o.d * 1.1f + 0.02f;
    for (int k = static_cast<int>(maxf(0.0f, (c - m + 1) * 0.5f * kSlots)); k < kSlots && k <= static_cast<int>((c + m + 1) * 0.5f * kSlots); ++k)
      if (gIn[k] < 64) gSlot[k][gIn[k]++] = static_cast<uint16_t>(i);
  }
  // The highest ground in each direction, step by step
  static float far[40], most[kSlots][40];
  int steps = 0;
  if (hilly) {
    for (float s = maxf(4.0f, (eye - zg) * 0.7f); s < 520 && steps < 40; s *= 1.16f) far[steps++] = s;
    for (int k = 0; k < kSlots; ++k)
      for (int i = 0; i < steps; ++i) {
        float m = -1e9f;
        for (int j = 0; j < 3; ++j) {
          const float c = minf(maxf((k + 0.5f * j) * 2.0f / kSlots - 1, -1.0f), 1.0f), a = sqrtf(1 - c * c);   // (looking back: not at these angles)
          m = maxf(m, height(pn + far[i] * (fn * a - fe * c), pe + far[i] * (fe * a + fn * c)));
        }
        most[k][i] = m + 0.1f + 0.004f * far[i];
      }
  }
  Wall* seen[200];
  int nw = 0;
  for (int i = 0; i < nWall; ++i) {
    Wall& q = gWall[i];
    const float a = 0.5f * (q.n1 + q.n2) - pn, b = 0.5f * (q.e1 + q.e2) - pe;
    if (a * a + b * b < 260.0f * 260.0f) seen[nw++] = &q;
  }
  for (int i = 0; i < from * w; ++i) out[i] = 200;
  for (int i = to * w; i < w * h; ++i) out[i] = 0;
  for (int y = from; y < to; ++y) {
    const float cz = (y + 0.5f - 0.5f * h) / f;
    for (int x = 0; x < w; ++x) {
      const float cy = (x + 0.5f - 0.5f * w) / f;
      const float vn = r0 + cy * r3 + cz * r6, ve = r1 + cy * r4 + cz * r7, vd = r2 + cy * r5 + cz * r8;
      const float ih = 1.0f / maxf(sqrtf(vn * vn + ve * ve), 1e-6f), el = -vd * ih, un = vn * ih, ue = ve * ih;
      const int slot = static_cast<int>(minf(maxf((fn * ue - fe * un + 1) * 0.5f, 0.0f), 0.999f) * kSlots);
      float v = -1.0f, t = el < -0.002f ? (eye - zg) / -el : 1e9f;
      if (hilly && el < 0.2f) {
        // Out in steps until the ground is above the ray, then closer in. The
        // steps that pass over the highest ground there are cost next to nothing.
        t = 1e9f;
        float a = 0.0f;
        for (int i = 0; i < steps; ++i) {
          const float s = far[i], z = eye + el * s;
          if (z > most[slot][i]) { a = s; continue; }
          const float here = height(pn + un * s, pe + ue * s);
          if (z >= here) { a = s; continue; }
          float b = s, za = maxf(eye + el * a - height(pn + un * a, pe + ue * a), 0.0f), zb = z - here;
          for (int k = 0; k < 2; ++k) {                // (nearly straight in between)
            const float m = a + (b - a) * za / (za - zb + 1e-6f), zm = eye + el * m - height(pn + un * m, pe + ue * m);
            if (zm < 0) { b = m; zb = zm; } else { a = m; za = zm; }
          }
          t = a + (b - a) * za / (za - zb + 1e-6f);
          break;
        }
      }
      for (int i = 0; i < gIn[slot]; ++i) {
        const Obj& o = *gSee[gSlot[slot][i]];
        if (o.d - o.r > t) break;
        const float along = o.dn * un + o.de * ue, cross = ue * o.dn - un * o.de;
        if (along < 0.36f * o.d || absf(cross) > o.r * along / o.d) continue;
        const float off = cross * o.d / along, side = absf(off), z = eye + el * o.d - o.z;
        if (z < 0 || z > o.h) continue;
        if (o.cls == TREE) {
          const float c = (z - o.h * 0.65f) / (o.h * 0.36f), r = side / o.r;
          if (c * c + r * r > 1 && !(z < o.h * 0.4f && side < 0.3f)) continue;
          v = 55 + 20 * vnoise(off * 1.2f + o.n, z * 1.2f);
        } else if (o.cls == TOWER) {
          const bool cab = z > o.h * 0.72f;
          if (side > (cab ? 0.32f : 0.09f)) continue;
          v = cab ? 205 : 120;
        } else if (o.cls == POLE) {
          v = 70;
        } else {
          v = 140 + 60 * o.shade + 25 * (static_cast<int>(z / 3) & 1);
        }
        t = minf(t, o.d);
        break;
      }
      for (int i = 0; i < nw; ++i) {
        const Wall& q = *seen[i];
        const float a = q.n1 - pn, b = q.e1 - pe, c = q.n2 - q.n1, d = q.e2 - q.e1, det = un * d - ue * c;
        if (absf(det) < 1e-6f) continue;
        const float s = (a * d - b * c) / det;
        if (s < 1 || s > t) continue;
        const float u = (a * ue - b * un) / det;
        if (u < 0 || u > 1) continue;
        const float z = eye + el * s - q.z;
        if (z < 0 || z > q.h || (q.cls == FENCE && (static_cast<int>(z * 5) & 1))) continue;
        v = q.cls == FENCE ? 150 : 60 + 18 * vnoise(u * 40, z * 3);
        t = s;
      }
      if (v < 0) {
        if (t < 520) {
          const float gn = pn + un * t, ge = pe + ue * t, px = t * t / maxf(0.3f, eye - zg) / f;
          v = t > 400 ? 98 : ground(gn, ge, px, strip);
          if (rough && !(gn >= n0 && gn <= n1 && absf(ge) <= half)) {
            const int i = static_cast<int>(floorF((gn + kHalf) / kKind)), j = static_cast<int>(floorF((ge + kHalf) / kKind));
            const int k = i < 0 || j < 0 || i >= kK || j >= kK ? GRASS : gK[i * kK + j];
            if (k == ROAD) v = 92 + 0.3f * (v - 105);
            else if (k == PATH) v = 128 + 0.3f * (v - 105);
            else if (k == WATER) v = 62 + 0.3f * (v - 105) + 30 * maxf(0.0f, 0.3f + el);
            else if (k == CROP)
              for (int c = 0; c < nCrop; ++c) {
                const Crop& p = gCrop[c];
                const float dn = gn - p.n, de = ge - p.e;
                if (dn * dn + de * de >= p.rn * p.rn + p.re * p.re) continue;
                v += p.shade;
                if (p.rows > 0) {
                  const float am = 9 * minf(1.0f, p.rows / (2 * px + 0.01f));
                  if (am > 0.4f) v += am * sinf((de * cosf(p.rot) - dn * sinf(p.rot)) * 6.283f / p.rows);
                }
                break;
              }
          }
          if (hilly && t < 400) v *= 1 + 0.45f * (0.6f * (height(gn + 1, ge) - height(gn - 1, ge)) - 0.8f * (height(gn, ge + 1) - height(gn, ge - 1)));
        } else if (!hilly && el < -0.002f) {
          v = 98;
        } else if (el > 0.093f) {
          v = 190 + 40 * minf(1.0f, el);
        } else {
          v = el < skyline(atan2q(pe + 250 * ue, pn + 250 * un)) ? 62 + 14 * vnoise(atan2q(ue, un) * 60, el * 200) : 190 + 40 * minf(1.0f, el);
        }
      }
      v = v * ex + noise * gGauss[rnd() >> 20];
      out[y * w + x] = static_cast<uint8_t>(v < 0 ? 0 : v > 255 ? 255 : v);
    }
  }
}
