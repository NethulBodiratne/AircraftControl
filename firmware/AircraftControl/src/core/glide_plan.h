// glide_plan.h - Can the plane glide to a landing spot with the motor off,
// and along which path? Pure geometry and energy, no state: the flight
// controller asks twice a second in flight (telemetry GLD/GLP) and five times
// a second while gliding.
//
// The path is the shortest of: turn, straight, turn, straight final onto the
// landing point (a circle-line-circle path). Every piece costs height: time =
// length / ground speed in that direction with the wind; sink = airspeed / L/D,
// more while turning. Height to spare is flown off by a longer final or, with
// a lot of it, by whole circles at the turn onto final.
#pragma once
#include <math.h>
#include <stdint.h>

namespace fc {
namespace glide {

const float kPiF = 3.14159265f;
const float kFinalMin = 25.0f, kFinalMax = 200.0f;  // m of straight final
const float kTurnSink = 1.2f;                      // sink in a 25 deg bank / wings level (simulator: 1.18-1.25)

struct State {
  float n, e;      // m, this flight's frame
  float chi;       // ground track, rad
  float h;         // m to lose before the flare
  float va;        // glide airspeed, m/s
  float wN, wE;    // wind (towards), m/s
  float ld;        // glide ratio, wings level, still air
  float r;         // turn radius, m
};

struct Path {
  bool ok = false;
  float n = 0, e = 0, hdg = 0;     // landing point and direction
  float lf = 0;                    // final, m
  float c1N = 0, c1E = 0, c2N = 0, c2E = 0, s1 = 1, s2 = 1;  // turn centres; +1 right, -1 left
  float t1N = 0, t1E = 0, t2N = 0, t2E = 0, psi = 0;  // the straight between the turns
  float a1 = 0, a2 = 0;            // rad to turn, a2 includes whole circles
  float len = 0, need = 0;         // m along it, m of height
};

inline float norm2pi(float a) {
  while (a < 0.0f) a += 2.0f * kPiF;
  while (a >= 2.0f * kPiF) a -= 2.0f * kPiF;
  return a > 2.0f * kPiF - 0.06f ? 0.0f : a;  // a hair short of straight on is straight on
}

// Ground speed on a track with the nose turned into the wind; < 0: impossible.
inline float groundSpeed(const State& s, float dir) {
  const float along = s.wN * cosf(dir) + s.wE * sinf(dir), across = -s.wN * sinf(dir) + s.wE * cosf(dir);
  const float q = s.va * s.va - across * across;
  return q > 0.0f ? sqrtf(q) + along : -1.0f;
}

const float kNever = 1.0e6f;

inline float lossStraight(const State& s, float len, float dir) {
  const float vg = groundSpeed(s, dir);
  return vg < 2.0f ? kNever : len / vg * s.va / s.ld;
}

inline float lossTurn(const State& s, float from, float ang, float side) {
  const int k = 1 + static_cast<int>(ang / 0.5f);
  const float d = ang / static_cast<float>(k);
  float sum = 0.0f;
  for (int i = 0; i < k; ++i) {
    const float vg = groundSpeed(s, from + side * d * (static_cast<float>(i) + 0.5f));
    if (vg < 2.0f) return kNever;
    sum += d * s.r / vg;
  }
  return sum * s.va / s.ld * kTurnSink;
}

// The path with turns s1, s2 and a final of lf metres; need = kNever if there is none.
inline Path make(const State& s, float n, float e, float hdg, float s1, float s2, float lf, int circles) {
  Path p;
  p.n = n; p.e = e; p.hdg = hdg; p.lf = lf; p.s1 = s1; p.s2 = s2; p.need = kNever;
  const float eN = n - lf * cosf(hdg), eE = e - lf * sinf(hdg);
  p.c1N = s.n - s1 * s.r * sinf(s.chi); p.c1E = s.e + s1 * s.r * cosf(s.chi);
  p.c2N = eN - s2 * s.r * sinf(hdg);    p.c2E = eE + s2 * s.r * cosf(hdg);
  const float dN = p.c2N - p.c1N, dE = p.c2E - p.c1E, D = sqrtf(dN * dN + dE * dE);
  const float th = atan2f(dE, dN);
  float mid;
  if (s1 == s2) {
    if (D < 0.5f) { p.psi = s.chi; mid = 0.0f; } else { p.psi = th; mid = D; }
  } else {
    if (D < 2.0f * s.r) return p;
    p.psi = th + s1 * asinf(2.0f * s.r / D);
    mid = sqrtf(D * D - 4.0f * s.r * s.r);
  }
  p.t1N = p.c1N + s1 * s.r * sinf(p.psi); p.t1E = p.c1E - s1 * s.r * cosf(p.psi);
  p.t2N = p.c2N + s2 * s.r * sinf(p.psi); p.t2E = p.c2E - s2 * s.r * cosf(p.psi);
  p.a1 = norm2pi(s1 * (p.psi - s.chi));
  p.a2 = norm2pi(s2 * (hdg - p.psi)) + 2.0f * kPiF * static_cast<float>(circles);
  p.len = s.r * (p.a1 + p.a2) + mid + lf;
  p.need = lossTurn(s, s.chi, p.a1, s1) + lossStraight(s, mid, p.psi) + lossTurn(s, p.psi, p.a2, s2) + lossStraight(s, lf, hdg);
  p.ok = p.need < kNever * 0.5f;
  return p;
}

// The cheapest path: is this landing in reach at all?
inline Path shortest(const State& s, float n, float e, float hdg) {
  Path b;
  b.need = kNever;
  for (int k = 0; k < 4; ++k) {
    const Path p = make(s, n, e, hdg, (k & 1) ? 1.0f : -1.0f, (k & 2) ? 1.0f : -1.0f, kFinalMin, 0);
    if (p.ok && p.need < b.need) b = p;
  }
  return b;
}

// The path that uses up the height: whole circles first, then the longest
// final and the turns that fit. margin: height wanted beyond the need (1.1 =
// 10 % more). Not ok if even the shortest path costs too much.
inline Path fit(const State& s, float n, float e, float hdg, float margin) {
  Path r = shortest(s, n, e, hdg);
  if (!r.ok || r.need * margin > s.h) {
    r.ok = false;
    return r;
  }
  const float h = s.h / margin, circle = lossTurn(s, hdg, 2.0f * kPiF, 1.0f);
  // Circles only when a long final could not use the height up either.
  const float far = r.need + lossStraight(s, kFinalMax - kFinalMin, hdg);
  int c = h > far ? 1 + static_cast<int>((h - far) / circle) : 0;
  while (c > 0 && r.need + circle * static_cast<float>(c) > h) --c;
  if (c > 20) c = 20;
  if (c > 0) r = make(s, n, e, hdg, r.s1, r.s2, kFinalMin, c);
  for (int k = 0; k < 4; ++k) {
    const float s1 = (k & 1) ? 1.0f : -1.0f, s2 = (k & 2) ? 1.0f : -1.0f;
    for (int i = 1; i <= 5; ++i) {
      const Path p = make(s, n, e, hdg, s1, s2, kFinalMin + 35.0f * static_cast<float>(i), c);
      if (p.ok && p.need <= h && p.need > r.need) r = p;
    }
  }
  float lo = r.lf, hi = r.lf + 35.0f;
  if (hi > kFinalMax) hi = kFinalMax;
  for (int i = 0; i < 5; ++i) {
    const float mid = 0.5f * (lo + hi);
    const Path p = make(s, n, e, hdg, r.s1, r.s2, mid, c);
    if (p.ok && p.need <= h) {
      lo = mid;
      if (p.need > r.need) r = p;
    } else {
      hi = mid;
    }
  }
  return r;
}

}  // namespace glide
}  // namespace fc
