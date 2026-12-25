#include "no_fly.h"

#include <math.h>

#include "fc_math.h"
#include "flight_plan.h"

namespace fc {

namespace {
const float kStep = 0.25f;                // s, path worked out ahead
const float kLookS = 5.0f, kKeepS = 7.0f; // s ahead that must be clear; to stop turning away
const float kTryS = 8.0f;                 // s ahead a way round must be clear
bool inside(float v, float lo, float hi) { return v >= lo && v <= hi; }  // (false for NaN)
}  // namespace

bool NoFly::begin(int n) {
  if (n < 1 || n > kNoFlyMax) return false;
  clear();
  n_ = static_cast<uint8_t>(n);
  return true;
}

bool NoFly::set(int i, const char* s) {
  if (i < 1 || i > n_ || ready_) return false;
  float v[6];
  for (int k = 0; k < 6; ++k) {
    if (!s) return false;
    s = planNumber(s, &v[k]);
    if (!s || (k < 5 && *s++ != '/')) return false;
  }
  if (*s) return false;
  const NoFlyArea a = {v[0], v[1], v[2], v[3], v[4], v[5]};
  return set(i, a);
}

bool NoFly::set(int i, const NoFlyArea& a) {
  if (i < 1 || i > n_ || ready_) return false;
  const float v[4] = {a.n1, a.e1, a.n2, a.e2};
  for (float x : v)
    if (!inside(x, -1000.0f, 1000.0f)) return false;
  if (!inside(a.r, 1.0f, 200.0f) || !inside(a.top, 0.0f, 120.0f)) return false;
  a_[i - 1] = a;
  got_ = static_cast<uint16_t>(got_ | (1u << (i - 1)));
  return true;
}

uint16_t NoFly::checksum() const {
  uint16_t c = planCrc(0xFFFF, n_);
  for (uint8_t i = 0; i < n_; ++i) {
    const float v[] = {a_[i].n1, a_[i].e1, a_[i].n2, a_[i].e2, a_[i].r, a_[i].top};
    for (float x : v) c = planCrc(c, planTenths(x));
  }
  return c;
}

const char* NoFly::commit(uint16_t crc) {
  if (!n_) return "no areas";
  if (got_ != (1u << n_) - 1u) return "areas missing";
  if (checksum() != crc) return "checksum";
  crc_ = crc;
  ready_ = true;
  place(0.0f, 0.0f, 0.0f);
  return nullptr;
}

void NoFly::place(float dN, float dE, float decl) {
  put(p_, dN, dE, decl);
  two_ = false;
}

void NoFly::placeSecond(float dN, float dE, float decl) {
  put(p_ + n_, dN, dE, decl);
  two_ = true;
}

bool NoFly::ends(uint8_t i, float alt, float* n1, float* e1, float* n2, float* e2) const {
  if (!ready_ || i >= n_) return false;
  const Placed& p = p_[i];
  if (p.top > 0.0f && alt > p.top + kNoFlyOver) return false;
  *n1 = p.n;
  *e1 = p.e;
  *n2 = p.n + p.dn;
  *e2 = p.e + p.de;
  return true;
}

void NoFly::put(Placed* to, float dN, float dE, float decl) {
  const float c = cosf(decl), s = sinf(decl);
  for (uint8_t i = 0; i < n_; ++i) {
    const NoFlyArea& a = a_[i];
    Placed& p = to[i];
    p.n = dN + a.n1 * c - a.e1 * s;
    p.e = dE + a.n1 * s + a.e1 * c;
    const float ln = a.n2 - a.n1, le = a.e2 - a.e1;
    p.dn = ln * c - le * s;
    p.de = ln * s + le * c;
    p.len2 = ln * ln + le * le;
    p.r = a.r;
    p.top = a.top;
  }
}

namespace {
float edge(float n, float e, float pn, float pe, float dn, float de, float len2, float r) {
  const float x = n - pn, y = e - pe;
  const float u = len2 > 0.01f ? clampf((x * dn + y * de) / len2, 0.0f, 1.0f) : 0.0f;
  return sqrtf(sqf(x - u * dn) + sqf(y - u * de)) - r;
}
}  // namespace

float NoFly::nearest(float n, float e, float alt, uint8_t* which) const {
  float best = 9999.0f;
  *which = 0;
  if (!ready_) return best;
  for (uint8_t i = 0; i < placed(); ++i) {
    const Placed& p = p_[i];
    if (p.top > 0.0f && alt > p.top + kNoFlyOver) continue;
    const float d = edge(n, e, p.n, p.e, p.dn, p.de, p.len2, p.r);
    if (d < best) {
      best = d;
      *which = static_cast<uint8_t>(i % n_ + 1);
    }
  }
  return best;
}

// Flies the wish ahead for secs. 0 = stays clear; else a cost: how soon and
// how long it is within margin (soon and long = dear).
float NoFly::flown(const NoFlyState& s, const NoFlyWish& w, float margin, float maxBank, float kp, float secs,
                   const bool* use, float* endCourse) const {
  float n = s.n, e = s.e, c = s.course, b = s.bank, cost = 0.0f;
  const float v = maxf(s.v, 5.0f), rollStep = 1.05f * kStep;  // 60 deg/s
  for (float t = 0.0f; t < secs; t += kStep) {
    const float want = w.heading ? clampf(kp * wrapPi(w.value - c), -maxBank, maxBank) : w.value;
    b += clampf(want - b, -rollStep, rollStep);
    c += kGravity * tanf(b) / v * kStep;
    n += v * cosf(c) * kStep;
    e += v * sinf(c) * kStep;
    for (uint8_t i = 0; i < placed(); ++i) {
      if (!use[i]) continue;
      const Placed& p = p_[i];
      const float d = edge(n, e, p.n, p.e, p.dn, p.de, p.len2, p.r);
      // (The margin may be used up a little where nothing better is left;
      // the area itself costs ten times as much.)
      if (d < margin) cost += (d < 0.0f ? 10.0f : 1.0f - d / margin * 0.5f) * (1.0f + secs - t);
    }
  }
  if (endCourse) *endCourse = wrapPi(c);
  return cost;
}

bool NoFly::steer(const NoFlyState& s, const NoFlyWish& w, float margin, float maxBank, float kp, int8_t* side,
                  float* course) const {
  bool use[2 * kNoFlyMax], any = false;
  const float reach = maxf(s.v, 5.0f) * kTryS + margin;
  for (uint8_t i = 0; i < placed(); ++i) {
    const Placed& p = p_[i];
    use[i] = ready_ && !(p.top > 0.0f && s.alt > p.top + kNoFlyOver) &&
             edge(s.n, s.e, p.n, p.e, p.dn, p.de, p.len2, p.r) < reach;
    any = any || use[i];
  }
  if (!any || flown(s, w, margin, maxBank, kp, *side ? kKeepS : kLookS, use, nullptr) <= 0.0f) {
    *side = 0;
    return false;
  }
  // The way it wants to go: the heading, or where the turn will point soon.
  float ref = w.value;
  if (!w.heading) flown(s, w, margin, maxBank, kp, 3.0f, use, &ref);
  const float kDeg10 = 0.17453f;
  float best = 1e9f, bestCourse = s.course;
  int8_t bestSide = *side ? *side : static_cast<int8_t>(1);
  for (int k = 0; k <= 18; ++k) {
    for (int q = 0; q < 2; ++q) {
      const int8_t sd = q ? -1 : 1;
      if (k == 0 && q) continue;
      const NoFlyWish h = {true, wrapPi(ref + static_cast<float>(sd * k) * kDeg10)};
      // A clear way: the smallest change wins; changing sides half way round
      // costs as much as 60 deg.
      const float c = flown(s, h, margin, maxBank, kp, kTryS, use, nullptr) * 100.0f + static_cast<float>(k) +
                      (*side && k && sd != *side ? 6.0f : 0.0f);
      if (c < best) {
        best = c;
        bestCourse = h.value;
        if (k) bestSide = sd;
      }
    }
    if (best < static_cast<float>(k)) break;  // nothing further round can be better
  }
  *side = bestSide;
  *course = bestCourse;
  return true;
}

}  // namespace fc
