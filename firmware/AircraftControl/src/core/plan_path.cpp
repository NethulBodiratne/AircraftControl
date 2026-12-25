#include "plan_path.h"

#include <math.h>

#include "fc_math.h"

namespace fc {

namespace {
const float kNone = 1e9f;
const float kTwoPi = 2.0f * kPi;
const float kCornerMax = 40.0f;   // m before a point a turn inside of it begins at most

// 0..2 pi; a hair under a full turn is rounding, not a turn.
float turnOf(float a) {
  a -= kTwoPi * floorf(a / kTwoPi);
  return a > kTwoPi - 0.003f ? 0.0f : a;
}
float dirOf(int k) { return static_cast<float>(k) * (kTwoPi / static_cast<float>(PlanPath::kDirs)); }
}  // namespace

PathPose PathLeg::at(float s, float* curve) const {
  PathPose p = from;
  if (curve) *curve = 0.0f;
  if (s < 0.0f) {
    p.n += s * cosf(p.h);
    p.e += s * sinf(p.h);
    return p;
  }
  for (int k = 0; k < 3; ++k) {
    const float d = minf(s, len[k]);
    if (turn[k]) {
      const float t = static_cast<float>(turn[k]), h = p.h + t * d / R;
      p.n += t * R * (sinf(h) - sinf(p.h));
      p.e -= t * R * (cosf(h) - cosf(p.h));
      p.h = h;
    } else {
      p.n += d * cosf(p.h);
      p.e += d * sinf(p.h);
    }
    if (s < len[k]) {
      if (curve) *curve = static_cast<float>(turn[k]) / R;
      s = 0.0f;
      break;
    }
    s -= d;
  }
  p.n += s * cosf(p.h);   // past the end
  p.e += s * sinf(p.h);
  p.h = wrapPi(p.h);
  return p;
}

float shortestWay(const PathPose& a, const PathPose& b, float R, PathLeg* leg) {
  const float dn = (b.n - a.n) / R, de = (b.e - a.e) / R, d2 = dn * dn + de * de, d = sqrtf(d2);
  float best = kNone, l0 = 0.0f, l1 = 0.0f, l2 = 0.0f;
  int8_t t0 = 0, t1 = 0, t2 = 0;
  const auto take = [&](float x, float y, float z, int8_t i, int8_t j, int8_t k) {
    if (x + y + z >= best) return;
    best = x + y + z;
    l0 = x; l1 = y; l2 = z;
    t0 = i; t1 = j; t2 = k;
  };
  if (d < 0.05f && absf(wrapPi(a.h - b.h)) < 0.01f) {
    take(kTwoPi, 0.0f, 0.0f, 1, 0, 0);
  } else {
    // In units of R, turned so that b lies straight ahead. Six kinds: turn, straight,
    // turn (each turn to either side) and three turns. 1: heading growing, a turn
    // to the right.
    const float th = atan2f(de, dn), al = turnOf(a.h - th), be = turnOf(b.h - th);
    const float sa = sinf(al), ca = cosf(al), sb = sinf(be), cb = cosf(be), cab = ca * cb + sa * sb;
    float p2 = 2.0f + d2 - 2.0f * cab + 2.0f * d * (sa - sb);
    if (p2 >= 0.0f) {
      const float k = atan2f(cb - ca, d + sa - sb);
      take(turnOf(k - al), sqrtf(p2), turnOf(be - k), 1, 0, 1);
    }
    p2 = 2.0f + d2 - 2.0f * cab + 2.0f * d * (sb - sa);
    if (p2 >= 0.0f) {
      const float k = atan2f(ca - cb, d - sa + sb);
      take(turnOf(al - k), sqrtf(p2), turnOf(k - be), -1, 0, -1);
    }
    p2 = d2 - 2.0f + 2.0f * cab + 2.0f * d * (sa + sb);
    if (p2 >= 0.0f) {
      const float p = sqrtf(p2), k = atan2f(-ca - cb, d + sa + sb) - atan2f(-2.0f, p);
      take(turnOf(k - al), p, turnOf(k - be), 1, 0, -1);
    }
    p2 = d2 - 2.0f + 2.0f * cab - 2.0f * d * (sa + sb);
    if (p2 >= 0.0f) {
      const float p = sqrtf(p2), k = atan2f(ca + cb, d - sa - sb) - atan2f(2.0f, p);
      take(turnOf(al - k), p, turnOf(be - k), -1, 0, 1);
    }
    if (d < 4.0f) {   // close together: three turns
      float c = (6.0f - d2 + 2.0f * cab + 2.0f * d * (sa - sb)) / 8.0f;
      if (absf(c) <= 1.0f) {
        const float p = kTwoPi - acosf(c), t = turnOf(al - atan2f(ca - cb, d - sa + sb) + 0.5f * p);
        take(t, p, turnOf(al - be - t + p), -1, 1, -1);
      }
      c = (6.0f - d2 + 2.0f * cab + 2.0f * d * (sb - sa)) / 8.0f;
      if (absf(c) <= 1.0f) {
        const float p = kTwoPi - acosf(c), t = turnOf(-al + atan2f(-ca + cb, d + sa - sb) + 0.5f * p);
        take(t, p, turnOf(be - al - t + p), 1, -1, 1);
      }
    }
  }
  if (best >= kNone) return kNone;
  if (leg) {
    leg->from = a;
    leg->R = R;
    leg->len[0] = l0 * R; leg->len[1] = l1 * R; leg->len[2] = l2 * R;
    leg->turn[0] = t0; leg->turn[1] = t1; leg->turn[2] = t2;
  }
  return best * R;
}

// 28 deg of bank in still air: what is left up to the bank limit takes the plane
// back onto the path. Half the wind on top: it blows from behind in some of the
// turns, never in all.
float PlanPath::turnRadius(float airspeed, float wind) {
  return maxf(sqf(airspeed + 0.5f * minf(wind, 8.0f)) / (kGravity * 0.532f), 18.0f);
}

void PlanPath::begin(const PathPoint* p, uint8_t n, uint8_t laps, float near, PathBlocked blocked, void* ctx) {
  n_ = n;
  laps_ = laps ? laps : 1;
  for (uint8_t i = 0; i < n; ++i) p_[i] = p[i];
  near_ = near;
  blocked_ = blocked;
  ctx_ = ctx;
  inside_ = left_ = 0;
  again_ = 0;
  if (n) startTable();
  else stage_ = NONE;
}

void PlanPath::startTable() {
  stage_ = TABLE;
  pass_ = 0;
  at_ = static_cast<int16_t>(n_ - 1);
  dir_ = 0;
}

// The corner at point i between the legs before and after it. Returns how far it
// turns (rad); un, ue: the direction to its inner side; cut: how far off the
// point a turn begun early enough to meet the next leg passes.
float PlanPath::corner(uint8_t i, float* un, float* ue, float* cut) const {
  const PathPoint& a = p_[i ? i - 1 : n_ - 1];
  const PathPoint& b = p_[i];
  const PathPoint& c = p_[i + 1 < n_ ? i + 1 : 0];
  float an = b.n - a.n, ae = b.e - a.e, cn = c.n - b.n, ce = c.e - b.e;
  const float la = sqrtf(an * an + ae * ae), lc = sqrtf(cn * cn + ce * ce);
  *un = *ue = *cut = 0.0f;
  if (la < 1.0f || lc < 1.0f) return 0.0f;
  an /= la; ae /= la; cn /= lc; ce /= lc;
  const float turn = absf(atan2f(an * ce - ae * cn, an * cn + ae * ce));
  *un = cn - an;
  *ue = ce - ae;
  const float lu = sqrtf(sqf(*un) + sqf(*ue));
  if (lu < 0.02f) return turn;
  *un /= lu;
  *ue /= lu;
  const float half = 0.5f * minf(turn, 2.8f), R = maxf(b.R, c.R);
  const float early = minf(R * tanf(half), minf(kCornerMax, 0.5f * minf(la, lc)));
  *cut = early / tanf(half) * (1.0f / cosf(half) - 1.0f);
  return turn;
}

float PlanPath::miss(uint8_t lap, uint8_t i) const {
  if (p_[i].circle != 0.0f || (lap == 0 && i == 0) || lastOfAll(lap, i)) return 0.0f;
  float un, ue, cut;
  corner(i, &un, &ue, &cut);
  return inside(i) ? cut : minf(near_, cut);
}

// Where the path goes through: the point, or as far inside its corner as allowed.
void PlanPath::aim(uint8_t lap, uint8_t i, float* n, float* e) const {
  *n = p_[i].n;
  *e = p_[i].e;
  const float m = miss(lap, i);
  if (m <= 0.0f) return;
  float un, ue, cut;
  corner(i, &un, &ue, &cut);
  *n += m * un;
  *e += m * ue;
}

float PlanPath::guess(const PathPose& from, uint8_t lap, uint8_t i) const {
  const PathPoint& b = p_[i];
  float an = b.n - from.n, ae = b.e - from.e;
  const float la = maxf(sqrtf(an * an + ae * ae), 0.1f);
  if (lastOfAll(lap, i)) return atan2f(ae, an);
  const PathPoint& c = p_[i + 1 < n_ ? i + 1 : 0];
  const float cn = c.n - b.n, ce = c.e - b.e, lc = maxf(sqrtf(cn * cn + ce * ce), 0.1f);
  an = an / la + cn / lc;
  ae = ae / la + ce / lc;
  return sqf(an) + sqf(ae) < 0.01f ? atan2f(cn, -ce) : atan2f(ae, an);
}

// The best way from a pose to point i and on to the end. rest: what comes after i.
float PlanPath::target(const PathPose& from, uint8_t lap, uint8_t i, PathLeg* out, float* rest) const {
  const PathPoint& p = p_[i];
  *rest = 0.0f;
  if (p.circle != 0.0f) {
    // Onto the circle where a straight line touches it, going its way round.
    const float dn = p.n - from.n, de = p.e - from.e, R = absf(p.circle), D = sqrtf(dn * dn + de * de);
    if (D < R + 1.0f) return kNone;
    const float h = atan2f(de, dn) - (p.circle > 0.0f ? 1.0f : -1.0f) * asinf(R / D), l = sqrtf(D * D - R * R);
    const PathPose to = {from.n + l * cosf(h), from.e + l * sinf(h), h};
    return shortestWay(from, to, p.R, out);
  }
  PathPose to;
  aim(lap, i, &to.n, &to.e);
  const float (*tab)[kDirs] = togo_[lap + 1 < laps_ ? 1 : 0];
  if (stage_ == NONE || stage_ == TABLE) {
    // (While the table is made this is only asked for by leg().)
    to.h = guess(from, lap, i);
    return shortestWay(from, to, p.R, out);
  }
  float best = kNone;
  int k = -1;
  for (int j = 0; j < kDirs; ++j) {
    to.h = dirOf(j);
    const float l = shortestWay(from, to, p.R, nullptr) + tab[i][j];
    if (l < best) { best = l; k = j; }
  }
  if (k < 0) return kNone;
  *rest = tab[i][k];
  to.h = dirOf(k);
  return shortestWay(from, to, p.R, out);
}

bool PlanPath::leg(const PathPose& from, uint8_t lap, uint8_t i, PathLeg* out) const {
  float rest;
  return i < n_ && target(from, lap, i, out, &rest) < kNone;
}

PathPose PlanPath::first() const {
  PathPose p = {p_[0].n, p_[0].e, 0.0f};
  int k = 0;
  const float* t = togo_[laps_ > 1 ? 1 : 0][0];
  for (int j = 1; j < kDirs; ++j)
    if (t[j] < t[k]) k = j;
  p.h = dirOf(k);
  return p;
}

PathPose PlanPath::leaving(uint8_t i) const {
  const PathPoint& a = p_[i];
  const PathPoint& b = p_[i + 1 < n_ ? i + 1 : 0];
  const float h = atan2f(b.e - a.e, b.n - a.n), side = h - (a.circle > 0.0f ? 0.5f : -0.5f) * kPi, R = absf(a.circle);
  const PathPose p = {a.n + R * cosf(side), a.e + R * sinf(side), h};
  return p;
}

bool PlanPath::step() {
  if (stage_ == TRACE) {
    traceLeg();
    return ready();
  }
  if (stage_ != TABLE) return ready();
  // One direction at one point: the shortest way on from there.
  const uint8_t i = static_cast<uint8_t>(at_), lap = pass_ ? 0 : static_cast<uint8_t>(laps_ - 1);
  float best = 0.0f;
  if (p_[i].circle == 0.0f && !lastOfAll(lap, i)) {
    const bool wrap = i + 1 >= n_;
    const uint8_t j = wrap ? 0 : static_cast<uint8_t>(i + 1);
    const uint8_t to = wrap ? static_cast<uint8_t>(laps_ - 1) : lap;   // (the round after an earlier one counts as the last)
    PathPose a;
    // (Not the plan's very first point: that one is passed exactly.)
    aim(lap == 0 && i == 0 && laps_ > 2 ? 1 : lap, i, &a.n, &a.e);
    a.h = dirOf(dir_);
    if (p_[j].circle != 0.0f) {
      float rest;
      best = target(a, to, j, nullptr, &rest);
      if (best >= kNone) best = 0.0f;
    } else {
      PathPose b;
      aim(to, j, &b.n, &b.e);
      const float (*tab)[kDirs] = togo_[wrap ? 0 : pass_];
      best = kNone;
      for (int k = 0; k < kDirs; ++k) {
        b.h = dirOf(k);
        const float l = shortestWay(a, b, p_[j].R, nullptr) + tab[j][k];
        if (l < best) best = l;
      }
    }
  }
  togo_[pass_][i][dir_] = best;
  if (++dir_ < kDirs) return false;
  dir_ = 0;
  if (--at_ >= 0) return false;
  if (pass_ == 0 && laps_ > 1) {
    pass_ = 1;
    at_ = static_cast<int16_t>(n_ - 1);
    return false;
  }
  stage_ = blocked_ ? TRACE : DONE;
  at_ = 0;
  more_ = false;
  left_ = 0;
  pose_ = first();
  return ready();
}

// Follows the path once through (two rounds show every leg): does it lead where
// the plane may not be? Then the corner it swings round is turned inside of.
void PlanPath::traceLeg() {
  const int total = n_ * (laps_ > 1 ? 2 : 1) - 1;
  if (at_ >= total) {
    if (more_ && ++again_ <= 3) startTable();
    else stage_ = DONE;
    return;
  }
  const uint8_t i = static_cast<uint8_t>(at_ % n_), j = static_cast<uint8_t>((at_ + 1) % n_);
  const uint8_t lap = at_ + 1 >= n_ ? static_cast<uint8_t>(laps_ - 1) : 0;
  ++at_;
  PathLeg l;
  if (p_[i].circle != 0.0f) pose_ = leaving(i);
  if (!leg(pose_, lap, j, &l)) return;
  const float len = l.length(), alt = minf(p_[i].alt, p_[j].alt);
  const float dn = p_[j].n - p_[i].n, de = p_[j].e - p_[i].e, d2 = maxf(dn * dn + de * de, 1.0f);
  for (float s = 0.0f; s < len; s += 3.0f) {
    const PathPose q = l.at(s, nullptr);
    if (!blocked_(ctx_, q.n, q.e, alt)) continue;
    left_ |= 1ul << j;
    // Is it the swing, or does the line itself lead through there?
    const float u = clampf(((q.n - p_[i].n) * dn + (q.e - p_[i].e) * de) / d2, 0.0f, 1.0f);
    if (blocked_(ctx_, p_[i].n + u * dn, p_[i].e + u * de, alt)) continue;
    const uint8_t c = s < 0.5f * len ? i : j;
    if (p_[c].circle != 0.0f || inside(c) || (laps_ < 2 && (c == 0 || c + 1 >= n_))) continue;
    inside_ |= 1ul << c;
    more_ = true;
  }
  pose_ = l.at(len, nullptr);
}

}  // namespace fc
