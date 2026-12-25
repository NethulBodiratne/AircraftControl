#include "plan_path.h"

#include <math.h>

#include "fc_math.h"

namespace fc {

namespace {
const float kNone = 1e9f;
const float kTwoPi = 2.0f * kPi;
const float kInto = 150.0f, kIntoPerM = 6.0f;   // m a way counts longer for leading into an area, and for each metre in it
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
  for (uint8_t k = 0; k < n; ++k) {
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

namespace {
// Every way of the six kinds there is from a to b: take(l0, l1, l2, t0, t1, t2),
// lengths in units of R.
template <class Take>
void eachWay(const PathPose& a, const PathPose& b, float R, Take take) {
  const float dn = (b.n - a.n) / R, de = (b.e - a.e) / R, d2 = dn * dn + de * de, d = sqrtf(d2);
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
}

void fill(PathLeg* leg, const PathPose& a, float R, float l0, float l1, float l2, int8_t t0, int8_t t1, int8_t t2) {
  leg->from = a;
  leg->R = R;
  leg->n = 3;
  leg->len[0] = l0 * R; leg->len[1] = l1 * R; leg->len[2] = l2 * R;
  leg->turn[0] = t0; leg->turn[1] = t1; leg->turn[2] = t2;
}

void join(PathLeg* a, const PathLeg& b) {
  for (uint8_t k = 0; k < b.n && a->n < 6; ++k, ++a->n) {
    a->len[a->n] = b.len[k];
    a->turn[a->n] = b.turn[k];
  }
}
}  // namespace

float shortestWay(const PathPose& a, const PathPose& b, float R, PathLeg* leg) {
  float best = kNone;
  eachWay(a, b, R, [&](float x, float y, float z, int8_t i, int8_t j, int8_t k) {
    if ((x + y + z) * R >= best) return;
    best = (x + y + z) * R;
    if (leg) fill(leg, a, R, x, y, z, i, j, k);
  });
  return best;
}

// The bank asked for, in still air. Half the wind on top: it blows from behind in
// some of the turns, never in all.
float PlanPath::turnRadius(float airspeed, float wind, float bankDeg) {
  return maxf(sqf(airspeed + 0.5f * minf(wind, 8.0f)) / (kGravity * tanf(bankDeg * kDegToRad)), 12.0f);
}

// The cheapest way from a to b: its length, and much more for every metre of it
// where the plane may not be. limit: dearer ones are of no use.
float PlanPath::way(const PathPose& a, const PathPose& b, float R, float alt, float limit, PathLeg* out) const {
  float best = limit;
  bool any = false;
  eachWay(a, b, R, [&](float x, float y, float z, int8_t i, int8_t j, int8_t k) {
    const float len = (x + y + z) * R;
    if (len >= best) return;
    PathLeg l;
    fill(&l, a, R, x, y, z, i, j, k);
    float cost = len;
    if (ground_) {
      PathPose q = a;
      float s = 0.0f;
      for (;;) {   // in strides as long as there is room for
        work_ += 2u + ground_->areas();
        const float room = ground_->room(q.n, q.e, alt), d = maxf(room, 3.0f);
        if (room < 0.0f) cost += (cost == len ? kInto : 0.0f) + kIntoPerM * minf(d, len - s);
        if (cost >= best) return;
        s += d;
        if (s >= len) break;
        q = l.at(s, nullptr);
      }
    }
    best = cost;
    any = true;
    if (out) *out = l;
  });
  return any ? best : kNone;
}

void PlanPath::begin(const PathPoint* p, uint8_t n, uint8_t laps, float near, const PathGround* ground) {
  n_ = n;
  laps_ = laps ? laps : 1;
  for (uint8_t i = 0; i < n; ++i) p_[i] = p[i];
  near_ = near;
  ground_ = ground;
  for (uint8_t i = 0; i < n; ++i) pickAreas(i);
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
  vias_ = false;
  now_.active = false;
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

// The (at most) two areas the line to point i passes nearest.
void PlanPath::pickAreas(uint8_t i) {
  near2_[i][0] = near2_[i][1] = -1;
  if (!ground_) return;
  const PathPoint& b = p_[i];
  const bool first = i == 0 && laps_ < 2;
  const PathPoint& a = first ? b : p_[i ? i - 1 : n_ - 1];
  float d[2] = {first ? 80.0f : 2.5f * b.R, first ? 80.0f : 2.5f * b.R};   // m beside the line that still matter
  for (uint8_t k = 0; k < ground_->areas(); ++k) {
    PathPose e1, e2;
    if (!ground_->area(k, minf(a.alt, b.alt), &e1, &e2)) continue;
    float best = kNone;
    for (int q = 0; q <= 16; ++q) {
      const float t = static_cast<float>(q) / 16.0f, n = a.n + t * (b.n - a.n), e = a.e + t * (b.e - a.e);
      const float dn = e2.n - e1.n, de = e2.e - e1.e, l2 = dn * dn + de * de;
      const float u = l2 > 0.01f ? clampf(((n - e1.n) * dn + (e - e1.e) * de) / l2, 0.0f, 1.0f) : 0.0f;
      best = minf(best, sqrtf(sqf(n - e1.n - u * dn) + sqf(e - e1.e - u * de)));
    }
    if (best < d[0]) {
      d[1] = d[0];
      near2_[i][1] = near2_[i][0];
      d[0] = best;
      near2_[i][0] = static_cast<int8_t>(k);
    } else if (best < d[1]) {
      d[1] = best;
      near2_[i][1] = static_cast<int8_t>(k);
    }
  }
}

// Place u beside the areas on the way to point i, just clear of them, passed
// along the edge. false: there is none.
bool PlanPath::via(uint8_t i, int u, PathPose* p) const {
  const int8_t k = near2_[i][u / kBeside];
  PathPose e[2];
  if (k < 0 || !ground_ || !ground_->area(static_cast<uint8_t>(k), p_[i].alt, &e[0], &e[1])) return false;
  u %= kBeside;
  const int end = u / 10, dirNo = u % 10 / 2;
  const float dn = e[end].n - e[1 - end].n, de = e[end].e - e[1 - end].e;
  const float out = (dn * dn + de * de > 0.01f ? atan2f(de, dn) : end ? kPi : 0.0f) + static_cast<float>(dirNo - 2) * 0.25f * kPi;
  float d = 10.0f;
  for (int q = 0; q < 4; ++q) d = maxf(d + 1.0f - ground_->room(e[end].n + d * cosf(out), e[end].e + d * sinf(out), p_[i].alt), 1.0f);
  p->n = e[end].n + d * cosf(out);
  p->e = e[end].e + d * sinf(out);
  p->h = wrapPi(out + (u % 2 ? -0.5f : 0.5f) * kPi);
  return ground_->room(p->n, p->e, p_[i].alt) >= 0.0f;   // (else beside another one)
}

void PlanPath::begin(Search* s, const PathPose& from, uint8_t lap, uint8_t i) const {
  *s = Search();
  s->from = from;
  s->lap = lap;
  s->i = i;
  s->best = kNone;
  s->vias = stage_ != NONE && stage_ != TABLE;
  s->active = true;
}

// From s->from to point s->i and on to the end; vias: also by a place beside an
// area. s->rest: what comes after the point. true: done.
bool PlanPath::search(Search* s) const {
  if (!s->active) return true;
  const PathPoint& p = p_[s->i];
  const PathPose& a = s->from;
  const int tab = s->lap + 1 < laps_ ? 1 : 0;
  const uint32_t stop = work_ + slice_;
  if (p.circle != 0.0f && s->k < kDirs) {
    // Onto the circle where a straight line touches it, going its way round.
    s->k = kDirs;
    const float dn = p.n - a.n, de = p.e - a.e, R = absf(p.circle), D = sqrtf(dn * dn + de * de);
    if (D < R + 1.0f) {
      s->active = false;
      return true;
    }
    const float h = atan2f(de, dn) - (p.circle > 0.0f ? 1.0f : -1.0f) * asinf(R / D), l = sqrtf(D * D - R * R);
    const PathPose to = {a.n + l * cosf(h), a.e + l * sinf(h), h};
    s->best = way(a, to, p.R, p.alt, kNone, &s->leg);
  } else if (s->k < kDirs) {
    PathPose to;
    aim(s->lap, s->i, &to.n, &to.e);
    if (stage_ == NONE || (stage_ == TABLE && s != &now_)) {   // the table is not there yet
      to.h = guess(a, s->lap, s->i);
      s->best = way(a, to, p.R, p.alt, kNone, &s->leg);
      s->active = false;
      return true;
    }
    const float D = sqrtf(sqf(to.n - a.n) + sqf(to.e - a.e));
    while (s->k < kDirs) {
      const float t = togo_[tab][s->i][s->k];
      to.h = dirOf(s->k++);
      if (D + t >= s->best) continue;
      const float w = way(a, to, p.R, p.alt, s->best - t, &s->leg);
      if (w < kNone) {
        s->best = w + t;
        s->rest = t;
      }
      if (work_ >= stop) return false;
    }
  }
  if (s->vias && near2_[s->i][0] >= 0) {
    while (s->k < kDirs + kVias) {
      const int u = s->k++ - kDirs;
      const float t = viaTogo_[tab][s->i][u];
      PathPose q;
      if (t >= s->best || !via(s->i, u, &q)) continue;
      work_ += 5u * ground_->areas();
      if (sqrtf(sqf(q.n - a.n) + sqf(q.e - a.e)) + t < s->best) {
        PathLeg l;
        const float w = way(a, q, p.R, p.alt, s->best - t, &l);
        if (w < kNone) {
          s->best = w + t;
          s->by = static_cast<int16_t>(u);
          s->first = l;
        }
      }
      if (work_ >= stop) return false;
    }
  }
  if (s->by >= 0 && s != &now_) {   // by a place beside an area: now from there on (the table only needs the length)
    const int16_t by = s->by;
    const PathLeg one = s->first;
    const float all = s->best;
    PathPose q;
    via(s->i, by, &q);
    begin(s, q, s->lap, s->i);
    s->vias = false;
    s->second = true;
    s->first = one;
    (void)all;
    return false;
  }
  if (s->second && s->best < kNone) {
    PathLeg l = s->first;
    join(&l, s->leg);
    s->leg = l;
  }
  s->active = false;
  return true;
}

bool PlanPath::leg(const PathPose& from, uint8_t lap, uint8_t i, PathLeg* out) const {
  if (i >= n_) return false;
  Search s;
  begin(&s, from, lap, i);
  while (!search(&s)) {}
  *out = s.leg;
  return found(s);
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
  // One step: the way on from one place beside an area, or in one direction from
  // one point. (at_ -1: the places on the way to the very first point.)
  const uint8_t lap = pass_ ? 0 : static_cast<uint8_t>(laps_ - 1);
  const bool wrap = at_ + 1 >= n_;
  const uint8_t j = wrap ? 0 : static_cast<uint8_t>(at_ + 1);
  const uint8_t to = wrap ? static_cast<uint8_t>(laps_ - 1) : lap;   // (the round after an earlier one counts as the last)
  const bool end = at_ >= 0 && lastOfAll(lap, static_cast<uint8_t>(at_));
  if (!vias_ && !end) {
    float& t = viaTogo_[wrap ? 0 : pass_][j][dir_];
    PathPose q;
    if (!now_.active) {
      if (via(j, dir_, &q)) {
        begin(&now_, q, to, j);
        now_.vias = false;
      } else {
        t = kNone;
      }
    }
    if (now_.active) {
      if (!search(&now_)) return false;
      t = now_.best;
    }
    if (near2_[j][0] < 0) {   // no area near this leg
      for (int u = 0; u < kVias; ++u) viaTogo_[wrap ? 0 : pass_][j][u] = kNone;
      dir_ = kVias - 1;
    }
    if (++dir_ < kVias) return false;
    dir_ = 0;
    vias_ = true;
    if (at_ >= 0) return false;
  }
  if (at_ >= 0) {
    const uint8_t i = static_cast<uint8_t>(at_);
    float best = 0.0f;
    if (p_[i].circle == 0.0f && !end) {
      if (!now_.active) {
        PathPose a;
        // (Not the plan's very first point: that one is passed exactly.)
        aim(lap == 0 && i == 0 && laps_ > 2 ? 1 : lap, i, &a.n, &a.e);
        a.h = dirOf(dir_);
        begin(&now_, a, to, j);
        now_.vias = true;
      }
      if (!search(&now_)) return false;
      best = now_.best < kNone ? now_.best : 0.0f;
    }
    togo_[pass_][i][dir_] = best;
    if (++dir_ < kDirs) return false;
    dir_ = 0;
    vias_ = false;
    if (--at_ >= 0) return false;
    if (pass_ + 1 >= (laps_ > 1 ? 2 : 1)) return false;   // then the way to the first point
  }
  if (pass_ == 0 && laps_ > 1) {
    pass_ = 1;
    at_ = static_cast<int16_t>(n_ - 1);
    return false;
  }
  stage_ = ground_ ? TRACE : DONE;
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
    if (ground_->room(q.n, q.e, alt) >= 0.0f) continue;
    left_ |= 1ul << j;
    // Is it the swing, or does the line itself lead through there?
    const float u = clampf(((q.n - p_[i].n) * dn + (q.e - p_[i].e) * de) / d2, 0.0f, 1.0f);
    if (ground_->room(p_[i].n + u * dn, p_[i].e + u * de, alt) < 0.0f) continue;
    const uint8_t c = s < 0.5f * len ? i : j;
    if (p_[c].circle != 0.0f || inside(c) || (laps_ < 2 && (c == 0 || c + 1 >= n_))) continue;
    inside_ |= 1ul << c;
    more_ = true;
  }
  pose_ = l.at(len, nullptr);
}

}  // namespace fc
