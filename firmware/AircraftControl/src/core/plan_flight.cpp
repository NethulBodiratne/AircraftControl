// Flying the flight plan (phase PLAN, mission 6) and keeping out of the no-fly
// areas: FlightController's part of flight_plan.h and no_fly.h. See
// docs/flight-plan.md and docs/no-fly.md.
#include <math.h>
#include <string.h>

#include "flight_controller.h"

namespace fc {

#if FC_NAV

namespace {
const float kPlanLeadS = 0.8f;         // s, the bank for a turn is asked for this much before it
const float kPlanOffM = 12.0f;         // m beside the path: a new one from here
const uint32_t kPlanBadMs = 5000u;    // position not good enough for this long ends the plan
const uint32_t kPlanNoOriginMs = 30000u;
// A whole number up to 99999, -1 = none.
long num(const char* s) {
  long v = 0;
  if (!s || !*s) return -1L;
  for (; *s; ++s) {
    if (*s < '0' || *s > '9' || v > 99999) return -1L;
    v = v * 10 + (*s - '0');
  }
  return v;
}
}  // namespace

bool FlightController::planEditable() const { return !armed_ && phase_ != FC_PHASE_WAIT_READY; }

// The "plan" command: new N LAPS/NEAR | I DIST/RADIAL/ALT/SPEED/RADIUS/AMOUNT(t|s)
// | ok CHECKSUM | clear. nullptr = done, else what is wrong.
const char* FlightController::planCommand(const char* a, const char* b, const char* c) {
  if (!a) return "use: plan new N LAPS/NEAR | plan I DIST/RADIAL/ALT/SPEED/RADIUS/AMOUNT(t|s) | plan ok CHECKSUM | plan clear";
  if (!planEditable()) return "disarm first";
  if (!strcmp(a, "clear")) {
    plan_.clear();
    path_.clear();
    pf_ = PlanFlight();
    return nullptr;
  }
  if (!strcmp(a, "new")) {
    pf_ = PlanFlight();
    path_.clear();
    float laps = 0.0f, near = 0.0f;                    // LAPS or LAPS/NEAR
    const char* e = c ? planNumber(c, &laps) : nullptr;
    if (e && *e == '/') e = planNumber(e + 1, &near);
    if (!e || *e) return "use: plan new N LAPS/NEAR";
    return plan_.begin(static_cast<int>(num(b)), static_cast<int>(laps), near) ? nullptr : "1-24 points, 1-20 rounds, at most 20 m beside a point";
  }
  if (!strcmp(a, "ok")) {
    const long crc = num(b);
    if (crc < 0 || crc > 0xFFFF) return "checksum";
    // (Sent again because the answer was lost: still fine.)
    if (plan_.ready() && plan_.crc() == crc) return nullptr;
    const char* bad = plan_.commit(static_cast<uint16_t>(crc), p_.max_alt_m, p_.anchor_up_m);
    if (!bad) planPath(false);
    return bad;
  }
  const long i = num(a);
  return i > 0 && plan_.set(static_cast<int>(i), b) ? nullptr : "point not accepted";
}

// Is there a plan that can be flown now? Its angles need a compass: without
// one the heading is only relative to how the plane stood at power-up.
bool FlightController::planFlyable(bool report) {
  if (!plan_.ready() || plan_.problem(p_.max_alt_m, p_.anchor_up_m)) {
    if (report) emit(EV_PLAN_NONE);
    return false;
  }
  // A setting the path depends on was changed since it was worked out.
  const float sig = p_.nofly_margin_m + 31.0f * p_.plan_bank_deg + 7.0f * p_.ftm_reach_m + 3.0f * p_.fence_range_m +
                    101.0f * p_.anchor_up_m + 53.0f * p_.mag_decl_deg + 211.0f * p_.cruise_speed_mps;
  if (sig != pathSig_) {
    planPath(false);
    pathSig_ = sig;
  }
  if (p_.ftm_mode < 0.5f || p_.ftm_acquire_s <= 0.0f) {
    if (report) emit(EV_PLAN_NO_RANGING);
    return false;
  }
#if FC_REDUNDANCY
  if (smgr_.status().mag_active == 0) {
    if (report) emit(EV_PLAN_NO_COMPASS);
    return false;
  }
#endif
  return true;
}

// Point i from the dongle, m north and east.
void FlightController::planOffset(uint8_t i, float* n, float* e) const {
  const PlanPoint& w = plan_.at(i);
  const float g = maxf(planGround(w.dist, w.alt, p_.anchor_up_m), 0.0f);
  const float a = (w.radial + p_.mag_decl_deg) * kDegToRad;
  *n = g * cosf(a);
  *e = g * sinf(a);
}

// Past the ranging only the camera holds the position, and it is 8-15 m off
// there: 12 m more by the time the dongle is 1.2 x its reach away.
float FlightController::noFlyMargin(float dist) const {
  const float reach = maxf(p_.ftm_reach_m, 30.0f);
  return p_.nofly_margin_m + 12.0f * clampf((dist - 0.8f * reach) / (0.4f * reach), 0.0f, 1.0f);
}

float FlightController::PlanGround::room(float n, float e, float alt) const {
  const Params& p = f_.p_;
  const float hN = n + f_.pf_.oN, hE = e + f_.pf_.oE, up = alt - p.anchor_up_m, d2 = sqf(n) + sqf(e);
  uint8_t which;
  float r = 9999.0f;
  if (f_.noFly_.ready()) r = f_.noFly_.nearest(hN, hE, alt, &which) - f_.noFlyMargin(sqrtf(d2)) - 2.0f;
  if (p.fence_range_m > 0.0f) r = minf(r, p.fence_range_m - 5.0f - sqrtf(d2 + sqf(up)));
  if (p.fence_r_m > 0.0f && f_.pf_.state == PLAN_FLYING) r = minf(r, p.fence_r_m - 5.0f - sqrtf(sqf(hN) + sqf(hE)));
  return r;
}
uint8_t FlightController::PlanGround::areas() const { return f_.noFly_.ready() ? f_.noFly_.count() : 0; }
bool FlightController::PlanGround::area(uint8_t i, float alt, PathPose* a, PathPose* b) const {
  if (!f_.noFly_.ends(i, alt, &a->n, &a->e, &b->n, &b->e)) return false;
  a->n -= f_.pf_.oN; b->n -= f_.pf_.oN;
  a->e -= f_.pf_.oE; b->e -= f_.pf_.oE;
  return true;
}

// The ring measured before the take-off and the ranges of the climb leave two
// places, one on either side of the path. Once a turn has ruled one out (nine
// tenths of the weight for 2 s) that is where the dongle is, long before its
// place is known well enough for the ranges to correct the position.
void FlightController::updateSpot() {
  const NavOutput& no = nav_.out();
  const bool one = airborne_ && no.dlState == DL_ACQUIRE && no.mode == NAV_VIO && no.dlLeadW >= 0.9f && no.dlAltW < 0.1f && no.dlSd < 15.0f;
  if (!one) spotMs_ = 0;
  else if (spotMs_ == 0) spotMs_ = nowMs_ ? nowMs_ : 1;
}

bool FlightController::dongleSpot(float* n, float* e) const {
  const NavOutput& no = nav_.out();
  if (no.dlState != DL_LOCKED && (spotMs_ == 0 || nowMs_ - spotMs_ < 2000u)) return false;
  *n = no.dlN;
  *e = no.dlE;
  return true;
}

// Does the path keep clear for the next 6 s, with the plane on it?
bool FlightController::planClearAhead(float vg) const {
  if (phase_ != FC_PHASE_PLAN || pf_.stage != 0 || !pf_.hasWay || absf(pf_.cross) > 5.0f) return false;
  const float len = pf_.way.length(), alt = alt_.altitude();
  for (float s = pf_.s; s < pf_.s + 6.0f * vg; s += 4.0f) {
    if (s > len && !pf_.hasAfter) break;
    const PathPose q = s <= len ? pf_.way.at(s, nullptr) : pf_.after.at(s - len, nullptr);
    if (ground_.room(q.n, q.e, alt) < -2.0f) return false;
  }
  return true;
}

void FlightController::planPath(bool flying) {
  if (!plan_.ready()) return;
  const NavOutput& no = nav_.out();
  const float wind = flying ? sqrtf(no.wN * no.wN + no.wE * no.wE) : 0.0f;
  // Without a pitot cruise throttle flies about a sixth faster than cruise speed.
  const float v = p_.cruise_speed_mps * (airspeedHealthy_ || !flying ? 1.0f : 1.17f);
  PathPoint q[kPlanMax];
  for (uint8_t i = 0; i < plan_.count(); ++i) {
    const PlanPoint& w = plan_.at(i);
    planOffset(i, &q[i].n, &q[i].e);
    q[i].alt = w.alt;
    q[i].circle = w.radius;
    q[i].R = PlanPath::turnRadius(v * (w.speed == PLAN_FAST ? 1.25f : 1.0f), wind, p_.plan_bank_deg);
  }
  // (runNoFly puts the areas there as well, once the dongle is found.)
  noFly_.place(pf_.oN, pf_.oE, p_.mag_decl_deg * kDegToRad);
  // In the air the table made on the ground is as good: only the turns are wider in wind.
  if (flying && path_.ready()) {
    for (uint8_t i = 0; i < plan_.count(); ++i) path_.radius(i, q[i].R);
    return;
  }
  path_.begin(q, plan_.count(), plan_.laps(), plan_.near(), &ground_);
}

void FlightController::startPlan() {
  pf_ = PlanFlight();
  float oN, oE;
  if (!dongleSpot(&oN, &oE)) {
    endPlan(PLAN_END_NO_DONGLE);
    return;
  }
  pf_.state = PLAN_FLYING;
  pf_.oN = oN;
  pf_.oE = oE;
  pf_.originMs = nowMs_;
  emit(EV_PLAN_START, plan_.count());
  planPath(true);
  planLeg();
  setPhase(FC_PHASE_PLAN);
}

bool FlightController::planAfter(uint8_t* i, uint8_t* lap) const {
  *i = static_cast<uint8_t>(pf_.cur + 1);
  *lap = pf_.lap;
  if (*i < plan_.count()) return true;
  *i = 0;
  return ++*lap < plan_.laps();
}

void FlightController::planWay() {
  const NavOutput& no = nav_.out();
  const float vg = sqrtf(no.vN * no.vN + no.vE * no.vE);
  const PathPose from = {no.pN - pf_.oN, no.pE - pf_.oE, vg > 3.0f ? atan2f(no.vE, no.vN) : att_.yaw()};
  pf_.hasWay = pf_.hasAfter = pf_.noWay = false;
  pf_.s = 0.0f;
  pf_.wayMs = nowMs_;
  seek(from, false);
}

// The search for a path goes on over some control cycles (planSeek).
void FlightController::seek(const PathPose& from, bool after) {
  uint8_t i = pf_.cur, lap = pf_.lap;
  if (after && !planAfter(&i, &lap)) return;
  seekAfter_ = after;
  path_.begin(&seek_, from, lap, i);
}

void FlightController::planSeek() {
  if (!seek_.active || !path_.search(&seek_)) return;
  const bool ok = PlanPath::found(seek_);
  if (seekAfter_) {
    pf_.after = seek_.leg;
    pf_.hasAfter = ok;
    return;
  }
  pf_.way = seek_.leg;
  pf_.hasWay = ok;
  pf_.noWay = !ok;
  pf_.best = path_.ready();
  pf_.s = 0.0f;
  if (ok && pf_.stage == 0) pf_.limitS = maxf(pf_.limitS, 30.0f + pf_.way.length() / 3.0f);
}

// The leg to point pf_.cur begins where the plane is.
void FlightController::planLeg() {
  planWay();
  pf_.sAlt = alt_.altitude();
  pf_.limitS = 30.0f;
  pf_.stage = 0;
  pf_.out = false;
  pf_.done = 0.0f;
  pf_.legMs = nowMs_;
  pf_.retries = 0;
}

void FlightController::planNext(bool on) {
  if (!planAfter(&pf_.cur, &pf_.lap)) {
    pf_.cur = static_cast<uint8_t>(plan_.count() - 1);
    pf_.lap = static_cast<uint8_t>(plan_.laps() - 1);
    endPlan(PLAN_END_DONE);
    return;
  }
  const bool on2 = on && pf_.hasAfter;
  const PathLeg after = pf_.after;
  const float s = pf_.hasWay ? maxf(pf_.s - pf_.way.length(), 0.0f) : 0.0f;
  const bool best = pf_.best;
  planLeg();
  if (!on2) return;
  seek_.active = false;
  pf_.way = after;
  pf_.hasWay = true;
  pf_.best = best;
  pf_.s = s;
  pf_.limitS = 30.0f + after.length() / 3.0f;
}

// Along the path: the bank its curve needs, asked for a little ahead because
// the plane takes time to roll, and back onto it when beside it.
bool FlightController::planFollow(float vg) {
  const NavOutput& no = nav_.out();
  const float pN = no.pN - pf_.oN, pE = no.pE - pf_.oE, len = pf_.way.length();
  PathPose q;
  for (int k = 0; k < 2; ++k) {
    q = pf_.way.at(pf_.s, nullptr);
    pf_.s = maxf(pf_.s + clampf((pN - q.n) * cosf(q.h) + (pE - q.e) * sinf(q.h), -5.0f, 5.0f), 0.0f);
  }
  if (!pf_.hasAfter && !seek_.active && plan_.at(pf_.cur).radius == 0.0f) seek(pf_.way.at(len, nullptr), true);
  q = pf_.way.at(pf_.s, nullptr);
  const float cross = -(pN - q.n) * sinf(q.h) + (pE - q.e) * cosf(q.h);
  pf_.cross = cross;
  const float ahead = pf_.s + kPlanLeadS * vg;
  float curve = 0.0f;
  if (ahead < len || !pf_.hasAfter) pf_.way.at(ahead, &curve);
  else pf_.after.at(ahead - len, &curve);
  const float chi = vg > 3.0f ? atan2f(no.vE, no.vN) : att_.yaw(), lim = (p_.plan_bank_deg + 4.0f) * kDegToRad;
  const float want = q.h - atan2f(cross, maxf(25.0f, 2.0f * vg));
  rollSp_ = clampf(atan2f(vg * vg * curve, kGravity) + p_.hdg_kp * wrapPi(want - chi), -lim, lim);
  pf_.togo = maxf(len - pf_.s, 0.0f);
  // Well beside it (blown off, went round a no-fly area, the dongle's place was
  // corrected), or the table is finished now: a new path from here.
  const bool off = absf(cross) > kPlanOffM && nfSide_ == 0 && nowMs_ - pf_.wayMs > 3000u;
  if (off) {
    planWay();
    return false;
  }
  if (!pf_.best && path_.ready() && pf_.togo > 2.0f * pf_.way.R) planWay();
  else if (!pf_.best && path_.ready() && pf_.togo > kPlanLeadS * vg + 2.0f) { pf_.hasAfter = seek_.active = false; pf_.best = true; }
  return pf_.s >= len - 0.5f;
}

// Over: land, by the usual rules (from the orbit, once down at its height).
void FlightController::endPlan(uint8_t why) {
  const bool land = why != PLAN_END_PILOT && why != PLAN_END_SAFETY;   // else something else took over
  pf_.state = PLAN_OVER;
  pf_.why = why;
  if (why == PLAN_END_DONE) emit(EV_PLAN_DONE, plan_.count());
  else emit(EV_PLAN_ENDED, why);
  if (!land) return;
  missionTimeUp_ = true;
  setPhase(FC_PHASE_ORBIT);
}

void FlightController::runPlan() {
  const NavOutput& no = nav_.out();
  controlsActive_ = true;
  yawMode_ = YAW_DAMPER;
  useAlt_ = true;
  useHeading_ = false;
  useSpeed_ = airspeedHealthy_;

  // Battery low or the flight time is up: land.
  if (missionTimeUp_) { endPlan(PLAN_END_TIME); return; }
  // Where the dongle is: follows the navigation. Doubted (found again): the
  // last place holds for a while.
  if (dongleSpot(&pf_.oN, &pf_.oE)) {
    pf_.originMs = nowMs_;
  } else if (nowMs_ - pf_.originMs > kPlanNoOriginMs) {
    endPlan(PLAN_END_DONGLE_LOST);
    return;
  }
  const bool posOk = (no.mode == NAV_VIO || no.mode == NAV_DEADRECKON) && no.posSd < 35.0f;
  if (posOk) pf_.posMs = nowMs_;
  else if (pf_.posMs == 0) pf_.posMs = nowMs_;
  if (nowMs_ - pf_.posMs > kPlanBadMs) {
    endPlan(PLAN_END_POSITION);
    return;
  }

  const PlanPoint& w = plan_.at(pf_.cur);
  // Beyond the ranging only the camera holds the position: without it, on to
  // the next point.
  if (no.mode == NAV_VIO) pf_.vioMs = nowMs_;
  else if (pf_.vioMs == 0) pf_.vioMs = nowMs_;
  if (w.dist + absf(w.radius) > 0.8f * p_.ftm_reach_m && nowMs_ - pf_.vioMs > 3000u) {
    emit(EV_PLAN_SKIP, pf_.cur + 1);
    planNext(false);
    return;
  }

  float tN, tE;
  planOffset(pf_.cur, &tN, &tE);
  const float pN = no.pN - pf_.oN, pE = no.pE - pf_.oE;   // from the dongle
  const float vg = maxf(sqrtf(no.vN * no.vN + no.vE * no.vE), 5.0f);
  const float legS = static_cast<float>(nowMs_ - pf_.legMs) * 0.001f;
  const float alt = minf(w.alt, p_.max_alt_m - 1.0f);
  float frac = 1.0f, thr = p_.thr_cruise;
  if (w.speed == PLAN_SLOW) thr -= 0.05f;
  else if (w.speed == PLAN_FAST) thr += 0.15f;
  speedSp_ = p_.cruise_speed_mps * (w.speed == PLAN_SLOW ? 0.9f : w.speed == PLAN_FAST ? 1.25f : 1.0f);

  if (pf_.stage == 0) {
    planSeek();
    bool end = pf_.noWay;
    if (!pf_.hasWay && !pf_.noWay) {   // being worked out (some hundredths of a second): towards the point
      rollSp_ = clampf(p_.hdg_kp * wrapPi(atan2f(tE - pE, tN - pN) - atan2f(no.vE, no.vN)), -0.35f, 0.35f);
    } else if (pf_.hasWay) {
      end = planFollow(vg);
      frac = clampf(pf_.s / maxf(pf_.way.length(), 1.0f), 0.0f, 1.0f);
      if (w.speed == PLAN_SLOW && absf(rollSp_) > 0.26f) {   // no slow flight in a turn
        thr = p_.thr_cruise;
        speedSp_ = p_.cruise_speed_mps;
      }
    }
    if (end && w.radius != 0.0f) {
      const float R = absf(w.radius), d = sqrtf(sqf(pN - tN) + sqf(pE - tE));
      rollSp_ = circleRoll(tN + pf_.oN, tE + pf_.oE, R, w.radius > 0.0f ? 1.0f : -1.0f);
      pf_.togo = 0.0f;
      if (absf(d - R) < 15.0f) {
        pf_.stage = 1;
        pf_.circleMs = nowMs_;
        pf_.th = atan2f(pE - tE, pN - tN);
        emit(EV_PLAN_CIRCLE, pf_.cur + 1);
      }
    } else if (end) {
      const PathPose q = pf_.way.at(pf_.way.length(), nullptr);
      const float miss = pf_.hasWay ? sqrtf(sqf(pN - q.n) + sqf(pE - q.e)) : 0.0f;
      if (miss < kPlanOffM + 3.0f || pf_.retries >= 2) {
        emit(miss < 2.0f * kPlanOffM ? EV_PLAN_POINT : EV_PLAN_SKIP, pf_.cur + 1);
        planNext(miss < kPlanOffM);
        return;
      }
      ++pf_.retries;   // passed it too far to the side: aim at it again from here
      planWay();
    }
    if (pf_.stage == 0 && legS > pf_.limitS * (1.0f + static_cast<float>(pf_.retries))) {   // against more wind than it can fly
      emit(EV_PLAN_SKIP, pf_.cur + 1);
      planNext(false);
      return;
    }
  } else {
    const float R = absf(w.radius), turn = w.radius > 0.0f ? 1.0f : -1.0f, th = atan2f(pE - tE, pN - tN);
    rollSp_ = circleRoll(tN + pf_.oN, tE + pf_.oE, R, turn);
    thr = maxf(thr, p_.thr_cruise + 0.05f);   // no slow flight in a turn
    if (w.speed == PLAN_SLOW) speedSp_ = p_.cruise_speed_mps;
    pf_.togo = 0.0f;
    pf_.done += turn * wrapPi(th - pf_.th) / (2.0f * kPi);
    pf_.th = th;
    const float s = static_cast<float>(nowMs_ - pf_.circleMs) * 0.001f;
    pf_.left = w.amount - (w.seconds ? s : pf_.done);
    // Round enough: leave where the circle points to the next point (at most
    // one more turn), or the next leg would begin with a wide swing.
    if (pf_.left <= 0.0f && !pf_.out) {
      pf_.out = true;
      pf_.outAt = pf_.done;
    }
    bool off = false;
    if (pf_.out) {
      uint8_t ni, nl;
      const bool more = planAfter(&ni, &nl);
      float nN, nE;
      planOffset(ni, &nN, &nE);
      const float err = wrapPi(atan2f(nE - pE, nN - pN) - atan2f(no.vE, no.vN));
      off = !more || absf(err) < 0.35f || pf_.done - pf_.outAt > 1.0f || plan_.count() == 1;
      pf_.left = 0.0f;
    }
    if (off || s > 60.0f + 4.0f * (w.seconds ? w.amount : (w.amount + 1.0f) * 2.0f * kPi * R / vg)) {
      planNext(false);
      return;
    }
  }
  // Up at once, down along the leg.
  altSp_ = alt > pf_.sAlt ? alt : pf_.sAlt + (alt - pf_.sAlt) * minf(1.4f * frac, 1.0f);
  if (altSp_ > alt_.altitude() + 2.0f) thr = maxf(thr, p_.thr_cruise + 0.2f);   // climbing costs speed
  thrTarget_ = clampf(thr, 0.3f, 0.95f);
  // Normal legs at the tuned speed, slow ones at the slowest it allows.
  ecoWant_ = w.speed != PLAN_FAST;
  ecoSlow_ = w.speed == PLAN_SLOW;
}

FlightController::PlanInfo FlightController::planInfo() const {
  PlanInfo r;
  memset(&r, 0, sizeof(r));
  r.state = pf_.state ? pf_.state : static_cast<uint8_t>(plan_.ready() ? PLAN_READY : plan_.receiving() ? PLAN_RECEIVING : PLAN_NONE);
  r.n = plan_.count();
  r.laps = plan_.laps();
  r.crc = plan_.ready() ? plan_.crc() : 0;
  r.why = pf_.why;
  if (pf_.state == PLAN_FLYING) {
    r.cur = static_cast<uint8_t>(pf_.cur + 1);
    r.lap = static_cast<uint8_t>(pf_.lap + 1);
    r.stage = pf_.stage;
    r.togo = pf_.togo;
    r.left = pf_.stage ? pf_.left : 0.0f;
    planOffset(pf_.cur, &r.tN, &r.tE);
    r.tN += pf_.oN;
    r.tE += pf_.oE;
    r.alt = plan_.at(pf_.cur).alt;
  }
  return r;
}

// ---------------------------------------------------------------------------
// No-fly areas
// ---------------------------------------------------------------------------

// The "nofly" command: new N | I N1/E1/N2/E2/R/TOP | ok CHECKSUM | clear.
// nullptr = done, else what is wrong.
const char* FlightController::noFlyCommand(const char* a, const char* b) {
  if (!a) return "use: nofly new N | nofly I N1/E1/N2/E2/R/TOP | nofly ok CHECKSUM | nofly clear";
  if (!planEditable()) return "disarm first";
  if (!strcmp(a, "clear")) {
    noFly_.clear();
    planPath(false);
    return nullptr;
  }
  if (!strcmp(a, "new")) return noFly_.begin(static_cast<int>(num(b))) ? nullptr : "1-12 areas";
  if (!strcmp(a, "ok")) {
    const long crc = num(b);
    if (crc < 0 || crc > 0xFFFF) return "checksum";
    if (noFly_.ready() && noFly_.crc() == crc) return nullptr;  // sent again: still fine
    const char* bad = noFly_.commit(static_cast<uint16_t>(crc));
    if (!bad) planPath(false);
    return bad;
  }
  const long i = num(a);
  return i > 0 && noFly_.set(static_cast<int>(i), b) ? nullptr : "area not accepted";
}

// After the phase logic, before the controllers: when the way the phase chose
// leads into an area, turns past it instead. Not on the final approach, not
// without the motor (it lands where it can reach) and not for the pilot, who is
// only warned.
void FlightController::runNoFly() {
  if (!noFly_.ready() || !armed_ || !airborne_) {
    nfAct_ = noFly_.ready() ? NOFLY_WATCHING : NOFLY_OFF;
    nfWhich_ = 0;
    return;
  }
  const NavOutput& no = nav_.out();
  // Before the dongle is located: the areas as seen from the likeliest place, and
  // from the second one (the mirror image across the path) until it is ruled out.
  const bool guess = no.dlState == DL_ACQUIRE && no.dlLeadW > 0.0f;
  if ((no.dlState == DL_LOCKED || guess) && (!nfPlaced_ || nowMs_ - nfMs_ >= 100u)) {
    float n, e;
    const float decl = p_.mag_decl_deg * kDegToRad;
    noFly_.place(no.dlN, no.dlE, decl);
    if (guess && no.dlAltW >= 0.02f && !dongleSpot(&n, &e)) noFly_.placeSecond(no.dlAltN, no.dlAltE, decl);
    nfPlaced_ = true;
  }
  const bool seen = nfPlaced_ && (no.mode == NAV_VIO || no.mode == NAV_DEADRECKON) && no.posSd < 35.0f;
  if (seen || nfSeenMs_ == 0) nfSeenMs_ = nowMs_;
  if (!seen) {
    nfAct_ = NOFLY_BLIND;
    nfWhich_ = 0;
    nfSide_ = 0;
    if (!nfTold_ && nowMs_ - nfSeenMs_ > (nfPlaced_ ? 5000u : 40000u)) {  // (the search takes its time)
      nfTold_ = true;
      emit(EV_NOFLY_BLIND);
    }
    return;
  }
  nfTold_ = false;
  const float vg = sqrtf(no.vN * no.vN + no.vE * no.vE);
  const float chi = vg > 3.0f ? atan2f(no.vE, no.vN) : att_.yaw();
  const float bank = minf(30.0f, p_.roll_max_deg) * kDegToRad;
  if (nfMs_ == 0 || nowMs_ - nfMs_ >= 100u) {
    nfMs_ = nowMs_;
    const uint8_t was = nfAct_;
    nfNear_ = noFly_.nearest(no.pN, no.pE, alt_.altitude(), &nfWhich_);
    const bool may = !manual_ && !avoidKind_ && controlsActive_ &&
                     (phase_ == FC_PHASE_CLIMB || phase_ == FC_PHASE_SEARCH || phase_ == FC_PHASE_PLAN ||
                      phase_ == FC_PHASE_ORBIT || phase_ == FC_PHASE_TUNE || phase_ == FC_PHASE_LINK_RECOVER ||
                      (phase_ == FC_PHASE_CRUISE && leg_ != LEG_G_FINAL && leg_ != LEG_TURN_FINAL)) &&
                     alt_.altitude() > 5.0f;
    bool turn = false;
    if (planClearAhead(vg)) {   // on a path that goes round them: no need to look where this turn would lead
      nfSide_ = 0;
    } else if (may) {
      const NoFlyState s = {no.pN, no.pE, chi, vg, att_.roll(), alt_.altitude()};
      const NoFlyWish w = {useHeading_, useHeading_ ? wrapPi(hdgSp_ + wrapPi(chi - att_.yaw())) : rollSp_};
      // What the position, and the dongle's place, are uncertain by; past the ranging at least what the map shows.
      const float sd = guess ? maxf(no.posSd, no.dlSd) : no.posSd;
      const float far = noFlyMargin(sqrtf(sqf(no.pN - no.dlN) + sqf(no.pE - no.dlE))) - p_.nofly_margin_m;
      const float margin = p_.nofly_margin_m + maxf(far, clampf(sd - 3.0f, 0.0f, 10.0f));
      turn = noFly_.steer(s, w, margin, bank, p_.hdg_kp, &nfSide_, &nfCourse_);
    } else {
      nfSide_ = 0;
    }
    nfAct_ = nfWhich_ && nfNear_ < 0.0f ? NOFLY_INSIDE : turn ? NOFLY_TURNING : NOFLY_WATCHING;
    if (nfAct_ != was && (nfAct_ == NOFLY_INSIDE || (nfAct_ == NOFLY_TURNING && was != NOFLY_INSIDE)) &&
        (nfEvMs_ == 0 || nowMs_ - nfEvMs_ > 8000u || nfAct_ == NOFLY_INSIDE)) {
      nfEvMs_ = nowMs_;
      emit(nfAct_ == NOFLY_INSIDE ? EV_NOFLY_IN : EV_NOFLY_TURN, nfWhich_);
    }
  }
  if (nfSide_ == 0) return;
  useHeading_ = false;
  rollSp_ = clampf(p_.hdg_kp * wrapPi(nfCourse_ - chi), -bank, bank);
}

FlightController::NoFlyInfo FlightController::noFlyInfo() const {
  NoFlyInfo r;
  r.state = static_cast<uint8_t>(noFly_.ready() ? PLAN_READY : noFly_.receiving() ? PLAN_RECEIVING : PLAN_NONE);
  r.n = noFly_.count();
  r.crc = noFly_.ready() ? noFly_.crc() : 0;
  r.act = r.state == PLAN_READY ? nfAct_ : static_cast<uint8_t>(NOFLY_OFF);
  r.which = nfWhich_;
  r.near = nfWhich_ ? nfNear_ : 0.0f;
  return r;
}

#endif  // FC_NAV

}  // namespace fc
