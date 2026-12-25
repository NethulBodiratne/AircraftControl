// Flying the flight plan (phase PLAN, mission 6) and keeping out of the no-fly
// areas: FlightController's part of flight_plan.h and no_fly.h. See
// docs/flight-plan.md and docs/no-fly.md.
#include <math.h>
#include <string.h>

#include "flight_controller.h"

namespace fc {

#if FC_NAV

namespace {
const float kPlanBank = 30.0f;        // deg, on the legs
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

// The "plan" command: new N LAPS | I DIST/RADIAL/ALT/SPEED/RADIUS/AMOUNT(t|s)
// | ok CHECKSUM | clear. nullptr = done, else what is wrong.
const char* FlightController::planCommand(const char* a, const char* b, const char* c) {
  if (!a) return "use: plan new N LAPS | plan I DIST/RADIAL/ALT/SPEED/RADIUS/AMOUNT(t|s) | plan ok CHECKSUM | plan clear";
  if (!planEditable()) return "disarm first";
  if (!strcmp(a, "clear")) {
    plan_.clear();
    pf_ = PlanFlight();
    return nullptr;
  }
  if (!strcmp(a, "new")) {
    pf_ = PlanFlight();
    return plan_.begin(static_cast<int>(num(b)), static_cast<int>(num(c))) ? nullptr : "1-24 points, 1-20 rounds";
  }
  if (!strcmp(a, "ok")) {
    const long crc = num(b);
    if (crc < 0 || crc > 0xFFFF) return "checksum";
    // (Sent again because the answer was lost: still fine.)
    if (plan_.ready() && plan_.crc() == crc) return nullptr;
    return plan_.commit(static_cast<uint16_t>(crc), p_.max_alt_m, p_.anchor_up_m);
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

void FlightController::startPlan() {
  pf_ = PlanFlight();
  const NavOutput& no = nav_.out();
  if (no.dlState != DL_LOCKED) {
    endPlan(PLAN_END_NO_DONGLE);
    return;
  }
  pf_.state = PLAN_FLYING;
  pf_.oN = no.dlN;
  pf_.oE = no.dlE;
  pf_.originMs = nowMs_;
  emit(EV_PLAN_START, plan_.count());
  planLeg(false);
  setPhase(FC_PHASE_PLAN);
}

// The leg to point pf_.cur begins. cut: at the previous point's corner, so the
// line flown is the one between the points; else from where the plane is.
void FlightController::planLeg(bool cut) {
  const NavOutput& no = nav_.out();
  if (cut) {
    planOffset(pf_.prev, &pf_.sN, &pf_.sE);
  } else {
    pf_.sN = no.pN - pf_.oN;
    pf_.sE = no.pE - pf_.oE;
  }
  pf_.sAlt = alt_.altitude();
  pf_.stage = 0;
  pf_.out = false;
  pf_.done = 0.0f;
  pf_.legMs = nowMs_;
  pf_.retries = 0;
}

void FlightController::planNext(bool cut) {
  pf_.prev = pf_.cur;
  if (++pf_.cur >= plan_.count()) {
    pf_.cur = 0;
    if (++pf_.lap >= plan_.laps()) {
      pf_.cur = static_cast<uint8_t>(plan_.count() - 1);
      pf_.lap = static_cast<uint8_t>(plan_.laps() - 1);
      endPlan(PLAN_END_DONE);
      return;
    }
  }
  planLeg(cut);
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
  if (no.dlState == DL_LOCKED) {
    pf_.oN = no.dlN;
    pf_.oE = no.dlE;
    pf_.originMs = nowMs_;
  } else if (nowMs_ - pf_.originMs > kPlanNoOriginMs) {
    endPlan(PLAN_END_DONGLE_LOST);
    return;
  }
  const bool posOk = (no.mode == NAV_VIO || no.mode == NAV_DEADRECKON) && no.posSd < 25.0f;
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
  const float dN = tN - pf_.sN, dE = tE - pf_.sE, len = sqrtf(dN * dN + dE * dE);
  const float legS = static_cast<float>(nowMs_ - pf_.legMs) * 0.001f;
  const float alt = minf(w.alt, p_.max_alt_m - 1.0f);
  float frac = 1.0f, thr = p_.thr_cruise;
  if (w.speed == PLAN_SLOW) thr -= 0.05f;
  else if (w.speed == PLAN_FAST) thr += 0.15f;
  speedSp_ = p_.cruise_speed_mps * (w.speed == PLAN_SLOW ? 0.9f : w.speed == PLAN_FAST ? 1.25f : 1.0f);

  if (w.radius != 0.0f) {
    const float R = absf(w.radius), turn = w.radius > 0.0f ? 1.0f : -1.0f;
    const float d = sqrtf(sqf(pN - tN) + sqf(pE - tE)), th = atan2f(pE - tE, pN - tN);
    rollSp_ = circleRoll(tN + pf_.oN, tE + pf_.oE, R, turn);
    if (pf_.stage == 0) {
      pf_.togo = maxf(d - R, 0.0f);
      frac = len > R + 5.0f ? 1.0f - pf_.togo / (len - R) : 1.0f;
      if (absf(d - R) < 15.0f) {
        pf_.stage = 1;
        pf_.circleMs = nowMs_;
        pf_.th = th;
        emit(EV_PLAN_CIRCLE, pf_.cur + 1);
      } else if (legS > 30.0f + maxf(len, 2.0f * R) / 3.0f) {
        emit(EV_PLAN_SKIP, pf_.cur + 1);
        planNext(false);
        return;
      }
    } else {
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
        const bool more = pf_.cur + 1 < plan_.count() || pf_.lap + 1 < plan_.laps();
        float nN, nE;
        planOffset(static_cast<uint8_t>(pf_.cur + 1 < plan_.count() ? pf_.cur + 1 : 0), &nN, &nE);
        const float err = wrapPi(atan2f(nE - pE, nN - pN) - atan2f(no.vE, no.vN));
        off = !more || absf(err) < 0.35f || pf_.done - pf_.outAt > 1.0f || plan_.count() == 1;
        pf_.left = 0.0f;
      }
      if (off || s > 60.0f + 4.0f * (w.seconds ? w.amount : (w.amount + 1.0f) * 2.0f * kPi * R / vg)) {
        planNext(false);
        return;
      }
    }
  } else {
    const float dir = atan2f(dE, dN), c = cosf(dir), s = sinf(dir);
    const float along = (pN - pf_.sN) * c + (pE - pf_.sE) * s, cross = -(pN - pf_.sN) * s + (pE - pf_.sE) * c;
    const float togo = len - along;
    rollSp_ = lineRoll(cross, dir, kPlanBank);
    pf_.togo = maxf(togo, 0.0f);
    frac = len > 1.0f ? clampf(along / len, 0.0f, 1.0f) : 1.0f;
    // Round the corner to the next point, flown beside it as much as the turn
    // needs; the last point, and one before a circle, is flown over.
    const uint8_t nx = static_cast<uint8_t>(pf_.cur + 1 < plan_.count() ? pf_.cur + 1 : 0);
    const bool more = pf_.cur + 1 < plan_.count() || pf_.lap + 1 < plan_.laps();
    float early = 3.0f;
    const bool corner = more && nx != pf_.cur && plan_.at(nx).radius == 0.0f;
    if (corner) {
      float nN, nE;
      planOffset(nx, &nN, &nE);
      const float turn = absf(wrapPi(atan2f(nE - tE, nN - tN) - dir));
      const float R = vg * vg / (kGravity * 0.5f);
      early = minf(R * tanf(0.5f * minf(turn, 2.0f)) + 0.4f * vg, minf(40.0f, 0.5f * len));
    }
    if (togo < maxf(early, 3.0f) || len < 5.0f) {
      const float near = pf_.retries ? 40.0f : 25.0f;
      if (absf(cross) < near || len < 5.0f || pf_.retries >= 2) {
        if (absf(cross) >= near && len >= 5.0f) emit(EV_PLAN_SKIP, pf_.cur + 1);
        else emit(EV_PLAN_POINT, pf_.cur + 1);
        planNext(corner);
        return;
      }
      // Passed it too far to the side: aim at it again from here.
      const uint8_t r = static_cast<uint8_t>(pf_.retries + 1);
      planLeg(false);
      pf_.retries = r;
    } else if (legS > 30.0f + len / 3.0f) {   // against more wind than it can fly
      emit(EV_PLAN_SKIP, pf_.cur + 1);
      planNext(false);
      return;
    }
  }
  // Up at once, down along the leg.
  altSp_ = alt > pf_.sAlt ? alt : pf_.sAlt + (alt - pf_.sAlt) * minf(1.4f * frac, 1.0f);
  if (altSp_ > alt_.altitude() + 2.0f) thr = maxf(thr, p_.thr_cruise + 0.2f);   // climbing costs speed
  thrTarget_ = clampf(thr, 0.3f, 0.95f);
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
    return nullptr;
  }
  if (!strcmp(a, "new")) return noFly_.begin(static_cast<int>(num(b))) ? nullptr : "1-12 areas";
  if (!strcmp(a, "ok")) {
    const long crc = num(b);
    if (crc < 0 || crc > 0xFFFF) return "checksum";
    if (noFly_.ready() && noFly_.crc() == crc) return nullptr;  // sent again: still fine
    return noFly_.commit(static_cast<uint16_t>(crc));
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
  if (no.dlState == DL_LOCKED && (!nfPlaced_ || nowMs_ - nfMs_ >= 100u)) {
    noFly_.place(no.dlN, no.dlE, p_.mag_decl_deg * kDegToRad);
    nfPlaced_ = true;
  }
  const bool seen = nfPlaced_ && (no.mode == NAV_VIO || no.mode == NAV_DEADRECKON) && no.posSd < 25.0f;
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
    if (may) {
      const NoFlyState s = {no.pN, no.pE, chi, vg, att_.roll(), alt_.altitude()};
      const NoFlyWish w = {useHeading_, useHeading_ ? wrapPi(hdgSp_ + wrapPi(chi - att_.yaw())) : rollSp_};
      const float margin = p_.nofly_margin_m + clampf(no.posSd - 3.0f, 0.0f, 10.0f);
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
