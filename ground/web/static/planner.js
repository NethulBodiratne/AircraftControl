/* Obstacle avoidance planner (ground station).
 *
 * For a detected obstacle (OBS message: bearing, distance, top angle, width)
 * and the plane's current speed and height, it works out:
 *   - whether the plane is on a collision course and the time to impact;
 *   - for each evasive action (climb, turn left, turn right) whether it
 *     clears the obstacle and with how much time to spare, by flying the
 *     manoeuvre forward in small time steps with the plane's performance:
 *     detection + link delay, roll-in rate, avoidance bank angle, climb rate.
 * The actions are the flight controller's own "avoid" command (see
 * applyAvoidance in flight_controller.cpp), so the plan matches what the
 * plane will actually do.
 */
"use strict";

const PLAN_DEFAULTS = {
  latency_s: 0.35,     // camera + detection + link, one way and back
  margin_v: 4,         // m to clear above the top
  margin_h: 6,         // m to clear beside it
  climb_rate: 2.4,     // m/s the plane achieves in an avoidance climb (stand-in, measured)
  climb_m: 10,         // avoid_climb_m
  bank_deg: 35,        // avoid_bank_deg
  roll_rate: 90,       // deg/s roll-in
  turn_deg: 45,        // avoid_turn_deg
  pitch_lag: 0.6,      // s to establish the climb
};

function planCaps() {
  const c = { ...PLAN_DEFAULTS };
  for (const k of Object.keys(PLAN_DEFAULTS)) if (S.settings["plan_" + k] != null) c[k] = +S.settings["plan_" + k];
  return c;
}

// Obstacle in the plane's frame: x ahead, y right (m), r radius, topRel = its
// top above (+) / below (-) the plane.
function obstacleGeom(o) {
  const D2R = Math.PI / 180;
  return { x: o.dist_m * Math.cos(o.bearing * D2R), y: o.dist_m * Math.sin(o.bearing * D2R),
    r: Math.max(1, o.dist_m * Math.tan((o.width || 4) * D2R / 2)),
    topRel: o.dist_m * Math.tan((o.top != null ? o.top : o.elev) * D2R) };
}

// o: the obstacle to plan for; others: every other detection, which the
// manoeuvre must not run into either.
function planAvoidance(o, state, caps = planCaps(), others = []) {
  const D2R = Math.PI / 180, g = 9.81;
  const V = Math.max(5, state.speed), h = state.agl;
  const G0 = obstacleGeom(o);
  const x0 = G0.x, y0 = G0.y, r = G0.r, topRel = G0.topRel;
  const needUp = topRel + caps.margin_v;                                           // height to gain
  const all = [G0, ...others.filter((d) => d !== o).map(obstacleGeom)].filter((q) => q.x > -20);
  const out = { x: x0, y: y0, r, topRel, V };
  if (x0 <= 0) return { ...out, onCourse: false, note: "behind" };
  // The plane may already be turning: start every path from its current
  // bank, and let it keep that bank until the command takes effect. A plane
  // in a right turn needs time to roll out before it can turn left.
  const phi0 = (state.roll || 0) * D2R;
  const fly = (kind, onStep) => {
    let t = 0, x = 0, y = 0, z = 0, psi = 0, phi = phi0, vz = 0, psiCmd = null;
    const dt = 0.02, side = kind === "left" ? -1 : kind === "right" ? 1 : 0, T = Math.max(6, (x0 - r) / V + 4);
    while (t < T) {
      const act = kind !== "none" && t > caps.latency_s;
      if (kind === "climb" && act) {
        const target = z < caps.climb_m ? caps.climb_rate : 0;
        vz += (target - vz) * Math.min(1, dt / caps.pitch_lag);
      }
      let want = phi;                                  // no command yet: keep the current bank
      if (side && act) {
        if (psiCmd == null) psiCmd = psi + side * caps.turn_deg * D2R;   // firmware: heading at command +- avoid_turn_deg
        const err = psiCmd - psi;
        want = Math.abs(err) > 15 * D2R ? Math.sign(err) * caps.bank_deg * D2R : Math.max(-caps.bank_deg * D2R, Math.min(caps.bank_deg * D2R, err * 2));
      }
      phi += Math.max(-caps.roll_rate * D2R * dt, Math.min(caps.roll_rate * D2R * dt, want - phi));
      psi += g * Math.tan(phi) / V * dt;
      x += V * Math.cos(psi) * dt; y += V * Math.sin(psi) * dt; z += vz * dt; t += dt;
      if (onStep(t, x, y, z, psi) === false) break;
    }
  };
  // no action: closest approach along the path it is flying now (curved if turning)
  let passBy = Infinity, tHit = null;
  fly("none", (t, x, y) => { const d = Math.hypot(x - x0, y - y0) - r; if (d < passBy) passBy = d; if (tHit == null && d < caps.margin_h) tHit = t; if (x > x0 + r + 5) return false; });
  out.passBy = passBy;
  out.onCourse = passBy < caps.margin_h && needUp > 0;
  out.tHit = tHit != null ? tHit : (x0 - r) / V;
  const simulate = (kind) => {
    let firstClear = null, minGap = Infinity, ok = true;
    fly(kind, (t, x, y, z, psi) => {
      const clearUp = z >= needUp;
      minGap = Math.min(minGap, clearUp ? Infinity : Math.hypot(x - x0, y - y0) - r);
      // clear once flying straight on from here would miss it by the margin
      const dx = x0 - x, dy = y0 - y, along = dx * Math.cos(psi) + dy * Math.sin(psi);
      const clearNow = clearUp || along < 0 || Math.abs(dx * Math.sin(psi) - dy * Math.cos(psi)) - r >= caps.margin_h;
      if (clearNow && firstClear == null && x < x0) firstClear = t;
      // must not come too close to ANY obstacle it cannot fly over
      for (const q of all) if (z < q.topRel + caps.margin_v && Math.hypot(x - q.x, y - q.y) - q.r < caps.margin_h * 0.7) ok = false;
      if (t > out.tHit + 4) return false;
    });
    if (kind === "climb" && needUp > caps.climb_m) ok = false;   // taller than an avoidance climb allows
    if (kind === "climb" && h + needUp > 115) ok = false;         // would break the height limit
    return { kind, ok, margin: ok && firstClear != null ? out.tHit - firstClear : ok ? out.tHit : -1,
      clearance: minGap === Infinity ? null : minGap };
  };
  out.options = out.onCourse ? ["climb", "left", "right"].map(simulate) : [];
  const good = out.options.filter((p) => p.ok).sort((a, b) => b.margin - a.margin);
  // prefer turning away from the side the obstacle is on when margins are close
  // When two turns are about as good, keep turning the way the plane is
  // already banked (no roll reversal); if it is level, turn away from the
  // side the obstacle is on.
  if (good.length > 1 && good[0].kind !== "climb") {
    const pref = Math.abs(phi0) > 5 * D2R ? (phi0 > 0 ? "right" : "left") : (y0 > 0 ? "left" : "right");
    const pp = good.find((p) => p.kind === pref);
    if (pp && pp !== good[0] && pp.margin > good[0].margin - 0.3) good.splice(good.indexOf(pp), 1) && good.unshift(pp);
  }
  out.best = good[0] || null;
  out.urgency = !out.onCourse ? "none" : !out.best ? "critical" : out.best.margin < 1.5 ? "now" : out.tHit < 10 ? "soon" : "watch";
  return out;
}

// One plan per obstacle in view, the most urgent first.
function currentPlans() {
  if (typeof detections === "undefined" || !detections.length) return [];
  const sys = msg("SYS"), alt = msg("ALT"), att = fresh("ATT", 2) ? msg("ATT") : null;
  if (!alt) return [];
  const gps = fresh("GPS", 3) ? msg("GPS") : null;
  const speed = airspeedAvailable() ? alt.airspeed : gps ? gps.gs : 12;
  const st = { speed, agl: alt.agl, roll: att ? att.roll : 0, airborne: !!(sys && sys.airborne) };
  const order = { critical: 0, now: 1, soon: 2, watch: 3, none: 4 };
  return detections.map((d) => ({ det: d, ...planAvoidance(d, st, planCaps(), detections) }))
    .filter((p) => p.x > 0)
    .sort((a, b) => order[a.urgency] - order[b.urgency] || (a.tHit || 99) - (b.tHit || 99));
}

// Automatic avoidance (off unless switched on): sends the best action when
// the time to spare falls below 2 s, once per avoidance.
const AUTO = { on: false, lastSent: -99 };
function autoAvoid(plans) {
  const sys = msg("SYS");
  if (!AUTO.on || !sys || !sys.airborne || !plans.length) return;
  const p = plans[0];
  if (!p.onCourse || !p.best) return;
  const t = now();
  if (p.best.margin < 2.0 && t - AUTO.lastSent > 4) {
    AUTO.lastSent = t;
    sendCmd("avoid " + p.best.kind);
    flashFeedback(`Auto-avoid: ${p.best.kind} (${p.det.cls} ${p.det.dist_m.toFixed(0)} m)`, "warn");
  }
}

function planText(p) {
  if (!p.onCourse) return `passes ${Math.max(0, p.passBy).toFixed(0)} m to the side${p.topRel < 0 ? " / below" : ""}`;
  if (!p.best) return `NO SAFE OPTION — impact in ${p.tHit.toFixed(1)} s`;
  const name = { climb: "CLIMB", left: "TURN LEFT", right: "TURN RIGHT" }[p.best.kind];
  return `${name} — impact in ${p.tHit.toFixed(1)} s, ${p.best.margin.toFixed(1)} s to spare`;
}
