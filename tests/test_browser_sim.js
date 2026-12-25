#!/usr/bin/env node
// Browser simulator check: the WebAssembly build of the flight core flies the
// stand-in plane (ground/web/static/sim) through a circuit and the in-flight
// calibration, and the JavaScript protocol decoder agrees with the C++
// encoder (build/telemetry_sample). Run after sim/wasm/build.sh:
//   node tests/test_browser_sim.js
"use strict";
globalThis.window = globalThis;
const fs = require("fs"), vm = require("vm"), path = require("path"), cp = require("child_process");
const ROOT = path.join(__dirname, "..");
for (const f of ["fc_wasm.js", "aircraft.js", "protocol.js", "fdm.js", "deadreckon.js", "field.js", "browsersim.js"])
  vm.runInThisContext(fs.readFileSync(path.join(ROOT, "ground/web/static/sim", f), "utf8"), { filename: f });
globalThis.S = { settings: {} };   // the planner reads ground-station settings
vm.runInThisContext(fs.readFileSync(path.join(ROOT, "ground/web/static/navproject.js"), "utf8"), { filename: "navproject.js" });
vm.runInThisContext(fs.readFileSync(path.join(ROOT, "ground/web/static/planner.js"), "utf8"), { filename: "planner.js" });

// Repeatable noise: every simulator starts its own sequence, numbered in the
// order they are created, so one check cannot change the next one's numbers.
// SEED=n flies another set (before trusting a change, try a few).
const SEED = +(process.env.SEED || 1);
// A check that sets its own Math.random (to fly the same noise twice) keeps it.
let simCount = 0, ours = Math.random;
function seedRandom(n) {  // mulberry32
  let a = (SEED * 1000003 + n * 7919) >>> 0;
  ours = Math.random = () => {
    a = (a + 0x6D2B79F5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}
// The scenarios below were timed with the 1.5 s arming warning: they keep it.
// The plane's own 5 s countdown has a check of its own (readyCountdown).
const createRaw = BrowserSim.create;
const createSim = (...a) => { ++simCount; if (Math.random === ours) seedRandom(simCount); return createRaw(...a); };
BrowserSim.create = async (...a) => { const sim = await createSim(...a); sim.rx("set arm_countdown_s 1.5\n"); return sim; };
async function readyCountdown() {
  let sys = null, rdy = null, out = null;
  const seen = [];
  const sim = await createSim((l) => {
    const [t, d] = Protocol.parseLine(l);
    if (t === "SYS") { sys = d; if (seen[seen.length - 1] !== d.phase) seen.push(d.phase); }
    if (t === "RDY") rdy = d; if (t === "OUT") out = d;
  }, () => {});
  let hb = 0;
  const run = (s) => { for (let i = 0; i < s * 20; i++) { sim.advance(0.05); if (i % 10 === 0) sim.rx(Protocol.heartbeat(hb++)); } };
  run(4); sim.rx(Protocol.command("mission 3")); run(0.5); sim.rx(Protocol.command("arm yes")); run(3);
  check(sys.phase === "WAITRDY" && sys.armed === 0 && rdy.stage === 2 && rdy.left_s > 2.5 && rdy.left_s < 3.5 && out.us_esc === 1500,   // the middle: a bidirectional controller, stopped
    `5 s countdown, motor off: ${sys.phase} ${JSON.stringify(rdy)}`);
  sim.rx(Protocol.command("disarm")); run(8);
  check(sys.phase === "DISARM" && rdy.stage === 0, "disarm stops the countdown for good");
  sim.rx(Protocol.command("arm yes")); run(7);
  check(seen.includes("ARMING") && seen.includes("TOROLL"), "a new request flies: " + seen.join(" "));
}

// Circuit with a tree on the climb-out: crashes without avoidance, and the
// planner + flight-controller "avoid" command must get it round safely.
async function treeOnClimbOut(auto) {
  let crash = null, sys = null, alt = null, att = null, obs = [], sent = 0;
  const sim = await BrowserSim.create((l) => {
    const [t, d] = Protocol.parseLine(l);
    if (t === "SYS") sys = d; if (t === "ALT") alt = d; if (t === "ATT") att = d; if (t === "OBS") obs.push(d);
  }, (e) => { crash = e.text; });
  sim.setOptions({ obstacles: "path" });
  let hb = 0, lastSent = -99;
  for (let i = 0; i < 20 * 200 && !crash; i++) {
    sim.advance(0.05);
    if (i % 10 === 0) sim.rx(Protocol.heartbeat(hb++));
    if (i === 20 * 45) sim.setOptions({ obstacles: "field" });   // on the climb-out only: a landing from that end would fly into it too
    if (i === 80) sim.rx(Protocol.command("mission 3"));
    if (i === 90) sim.rx(Protocol.command("arm yes"));
    if (obs.length) { const nw = Math.max(...obs.map((o) => o.t_ms)); obs = obs.filter((o) => o.t_ms >= nw - 250); }
    if (auto && sys && sys.airborne && alt) {
      const p = obs.map((d) => planAvoidance(d, { speed: alt.airspeed > 0 ? alt.airspeed : 12, agl: alt.agl, roll: att ? att.roll : 0 }, planCaps(), obs))
        .filter((q) => q.onCourse && q.best).sort((a, b) => a.tHit - b.tHit)[0];
      if (p && p.best.margin < 2 && sim.t - lastSent > 4) { lastSent = sim.t; sent++; sim.rx(Protocol.command("avoid " + p.best.kind)); }
    }
    if (i > 400 && sys && !sys.armed) break;
  }
  return { crash, sent, landed: sys && !sys.armed };
}

let fails = 0;
const check = (c, what) => { if (!c) { fails++; console.log("  FAIL", what); } else if (process.env.VERBOSE) console.log("  ok  ", what); };

// 1. JS decoder vs C++ encoder
const sample = path.join(ROOT, "build", "telemetry_sample");
if (fs.existsSync(sample)) {
  const out = cp.execFileSync(sample, { input: "" }).toString().split("\n");
  const got = {};
  for (const l of out.slice(0, out.indexOf("END"))) { const [t, d] = Protocol.parseLine(l); got[t] = d; }
  check(got.SYS && got.SYS.phase === "CRUISE" && got.SYS.faults === 0x11 && got.SYS.cpu_pct === 37, "JS decodes SYS");
  check(got.CAL && got.CAL.trim_roll === -0.042 && got.CAL.p_roll === 66, "JS decodes CAL");
  check(got.OUT && got.OUT.us_esc === 1620, "JS decodes OUT");
} else console.log("  (build/telemetry_sample missing: skipped protocol cross-check)");

// 2. Planner: a plane already in a right turn is not told to reverse into a
// left turn when continuing right clears the obstacle about as well.
{
  const tree = { bearing: 2, dist_m: 70, top: 8, width: 8, cls: "tree" };
  const banked = planAvoidance(tree, { speed: 14, agl: 30, roll: 30 }, planCaps(), [tree]);
  const level = planAvoidance(tree, { speed: 14, agl: 30, roll: 0 }, planCaps(), [tree]);
  check(!banked.onCourse || (banked.best && banked.best.kind !== "left"), "planner keeps turning right when already banked right (got " + (banked.best ? banked.best.kind : banked.onCourse) + ")");
  // a level plane heading straight at it still gets a plan
  check(level.onCourse && level.best, "planner finds an avoidance for a level plane");
  const lt = level.options.find((o) => o.kind === "left"), bt = banked.options.length ? banked.options.find((o) => o.kind === "left") : null;
  check(!bt || !bt.ok || bt.margin < lt.margin, "a roll reversal costs time in the plan");
}

// (above: extra commands sent with the mission, e.g. a height clear of the
// field's 12-18 m trees for tests that are not about obstacles)
async function fly(mission, cal, opts, seconds, above = []) {
  const phases = [], evts = []; let crash = null, last = {};
  const sim = await BrowserSim.create((line) => {
    const [t, d] = Protocol.parseLine(line);
    if (t === "SYS" && phases[phases.length - 1] !== d.phase) phases.push(d.phase);
    if (t === "EVT") evts.push(d.text);
    last[t] = d;
  }, (e) => { crash = e.text; });
  sim.setOptions(opts);
  let hb = 0, done = false;
  for (let i = 0; i < 20 * seconds && !done; i++) {
    sim.advance(0.05);
    if (i % 10 === 0) sim.rx(Protocol.heartbeat(hb++));
    if (i === 60) {
      for (const c of above) sim.rx(Protocol.command(c));
      if (cal) sim.rx(Protocol.command("set cal_mask " + cal));
      sim.rx(Protocol.command("mission " + mission));
    }
    if (i === 70) sim.rx(Protocol.command("arm yes"));
    if (crash) break;
    done = i > 200 && last.SYS && !last.SYS.armed && phases.includes("ROLLOUT");
  }
  return { phases, evts, crash, last, sim };
}

const fmtN = (v) => (typeof v === "number" ? v.toFixed(1) : String(v));
(async () => {
  {
    // Left or right: the planner's choice against both turns flown for real.
    // A tree just right of the climb-out (turning left is better) and its
    // mirror image just left of it (right is better), plus a tree inside and
    // one outside the right-hand crosswind turn.
    const rnd = Math.random;
    const runCase = async (trees, force, at) => {
      let s = 1; Math.random = () => { s = (s * 1103515245 + 12345) % 2147483648; return s / 2147483648; };
      let sys, alt, att, obs = [], crash = null, gap = 1e9, pick = null, sent = false;
      const sim = await BrowserSim.create((l) => { const [t, d] = Protocol.parseLine(l);
        if (t === "SYS") sys = d; if (t === "ALT") alt = d; if (t === "ATT") att = d; if (t === "OBS") obs.push(d); }, (e) => { crash = e.text; });
      sim.setOptions({ obstacles: "path" }); sim.obstacles = () => trees;
      let hb = 0;
      for (let i = 0; i < 20 * 40 && !crash; i++) {
        sim.advance(0.05);
        if (i % 10 === 0) sim.rx(Protocol.heartbeat(hb++));
        if (i === 80) sim.rx(Protocol.command("mission 3"));
        if (i === 90) sim.rx(Protocol.command("arm yes"));
        if (obs.length) { const nw = Math.max(...obs.map((o) => o.t_ms)); obs = obs.filter((o) => o.t_ms >= nw - 250); }
        if (force && sim.t >= at && sim.t <= at + 12) {
          const tr = sim.truth();
          for (const o of trees) if (-tr.pos[2] < o.h + 2) gap = Math.min(gap, Math.hypot(tr.pos[0] - o.n, tr.pos[1] - o.e) - o.r);
        }
        if (force && !sent && sim.t >= at) { sent = true; sim.rx(Protocol.command("avoid " + force)); }
        if (!force && !pick && sys && sys.airborne && alt && i % 2 === 0) {
          const st = { speed: alt.airspeed > 0 ? alt.airspeed : 12, agl: alt.agl, roll: att ? att.roll : 0, routeRoll: att ? att.roll_sp : 0 };
          const p = obs.map((d) => planAvoidance(d, st, planCaps(), obs)).filter((q) => q.onCourse && q.best).sort((a, b) => a.tHit - b.tHit)[0];
          if (p && p.best.margin < 2) pick = { kind: p.best.kind, t: sim.t };
        }
      }
      Math.random = rnd;
      return { pick, gap: crash ? -1 : gap };
    };
    const tree = (n, e) => [{ n, e, h: 17, r: 4, cls: "tree" }];
    for (const [name, trees] of [["tree right of the climb-out", tree(105, 4)], ["tree left of the climb-out", tree(105, -8)],
      ["tree inside the crosswind turn", tree(144, 15)], ["tree outside the crosswind turn", tree(146, -2)]]) {
      const a = await runCase(trees, null);
      if (!a.pick) { check(false, name + ": no avoidance planned"); continue; }
      const L = await runCase(trees, "left", a.pick.t), R = await runCase(trees, "right", a.pick.t);
      const better = L.gap > R.gap ? "left" : "right", picked = a.pick.kind === "left" ? L : R;
      // (either side will do when it clears the tree by 5 m or more)
      check(a.pick.kind === better || picked.gap >= 5 || picked.gap > Math.max(L.gap, R.gap) - 1.5,
        `${name}: planner turns ${a.pick.kind}; flown, left clears by ${L.gap.toFixed(1)} m and right by ${R.gap.toFixed(1)} m`);
    }
  }
  const c = await fly(3, 0, {}, 200);
  check(!c.crash && c.phases.includes("CRUISE") && c.phases.includes("ROLLOUT") && !c.last.SYS.armed,
    "circuit: " + c.phases.join(">") + (c.crash ? " crash " + c.crash : ""));
  const t = await fly(5, 15, { ailEffect: 0.5, elevEffect: 0.6, rollAsym: 0.004 }, 260, ["set target_alt_m 25"]);
  check(!t.crash && t.last.CAL && t.last.CAL.done === 15, "calibration flight completes: " + JSON.stringify(t.last.CAL));
  check(t.last.CAL && t.last.CAL.roll_ratio > 1.3 && t.last.CAL.pitch_ratio > 1.3, "weak controls detected (gains scaled up)");
  // manual take-over through the protocol, then hand back
  const m = await BrowserSim.create(() => {}, () => {});
  let sys = null;
  m.onLine = (line) => { const [ty, d] = Protocol.parseLine(line); if (ty === "SYS") sys = d; };
  let hb = 0;
  for (let i = 0; i < 20 * 40; i++) {
    m.advance(0.05);
    if (i % 10 === 0) m.rx(Protocol.heartbeat(hb++));
    if (i === 60) m.rx(Protocol.command("mission 4"));
    if (i === 70) m.rx(Protocol.command("arm yes"));
    if (i >= 500 && i < 600) m.rx(Protocol.manual(true, 0, 0.05, 0, 0.6));
    if (i === 590) check(sys && sys.phase === "MANUAL" && sys.gcs_manual === 1, "manual take-over: " + JSON.stringify(sys && sys.phase));
  }
  check(sys && sys.phase !== "MANUAL", "hand-back to the autopilot: " + (sys && sys.phase));
  {
    // dead reckoning: air data + heading must beat the IMU-only solution
    const sim = await BrowserSim.create(() => {}, () => {});
    sim.setOptions({ wind: 3, windDir: 250, obstacles: "none" });
    let hb = 0; const run = (s) => { for (let i = 0; i < s * 20; i++) { sim.advance(0.05); if (i % 10 === 0) sim.rx(Protocol.heartbeat(hb++)); } };
    run(4); sim.rx(Protocol.command("mission 4")); run(0.5); sim.rx(Protocol.command("arm yes")); run(14);
    sim.startDeadReckoning(false); run(60);
    const l = sim.dr.hist[sim.dr.hist.length - 1];
    // (the copies go quiet once the plane has landed and disarmed)
    const m = sim.dr.hist.filter((x) => x.now && x.now_pitot && x.now_novio).pop();
    check(m && m.now.err < 60 && m.now.err < m.imu.err && m.now_pitot.err < m.imu.err,
      "the plane's own navigation: " + (m ? `${m.now.err.toFixed(0)} m, + pitot ${m.now_pitot.err.toFixed(0)} m, camera lost ${m.now_novio.err.toFixed(0)} m, imu ${m.imu.err.toFixed(0)} m` : "none"));
    check(l.air_mag.err < l.imu.err && l.air_wifi.err < 600 && l.headingErr < 30,
      `dead reckoning after 60 s: imu ${l.imu.err.toFixed(0)} m, air+mag ${l.air_mag.err.toFixed(0)} m, +wifi ${l.air_wifi.err.toFixed(0)} m, heading err ${l.headingErr.toFixed(1)} deg`);
  }
  {
    // Dead reckoning page: with the plane's own sensors (no pitot) the filter
    // copy is the plane's filter. Parked in wind the plane stands still, so
    // its heading holds in the air; and the bearing to the dongle is there
    // the whole flight.
    const st = {}; let sim = null;
    sim = await BrowserSim.create((l) => { const [t, d] = Protocol.parseLine(l); st[t] = d; st["@" + t] = sim ? sim.t : 0; }, () => {});
    sim.setOptions({ fitAirspeed: false, obstacles: "none", wind: 2, windDir: 37, dongleN: -20, dongleE: 25 });
    let hb = 0, apart = 0, worstHdg = 0, shown = 0, air = 0;
    const step = (s, f) => { for (let i = 0; i < s * 20; i++) { sim.advance(0.05); if (i % 10 === 0) sim.rx(Protocol.heartbeat(hb++)); if (f) f(); } };
    step(25); check(Math.abs(sim.ac.euler()[2]) < 0.01, "wind does not turn the parked plane: " + (sim.ac.euler()[2] * 57.3).toFixed(1) + " deg");
    sim.rx(Protocol.command("mission 4")); step(1); sim.rx(Protocol.command("arm yes")); step(14); sim.startDeadReckoning(false);
    step(25, () => {
      const tr = sim.navTruth(), q = sim.dr.env.shadow(0), og = sim.origin;
      if (q) apart = Math.max(apart, Math.hypot(q[0] - og[0] - tr.est[0], q[1] - og[1] - tr.est[1]));
      worstHdg = Math.max(worstHdg, Math.abs(((st.ATT.yaw - sim.ac.euler()[2] * 57.2958) % 360 + 540) % 360 - 180));
      if (st.SYS.airborne) { air++; const b = NavProject.bearing({ pn: st.NAV.pn, pe: st.NAV.pe }, st.NAV, st.LNK, st.DFT && sim.t - st["@DFT"] < 5 ? st.DFT : null); if (b && b.state !== "searching") shown++; }
    });
    check(apart < 0.01, `filter copy = the plane's filter (${apart.toFixed(3)} m apart)`);
    check(worstHdg < 15, `heading holds after parking in wind: worst ${worstHdg.toFixed(1)} deg`);
    check(air > 100 && shown > 0.9 * air, `bearing to the dongle shown ${shown}/${air}`);
    const at = { pn: 0, pe: 0 }, nav = { mode: 1, pos_sd: 3 };
    const loc = NavProject.bearing(at, nav, { dl_st: 3, dl_n: 0, dl_e: -100, dl_sd: 4 }, null);
    check(Math.abs(loc.brg - 270) < 1e-6 && loc.state === "located" && Math.abs(loc.half - 2.86) < 0.02 && loc.dist === 100, "bearing, located: " + JSON.stringify(loc));
    check(NavProject.bearing(at, nav, { dl_st: 2, dl_lead: 10, range: 80 }, null).state === "searching" && NavProject.bearing(at, nav, { dl_st: 1 }, null) === null &&
      NavProject.bearing(at, nav, { dl_st: 2 }, { ok: 1, n: 50, e: 50, major: 5, mirror: 3 }).mirror === true, "bearing while finding");
  }
  {
    // command ids: a re-sent command (lost ACK) is acknowledged again but not executed twice
    const acks = [];
    const sim = await BrowserSim.create((l) => { const [t, d] = Protocol.parseLine(l); if (t === "ACK") acks.push(d); }, () => {});
    sim.rx(Protocol.command("#7 set avoid_time_s 9")); sim.advance(0.3);
    sim.rx(Protocol.command("#7 set avoid_time_s 9")); sim.advance(0.3);
    check(acks.length === 2 && acks[0].cmd === "#7 set avoid_time_s 9" && acks[0].text === "done" && acks[1].text === "repeat",
      "repeated command id is re-acknowledged, not re-run: " + JSON.stringify(acks));
  }
  {
    // power saving: telemetry and slow sensors drop to their minimum rates
    const count = {}; let sys = null;
    const sim = await BrowserSim.create((l) => { const [t, d] = Protocol.parseLine(l); count[t] = (count[t] || 0) + 1; if (t === "SYS") sys = d; }, () => {});
    let hb = 0; const run = (s) => { for (let i = 0; i < s * 20; i++) { sim.advance(0.05); if (i % 10 === 0) sim.rx(Protocol.heartbeat(hb++)); } };
    // On the ground with nothing to do: idle (psave 2), minimum rates.
    run(4); const b0 = count.IMU || 0; run(5); const idle = (count.IMU || 0) - b0; const idleFlag = sys && sys.psave;
    check(idleFlag === 2 && idle < 10, `ground idle: IMU telemetry ${idle} msgs/5 s, psave=${idleFlag}`);
    // A mission starts: full rates at once.
    sim.rx(Protocol.command("mission 4")); run(0.5); sim.rx(Protocol.command("arm yes")); run(15);
    const before = count.IMU || 0; run(5); const normal = (count.IMU || 0) - before; const flyFlag = sys && sys.psave;
    sim.rx(Protocol.command("powersave on")); run(2); const b2 = count.IMU || 0; run(10); const saving = (count.IMU || 0) - b2;
    check(flyFlag === 0 && sys && sys.psave === 1 && normal > 100 && saving < 10, `power saving: IMU telemetry ${normal} msgs/5 s flying, ${saving} msgs/10 s saving, psave=${sys && sys.psave}`);
  }
  {
    // glide down: motor stops, the plane circles down and lands without a crash
    let crash = null, st = {}, maxThr = 0;
    const sim = await BrowserSim.create((l) => { const [t, d] = Protocol.parseLine(l); st[t] = d; }, (e) => { crash = e.text; });
    // (OUT and SYS are sent at different rates: only count OUT frames made
    // after the switch to EMLAND, not one still in flight from before it.)
    let emT = null;
    let hb = 0; const run = (s) => { for (let i = 0; i < s * 20; i++) { sim.advance(0.05); if (i % 10 === 0) sim.rx(Protocol.heartbeat(hb++));
      if (st.SYS && st.SYS.phase === "EMLAND" && emT === null) emT = st.SYS.t_ms;
      if (emT !== null && st.SYS && st.SYS.phase === "EMLAND" && st.OUT && st.OUT.t_ms > emT + 150) maxThr = Math.max(maxThr, st.OUT.throttle); } };
    sim.setOptions({ obstacles: "none" });   // where it glides down is chance: this is not about trees
    run(3); sim.rx(Protocol.command("set target_alt_m 25")); sim.rx(Protocol.command("mission 4")); run(0.5); sim.rx(Protocol.command("arm yes"));
    run(35); sim.rx(Protocol.command("glide"));
    for (let i = 0; i < 120 && !(st.SYS && !st.SYS.armed); i++) run(1);
    check(!crash && maxThr < 0.01 && st.SYS && !st.SYS.armed, `glide down: lands with the motor off (max throttle ${maxThr}, crash ${crash})`);
  }
  {
    // best cruise speed: the sweep finishes and sets a speed inside the tested range
    let crash = null, st = {};
    const sim = await BrowserSim.create((l) => { const [t, d] = Protocol.parseLine(l); st[t] = d; }, (e) => { crash = e.text; });
    let hb = 0; const run = (s) => { for (let i = 0; i < s * 20; i++) { sim.advance(0.05); if (i % 10 === 0) sim.rx(Protocol.heartbeat(hb++)); } };
    run(3); sim.rx(Protocol.command("set target_alt_m 25"));  // clear of the field's trees
    sim.rx(Protocol.command("set cal_mask 16")); sim.rx(Protocol.command("set cruise_obj 1")); run(0.5);
    sim.rx(Protocol.command("mission 5")); run(0.5); sim.rx(Protocol.command("arm yes"));
    for (let i = 0; i < 260 && !(st.SYS && !st.SYS.armed && i > 30); i++) run(1);
    const s = st.SPD;
    check(!crash && s && s.n === 5 && s.cruise_speed >= s.v1 - 0.5 && s.cruise_speed <= s.v5 + 0.5 && st.CAL.speed_best > 0,
      "best cruise speed sweep: " + JSON.stringify(s) + " crash " + crash);
  }
  // ---- redundant sensors ----
  const rig = async (opts) => {
    const r = { st: {}, evts: [], crash: null, phases: [] };
    r.sim = await BrowserSim.create((l) => {
      const [t, d] = Protocol.parseLine(l); r.st[t] = d;
      if (t === "EVT") r.evts.push(d.text);
      if (t === "SYS" && r.phases[r.phases.length - 1] !== d.phase) r.phases.push(d.phase);
    }, (e) => { r.crash = e.text; });
    if (opts) r.sim.setOptions(opts);
    let hb = 0;
    r.run = (sec, each) => { for (let i = 0; i < sec * 20; i++) { r.sim.advance(0.05); if (i % 10 === 0) r.sim.rx(Protocol.heartbeat(hb++)); if (each) each(); } };
    r.cmd = (c) => r.sim.rx(Protocol.command(c));
    r.p = (n) => r.sim._param(n);
    r.yawTruth = () => ((r.sim.ac.euler()[2] / D2R) + 360) % 360;
    return r;
  };
  const angDiff = (a, b) => Math.abs(((a - b + 540) % 360) - 180);
  const D2R = Math.PI / 180;
  {
    // compass calibration + motor test, then the compass heading is used
    const r = await rig();
    r.run(3); r.cmd("magcal start"); r.run(30);
    const red = r.st.RED;
    check(red && red.magcal === 2 && Math.abs(r.p("mag_field") - 0.49) < 0.05 && Math.abs(r.p("mag1_ox") - 0.03) < 0.01 && Math.abs(r.p("mag2_oy") - 0.05) < 0.01,
      `compass calibration: state ${red && red.magcal}, field ${r.p("mag_field").toFixed(3)} G, boom offset x ${r.p("mag1_ox").toFixed(3)}, backup offset y ${r.p("mag2_oy").toFixed(3)}`);
    r.run(5);
    check(r.st.RED.mag_act === 1 && angDiff(r.st.RED.mag_hdg, r.yawTruth()) < 4 && angDiff(r.st.ATT.yaw, r.yawTruth()) < 4,
      `compass heading in use: compass ${fmtN(r.st.RED.mag_hdg)}°, estimate ${fmtN(r.st.ATT.yaw)}°, truth ${fmtN(r.yawTruth())}°`);
    r.cmd("magmot start"); r.run(16);
    const c2 = r.p("mag2_cx"), c1 = Math.hypot(r.p("mag1_cx"), r.p("mag1_cy"), r.p("mag1_cz"));
    check(r.st.RED.magmot === 2 && Math.abs(c2 - 2e-3) < 6e-4 && c1 < 1e-3,
      `compass motor test: backup cx ${c2.toExponential(2)} G/A (true 2.0e-3), boom |c| ${c1.toExponential(2)} (true 4e-4), state ${r.st.RED.magmot}`);
    // A magnet near the boom compass: rejected, the backup compass takes over
    r.sim.setOptions({ fail: { magNoise: true } }); r.run(6);
    check(r.st.RED.mag1_ok === 0 && r.st.RED.mag_act === 2, `magnet near the boom compass: boom ok ${r.st.RED.mag1_ok}, compass in use ${r.st.RED.mag_act}`);
    r.sim.setOptions({ fail: { magNoise: false } });
  }
  {
    // Position on the map: NAV as often as the radio's airtime budget allows
    // (at least 5 Hz on a good link with FTM running, the 20 % budget kept,
    // 2 Hz within 1 s of the link turning weak), and moved forward along
    // the turn by its age: never more than 1 m ahead of the plane (95 % of
    // the time), and in turns no further to the side than unprojected + 0.5 m.
    const r = await rig();
    const clock = new NavProject.NavClock();
    let nav = null, att = null, weakAt = null, weakNavAt = null, prevNavT = null;
    const navTimes = [], ahead = [], aheadTruth = [], aheadTruthU = [], sideP = [], sideU = [], overBudget = [];
    r.sim.onLine = ((orig) => (line) => {
      orig(line);
      const [t, d] = Protocol.parseLine(line);
      if (t === "NAV" && d.mode >= 1) { nav = d; clock.observe(r.sim.t, d.t_ms); navTimes.push([r.sim.t, r.st.LNK ? r.st.LNK.tier : -1, r.st.LNK ? r.st.LNK.ftm_run : 0]);
        if (weakAt !== null && weakNavAt === null && prevNavT !== null && r.sim.t - prevNavT > 0.45) weakNavAt = r.sim.t;
        prevNavT = r.sim.t; }
      if (t === "ATT") att = d;
    })(r.sim.onLine);
    const each = () => {
      const ac = r.sim.ac, X = r.sim.fc.X, T = Math.floor(r.sim.t * 1000);
      if (!(r.st.SYS && r.st.SYS.airborne) || !nav) return;
      const tot = X.fc_radio_at(13), iv = X.fc_nav_interval_ms(T, 0);
      if (iv < 500) overBudget.push(tot > 20.5 ? 1 : 0);
      if (weakAt === null && r.st.LNK && r.st.LNK.tier === 1) weakAt = r.sim.t;
      const og = r.sim.origin, pos = [ac.pos[0] - og[0], ac.pos[1] - og[1]], v = Math.hypot(ac.vel[0], ac.vel[1]);
      if (v < 5) return;
      const un = ac.vel[0] / v, ue = ac.vel[1] / v;
      const p = NavProject.project(nav, att ? att.roll : 0, clock.age(r.sim.t, nav.t_ms));
      const err = (q) => [(q[0] - pos[0]) * un + (q[1] - pos[1]) * ue, -(q[0] - pos[0]) * ue + (q[1] - pos[1]) * un];
      const ep = err([p.pn, p.pe]), eu = err([nav.pn, nav.pe]), est = err([X.fc_nav_at(1), X.fc_nav_at(2)]);
      // "ahead" against the estimate itself (the projection can only follow it)
      ahead.push(ep[0] - est[0]); aheadTruth.push(ep[0]); aheadTruthU.push(eu[0]);
      if (Math.abs(ac.euler()[0]) > 20 * D2R) { sideP.push(Math.abs(ep[1] - est[1])); sideU.push(Math.abs(eu[1] - est[1])); }  // against the estimate, as above
    };
    r.run(3, each); r.cmd("mission 3"); r.run(0.5, each); r.cmd("arm yes"); r.run(70, each);
    // good link, FTM running: NAV rate
    // within stretches of good link with FTM running (gaps between two
    // such reports, ignoring the jumps across weak stretches)
    const gaps = [];
    for (let i = 1; i < navTimes.length; i++) {
      const a = navTimes[i - 1], b = navTimes[i];
      if (a[1] === 0 && b[1] === 0 && a[2] && b[2] && b[0] - a[0] < 1.0) gaps.push(b[0] - a[0]);
    }
    const hz = gaps.length > 20 ? gaps.length / gaps.reduce((x, y) => x + y, 0) : 0;
    r.sim.setOptions({ rssiP0: -52 }); r.run(25, each);
    const q95 = (a) => a.slice().sort((x, y) => x - y)[Math.floor(0.95 * a.length)];
    const mean = (a) => a.reduce((x, y) => x + y, 0) / Math.max(1, a.length);
    const budgetFrac = mean(overBudget);
    check(hz >= 5, `NAV on a good link with FTM running: ${hz.toFixed(1)} Hz (at least 5)`);
    check(budgetFrac < 0.05, `airtime budget: over 20 % in ${(100 * budgetFrac).toFixed(1)} % of the time NAV was faster than 2 Hz`);
    check(weakAt !== null && weakNavAt !== null && weakNavAt - weakAt <= 1.5,
      `weak link: NAV back to 2 Hz ${weakAt === null ? "(never weak)" : weakNavAt === null ? "never" : (weakNavAt - weakAt).toFixed(1) + " s"} after the link turned weak`);
    check(ahead.length > 100 && q95(ahead) <= 1.0, `projected position ahead of the estimate: 95th percentile ${q95(ahead).toFixed(2)} m (at most 1 m)`);
    console.log(`  (info) ahead of the true plane, 95th percentile: projected ${q95(aheadTruth).toFixed(2)} m, unprojected ${q95(aheadTruthU).toFixed(2)} m; median ${aheadTruth.slice().sort((a, b) => a - b)[aheadTruth.length >> 1].toFixed(2)} / ${aheadTruthU.slice().sort((a, b) => a - b)[aheadTruthU.length >> 1].toFixed(2)} m`);
    check(sideP.length > 50 && mean(sideP) <= mean(sideU) + 0.5, `sideways in turns: projected ${mean(sideP).toFixed(2)} m, unprojected ${mean(sideU).toFixed(2)} m`);
  }
  {
    // Range rings round the plane (RNG): they arrive from the first range,
    // before the dongle is located, and few are lost between messages.
    const r = await rig();
    const seen = new Map(); let armT = null, lockT = null;
    const each = () => {
      const g = r.st.RNG, l = r.st.LNK;
      if (g && g.raw) {
        const v = g.raw.map(Number);
        for (let i = 0; i < v[1]; i++) { const seq = v[2 + 7 * i]; if (!seen.has(seq)) seen.set(seq, { kind: Math.floor(v[3 + 7 * i] / 10), st: v[3 + 7 * i] % 10, t: r.sim.t }); }
      }
      if (armT === null && r.st.SYS && r.st.SYS.armed) armT = r.sim.t;
      if (lockT === null && l && l.dl_st === 3) lockT = r.sim.t;
    };
    r.run(3, each); r.cmd("mission 3"); r.run(0.5, each); r.cmd("arm yes"); r.run(80, each);
    const all = [...seen.values()], before = all.filter((g) => g.kind === 1 && g.st === 0 && (lockT === null || g.t < lockT));
    const seqs = [...seen.keys()].sort((a, b) => a - b), span = seqs.length ? seqs[seqs.length - 1] - seqs[0] + 1 : 0;
    const first = all.length ? Math.min(...all.map((g) => g.t)) : null;
    check(before.length >= 3 && first !== null && armT !== null && first < armT + 10 && seen.size >= 0.9 * span,
      `range rings: first at ${first && first.toFixed(1)} s (armed ${armT && armT.toFixed(1)} s), ${before.length} FTM rings before the lock (${lockT === null ? "not located" : "located at " + lockT.toFixed(1) + " s"}), ${seen.size} of ${span} ranges received`);
  }
  {
    // main IMU freezes in flight: backup takes over, the flight goes on
    // (no dongle search: the check is timed for the orbit)
    const r = await rig();
    r.run(3); r.cmd("set ftm_acquire_s 0"); r.cmd("set target_alt_m 25"); r.cmd("mission 4"); r.run(0.5); r.cmd("arm yes"); r.run(30);
    r.sim.setOptions({ fail: { imuFreeze: true } }); r.run(25);
    const ok = !r.crash && r.st.RED.imu_act === 2 && r.st.SYS.armed && /CRUISE|ORBIT/.test(r.st.SYS.phase) && (r.st.SYS.faults & (1 << 13)) &&
      r.evts.some((e) => /backup IMU/.test(e)) && Math.abs(r.st.ATT.roll - r.sim.ac.euler()[0] / D2R) < 5;
    check(ok, `main IMU frozen in flight: imu ${r.st.RED.imu_act}, phase ${r.st.SYS.phase}, roll est ${fmtN(r.st.ATT.roll)} vs ${fmtN(r.sim.ac.euler()[0] / D2R)}, crash ${r.crash}`);
  }
  {
    // without a backup IMU an IMU failure still ends in the motor-off glide
    const r = await rig({ fitImu2: false });
    r.run(3); r.cmd("mission 4"); r.run(0.5); r.cmd("arm yes"); r.run(30);
    r.sim.setOptions({ fail: { imu: true } }); r.run(3);
    check(r.st.SYS.phase === "GLIDEFS", `no backup IMU: IMU loss -> ${r.st.SYS.phase}`);
  }
  {
    // static barometer fails in flight: the pitot barometer keeps the altitude
    // (no dongle search: the check is timed for the orbit)
    const r = await rig();
    r.run(3); r.cmd("set ftm_acquire_s 0"); r.cmd("set target_alt_m 25"); r.cmd("mission 4"); r.run(0.5); r.cmd("arm yes"); r.run(35);
    r.sim.setOptions({ fail: { baro: true } }); r.run(30);
    const h = -r.sim.ac.pos[2];
    check(!r.crash && r.st.RED.baro_src === 2 && /CRUISE|ORBIT|APPRCH|FLARE/.test(r.st.SYS.phase) && Math.abs(h - 25) < 6,
      `static barometer lost: altitude from ${r.st.RED.baro_src}, phase ${r.st.SYS.phase}, true height ${h.toFixed(1)} m (target 25)`);
  }
  {
    // airspeed from the two barometers (no differential sensor)
    const r = await rig({ fitAirspeed: false });
    r.run(3); r.cmd("set as_src 1"); r.run(0.5); r.cmd("calib"); r.run(8);
    r.cmd("mission 4"); r.run(0.5); r.cmd("arm yes"); r.run(40);
    const v = r.st.ALT.airspeed, vt = r.sim.ac.aero.V;
    check(Math.abs(r.p("as_zero_pa") - r.sim.baro2Offset) < 6 && Math.abs(v - vt) < 1.5,
      `two-barometer airspeed: zero ${r.p("as_zero_pa").toFixed(1)} Pa (true ${r.sim.baro2Offset.toFixed(1)}), airspeed ${fmtN(v)} vs true ${vt.toFixed(1)} m/s`);
  }
  {
    // motor failure: no current at high throttle -> glide down and land
    const r = await rig({ obstacles: "none" });
    r.run(3); r.cmd("set target_alt_m 25"); r.cmd("mission 4"); r.run(0.5); r.cmd("arm yes"); r.run(35);
    r.sim.setOptions({ fail: { motor: true } }); r.run(8);
    const detected = (r.st.SYS.faults & (1 << 16)) && r.st.SYS.phase === "EMLAND";
    for (let i = 0; i < 120 && r.st.SYS.armed; i++) r.run(1);
    check(detected && !r.crash && !r.st.SYS.armed, `motor failure detected (${detected ? "yes" : "no"}), glide landing, crash ${r.crash}`);
  }
  {
    // a dead backup IMU blocks arming
    const r = await rig();
    r.run(3); r.sim.setOptions({ fail: { imu2: true } }); r.run(1); r.cmd("mission 4"); r.run(0.5); r.cmd("arm yes"); r.run(3);
    check(!r.st.SYS.armed && r.evts.some((e) => /arming refused/.test(e)), "arming refused with a failed backup IMU");
  }
  // ---- fly-by-wire, take-off speeds, landing gear, landings ----
  {
    // stabilized manual: let go of the sticks right after taking over -> level, altitude held
    const r = await rig();
    r.run(3); r.cmd("set target_alt_m 25"); r.cmd("mission 4"); r.run(0.5); r.cmd("arm yes"); r.run(40);
    const h0 = -r.sim.ac.pos[2], thr = r.st.OUT.throttle;
    for (let i = 0; i < 20 * 20; i++) { r.sim.rx(Protocol.manual(true, 0, 0, 0, thr)); r.run(0.05); }
    const h1 = -r.sim.ac.pos[2], roll = r.sim.ac.euler()[0] / D2R;
    check(!r.crash && r.st.SYS.phase === "MANUAL" && Math.abs(h1 - h0) < 2 && Math.abs(roll) < 5 && r.st.TKO.fbw_stab === 1,
      `stabilized manual, hands off for 20 s: height ${h0.toFixed(1)} -> ${h1.toFixed(1)} m, bank ${roll.toFixed(0)}°, crash ${r.crash}`);
    // full right stick: bank limited to fbw_bank_max_deg
    for (let i = 0; i < 20 * 4; i++) { r.sim.rx(Protocol.manual(true, 1, 0, 0, thr)); r.run(0.05); }
    const bank = r.sim.ac.euler()[0] / D2R;
    // full back stick with the throttle closed: the protections stop a stall
    let maxAlpha = 0;
    for (let i = 0; i < 20 * 12; i++) { r.sim.rx(Protocol.manual(true, 0, 1, 0, 0)); r.run(0.05); if (-r.sim.ac.pos[2] > 2) maxAlpha = Math.max(maxAlpha, r.sim.ac.aero.alpha / D2R); }
    check(!r.crash && bank > 28 && bank < 46 && maxAlpha < 11,
      `stabilized limits: full roll stick -> ${bank.toFixed(0)}° bank; full back stick, throttle closed -> max angle of attack ${maxAlpha.toFixed(1)}° (stall ~11°), crash ${r.crash}`);
  }
  {
    // direct law: the old pass-through, hands off it drifts (kept for pilots who want it)
    const r = await rig();
    r.run(3); r.cmd("fbw direct"); r.cmd("mission 4"); r.run(0.5); r.cmd("arm yes"); r.run(40);
    for (let i = 0; i < 20 * 3; i++) { r.sim.rx(Protocol.manual(true, 0, 0, 0, 0.4)); r.run(0.05); }
    check(r.st.TKO.fbw === 0 && r.st.TKO.fbw_stab === 0, "direct law selectable (fbw direct)");
  }
  {
    // take-off speeds: computed on the ground, V1 <= VR < V2, rotation at VR
    const r = await rig();
    r.run(3);
    const k = r.st.TKO;
    let rotV = null;
    r.cmd("mission 3"); r.run(0.5); r.cmd("arm yes");
    // a tail dragger first lifts its tail (nose down to about level), then rotates
    let thMin = 90;
    for (let i = 0; i < 20 * 12 && rotV === null; i++) {
      r.run(0.05); const th = r.sim.ac.euler()[1] / D2R;
      if (r.sim.ac.aero.V > 3) thMin = Math.min(thMin, th);
      if (thMin < 8 && th > thMin + 1.5 && r.st.SYS.phase === "TOROLL") rotV = r.sim.ac.aero.V;
    }
    check(k && k.vs > 7 && k.vs < 9.5 && k.v1 <= k.vr && k.vr < k.v2 && k.rwy_ok === 1 && rotV > k.vr - 0.5 && rotV < k.vr + 3 &&
      r.evts.some((e) => /V1/.test(e)),
      `take-off speeds: VS ${k && k.vs} V1 ${k && k.v1} VR ${k && k.vr} V2 ${k && k.v2} m/s, needs ${k && k.d_req} of ${k && k.runway} m; nose up at ${rotV && rotV.toFixed(1)} m/s`);
  }
  {
    // runway too short: arming refused
    const r = await rig();
    r.run(3); r.cmd("set runway_length_m 4"); r.run(1.5); r.cmd("mission 3"); r.run(0.5); r.cmd("arm yes"); r.run(3);
    check(!r.st.SYS.armed && r.evts.some((e) => /runway too short/.test(e)), "arming refused on a 4 m runway: " + r.evts.filter((e) => /runway/.test(e)).join("; "));
  }
  {
    // weak acceleration below V1 (thrust far below what the data promises): take-off aborted on the runway
    const r = await rig();
    r.run(3); r.cmd("set static_thrust_n 30"); r.cmd("set runway_length_m 60"); r.run(1.5); r.cmd("mission 3"); r.run(0.5); r.cmd("arm yes"); r.run(24);
    check(!r.crash && !r.st.SYS.armed && r.evts.some((e) => /acceleration too low/.test(e)) && -r.sim.ac.pos[2] < 0.5,
      "take-off aborted on weak acceleration: " + r.evts.filter((e) => /abort/.test(e)).join("; ") + `, armed ${r.st.SYS.armed}, height ${(-r.sim.ac.pos[2]).toFixed(2)}`);
  }
  {
    // retractable gear: up in the climb, down and confirmed before the approach
    const r = await rig();
    let sawUp = false;
    r.run(3); r.cmd("set gear_type 2"); r.cmd("set cruise_time_s 8"); r.run(1); r.cmd("mission 3"); r.run(0.5); r.cmd("arm yes");
    for (let i = 0; i < 160 && r.st.SYS.armed !== 0 || i < 10; i++) { r.run(1); if (r.st.TKO.gear === 2) sawUp = true; if (r.crash) break; }
    check(sawUp && !r.crash && !r.st.SYS.armed && r.evts.some((e) => /gear down and locked/.test(e)),
      `retractable gear cycled up and down, landed: up ${sawUp}, crash ${r.crash}`);
  }
  {
    // gear position comes from the gear servo itself: bench calibration
    const r = await rig();
    r.run(3); r.cmd("set gear_type 2"); r.cmd("set gear_fb_up 0"); r.cmd("set gear_fb_down 0"); r.run(0.5);
    r.cmd("gear cal"); r.run(6);
    const up = r.sim._param("gear_fb_up"), dn = r.sim._param("gear_fb_down");
    check(Math.abs(up - 900) < 40 && Math.abs(dn - 3100) < 40 && r.evts.some((e) => /gear feedback calibrated/.test(e)) && r.sim.gearPos > 0.99,
      `gear feedback calibrated on the bench: up ${up}, down ${dn}, gear back down ${r.sim.gearPos.toFixed(2)}`);
  }
  {
    // gear jams 40 % of the way up: lowered again, stays down, normal landing
    const r = await rig({ fail: { gearJam: true } });
    r.run(3); r.cmd("set gear_type 2"); r.cmd("set cruise_time_s 6"); r.run(1); r.cmd("mission 3"); r.run(0.5); r.cmd("arm yes");
    for (let i = 0; i < 200 && (r.st.SYS.armed !== 0 || i < 10) && !r.crash; i++) r.run(1);
    check(r.evts.some((e) => /gear jammed/.test(e)) && !r.evts.some((e) => /GEAR NOT DOWN/.test(e)) && !r.crash && !r.st.SYS.armed,
      `gear jam on retraction: lowered again and landed normally (${r.evts.filter((e) => /gear/.test(e)).join("; ")})`);
  }
  {
    // broken feedback wire: the gear is timed instead, still lands
    const r = await rig({ fail: { noGearFb: true } });
    r.run(3); r.cmd("set gear_type 2"); r.cmd("set cruise_time_s 6"); r.run(1); r.cmd("mission 3"); r.run(0.5); r.cmd("arm yes");
    for (let i = 0; i < 200 && (r.st.SYS.armed !== 0 || i < 10) && !r.crash; i++) r.run(1);
    check(!r.crash && !r.st.SYS.armed && r.st.TKO.gear_pos === 255 && r.evts.some((e) => /gear down and locked/.test(e)),
      `gear without feedback: timed, landed (crash ${r.crash})`);
  }
  {
    // rejected take-off: stopping distance with and without reverse thrust,
    // and the reverse thrust must not push the plane backwards
    const res = [];
    for (const rev of [0, 1]) {
      const r = await rig();
      r.run(3); r.cmd("set static_thrust_n 30"); r.cmd("set runway_length_m 60"); r.cmd(`set esc_3d ${rev}`); r.run(1.5);
      r.cmd("mission 3"); r.run(0.5); r.cmd("arm yes");
      let at = null, dir = null, v0 = 0, vMin = 0;
      for (let i = 0; i < 20 * 30 && (r.st.SYS.armed !== 0 || i < 40) && !r.crash; i++) {
        r.run(0.05);
        const v = r.sim.ac.vel;
        if (at === null && r.evts.some((e) => /acceleration too low/.test(e))) {
          at = r.sim.ac.pos.slice(); v0 = Math.hypot(v[0], v[1]); dir = [v[0] / (v0 || 1), v[1] / (v0 || 1)];
        }
        if (dir) vMin = Math.min(vMin, v[0] * dir[0] + v[1] * dir[1]);
      }
      const end = r.sim.ac.pos;
      res.push({ d: at ? Math.hypot(end[0] - at[0], end[1] - at[1]) : null, v0, vMin });
      if (rev) check(r.evts.some((e) => /reverse thrust/.test(e)), "reverse thrust used on the rejected take-off");
    }
    const [c, b] = res;
    check(c.d !== null && b.d !== null && b.d < 0.6 * c.d * (b.v0 * b.v0) / Math.max(c.v0 * c.v0, 0.01) + 0.3 && b.vMin > -0.3,
      `rejected take-off: ${b.d && b.d.toFixed(1)} m from ${b.v0.toFixed(1)} m/s with reverse thrust (never backwards: ${b.vMin.toFixed(2)} m/s) vs ${c.d && c.d.toFixed(1)} m from ${c.v0.toFixed(1)} m/s coasting`);
  }
  {
    // gear stuck up: two go-arounds, then a motor-off belly landing
    const r = await rig({ fail: { gearStuck: true } });
    r.run(3); r.cmd("set gear_type 2"); r.cmd("set cruise_time_s 6"); r.run(1); r.cmd("mission 3"); r.run(0.5); r.cmd("arm yes");
    // after "landing on the belly, motor off" the motor must stay off
    let thrAfterBelly = 0;
    for (let i = 0; i < 3000 && (r.st.SYS.armed !== 0 || i < 100) && !r.crash; i++) {
      r.run(0.1);
      if (r.evts.some((e) => /belly/.test(e)) && !r.sim.ac.onGround && !r.sim.ac.bellyContact)
        thrAfterBelly = Math.max(thrAfterBelly, r.sim.ac.cmd.thr);  // the ESC command itself (telemetry lags)
    }
    const unsafe = r.evts.filter((e) => /GEAR NOT DOWN/.test(e)).length;
    check(unsafe === 2 && r.evts.some((e) => /belly/.test(e)) && /belly/.test(r.crash || "") && thrAfterBelly === 0,
      `gear stuck: ${unsafe} go-arounds, then belly landing (${r.crash}), throttle after "motor off" ${thrAfterBelly}`);
  }
  {
    // landings: touchdown sink rate (sim truth) with and without the rangefinder
    // five each: the middle one is judged, as 1 landing in 40 is firmer than the rest
    const all = [[], [], []];
    for (let n = 0; n < 15; n++) {
      const o = [{}, { rangeType: "vl53l1x" }, { fitRange: false }][n % 3];
      const r = await rig({ ...o, obstacles: "none" });
      r.run(3); r.cmd("set cruise_time_s 8"); r.cmd("mission 3"); r.run(0.5); r.cmd("arm yes");
      let prev = 0, td = null, flying = false;
      for (let i = 0; i < 20 * 260 && td === null && !r.crash; i++) {
        r.run(0.05);
        const a = r.sim.ac;
        if (!a.onGround && -a.pos[2] > 3) flying = true;
        if (flying && a.onGround) td = prev;
        prev = a.vel[2];
      }
      all[n % 3].push(td);
    }
    // it comes down at 0.5 m/s on purpose (land_sink_mps): a floating touchdown lands anywhere. The legs take 0.9
    const res = all.map((v) => [...v].sort((a, b) => a - b)[2]);
    check(all.flat().every((v) => v !== null && v < 1.0) && res.every((v) => v < 0.75), `touchdown sink rate: ${res.map((v) => v && v.toFixed(2)).join(" / ")} m/s, hardest ${Math.max(...all.flat()).toFixed(2)} (TF-Luna / VL53L1X / no rangefinder)`);
  }
  await readyCountdown();
  const noAvoid = await treeOnClimbOut(false);
  check(noAvoid.crash && /tree/.test(noAvoid.crash), "tree on the climb-out is hit without avoidance: " + noAvoid.crash);
  const avoid = await treeOnClimbOut(true);
  check(!avoid.crash && avoid.sent >= 1 && avoid.landed, "automatic avoidance gets round the tree and lands: " + JSON.stringify(avoid));
  {
    // No pitot, flying faster than cruise_speed_mps: the bank angle must not
    // be under-read (the plane then banked to 45 deg and spiralled down).
    let crashes = 0, bank = 0;
    for (let k = 0; k < 6; k++) {
      let sys = null;
      const sim = await BrowserSim.create((l) => { const [t, d] = Protocol.parseLine(l); if (t === "SYS") sys = d; }, () => {});
      sim.setOptions({ fitAirspeed: false, obstacles: "none", wind: 1 + k * 0.5, windDir: -50 + k * 20 });
      let hb = 0; const run = (s, f) => { for (let i = 0; i < s * 20; i++) { sim.advance(0.05); if (i % 10 === 0) sim.rx(Protocol.heartbeat(hb++)); if (f) f(); } };
      run(5); sim.rx(Protocol.command("magcal start")); run(27); sim.rx(Protocol.command("magcal stop")); run(5);
      sim.rx(Protocol.command("mission 4")); run(1); sim.rx(Protocol.command("arm yes"));
      run(35, () => { if (sys && sys.airborne) bank = Math.max(bank, Math.abs(sim.ac.euler()[0]) * 57.3); });
      if (sim.ac.crashed) crashes++;
    }
    check(crashes === 0 && bank < 42, `no pitot: ${crashes} crashes in 6 flights, steepest bank ${bank.toFixed(0)} deg`);
  }
  {
    // Dead reckoning started on the parked plane, then reset: it waits for
    // lift-off, every line starts together, and they stay after landing.
    let sys = null;
    const sim = await BrowserSim.create((l) => { const [t, d] = Protocol.parseLine(l); if (t === "SYS") sys = d; }, () => {});
    sim.setOptions({ obstacles: "none" });
    let hb = 0; const run = (s) => { for (let i = 0; i < s * 20; i++) { sim.advance(0.05); if (i % 10 === 0) sim.rx(Protocol.heartbeat(hb++)); } };
    run(3); sim.startDeadReckoning(false); run(3);
    check(sim.drState() === "waiting" && !sim.dr, "dead reckoning waits on the ground: " + sim.drState());
    sim.resetAircraft(); run(2);
    check(sim.drState() === "waiting", "still waiting after a reset");
    sim.rx(Protocol.command("mission 4")); run(0.5); sim.rx(Protocol.command("arm yes")); run(25);
    const h = sim.dr ? sim.dr.hist : [];
    check(h.length > 50 && h.every((x) => x.now && x.now_pitot && x.now_novio && x.imu), `every line from lift-off on: ${h.filter((x) => x.now).length}/${h.length}`);
    run(200);
    check(sim.drState() === "ended" && sim.dr.hist.every((x) => x.now), "lines kept after landing: " + sim.drState() + " " + (sys && sys.phase));
  }
  {
    // What the page says beside "located".
    const src = fs.readFileSync(path.join(ROOT, "ground/web/static/warnings.js"), "utf8");
    const at = src.indexOf("function dongleNote");
    const note = vm.runInThisContext("(" + src.slice(at, src.indexOf("\n}\n", at) + 2) + ")");
    const l = { dl_st: 3, dl_n: 0, dl_e: 0, reach: 150, reach_st: 0, range_src: 1, range_age_ms: 500 }, n = { pn: 160, pe: 0, mode: 1 };
    check(note(l, n, true) === null, "located: nothing beside it while ranges come in");
    check(note({ ...l, reach_st: 5 }, n, true).k === "check", "located: checking");
    check(note({ ...l, range_src: 2 }, n, true).s === "out of distance range, using the camera", "located: out of range");
    check(note({ ...l, range_src: 2 }, { ...n, pn: 60 }, true) === null, "a gap in the ranges close in is not out of range");
    check(note({ ...l, dl_st: 2, reach_st: 4 }, n, true) === null && note({ ...l, reach_st: 4 }, n, false) === null, "only when located and flying");
  }
  console.log("browser simulator:", fails ? `${fails} failures` : "OK");
  process.exit(fails ? 1 : 0);
})();
