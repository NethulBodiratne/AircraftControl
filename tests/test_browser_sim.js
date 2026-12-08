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
for (const f of ["fc_wasm.js", "aircraft.js", "protocol.js", "fdm.js", "deadreckon.js", "browsersim.js"])
  vm.runInThisContext(fs.readFileSync(path.join(ROOT, "ground/web/static/sim", f), "utf8"), { filename: f });
globalThis.S = { settings: {} };   // the planner reads ground-station settings
vm.runInThisContext(fs.readFileSync(path.join(ROOT, "ground/web/static/planner.js"), "utf8"), { filename: "planner.js" });

// Circuit with a tree on the climb-out: crashes without avoidance, and the
// planner + flight-controller "avoid" command must get it round safely.
async function treeOnClimbOut(auto) {
  let crash = null, sys = null, alt = null, obs = [], sent = 0;
  const sim = await BrowserSim.create((l) => {
    const [t, d] = Protocol.parseLine(l);
    if (t === "SYS") sys = d; if (t === "ALT") alt = d; if (t === "OBS") obs.push(d);
  }, (e) => { crash = e.text; });
  sim.setOptions({ obstacles: "path" });
  let hb = 0, lastSent = -99;
  for (let i = 0; i < 20 * 120 && !crash; i++) {
    sim.advance(0.05);
    if (i % 10 === 0) sim.rx(Protocol.heartbeat(hb++));
    if (i === 80) sim.rx(Protocol.command("mission 3"));
    if (i === 90) sim.rx(Protocol.command("arm yes"));
    if (obs.length) { const nw = Math.max(...obs.map((o) => o.t_ms)); obs = obs.filter((o) => o.t_ms >= nw - 250); }
    if (auto && sys && sys.airborne && alt) {
      const p = obs.map((d) => planAvoidance(d, { speed: alt.airspeed > 0 ? alt.airspeed : 12, agl: alt.agl }, planCaps(), obs))
        .filter((q) => q.onCourse && q.best).sort((a, b) => a.tHit - b.tHit)[0];
      if (p && p.best.margin < 2 && sim.t - lastSent > 4) { lastSent = sim.t; sent++; sim.rx(Protocol.command("avoid " + p.best.kind)); }
    }
    if (i > 400 && sys && !sys.armed) break;
  }
  return { crash, sent, landed: sys && !sys.armed };
}

let fails = 0;
const check = (c, what) => { if (!c) { fails++; console.log("  FAIL", what); } };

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

async function fly(mission, cal, opts, seconds) {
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
    if (i === 60) { if (cal) sim.rx(Protocol.command("set cal_mask " + cal)); sim.rx(Protocol.command("mission " + mission)); }
    if (i === 70) sim.rx(Protocol.command("arm yes"));
    if (crash) break;
    done = i > 200 && last.SYS && !last.SYS.armed && phases.includes("ROLLOUT");
  }
  return { phases, evts, crash, last, sim };
}

(async () => {
  const c = await fly(3, 0, {}, 200);
  check(!c.crash && c.phases.includes("CRUISE") && c.phases.includes("ROLLOUT") && !c.last.SYS.armed,
    "circuit: " + c.phases.join(">") + (c.crash ? " crash " + c.crash : ""));
  const t = await fly(5, 15, { ailEffect: 0.5, elevEffect: 0.6, rollAsym: 0.004 }, 260);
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
    sim.setOptions({ wind: 3, windDir: 250 });
    let hb = 0; const run = (s) => { for (let i = 0; i < s * 20; i++) { sim.advance(0.05); if (i % 10 === 0) sim.rx(Protocol.heartbeat(hb++)); } };
    run(4); sim.rx(Protocol.command("mission 4")); run(0.5); sim.rx(Protocol.command("arm yes")); run(14);
    sim.startDeadReckoning(false); run(60);
    const l = sim.dr.hist[sim.dr.hist.length - 1];
    check(l.air_mag.err < l.imu.err && l.air_wifi.err < 600 && l.headingErr < 20,
      `dead reckoning after 60 s: imu ${l.imu.err.toFixed(0)} m, air+mag ${l.air_mag.err.toFixed(0)} m, +wifi ${l.air_wifi.err.toFixed(0)} m, heading err ${l.headingErr.toFixed(1)} deg`);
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
    run(3); const before = count.IMU || 0; run(5); const normal = (count.IMU || 0) - before;
    sim.rx(Protocol.command("powersave on")); run(2); const b2 = count.IMU || 0; run(10); const saving = (count.IMU || 0) - b2;
    check(sys && sys.psave === 1 && normal > 100 && saving < 10, `power saving: IMU telemetry ${normal} msgs/5 s normal, ${saving} msgs/10 s saving, psave=${sys && sys.psave}`);
  }
  {
    // glide down: motor stops, the plane circles down and lands without a crash
    let crash = null, st = {}, maxThr = 0;
    const sim = await BrowserSim.create((l) => { const [t, d] = Protocol.parseLine(l); st[t] = d; }, (e) => { crash = e.text; });
    let hb = 0; const run = (s) => { for (let i = 0; i < s * 20; i++) { sim.advance(0.05); if (i % 10 === 0) sim.rx(Protocol.heartbeat(hb++));
      if (st.SYS && st.SYS.phase === "EMLAND" && st.OUT) maxThr = Math.max(maxThr, st.OUT.throttle); } };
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
    run(3); sim.rx(Protocol.command("set cal_mask 16")); sim.rx(Protocol.command("set cruise_obj 1")); run(0.5);
    sim.rx(Protocol.command("mission 5")); run(0.5); sim.rx(Protocol.command("arm yes"));
    for (let i = 0; i < 260 && !(st.SYS && !st.SYS.armed && i > 30); i++) run(1);
    const s = st.SPD;
    check(!crash && s && s.n === 5 && s.cruise_speed >= s.v1 - 0.5 && s.cruise_speed <= s.v5 + 0.5 && st.CAL.speed_best > 0,
      "best cruise speed sweep: " + JSON.stringify(s) + " crash " + crash);
  }
  const noAvoid = await treeOnClimbOut(false);
  check(noAvoid.crash && /tree/.test(noAvoid.crash), "tree on the climb-out is hit without avoidance: " + noAvoid.crash);
  const avoid = await treeOnClimbOut(true);
  check(!avoid.crash && avoid.sent >= 1 && avoid.landed, "automatic avoidance gets round the tree and lands: " + JSON.stringify(avoid));
  console.log("browser simulator:", fails ? `${fails} failures` : "OK");
  process.exit(fails ? 1 : 0);
})();
