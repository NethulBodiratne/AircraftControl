#!/usr/bin/env node
// Measures how far behind the plane its position estimate is, and why.
// It flies the browser simulator (the real flight core in WebAssembly) and
// separates three things:
//   1. the estimator itself: its estimate against the truth at the same moment;
//   2. the telemetry: NAV is sent every 0.2 s (USB) / 0.5 s (radio) / 2 s
//      (power saving, slim), so the map shows an estimate up to that old;
//   3. the link delay (the simulator's linkDelayMs, 40 ms by default).
// "Along-track" is the error along the direction of flight: negative means
// behind the plane. The effective lag is the time shift that best lines the
// estimate up with the true track.
//   node tools/measure_lag.js [--mission=3] [--seconds=120] [--no-vio] [--seed-runs=3]
"use strict";
globalThis.window = globalThis;
const fs = require("fs"), vm = require("vm"), path = require("path");
const ROOT = path.join(__dirname, "..");
for (const f of ["fc_wasm.js", "aircraft.js", "protocol.js", "fdm.js", "deadreckon.js", "field.js", "browsersim.js"])
  vm.runInThisContext(fs.readFileSync(path.join(ROOT, "ground/web/static/sim", f), "utf8"), { filename: f });

const arg = (k, d) => { const a = process.argv.find((x) => x.startsWith(`--${k}=`)); return a ? a.split("=")[1] : d; };
const MISSION = +arg("mission", 3), SECONDS = +arg("seconds", 120), RUNS = +arg("seed-runs", 3);
const VIO = !process.argv.includes("--no-vio");
const STEP = 0.02;

const stats = (v) => {
  if (!v.length) return { n: 0 };
  const s = v.slice().sort((a, b) => a - b), q = (p) => s[Math.min(s.length - 1, Math.floor(p * s.length))];
  return { n: v.length, mean: v.reduce((a, b) => a + b, 0) / v.length, med: q(0.5), p95: q(0.95) };
};
const f1 = (x) => (x === undefined || isNaN(x) ? "  -  " : x.toFixed(2).padStart(6));

async function run() {
  const navMsgs = [];   // NAV as the ground station receives it: [receivedAt, t_ms, pn, pe]
  let sys = null, crash = null, simRef = null;
  const sim = await BrowserSim.create((line) => {
    const [t, d] = Protocol.parseLine(line);
    if (t === "SYS") sys = d;
    if (t === "NAV" && d.mode >= 1) navMsgs.push([simRef.t, d.t_ms, d.pn, d.pe, d.vn, d.ve]);
  }, (e) => { crash = e.text; });
  simRef = sim;
  sim.setOptions({ fitPi: VIO });
  const X = sim.fc.X, samples = [];
  let hb = 0;
  for (let i = 0; i * STEP < SECONDS && !crash; i++) {
    sim.advance(STEP);
    if (i % 25 === 0) sim.rx(Protocol.heartbeat(hb++));
    if (i === 150) sim.rx(Protocol.command(`mission ${MISSION}`));
    if (i === 175) sim.rx(Protocol.command("arm yes"));
    const ac = sim.ac, og = sim.origin;
    if (sys && sys.airborne && X.fc_nav_at(0) >= 1)
      samples.push({ t: sim.t, pos: [ac.pos[0] - og[0], ac.pos[1] - og[1]], vel: [ac.vel[0], ac.vel[1]], est: [X.fc_nav_at(1), X.fc_nav_at(2)] });
    if (i > 400 && sys && !sys.armed) break;
  }
  return { samples, navMsgs, crash, delay: sim.opts.linkDelayMs / 1000 };
}

// Truth at time t (linear between samples).
function truthAt(S, t) {
  let lo = 0, hi = S.length - 1;
  if (t <= S[0].t || t >= S[hi].t) return null;
  while (hi - lo > 1) { const m = (lo + hi) >> 1; if (S[m].t <= t) lo = m; else hi = m; }
  const a = S[lo], b = S[hi], u = (t - a.t) / (b.t - a.t);
  return [a.pos[0] + u * (b.pos[0] - a.pos[0]), a.pos[1] + u * (b.pos[1] - a.pos[1])];
}
// Error of a shown position against the truth now: total, along track, across.
function err(shown, s) {
  const dn = shown[0] - s.pos[0], de = shown[1] - s.pos[1], v = Math.hypot(...s.vel) || 1;
  const un = s.vel[0] / v, ue = s.vel[1] / v;
  return { tot: Math.hypot(dn, de), along: dn * un + de * ue, across: -dn * ue + de * un, v };
}
// Time shift that best matches positions to the true track (s).
function bestLag(S, shownFn) {
  let best = [0, 1e9];
  for (let tau = -0.5; tau <= 2.0001; tau += 0.02) {
    let sum = 0, n = 0;
    for (const s of S) {
      const sh = shownFn(s); if (!sh) continue;
      const tr = truthAt(S, s.t - tau); if (!tr) continue;
      sum += Math.hypot(sh[0] - tr[0], sh[1] - tr[1]); n++;
    }
    if (n && sum / n < best[1]) best = [tau, sum / n];
  }
  return best;
}

(async () => {
  const rows = {};
  const add = (k, e) => { (rows[k] = rows[k] || { tot: [], along: [], across: [], lag: [] }); for (const q of ["tot", "along", "across"]) rows[k][q].push(e[q]); };
  let speeds = [];
  for (let r = 0; r < RUNS; r++) {
    const { samples: S, navMsgs, crash, delay } = await run();
    if (crash) console.log(`run ${r + 1}: crashed (${crash})`);
    if (S.length < 100) { console.log(`run ${r + 1}: too few airborne samples`); continue; }
    speeds = speeds.concat(S.map((s) => Math.hypot(...s.vel)));
    // 1. the estimator at the same moment
    for (const s of S) add("1 estimator (same moment)", err(s.est, s));
    rows["1 estimator (same moment)"].lag.push(bestLag(S, (s) => s.est)[0]);
    // 2. what the map shows: the NAV telemetry actually received (USB rate here)
    const shownReal = (s) => { let m = null; for (const q of navMsgs) { if (q[0] <= s.t) m = q; else break; } return m ? [m[2], m[3]] : null; };
    for (const s of S) { const sh = shownReal(s); if (sh) add("2 map, received NAV (0.2 s + link)", err(sh, s)); }
    rows["2 map, received NAV (0.2 s + link)"].lag.push(bestLag(S, shownReal)[0]);
    // 2b. the same, projected forward on the ground station by the message's
    // age and its velocity. The ground station cannot read the plane's clock
    // directly: it learns the offset as the smallest (received - sent) seen,
    // which is the link delay's floor, so the age it uses is
    // (now - received) + that floor.
    let floor = Infinity;
    for (const q of navMsgs) floor = Math.min(floor, q[0] - q[1] / 1000);
    const shownProj = (s) => {
      let m = null; for (const q of navMsgs) { if (q[0] <= s.t) m = q; else break; }
      if (!m) return null;
      const age = (s.t - m[0]) + (m[0] - m[1] / 1000 - floor) + Math.min(floor, 0.05);
      return [m[2] + m[4] * age, m[3] + m[5] * age];
    };
    for (const s of S) { const sh = shownProj(s); if (sh) add("2b map, NAV projected forward", err(sh, s)); }
    rows["2b map, NAV projected forward"].lag.push(bestLag(S, shownProj)[0]);
    // 3. the same for other NAV intervals (sampled from the estimate history)
    for (const iv of [0.05, 0.1, 0.5, 2.0]) {
      const k = `3 map if NAV every ${iv} s (+${(delay * 1000).toFixed(0)} ms link)`;
      const shown = (s) => {
        const tSend = Math.floor((s.t - delay) / iv) * iv;   // last send that has arrived
        let best = null; for (const q of S) { if (q.t <= tSend) best = q; else break; }
        return best ? best.est : null;
      };
      for (const s of S) { const sh = shown(s); if (sh) add(k, err(sh, s)); }
      rows[k].lag.push(bestLag(S, shown)[0]);
    }
  }
  const v = stats(speeds);
  console.log(`\nMission ${MISSION}, ${RUNS} run(s), VIO ${VIO ? "on" : "off"}, speed over ground ${v.mean.toFixed(1)} m/s (median ${v.med.toFixed(1)})`);
  console.log("errors in m; along < 0 = behind the plane; lag = best time shift (s)\n");
  console.log("what".padEnd(46) + "  |err| med   p95  along mean  across mean   lag");
  for (const [k, r] of Object.entries(rows)) {
    const t = stats(r.tot), al = stats(r.along), ac = stats(r.across), lg = stats(r.lag);
    console.log(k.padEnd(46) + `   ${f1(t.med)} ${f1(t.p95)}    ${f1(al.mean)}      ${f1(ac.mean)}   ${f1(lg.mean)}`);
  }
})();
