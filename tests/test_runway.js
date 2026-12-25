#!/usr/bin/env node
// Runway recognition (ground/web/static/runway.js) against the real flight
// core flying in the browser simulator, with simulated camera pictures.
//   1. standing: "on the runway" within 5 m, "not on it" beyond 30 m
//   2. five flights in a row, the plane never carried back: the runway shown
//      within 10 m of the truth (median) once the dongle is located, the plane landing on it
//   3. the pilot must confirm: it circles until then; no video: the same
// Run after sim/wasm/build.sh:  node tests/test_runway.js   (SEED=n, VERBOSE=1)
"use strict";
globalThis.window = globalThis;
const fs = require("fs"), vm = require("vm"), path = require("path"), ROOT = path.join(__dirname, "..", "ground/web/static");
for (const f of ["sim/fc_wasm.js", "sim/aircraft.js", "sim/protocol.js", "sim/fdm.js", "sim/deadreckon.js", "sim/field.js", "sim/browsersim.js", "sim/camsim.js", "runway.js"])
  vm.runInThisContext(fs.readFileSync(path.join(ROOT, f), "utf8"), { filename: f });
const F = RunwayFinder, SEED = +(process.env.SEED || 1), D2R = Math.PI / 180;
function seedRandom(n) {  // mulberry32
  let a = (SEED * 1000003 + n * 7919) >>> 0;
  Math.random = () => { a = (a + 0x6D2B79F5) >>> 0; let t = a; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
}
let fails = 0;
const check = (c, what) => { if (!c) { fails++; console.log("  FAIL", what); } else if (process.env.VERBOSE) console.log("  ok  ", what); };
const say = (...a) => process.env.VERBOSE && console.log("      ", ...a);

function standing() {
  const fields = [];
  seedRandom(1);
  for (let k = 0; k < 24; k++) fields.push(Array.from({ length: 8 }, () => { const a = Math.random() * 2 * Math.PI, d = 40 + Math.random() * 180; return { n: d * Math.cos(a), e: d * Math.sin(a), h: 8 + Math.random() * 12, r: 3 + Math.random() * 4, cls: Math.random() < 0.7 ? "tree" : "building" }; }));
  const res = { near: [0, 0, 0], far: [0, 0, 0], away: [0, 0, 0] }, idx = { on: 0, unsure: 1, not: 2 };
  fields.forEach((field) => {
    const y0 = Math.random() * 2 * Math.PI, cam = { hfov: 90, dPitch: FDM.gauss() * 0.01, dYaw: FDM.gauss() * 0.01, dRoll: FDM.gauss() * 0.01 };
    const s = new F.Session();
    const look = (n, e, yaw) => {            // seven pictures from there, through the session
      const er = [0, 0, 0].map(() => FDM.gauss() * 0.015); s.sky = [];
      for (let i = 0; i < 7; i++) {
        const t = (s.tt = (s.tt || 0) + 500), a = { t_ms: t, roll: er[0] / D2R, pitch: 10 + er[1] / D2R, yaw: (yaw + er[2]) / D2R, p_dps: 0, q_dps: 0, r_dps: 0 };
        const img = CamSim.render({ pos: [n, e, -0.3], q: FDM.qFromEuler(0, 10 * D2R, yaw) }, field, 320, 180, cam, CamSim.STRIP, 0.7 + 0.6 * Math.random());
        s.telemetry("SYS", { t_ms: t, armed: 0, airborne: 0, phase: "IDLE" }); s.picture(t, img); s.telemetry("ATT", a);
      }
      return s.judgeNow();
    };
    look(0, 0, y0); s.ref = { sky: F.mergeSkylines(s.sky), hdg: y0, views: [], rel: null };
    for (const [key, d] of [["near", Math.random() * 5], ["far", 30 + Math.random() * 20], ["away", 50 + Math.random() * 60]]) {
      const a = Math.random() * 2 * Math.PI; res[key][idx[look(d * Math.cos(a), d * Math.sin(a), y0 + (Math.random() - 0.5) * 0.3).state]]++;
    }
  });
  console.log("  standing  on / unsure / not:  within 5 m", res.near.join(" / "), "  30-50 m", res.far.join(" / "), "  50-110 m", res.away.join(" / "));
  check(res.near[2] === 0 && res.near[0] >= 16, "within 5 m: never 'not', mostly 'on'");
  check(res.far[0] <= 2 && res.far[2] >= 17, "30-50 m: 'not', rarely 'on'");
  check(res.away[0] === 0 && res.away[2] >= 22, "beyond 50 m: 'not'");
}

// One day at the field. o: {flights, land, confirm, video, wind, look, confirmAfter: s of circling before the pilot confirms}
async function day(n, o) {
  seedRandom(n);
  const last = {}, evts = []; let crash = null, lines = 0;
  const ses = new F.Session({ land: o.land, confirm: !!o.confirm });
  const sim = await BrowserSim.create((l) => { const [t, d] = Protocol.parseLine(l); last[t] = d; if (t === "EVT") evts.push(d.text); else if (t !== "console") ses.telemetry(t, d); lines++; }, (e) => { crash = e.text; });
  sim.setOptions({ obstacles: o.field || "field", fieldSeed: o.seed || 1, batteryMah: 2200,   // enough for circling and two go-arounds
    wind: o.wind || 0, windDir: o.windDir || 0, turbulence: 0.3,
    strip: { ...CamSim.STRIP, look: o.look || "asphalt" }, piVision: false });   // the ground station's own recognition; the Pi's: test_landing.js
  const cam = { hfov: 90, dPitch: 0.012, dYaw: -0.01, dRoll: 0.01 }, strip = { ...CamSim.STRIP, look: o.look || "asphalt" };
  let i = 0; const out = [];
  const run = (secs, each) => {
    for (let k = 0; k < secs * 20 && !crash; k++, i++) {
      sim.advance(0.05);
      if (i % 10 === 0) sim.rx(Protocol.heartbeat(i));
      const air = last.SYS && last.SYS.airborne;
      if (o.video !== false && i % (air ? 6 : 20) === 0) ses.picture(Math.floor(sim.t * 1000), CamSim.render(sim.ac, sim.obstacles(), air ? 160 : 320, air ? 90 : 180, cam, strip, 0.7 + 0.6 * Math.random(), 4, sim.field));
      ses.step(1e9);
      const c = ses.command(); if (c) { sim.rx(Protocol.command(c)); }
      if (each && each()) return;
    }
  };
  for (const c of ["set arm_countdown_s 1.5", "set land_at " + (o.land === "original" ? 2 : 1), "set target_alt_m 22", "set runway_length_m 130", "set max_flight_s 900"]) sim.rx(Protocol.command(c));
  for (let k = 0; k < o.flights && !crash; k++) {
    run(8); sim.rx(Protocol.command("mission 3")); run(0.5); evts.length = 0; sim.rx(Protocol.command("arm yes"));
    const f = { start: null, err: [], how: {}, wait: 0 }; let armed = false, t0 = 0, waited = 0;
    run(400, () => {
      const s = last.SYS; if (s.armed && !armed) { armed = true; f.start = sim.ac.pos.slice(0, 2); t0 = sim.t; f.on = ses.on && ses.on.state; }
      if (armed && !s.armed) return true; { const q = sim.navTruth(); if (q.mode && s.airborne) f.nerr = (q.est[0] - q.pos[0]).toFixed(0) + ',' + (q.est[1] - q.pos[1]).toFixed(0); }
      const r = armed && ses.runway();
      if (r) { f.how[r.how] = (f.how[r.how] || 0) + 1; f.last = r; if (last.LNK && last.LNK.dl_st === 3 && k) f.err.push(Math.hypot(r.n + f.start[0], r.e + f.start[1])); }
      if (last.RWY && armed && last.RWY.wait) { waited += 0.05; if (o.confirmAfter && waited > o.confirmAfter && ses.needsConfirm()) { f.confirmed = true; ses.confirm(); } }
      if (o.stop && sim.t - t0 > o.stop) return true;
    });
    f.err.sort((a, b) => a - b); f.end = sim.ac.pos.slice(0, 2); f.secs = sim.t - t0; f.wait = waited; f.landed = !last.SYS.armed; f.evts = evts.slice(); out.push(f);
    const q = (p) => f.err.length ? f.err[Math.floor(p * (f.err.length - 1))].toFixed(1) : "-";
    say(`flight ${k + 1}  from ${f.start && f.start.map((x) => x.toFixed(0))} to ${f.end.map((x) => x.toFixed(0))}, ${f.secs.toFixed(0)} s, circled ${f.wait.toFixed(0)} s, standing: ${f.on}, hits ${ses.hits.length} tries ${ses.tries} last ${ses.last ? ses.last.score.toFixed(2) + '-' + ses.last.second.toFixed(2) + ' c' + ses.last.cells : ''} nav err ${f.nerr}, runway by ${JSON.stringify(f.how)}, error median ${q(0.5)} worst ${q(1)} m ${crash || ""}  ${evts.filter((x) => /land|runway|circl/i.test(x) && !/V1|phase|searching/.test(x)).join(" | ")}`);
  }
  return { out, crash, ses, sim };
}

(async () => {
  const only = process.env.ONLY;
  if (!only || only === "1") standing();
  if (!only || only === "2") for (const look of (process.env.LOOK || "asphalt,none").split(",")) {
    say("five flights, runway: " + look);
    const d = await day(10, { flights: 5, land: "original", look, wind: 2, windDir: 200 });
    const later = d.out.slice(1), errs = later.flatMap((f) => f.err).sort((a, b) => a - b), p90 = errs[Math.floor(0.9 * errs.length)], miss = d.out.map((f) => Math.abs(f.end[1]));
    console.log(`  five flights (${look}): runway shown ${errs[errs.length >> 1].toFixed(1)} m off (median), ${p90.toFixed(1)} m (90 %); stopped beside the centre line by ${miss.map((x) => x.toFixed(0)).join(", ")} m, along it at ${d.out.map((f) => f.end[0].toFixed(0)).join(", ")} m`);
    check(!d.crash && d.out.length === 5 && d.out.every((f) => f.landed), "five flights landed: " + d.crash);
    check(errs[errs.length >> 1] < 9 && p90 < 20, "the runway is shown within 9 m (median of the day; 90 % within 20 m). This day is the worst of 18; over all of them 3.8 m");
    check(d.out.every((f) => Math.abs(f.end[1]) < 18 && f.end[0] > -60 && f.end[0] < 135), "every landing ends on the original runway");
  }
  if (!only || only === "3") {
    // The pilot confirms (after 40 s of circling), with and without video.
    for (const video of [true, false]) {
      say("pilot confirms, video " + video);
      const d = await day(20 + video, { flights: 2, land: "original", confirm: true, confirmAfter: 40, video, wind: 1, windDir: 90 }), f = d.out[1], how = Object.keys((f && f.how) || {});
      check(!d.crash && f && f.landed && f.confirmed && f.wait > 39 && f.wait < 70, `circles until the pilot confirms, then lands (video ${video}): ${d.crash || (f && f.wait.toFixed(0))}`);
      check(f && (video ? how.includes("video") : how.every((h) => h === "dongle") && f.on === "unknown"), `runway known by ${how} (video ${video}), standing: ${f && f.on}`);
      check(f && Math.abs(f.end[1]) < (video ? 18 : 30), `stops ${f && f.end.map((x) => x.toFixed(0))} m from the original take-off point`);
      console.log(`  pilot confirms, ${video ? "video" : "no video"}: circled ${f.wait.toFixed(0)} s, runway by ${how.join(", ")}, stopped at ${f.end.map((x) => x.toFixed(0))} m`);
    }
    // Never confirmed: it keeps circling and does not land there by itself.
    const d = await day(22, { flights: 2, land: "original", confirm: true, stop: 260 }), f = d.out[1];
    check(!d.crash && f && !f.landed && f.wait > 60, `not confirmed: still circling (${f && f.wait.toFixed(0)} s)`);
  }
  console.log(fails ? `runway: ${fails} FAILED` : "runway: OK");
  process.exit(fails ? 1 : 0);
})();
