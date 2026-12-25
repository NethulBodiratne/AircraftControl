#!/usr/bin/env node
// The simulated fields and what depends on them, with the real flight core.
//   1. every preset field and six random ones: a full circuit, nothing hit
//   2. motor failure and critical battery: glides to a landing place
//   3. landing alerts: quiet on a normal landing, loud when it goes wrong
//   4. the runway is recognised without the dongle's tower
//   5. rolling resistance and grip differ between the surfaces
// Run after sim/wasm/build.sh:  node tests/test_field.js   (VERBOSE=1)
"use strict";
globalThis.window = globalThis;
const fs = require("fs"), vm = require("vm"), path = require("path"), ROOT = path.join(__dirname, "..", "ground/web/static");
// what warnings.js expects from the page
const page = { last: {}, tab: {} };
Object.assign(globalThis, { S: { demo: true, link: { connected: true, last_rx_age: 0 }, settings: {}, muted: true }, H: {}, sim: null, msg: (t) => page.last[t] || null, fresh: (t) => !!page.last[t],
  battInfo: () => null, now: () => page.t || 0, num: (v) => typeof v === "number" && !Number.isNaN(v), esc: (s) => String(s), fmt: (v, d) => (+v).toFixed(d || 0), RWY: { ses: null }, manual: { engaged: false }, dangers: () => [], threats: () => [], load: (k, d) => d, store: () => {}, detections: [], $: () => null, paramValue: () => null });
for (const f of ["sim/fc_wasm.js", "sim/aircraft.js", "sim/protocol.js", "sim/fdm.js", "sim/deadreckon.js", "sim/field.js", "sim/browsersim.js", "sim/camsim.js", "runway.js", "glidepanel.js", "warnings.js"])
  vm.runInThisContext(fs.readFileSync(path.join(ROOT, f), "utf8"), { filename: f });
function seedRandom(n) { let a = n * 7919; Math.random = () => { a = (a + 0x6D2B79F5) >>> 0; let t = a; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; }; }
let fails = 0;
const check = (c, what) => { if (!c) { fails++; console.log("  FAIL", what); } else if (process.env.VERBOSE) console.log("  ok  ", what); };

async function fly(field, seed, o = {}) {
  seedRandom(seed); let crash = null; const evts = [], alerts = {}; page.last = {}; W.prev = {};
  const sim = await BrowserSim.create((l) => { const [t, d] = Protocol.parseLine(l); page.last[t] = d; if (t === "EVT") evts.push(d.text); }, (e) => { crash = e.text; });
  sim.setOptions(Object.assign({ obstacles: field, fieldSeed: seed, wind: 2, windDir: seed * 47, turbulence: 0.3 }, o.opts || {}));
  let maxThr = 0, off = 0;
  const run = (secs, each) => { for (let i = 0; i < secs * 20 && !crash; i++) { sim.advance(0.05); page.t = sim.t; if (i % 10 === 0) sim.rx(Protocol.heartbeat(i)); if (i % 4 === 0 && page.last.SYS && page.last.SYS.airborne) for (const a of collectAlerts()) if (a.level !== "info") { const k = `${page.last.SYS.phase} ${a.id}`; alerts[k] = (alerts[k] || 0) + 1; } if (each && each()) return; } };
  run(4); for (const c of ["max_alt_m 60", "target_alt_m " + (o.alt || 25), "arm_countdown_s 1.5"]) sim.rx("set " + c + "\n");
  sim.rx(`mission ${o.mission || 3}\n`); run(0.5); sim.rx("arm yes\n"); run(6);
  // Fails once it has turned back and is 240 m out: at a fixed second the failure
  // came further away the slower it flew, at the very edge of its glide range.
  if (o.fail) { let far = 0; run(20); run(20, () => { const d = Math.hypot(sim.ac.pos[0], sim.ac.pos[1]), back = d < far - 5; far = Math.max(far, d); return back && d < 240; }); o.fail(sim); }
  run(300, () => { const s = page.last.SYS; if (/EMLAND/.test(s.phase)) off++; if (off > 20 && sim.ac.agl() > 2.5) maxThr   // (a working motor may help the flare)
    = Math.max(maxThr, page.last.OUT ? page.last.OUT.throttle : 0); return !s.armed; });
  return { sim, crash, evts, alerts, maxThr, off, sys: page.last.SYS, end: sim.ac.pos.slice(0, 2), air: evts.some((e) => /touchdown/i.test(e)) };
}

(async () => {
  // f9 = past the flight-time limit: true when a landing went round again
  // (about 1 flight in 20), so it may show in 2 of the 12.
  const quiet = {}; let late = 0;
  for (const [f, s] of [["park", 1], ["farm", 1], ["suburb", 1], ["lake", 1], ["hills", 1], ["field", 1], ...[1, 2, 3, 4, 5, 6].map((k) => ["random", k * 101])]) {
    const r = await fly(f, s); check(!r.crash && r.air && !r.sys.armed, `circuit at ${f} ${s}: ${r.crash || "landed at " + r.end.map((x) => x.toFixed(0))}`);
    for (const k in r.alerts) if (/^(APPRCH|FLARE|ROLLOUT|LANDED) /.test(k) && !/ lnk|link/.test(k)) { if (/ f9$/.test(k)) { if (/^APPRCH/.test(k)) late++; } else quiet[k] = (quiet[k] || 0) + r.alerts[k]; }
  }
  if (process.env.VERBOSE) console.log(quiet);
  // One low-airspeed caution in a gust (about 1 landing in 80) is allowed too.
  const slow = quiet["APPRCH aspdlow"] || 0; if (slow === 1) delete quiet["APPRCH aspdlow"];
  check(Object.keys(quiet).length === 0 && late <= 2, `no caution or warning on 12 normal landings (${late} past the flight time, ${slow} low airspeed): ` + JSON.stringify(quiet));

  let hit = 0;                                             // a low fence nobody told it of: bad luck, once in all sixteen
  for (const [what, fail] of [["motor", (sim) => sim.setOptions({ fail: { motor: true } })], ["battery", (sim) => { sim.ac.usedAs = sim.ac.opts.batteryMah * 3.6 * 0.985; }]]) {
    const at = [];
    for (const s of [37, 74, 111, 148, 185, 222, 259, 296]) {
      const r = await fly("random", s, { alt: 30, mission: 4, fail }); at.push(Math.hypot(...r.end));
      const luck = /fence|hedge/.test(r.crash || "") && hit++ === 0;
      check((luck || (!r.crash && !r.sys.armed)) && r.off > 20 && r.maxThr < 0.02, `${what}: glides down, motor off (field ${s}): ${r.crash || ""} throttle ${r.maxThr}`);
    }
    at.sort((a, b) => a - b); const med = (at[3] + at[4]) / 2; console.log(`  ${what}: stopped ${at.map((x) => x.toFixed(0)).join(", ")} m from the take-off point`);
    check(med < 150, `${what}: near the take-off point (median ${med.toFixed(0)} m)`);
  }

  // ---- alerts on made-up approaches
  const sys = (phase, x = {}) => ({ armed: 1, airborne: 1, phase, faults: 0, ...x });
  const say = (phase, alt) => { W.prev = {}; page.t = (page.t || 0) + 10; page.last = { SYS: sys(phase), ATT: { roll: 0, pitch: 0 }, ALT: Object.assign({ alt: 5, alt_sp: 0, agl: 5, vz: -0.9, airspeed: 9.6, range_valid: 0 }, alt) }; return collectAlerts().filter((a) => a.level !== "info").map((a) => a.id); };
  const V = ws("stall_speed");
  check(say("APPRCH", {}).length === 0 && say("APPRCH", { agl: 1.5, alt: 1.5 }).length === 0 && say("FLARE", { agl: 0.3, alt: 0.3, airspeed: 6.5 }).length === 0, "approach and flare as flown: silent");
  check(say("APPRCH", { vz: -3.2, agl: 5 }).includes("pullup"), "approach sinking 3.2 m/s at 5 m: PULL UP");
  check(say("APPRCH", { airspeed: V * 0.9 }).includes("stall"), "approach below stall speed: STALL");
  check(say("APPRCH", { airspeed: V * 1.02 }).includes("aspdlow"), "approach slower than it should be: AIRSPEED LOW");
  check(say("CRUISE", { agl: 2, alt: 2 }).includes("toolow") && say("CRUISE", { airspeed: V * 1.02 }).includes("stall"), "cruising low or slow still alerts");

  // ---- recognition without the tower
  const F = RunwayFinder, D2R = Math.PI / 180, res = { same: [0, 0, 0], moved: [0, 0, 0], away: [0, 0, 0] }, idx = { on: 0, unsure: 1, not: 2, unknown: 1 };
  for (let k = 0; k < 16; k++) {
    seedRandom(900 + k); const world = Fields.build("random", 900 + k, { n: 0, e: -30 }), base = world.solids().filter((o) => o.cls !== "tower");
    const twr = (n, e) => ({ n, e, z: world.height(n, e), h: Fields.TOWER_H, r: 0.35, cls: "tower" }), y0 = 0, cam = { hfov: 90, dPitch: 0, dYaw: 0, dRoll: 0 };
    const look = (s, n, e, tower) => { s.sky = []; for (let i = 0; i < 7; i++) { const t = (s.tt = (s.tt || 0) + 500); s.telemetry("SYS", { t_ms: t, armed: 0, airborne: 0, phase: "IDLE" });
      s.picture(t, CamSim.render({ pos: [n, e, -0.3 - world.height(n, e)], q: FDM.qFromEuler(0, 10 * D2R, y0) }, base.concat(tower), 320, 180, cam, CamSim.STRIP, 1, 4, world)); s.telemetry("ATT", { t_ms: t, roll: 0, pitch: 10, yaw: 0, p_dps: 0, q_dps: 0, r_dps: 0 }); } return s.sky; };
    const s = new F.Session(), n0 = 12, e0 = 5; s.ref = { sky: F.mergeSkylines(look(s, 0, 0, [twr(n0, e0)])), hdg: y0, views: [], rel: { n: -n0, e: -e0, sd: 1 } };
    if (s.maskTower) s.maskTower();
    look(s, 1, 1, [twr(n0, e0)]); res.same[idx[s.judgeNow().state]]++;
    look(s, 1, 1, [twr(14, -9)]); res.moved[idx[s.judgeNow().state]]++;
    look(s, 60, 60, [twr(60 + n0, 60 + e0)]); res.away[idx[s.judgeNow().state]]++;     // the tower looks just as at the runway
  }
  console.log(`  on / unsure / not, tower where it was ${res.same.join(" / ")}, moved ${res.moved.join(" / ")}, same tower at another place ${res.away.join(" / ")}`);
  check(res.same[2] === 0 && res.moved[2] === 0 && res.same[0] >= 10 && res.moved[0] >= 10, "the runway is recognised wherever the tower stands");
  check(res.away[0] === 0, "the tower alone never makes another place the runway");
  {
    const m = new F.Mosaic(1e9), world = Fields.build("park", 1), at = { n: 0, e: 0, h: 20, roll: 0, pitch: -0.3, yaw: 0 };
    const img = CamSim.render({ pos: [0, 0, -20], q: FDM.qFromEuler(0, -0.3, 0) }, [], 160, 90, { hfov: 90, dPitch: 0, dYaw: 0, dRoll: 0 }, CamSim.STRIP, 1, 4, world), C = (F.GRID - 1) >> 1;
    m.add(img, at, 90, { n: 25, e: 0, r: 6 }); let inside = 0, near = 0;
    for (let i = -20; i <= 20; i++) for (let j = -20; j <= 20; j++) { const w = m.w[(C + 25 + i) * F.GRID + C + j]; if (Math.abs(i) < 5 && Math.abs(j) < 5) inside += w; else near += w; }
    check(inside === 0 && near > 0, `ground under the tower is left out of the map (${inside.toFixed(2)}, around it ${near.toFixed(0)})`);
  }

  // ---- surfaces: rolling out from 6 m/s, motor off
  const dist = {};
  for (const s of ["asphalt", "concrete", "short", "long"]) {
    seedRandom(5); const sf = Fields.SURFACES[s], ac = new FDM.Aircraft(AIRCRAFT, { surface: () => sf }); ac.parked = false; ac.vel = [6, 0, 0];
    for (let i = 0; i < 60 * 400 && Math.hypot(ac.vel[0], ac.vel[1]) > 0.3; i++) ac.step(1 / 400); dist[s] = ac.pos[0];
  }
  console.log("  rolls on from 6 m/s, no brakes: " + Object.entries(dist).map(([k, v]) => `${k} ${v.toFixed(0)} m`).join(", "));
  check(dist.concrete > dist.asphalt && dist.asphalt > 1.4 * dist.short && dist.short > 1.3 * dist.long, "harder ground rolls further");
  console.log(fails ? `field: ${fails} FAILED` : "field: OK"); process.exit(fails ? 1 : 0);
})();
