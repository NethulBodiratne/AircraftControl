#!/usr/bin/env node
// Flight plans, with the page's own code (flightplan.js) and the real flight core:
//   1. angles, distances, checksum; what is refused
//   2. flown on several fields: every point reached, circles round, then a landing
//   3. no dongle found: the plan is not flown; camera lost: far points are left out
//   4. no-fly areas: loaded like a plan, kept out of on a plan and in an orbit
//   5. "return" from a plan and from an orbit: lands on the runway
//   6. a normal take-off raises no caution or warning
// Run after sim/wasm/build.sh:  node tests/test_plan.js   (VERBOSE=1)
"use strict";
globalThis.window = globalThis;
const fs = require("fs"), vm = require("vm"), path = require("path"), ROOT = path.join(__dirname, "..", "ground/web/static");
const page = { last: {} };
Object.assign(globalThis, { S: { demo: true, link: { connected: true, last_rx_age: 0 }, settings: {}, muted: true }, H: {}, sim: null, msg: (t) => page.last[t] || null, fresh: (t) => !!page.last[t],
  battInfo: () => null, now: () => page.t || 0, num: (v) => typeof v === "number" && !Number.isNaN(v), esc: String, fmt: (v, d) => (+v).toFixed(d || 0), RWY: { ses: null }, manual: { engaged: false }, dangers: () => [], threats: () => [], load: (k, d) => d, store: () => {} });
for (const f of ["sim/fc_wasm.js", "sim/aircraft.js", "sim/protocol.js", "sim/fdm.js", "sim/deadreckon.js", "sim/field.js", "sim/browsersim.js", "sim/camsim.js", "runway.js", "glidepanel.js", "flightplan.js", "nofly.js", "seen.js", "warnings.js"])
  vm.runInThisContext(fs.readFileSync(path.join(ROOT, f), "utf8"), { filename: f });
function seedRandom(n) { let a = n * 7919; Math.random = () => { a = (a + 0x6D2B79F5) >>> 0; let t = a; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; }; }
let fails = 0;
const check = (c, what) => { if (!c) { fails++; console.log("  FAIL", what); } else if (process.env.VERBOSE) console.log("  ok  ", what); };
const P = FlightPlan, near = (a, b, e = 0.01) => Math.abs(a - b) < e;
const plan = (pts, laps = 1, to = false, near = 0) => ({ to, laps, near, pts: pts.map(([d, a, h, x]) => ({ ...P.point(d, a, h), ...x })) });

const airspeed = (ac) => { const w = ac.windNED(); return Math.hypot(ac.vel[0] - w[0], ac.vel[1] - w[1], ac.vel[2] - w[2]); };
async function start(seed, o = {}) {
  seedRandom(seed); page.last = {}; W.prev = {}; const r = { crash: null, evts: [], lines: [], alerts: {}, track: [] };
  r.sim = await BrowserSim.create((l) => { if (l[0] !== "$") { r.lines.push(l.trim()); return; } const [t, d] = Protocol.parseLine(l); page.last[t] = d; if (t === "EVT") r.evts.push(d.text); }, (e) => { r.crash = e.text; });
  r.sim.setOptions({ obstacles: "none", wind: 1.5, windDir: seed * 47, turbulence: 0.3, ...o });
  let k = 0; r.run = (s, stop) => { for (let i = 0; i < s * 20 && !r.crash; i++) { r.sim.advance(0.05); page.t = r.sim.t; if (k++ % 10 === 0) r.sim.rx(Protocol.heartbeat(k));
    const sy = page.last.SYS; if (sy && k % 4 === 0) { for (const a of collectAlerts()) if (a.level !== "info") r.alerts[`${sy.phase} ${a.level} ${a.id}`] = 1; if (sy.phase === "PLAN") r.track.push([r.sim.ac.pos[0] - r.sim.opts.dongleN, r.sim.ac.pos[1] - r.sim.opts.dongleE, r.sim.ac.agl(), airspeed(r.sim.ac)]); }
    if (stop && stop()) return true; } return false; };
  r.send = (p) => { const c = P.commands(p); for (const t of [c.first, ...c.points, c.last]) { r.sim.rx(t + "\n"); r.run(0.1); } };
  r.run(4); return r;
}
async function fly(p, seed, o = {}) {
  const r = await start(seed, o.opts); r.sim.rx("set max_flight_s 300\n"); r.send(p); r.run(1); r.fpl = page.last.FPL; if (o.before) o.before(r);
  r.sim.rx("mission 6\n"); r.run(0.5); r.sim.rx("arm yes\n"); r.run(20); if (o.air) o.air(r);
  r.run(330, () => !page.last.SYS.armed); r.plan = p; r.end = page.last.FPL; return r;
}
const zigzag = () => plan([[40, -60], [40, 40], [-60, 60], [60, 75], [60, -20], [-40, 20], [-50, -70], [-20, 70]].map(([n, e]) => { const q = P.fromXY({ to: false }, n, e, 15); return [q.d, q.a, 15]; }));
// How near the plane came to each point (or its circle), m, and its height there.
const passes = (r) => r.plan.pts.map((p) => { const c = P.xy(r.plan, p); let b = [1e9, 0]; for (const t of r.track) { const d = Math.abs(Math.hypot(t[0] - c[0], t[1] - c[1]) - Math.abs(p.r)); if (d < b[0]) b = [d, t[2] - p.h]; } return b; });

(async () => {
  P.useCore(await BrowserSim.core());
  // ---- numbers
  { const p = plan([[100, 90, 21]]), [n, e] = P.xy(p, p.pts[0]); check(near(n, 0) && near(e, Math.sqrt(100 * 100 - 400)), "100 m on radial 090 at 21 m lies 98 m east"); }
  { const p = plan([[80, 30, 10], [60, 200, 12]]), before = p.pts.map((q) => P.xy(p, q)), sum = P.checksum(p); P.setTo(p, true);
    check(near(p.pts[0].a, 210) && p.pts.every((q, i) => near(P.xy(p, q)[0], before[i][0]) && near(P.xy(p, q)[1], before[i][1])) && P.checksum(p) === sum, "written as bearings to the dongle: same places, same checksum"); }
  { const p = plan([]), a = P.fromXY(p, 30, -40, 10); check(a.d === 51 && a.a === 307, "a place on the map becomes distance and angle " + JSON.stringify(a)); }
  check(P.checksum(plan([[85.5, 120, 15], [60, 300.5, 12, { spd: 2, r: -47.5, amt: 90, unit: "s" }]], 3)) === 43396, "checksum: the same number as the flight core and sim/fcsil.py");
  const errs = (pts, laps, L) => P.check(plan(pts, laps), { ...P.LIMITS, ...L }), bad = (...a) => errs(...a).errors.length > 0;
  check(bad([]) && bad([[80, 0, 2]]) && bad([[80, 0, 30]]) && bad([[8, 0, 20]]) && bad([[80, NaN, 10]]) && bad([[80, 0, 10, { r: 20 }]]) && bad([[80, 0, 10]], 21) && bad([[80, 0, 10]], 1, { fence: 60 }), "plans that cannot be flown are refused on the page");
  check(!bad([[80, 0, 10]]) && errs([[80, 0, 10]]).warnings.length === 0, "a simple plan is fine");
  check(errs([[130, 0, 10]]).warnings.some((w) => /camera/.test(w)) && errs([[60, 0, 10], [60, 180, 10]]).warnings.some((w) => /over the ground station/.test(w)) && errs([[110, 0, 10], [110, 120, 10], [110, 240, 10]], 9).warnings.some((w) => /flight-time/.test(w)), "far points, legs over the ground station and long plans are pointed out");
  check(JSON.stringify(P.read(JSON.parse(JSON.stringify(plan([[80, 5, 10, { r: -50, amt: 2 }]], 3))))) === JSON.stringify(plan([[80, 5, 10, { r: -50, amt: 2 }]], 3)), "saved and loaded: the same plan");

  { const p = { ...plan([[80, 5, 10], [60, 100, 10]]), near: 5 }; check(P.commands(p).first === "plan new 2 1/5" && P.checksum(p) !== P.checksum({ ...p, near: 0 }) && P.read(JSON.parse(JSON.stringify(p))).near === 5 && P.check({ ...p, near: 25 }).errors.length === 1, "pass within: sent, saved, in the checksum, at most 20 m"); }

  // ---- the way through the points, as the page draws it
  { const zig = zigzag(), line = P.path(zig).legs.reduce((s, g) => s + g.line, 0), len = (near) => P.path({ ...zig, near }).legs.reduce((s, g) => s + g.len, 0);
    check(len(0) > line && len(0) < 1.14 * line && len(5) < 0.95 * len(0) && len(10) < len(5), `shortest way through a zigzag of ${line.toFixed(0)} m: ${len(0).toFixed(0)} m, within 5 m ${len(5).toFixed(0)} m`);
    const g = P.path(zig).legs, c = zig.pts.map((q) => P.xy(zig, q)); check(g.every((l) => Math.hypot(l.pts[0][0] - c[l.i - 1][0], l.pts[0][1] - c[l.i - 1][1]) < 1 && Math.hypot(l.pts[l.pts.length - 1][0] - c[l.i][0], l.pts[l.pts.length - 1][1] - c[l.i][1]) < 1), "it goes through every point"); }
  { const sq = plan([[70, 45, 15], [90, 110, 20], [80, 200, 12], [60, 300, 15]]), areas = [{ n1: -55, e1: 80, n2: -55, e2: 80, r: 4, top: 0 }], w = P.check(sq, { ...P.LIMITS, areas, margin: 8 });
    const clear = (q) => Math.min(...areas.map((z) => NoFlyAreas.edge(z, q[0], q[1]))), last = w.path.legs[0].pts.slice(-1)[0], pt = P.xy(sq, sq.pts[1]);
    check(!w.path.inside.length && w.path.legs.every((l) => l.pts.every((q) => clear(q) > 7.5)) && Math.hypot(last[0] - pt[0], last[1] - pt[1]) < 1, "a swing into a no-fly area: the other way round or a loop, still over the point"); }
  { // The user's plan of 25 Dec: point 8 in the bend of an area, a leg through the tip of one far out
    const p = plan([[103, 119], [88, 190], [90, 92], [178, 31], [118, 313], [155, 256], [110, 219], [95, 348], [118, 149], [29, 265]].map(([d, a]) => [d, a, 10])), areas = [{ n1: 88, e1: 62, n2: 61, e2: 108, r: 8, top: 0 }, { n1: 125, e1: 10, n2: 40, e2: 43, r: 8, top: 0 }], w = P.check(p, { ...P.LIMITS, areas, margin: 8 });
    check(!w.path.inside.length && w.path.legs.every((l) => l.pts.every((q) => areas.every((z) => NoFlyAreas.edge(z, q[0], q[1]) > 7.5 + NoFlyAreas.far(q[0], q[1])))) && w.path.m < 1.03 * P.check(p).path.m, `ten points round two areas: ${w.path.m.toFixed(0)} m, without them ${P.check(p).path.m.toFixed(0)} m`); }
  { const O = SeenObstacles, l = [], t = (o) => ({ n: 30, e: -90, r: 2, top: 10, hits: 8, p: 0.9, tall: true, far: 60, votes: { tree: 5, building: 1 }, id: 1, ...o }), at = { n: -35, e: 30 };
    check(O.note(l, t(), at, 1) && !O.note(l, t({ hits: 3, n: 200 }), at, 1) && !O.note(l, t({ n: 200, tall: false, top: 1.5, hits: 20 }), at, 1) && l.length === 1 && l[0].cls === "tree" && near(l[0].n, 65) && near(l[0].e, -120), "seen by the camera: kept by its place from the dongle, unsure ones not");
    O.note(l, t({ n: 34, id: 9 }), at, 2); check(l.length === 1 && l[0].flights === 2 && l[0].n > 65 && l[0].n < 69, "seen again in the next flight: the same tree");
    const a = O.area(l[0]); check(a.r >= 4 && a.top >= 13 && O.open(l, []).length === 1 && O.open(l, [a]).length === 0 && O.read(JSON.parse(JSON.stringify(l))).length === 1, "suggested as an area until there is one"); }

  // ---- the plane takes only a whole, right plan, and only on the ground
  { const r = await start(1), p = plan([[70.5, 359.9, 15.5, { r: -47.5, amt: 1.5 }], [90, 110, 20, { spd: 2 }], [80, 200, 12, { spd: 0, r: 60, amt: 45, unit: "s" }]], 2), c = P.commands(p), st = () => { r.run(1.5); return page.last.FPL ? page.last.FPL.st : 0; };
    r.sim.rx(c.first + "\n"); r.sim.rx(c.points[0] + "\n"); r.sim.rx(c.points[2] + "\n"); r.sim.rx(c.last + "\n"); check(st() === 1 && r.lines.some((l) => /missing/.test(l)), "a point missing: not accepted");
    r.sim.rx(c.points[1].replace("90/110", "90/111") + "\n"); r.sim.rx(c.last + "\n"); check(st() === 1 && r.lines.some((l) => /checksum/.test(l)), "a wrong number: not accepted");
    r.sim.rx(c.points[1] + "\n"); r.sim.rx(c.last + "\n"); check(st() === 2 && page.last.FPL.crc === P.checksum(p) && page.last.FPL.n === 3 && page.last.FPL.laps === 2, "whole and right: accepted, same checksum");
    r.lines.length = 0; r.send(plan([[80, 0, 40]])); check(r.lines.some((l) => /max_alt/.test(l)), "above the plane's own ceiling: refused by the plane too");
    r.sim.rx("mission 6\n"); r.sim.rx("arm yes\n"); r.run(8); check(!page.last.SYS.armed && r.evts.some((e) => /no flight plan/.test(e)), "no plan: arming refused"); }

  // ---- flown
  const square = plan([[70, 45, 15], [90, 110, 20], [80, 200, 12], [60, 300, 15]]), circles = plan([[80, 60, 15, { r: 45, amt: 2 }], [70, 180, 15, { r: -50, amt: 1 }], [60, 270, 12, { spd: 2 }]]);
  for (const [name, p, seeds] of [["four points", square, [1, 2, 3, 4]], ["circles", circles, [5, 6, 7]], ["two rounds", { ...square, laps: 2 }, [8]], ["zigzag", zigzag(), [9, 10]]]) for (const s of seeds) {
    const r = await fly(p, s), d = passes(r), v = Math.min(...r.track.map((t) => t[3]));
    if (process.env.VERBOSE) console.log(`  ${name} ${s}:`, d.map((x) => `${x[0].toFixed(0)} m, height ${x[1] >= 0 ? "+" : ""}${x[1].toFixed(0)}`).join("; "), `slowest ${v.toFixed(1)} m/s`);
    check(!r.crash && !page.last.SYS.armed && r.evts.some((e) => /touchdown/i.test(e)) && r.evts.some((e) => /plan complete/.test(e)), `${name}, flight ${s}: flown and landed ${r.crash || ""}`);
    check(d.every((x) => x[0] < 12 && Math.abs(x[1]) < 4) && d.reduce((s, x) => s + x[0], 0) / d.length < 6, `${name}, flight ${s}: passed every point ${JSON.stringify(d.map((x) => x.map(Math.round)))}`);
    check(v > 8.4, `${name}, flight ${s}: never slow through the air (${v.toFixed(1)} m/s, stall 7.5)`);
    const early = Object.keys(r.alerts).filter((k) => /^(DISARM|WAITRDY|ARMING|TOROLL|CLIMB) /.test(k)); check(early.length === 0, `${name}, flight ${s}: no caution before or during take-off: ${early}`);
  }

  // ---- when something is missing
  { const r = await fly(square, 11, { before: (q) => q.sim.setOptions({ fail: { dongle: true } }) }); check(!r.track.length && !r.crash && (!r.evts.some((e) => /liftoff|lift-off detected/i.test(e)) || r.evts.some((e) => /ended early/.test(e))), "no dongle: the plan is not flown " + (r.crash || "")); }
  { const far = plan([[220, 20, 20], [80, 90, 12]]), r = await fly(far, 12, { air: (q) => q.sim.setOptions({ fail: { vio: true } }) }); check(!r.crash && Math.max(...r.track.map((t) => Math.hypot(t[0], t[1])), 0) < 190 && r.evts.some((e) => /left out point/.test(e)), "camera navigation lost: the point past the ranging is left out " + (r.crash || "")); }
  { const r = await start(13); r.send(square); r.sim.rx("mission 6\n"); r.run(0.5); r.sim.rx("arm yes\n"); r.run(12); r.lines.length = 0; r.sim.rx("plan clear\n"); r.run(0.5); check(r.lines.some((l) => /disarm first/.test(l)) && page.last.FPL.n === 4, "in the air the plan cannot be changed"); }

  // ---- no-fly areas
  const Z = NoFlyAreas, area = (n1, e1, n2, e2, r, top = 0) => ({ n1, e1, n2, e2, r, top }), sendZ = (r, l) => { const c = Z.commands(l); for (const t of [c.first, ...c.points, c.last]) { r.sim.rx(t + "\n"); r.run(0.1); } r.run(1); };
  check(Z.checksum([area(50, 0, 50, 0, 8), area(-20, 100, 20.5, -100, 10, 12)]) === 0x1711, "areas: the same checksum as the flight core");
  { const e = (l) => Z.check(square, l, P.LIMITS); check(e([area(49, 49, 49, 49, 5)]).errors.length === 1 && e([area(49, 49, 49, 49, 5, 8)]).errors.length === 0, "a point in an area is an error, above it is not");
    check(e([area(10, 67, 10, 67, 5)]).warnings.some((w) => /point 2/.test(w)) && !e([area(0, 0, 0, 0, 5)]).warnings.length, "a leg through an area is pointed out"); }
  // The nearest the plane came to them, m, with the motor's help (not on final).
  const watch = (r, l) => { r.near = 1e9; r.acts = new Set(); const old = r.run; r.run = (s, stop) => old(s, () => { const sy = page.last.SYS, z = page.last.NFZ; if (sy && sy.airborne && z && z.act !== 4 && !/APPR|FLARE|ROLL/.test(sy.phase)) { r.acts.add(z.act); r.near = Math.min(r.near, ...l.map((a) => Z.edge(a, r.sim.ac.pos[0] - r.sim.opts.dongleN, r.sim.ac.pos[1] - r.sim.opts.dongleE))); } return stop && stop(); }); };
  { const l = [area(10, 67, 10, 67, 8), area(-25, 30, -25, 45, 6)];
    for (const s of [21, 22, 23]) { const r = await fly(square, s, { before: (q) => { sendZ(q, l); check(page.last.NFZ.st === 2 && page.last.NFZ.crc === Z.checksum(l), "areas accepted"); watch(q, l); } });
      if (process.env.VERBOSE) console.log(`  plan past areas ${s}: nearest ${r.near.toFixed(1)} m`); check(!r.crash && r.near > 0 && r.acts.has(2) && r.evts.some((e) => /touchdown/i.test(e)), `plan with areas, flight ${s}: kept out (${r.near.toFixed(1)} m), landed ${r.crash || ""}`); } }
  for (const [m, s] of [[4, 24], [4, 25]]) { const l = [area(50, 50, 50, 50, 8), area(-5, 100, 5, 100, 6)], r = await start(s); sendZ(r, l); watch(r, l); r.sim.rx(`mission ${m}\n`); r.run(0.5); r.sim.rx("arm yes\n"); r.run(20); r.run(300, () => !page.last.SYS.armed);
    if (process.env.VERBOSE) console.log(`  orbit past areas ${s}: nearest ${r.near.toFixed(1)} m`); check(!r.crash && r.near > 0 && r.acts.has(2) && r.evts.some((e) => /touchdown/i.test(e)), `orbit with areas, flight ${s}: kept out (${r.near.toFixed(1)} m) ${r.crash || ""}`); }

  { const l = [area(-55, 80, -55, 80, 4)], r = await fly(square, 30, { before: (q) => { sendZ(q, l); watch(q, l); } }), d = passes(r);
    if (process.env.VERBOSE) console.log(`  swing at an area: nearest ${r.near.toFixed(1)} m, points passed at ${d.map((x) => x[0].toFixed(0)).join(", ")} m`); check(!r.crash && r.near > 0 && d[1][0] < 12 && d[0][0] < 12 && d[3][0] < 12, `an area outside a corner: still over the point (${r.near.toFixed(1)} m) ${r.crash || ""}`); }

  // ---- return and land
  for (const [m, s, T] of [[6, 26, 40], [4, 27, 45], [4, 28, 6], [3, 29, 5]]) { const r = await start(s); r.sim.rx("set max_flight_s 600\n"); r.sim.rx("set orbit_time_s 300\n"); r.send({ ...square, laps: 9 }); r.sim.rx("return\n"); r.run(0.3); check(r.lines.some((l) => /not flying/.test(l)), "return on the ground: refused");
    r.sim.rx(`mission ${m}\n`); r.run(0.5); r.sim.rx("arm yes\n"); r.run(60, () => page.last.SYS.airborne); r.run(T); const t0 = r.sim.t; r.sim.rx("return\n"); r.run(200, () => !page.last.SYS.armed); const q = r.sim.ac.pos;
    if (process.env.VERBOSE) console.log(`  return ${m} ${s}: ${(r.sim.t - t0).toFixed(0)} s, stands at ${q[0].toFixed(0)}, ${q[1].toFixed(1)}`);
    check(!r.crash && !page.last.SYS.armed && r.sim.t - t0 < 140 && Math.abs(q[1]) < 4 && q[0] > -2 && q[0] < 30, `return, mission ${m} after ${T} s: on the runway within ${(r.sim.t - t0).toFixed(0)} s, at ${q[0].toFixed(0)}, ${q[1].toFixed(1)} m ${r.crash || ""}`); }

  console.log(fails ? `flight plan: ${fails} FAILED` : "flight plan: OK"); process.exit(fails ? 1 : 0);
})();
