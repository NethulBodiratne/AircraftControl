// Landing on the runway it took off from: the Pi's recognition (the code of
// pi/vio/src/runway_*.cpp, compiled to WebAssembly) learns the runway on the
// take-off, finds it again in the rendered camera picture on the way in, and
// the flight code lands on its first metres.
//   node tests/test_landing.js            (about 2 minutes)
//   VERBOSE=1 node tests/test_landing.js
const fs = require("fs"), vm = require("vm"), path = require("path"), ROOT = path.join(__dirname, "..", "ground/web/static");
globalThis.window = globalThis;
for (const f of ["sim/fc_wasm.js", "sim/aircraft.js", "sim/protocol.js", "sim/fdm.js", "sim/deadreckon.js", "sim/field.js", "sim/camsim.js", "sim/browsersim.js"])
  vm.runInThisContext(fs.readFileSync(path.join(ROOT, f), "utf8"), { filename: f });
function seedRandom(n) { let a = n * 7919; Math.random = () => { a = (a + 0x6D2B79F5) >>> 0; let t = a; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; }; }
let fails = 0;
const check = (c, what) => { if (!c) { fails++; console.log("  FAIL", what); } else if (process.env.VERBOSE) console.log("  ok  ", what); };

async function fly(seed, opts, sets = [], hook = null) {
  seedRandom(seed); let crash = null; const last = {}, evts = [];
  const sim = await BrowserSim.create((l) => { const [t, d] = Protocol.parseLine(l); last[t] = d; if (t === "EVT") evts.push(d.text); }, (e) => { crash = e.text; });
  sim.setOptions(Object.assign({ obstacles: ["park", "farm", "lake", "hills"][seed % 4], fieldSeed: seed * 37, turbulence: 0.2 }, opts));
  const run = (s, each) => { for (let i = 0; i < s * 50 && !crash; i++) { sim.advance(0.02); if (i % 25 === 0) sim.rx(Protocol.heartbeat(i)); if (each && each()) return; } };
  run(4); for (const c of ["max_alt_m 60", "target_alt_m 10", "arm_countdown_s 1.5", "max_flight_s 100", ...sets]) sim.rx("set " + c + "\n");
  sim.rx("mission 3\n"); run(0.5); sim.rx("arm yes\n"); run(6);
  const strip = sim.field.strip; let td = null, flown = false;
  run(500, () => {
    if (hook) hook(sim, last);
    if (!sim.ac.onGround && sim.ac.agl() > 2) flown = true;
    if (!td && flown && sim.ac.onGround) {
      // the first wheel to touch, from the runway's edge it comes in over
      const back = Math.cos(sim.ac.euler()[2]) < 0, n = sim.ac.pos[0];
      td = { x: back ? strip.n1 - n : n - strip.n0, y: sim.ac.pos[1], v: sim.ac.aero.V, back };
    }
    return !last.SYS.armed;
  });
  const V = sim.vision.X, r = { td, crash, evts, looks: V.rw_count(0), fixes: V.rw_count(2), width: V.rw_width(), length: V.rm_length(), roll: td ? Math.abs(sim.ac.pos[0] - (td.back ? strip.n1 - td.x : strip.n0 + td.x)) : 0, landed: !!td && !last.SYS.armed && !crash };
  if (process.env.VERBOSE) console.log(seed, JSON.stringify({ ...r, evts: undefined }));
  return r;
}

(async () => {
  const strip = (len, half, look) => ({ strip: { n0: -0.65, n1: len - 0.65, half, look } });
  // The runway in several sizes and surfaces, wind from ahead, the side, behind.
  const all = [];
  for (const [what, seed, o, w, len] of [
    ["paved path 20 x 3 m, calm", 1, { ...strip(20, 1.5, "asphalt") }, 3, 20],
    ["paved path 20 x 3 m, 2 m/s across", 5, { ...strip(20, 1.5, "asphalt"), wind: 2, windDir: 90 }, 3, 20],
    ["paved path 20 x 3 m, 2 m/s ahead", 2, { ...strip(20, 1.5, "asphalt"), wind: 2, windDir: 20 }, 3, 20],
    ["painted asphalt 60 x 10 m", 3, { ...strip(60, 5, "asphalt"), wind: 1.5, windDir: 300 }, 10, 60],
    ["mown grass 40 x 8 m", 6, { ...strip(40, 4, "mown"), wind: 1.5, windDir: 20 }, 8, 0],
    ["concrete 25 x 5 m, 3 m/s from behind: from the far end", 7, { ...strip(25, 2.5, "concrete"), wind: 3, windDir: 180 }, 5, 25]]) {
    const r = await fly(seed, o); all.push(r);
    check(r.landed && !/going around/.test(r.evts.join()), `${what}: lands at the first try: ${r.crash || r.evts.filter((e) => /around/.test(e))}`);
    if (!r.td) continue;
    check(Math.abs(r.width - w) < 0.2 * w + 0.3 && (!len || !r.length || Math.abs(r.length - len) < 3), `${what}: learned as ${r.length.toFixed(1)} x ${r.width.toFixed(1)} m`);
    check(r.fixes >= 8 && r.fixes > 0.6 * r.looks, `${what}: recognised in ${r.fixes} of ${r.looks} pictures`);
    // (12 seeds each: 0.1 to 1.5 m on the 20 m path, 1.4 to 2.2 m on mown grass)
    check(r.td.x > -0.4 && r.td.x < (len ? 1.7 : 2.3), `${what}: touches down ${r.td.x.toFixed(1)} m past the edge`);
    check(Math.abs(r.td.y) < 3 && r.td.v < 9.3, `${what}: ${r.td.y.toFixed(1)} m beside the middle at ${r.td.v.toFixed(1)} m/s`);
    check(r.td.back === /far end/.test(what), `${what}: direction`);
    // braking is even, over up to 0.8 of the runway: well before its other end
    const all_m = o.strip.n1 - o.strip.n0; check(r.td.x + r.roll < 0.87 * all_m, `${what}: stops ${(r.td.x + r.roll).toFixed(1)} m into ${all_m.toFixed(0)}`);
  }
  // Plain grass: said so at once, and it lands by position alone.
  const g = await fly(4, strip(30, 3, "none"));
  check(g.landed && g.width === 0 && g.fixes === 0 && /cannot tell the runway/.test(g.evts.join()), `plain grass: ${JSON.stringify({ ...g, evts: g.evts.filter((e) => /camera|around/.test(e)) })}`);
  // The odometry lost on the circuit: the picture brings the position back.
  let done = false;
  const l = await fly(9, strip(20, 1.5, "asphalt"), [], (sim, last) => {
    if (!done && last.SYS.phase === "CRUISE" && sim.t > 45) { done = true; sim.setOptions({ fail: { vio: true } }); }
    if (done && sim.t > 60) sim.setOptions({ fail: { vio: false } });
  });
  check(l.landed && l.td.x > -1.5 && l.td.x < 8 && Math.abs(l.td.y) < 3.5, `odometry lost for 15 s: touches down ${l.td && l.td.x.toFixed(1)} m past the edge, ${l.td && l.td.y.toFixed(1)} m beside the middle`);
  console.log(`  touchdown past the edge: ${all.map((r) => (r.td ? r.td.x.toFixed(1) : "-")).join(", ")} m; recognised in ${all.map((r) => r.fixes + "/" + r.looks).join(", ")} pictures`);
  console.log(fails ? `landing: ${fails} FAILED` : "landing: OK");
  process.exit(fails ? 1 : 0);
})();
