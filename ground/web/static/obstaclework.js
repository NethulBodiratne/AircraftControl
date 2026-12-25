/* Obstacle detection on the ground station: takes the newest camera picture,
 * has the neural network look at it on whichever processor is quickest now
 * (placer.js), and keeps the obstacles found (obstacles.js) in `detections`,
 * from which the planner works. One picture at a time; what comes meanwhile is
 * left out, so an answer is never about an old picture waiting in a queue.
 */
"use strict";
const OBST = {
  workers: {}, run: 0, state: "off", why: {}, wait: new Map(), id: 0, again: 0, busy: false, since: 0, next: 0, soft: false, threads: 1,
  place: new Placer({ deadline: 250, every: 200 }), poses: null, tracks: null, raw: [], last: null, ms: null, age: null, n: 0, rate: [], cv: null, y: null, roll: 0,
};
// "network": the real thing. "ideal": the simulator's own list of what stands
// there, with a little noise (simulator only).
const obstKind = () => (S.demo && S.settings.obst_detector === "ideal" ? "ideal" : S.settings.obst_detector === "off" ? "off" : "network");
const obstOn = () => (obstKind() === "network" ? OBST.last && now() - OBST.last.at < 2 : fresh("OBS", 5));
function obstAsk(way, msg, move = [], limit = 1500) {
  return new Promise((ok, no) => {
    const w = OBST.workers[way]; if (!w) { no(new Error("stopped")); return; }
    const id = ++OBST.id, stop = setTimeout(() => { OBST.wait.delete(id); no(new Error("no answer in time")); }, limit);
    OBST.wait.set(id, (d) => { clearTimeout(stop); d.error ? no(new Error(d.error)) : ok(d); });
    try { w.postMessage({ id, way, ...msg }, move); } catch (e) { clearTimeout(stop); OBST.wait.delete(id); no(e); }
  });
}
function obstDrop(way, why) { const w = OBST.workers[way]; if (w) w.terminate(); delete OBST.workers[way]; OBST.why[way] = why; OBST.place.remove(way); }
function obstStop() { for (const w of Object.keys(OBST.workers)) obstDrop(w, ""); for (const f of [...OBST.wait.values()]) f({ error: "stopped" }); OBST.wait.clear(); OBST.state = "off"; OBST.busy = false; }
// Every processor there is gets its own copy of the network and is timed
// before it is used in flight; what is far too slow is not used at all.
async function obstStart() {
  if (OBST.state !== "off" && !(OBST.state === "failed" && now() > OBST.again)) return;
  OBST.state = "loading"; OBST.why = {}; const run = ++OBST.run, base = new URL("static/", document.baseURI).href;
  for (const [way, proc] of [["cpu", "CPU"], ["gpu", "GPU"], ["npu", "NPU"]]) {
    try {
      const w = OBST.workers[way] = new Worker("static/obstacleworker.js"); w.onerror = (e) => { e.preventDefault(); obstDrop(way, String(e.message || "stopped")); };
      w.onmessage = (e) => { const f = OBST.wait.get(e.data.id); if (f) { OBST.wait.delete(e.data.id); f(e.data); } };
      const d = await obstAsk(way, { open: way, base, soft: OBST.soft }, [], 60000); if (run !== OBST.run) return;
      if (d.ok !== true) { obstDrop(way, d.ok); continue; }
      if (d.ms > 900 && way !== "cpu") { obstDrop(way, `too slow: ${Math.round(d.ms)} ms a picture`); continue; }
      OBST.threads = d.threads; OBST.place.add(way, proc); for (let i = 0; i < 2; i++) OBST.place.note(way, d.ms + 20, now()); OBST.state = "ready";
    } catch (e) { if (run !== OBST.run) return; obstDrop(way, String((e && e.message) || e)); }
  }
  if (!OBST.place.ways.length) { OBST.state = "failed"; OBST.again = now() + 20; }
}
// The camera's picture as it is now, without anything drawn on it, and when it
// was taken on the plane's clock (ms)
function obstPicture() {
  if (S.demo) {
    if (!sim || !sim.opts.detector || sim.opts.fail.link || !(sim.pi && sim.pi.runSince != null)) return null;
    if (!OBST.cv) { OBST.cv = document.createElement("canvas"); OBST.cv.width = 512; OBST.cv.height = 288; }
    drawSimPicture(OBST.cv); return { src: OBST.cv, t: sim.t * 1000, hfov: sim.camera().hfov };
  }
  if (!S.camera || S.camera.status !== "streaming") return null;
  const src = document.querySelector("[data-camview] canvas.h264, [data-camview] img"); if (!src || !(src.naturalWidth || src.width)) return null;
  const t = planeClock(); return t == null ? null : { src, t: t - (+S.settings.camera_delay_s || 0) * 1000, hfov: +S.settings.camera_hfov || 90 };
}
async function obstStep() {
  const t = now(); if (S.demo && sim) sim.opts.ownObs = obstKind() === "ideal";
  if (obstKind() !== "network") { if (OBST.state !== "off") { OBST.run++; obstStop(); } OBST.raw = []; return; }
  if (!OBST.poses) { OBST.poses = new Obstacles.Poses(); OBST.tracks = new Obstacles.Tracker(); }
  if (t > 4) obstStart();                                  // before the flight: loading takes seconds
  const sys = msg("SYS"); if (!(sys && (sys.armed || S.obstTry))) { OBST.raw = []; return; }   // on the ground, disarmed: nothing to avoid
  if (!OBST.place.ways.length || OBST.busy || t < OBST.next) return;
  const pic = obstPicture(); if (!pic) return;
  const at0 = OBST.poses.at(pic.t); if (!at0) return;
  OBST.busy = true; OBST.since = performance.now(); let way = null; const run = OBST.run;
  try {
    const bmp = await createImageBitmap(pic.src, { resizeWidth: 512, resizeHeight: 288, resizeQuality: "medium" });
    if (S.mode === "dev" && curTab === "camera") { const c = OBST.shot || (OBST.shot = Object.assign(document.createElement("canvas"), { width: 256, height: 144 })), x = c.getContext("2d"); x.setTransform(1, 0, 0, 1, 0, 0); x.fillStyle = "#737373"; x.fillRect(0, 0, 256, 144); x.translate(128, 72); x.rotate(at0.roll); x.drawImage(bmp, -128, -72, 256, 144); }
    way = OBST.place.pick(t); if (!way) throw new Error("no processor");
    const d = await obstAsk(way, { pic: bmp, roll: at0.roll }, [bmp]), ms = performance.now() - OBST.since; if (run !== OBST.run) return;
    OBST.place.note(way, ms, now()); OBST.place.way(way).fails = 0; OBST.ms = OBST.ms == null ? ms : 0.8 * OBST.ms + 0.2 * ms;
    const pos = OBST.poses.at(pic.t) || at0;                // by now the telemetry around the picture has come
    const cr = Math.cos(at0.roll), sr = Math.sin(at0.roll);
    const blank = (u, v) => { const x = u + 0.5 - 64, y = v + 0.5 - 36; return Math.abs(x * cr + y * sr) > 63 || Math.abs(-x * sr + y * cr) > 35.3; };   // corners the turned picture leaves empty
    OBST.raw = pos.h > 1 ? Obstacles.find(d.y, { roll: pos.roll - at0.roll, pitch: pos.pitch, h: pos.h, hfov: pic.hfov, blank }) : [];
    OBST.tracks.see(OBST.raw, pos, pic.t / 1000); OBST.y = d.y; OBST.roll = at0.roll;
    OBST.last = { at: now(), t: pic.t, way, ms, parts: d.ms }; OBST.age = Math.max(0, planeClock() - pic.t); OBST.n++; OBST.rate.push(now()); while (OBST.rate[0] < now() - 3) OBST.rate.shift();
    // never more than 60 % of the time on it, at most 8 a second
    OBST.next = t + Math.max(0.125, ms / 600);
  } catch (e) {
    // Another processor takes over at once; one that fails twice in a row is
    // out. The only one there is gets three tries, then a new start.
    const w = way && run === OBST.run && OBST.place.way(way);
    if (w) {
      const only = OBST.place.ways.length === 1; w.fails = (w.fails || 0) + 1; if (!only) OBST.place.failed(way, now());
      if (w.fails > (only ? 2 : 1)) { obstDrop(way, e.message); if (only) { OBST.state = "failed"; OBST.again = now() + 1; } }
    }
    OBST.next = 0;
  } finally { OBST.busy = false; }
}
// Where they are now, for the planner and the screen
function obstDetections() {
  if (obstKind() !== "network" || !OBST.tracks || !OBST.last || now() - OBST.last.at > 2.5) return null;
  const t = planeClock(), pos = t == null ? null : OBST.poses.at(t); return pos ? OBST.tracks.now(pos, t / 1000, /^(APPRCH|FLARE|EMLAND)$/.test((msg("SYS") || {}).phase)).map((d) => ({ ...d, t_ms: t, seen: now() })) : null;
}
