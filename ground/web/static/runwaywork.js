/* The search for the original runway, handed to whichever processor of this
 * computer does it soonest (placer.js, runwayworker.js). Without workers the
 * page does it itself, in slices (Session.step in runway.js).
 */
"use strict";
const RWORK = { worker: null, dead: false, fails: 0, again: 0, wait: new Map(), id: 0, key: 0, sent: null, refs: new WeakMap(), low: {}, last: null, since: 0, soft: false,
  place: new Placer({ deadline: 4000, every: 4000 }) };
function rworkAsk(msg, transfer = []) {
  return new Promise((ok, no) => {
    const id = ++RWORK.id, stop = setTimeout(() => { RWORK.wait.delete(id); no(new Error("no answer")); }, 8000);
    RWORK.wait.set(id, (d) => { clearTimeout(stop); d.error ? no(new Error(d.error)) : ok(d); });
    try { RWORK.worker.postMessage({ id, ...msg }, transfer); } catch (e) { clearTimeout(stop); RWORK.wait.delete(id); no(e); }
  });
}
// Something went wrong with the worker: a new one in a while, and after three
// times the page does the work for good.
function rworkStop() {
  if (RWORK.worker) RWORK.worker.terminate(); RWORK.worker = null; RWORK.sent = null; RWORK.place.ways = []; RWORK.dead = ++RWORK.fails >= 3; RWORK.again = now() + 10;
  for (const f of [...RWORK.wait.values()]) f({ error: "worker stopped" }); RWORK.wait.clear();
}
function rworkStart() {
  if (RWORK.worker || RWORK.dead || now() < RWORK.again) return;
  const off = rworkStop;
  try {
    RWORK.worker = new Worker("static/runwayworker.js"); RWORK.worker.onerror = off;
    RWORK.worker.onmessage = (e) => { const f = RWORK.wait.get(e.data.id); if (f) { RWORK.wait.delete(e.data.id); f(e.data); } };
    rworkAsk({ open: true, soft: RWORK.soft }).then((d) => { RWORK.place.add("cpu", "CPU"); if (d.gpu) RWORK.place.add("gpu", "GPU"); }, off);
  } catch (e) { off(); }
}
// How loaded each processor is: the small job now against its best time so far
async function rworkLoads() {
  const d = await rworkAsk({ probe: true }), low = RWORK.low, best = (k) => (low[k] = Math.min(low[k] ?? 1e9, d[k])), out = {};
  out.cpu = { times: Math.max(1, d.cpu / best("cpu")), plus: 0 };
  if (d.gpu != null) out.gpu = { times: 1, plus: Math.max(0, d.gpu - best("gpu")) };
  return out;
}
// How much there is to do: places tried x points compared, and the preparation
function rworkSize(pts, want) { const n = pts.length / 3, w = RunwayFinder.window2(want) + 1; return 1 + (7 * w * w * n / RunwayFinder.thinned(pts) + 175 * n / 3) / 5e6; }
async function rworkSearch(pts, live, want) {
  const P = RWORK.place, size = rworkSize(pts, want), since = performance.now(); RWORK.since = since;
  try { return await rworkGo(P, size, pts, live, want); } finally { RWORK.since = 0; }
}
async function rworkGo(P, size, pts, live, want) {
  const loads = await rworkLoads(), way = P.pick(now(), loads, size); if (!way) { rworkStop(); throw new Error("no processor"); }
  if (!RWORK.refs.has(pts)) RWORK.refs.set(pts, ++RWORK.key);
  const key = RWORK.refs.get(pts), send = RWORK.sent === key ? null : Float32Array.from(pts), t = performance.now(); RWORK.sent = key;
  try {
    const d = await rworkAsk({ way, key, pts: send, w: live.w, v: live.v, n: live.n, want }, [live.w.buffer, live.v.buffer]);
    const ms = performance.now() - t; P.note(way, ms, now(), size); RWORK.last = { way, ms, at: now() }; return d.r;
  } catch (e) { P.failed(way, now()); RWORK.sent = null; throw e; }
}
// For Session.opts.search: null = the page does it
const rworkReady = () => (rworkStart(), RWORK.worker && RWORK.place.ways.length ? rworkSearch : null);
