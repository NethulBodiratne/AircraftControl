/* Where work is done on the ground station's computer. A task can be done in
 * several ways (another CPU core, the GPU, a video chip, an NPU: whatever this
 * computer turns out to have). Nothing is assumed about which is faster: each
 * way is timed on the real work, and the quickest one *now* gets the next job.
 *
 *   load     what else keeps a processor busy shows in a small fixed job run on
 *            it just before: {times, plus}, everything there takes `times` as
 *            long and waits `plus` ms first. Kept apart from the time of the
 *            work itself, so that a way not used lately can still be judged.
 *   crowding a processor our own tasks keep busy for more than FULL of the time
 *            gets no more work while another way is in time.
 *   change   only for a clear gain, so that it does not flip to and fro.
 *   retry    a way not used for a while is timed again, unless it is loaded.
 *
 *
 * Jobs differ in size: times are kept per unit of work (size, 1 = all alike).
 * No dependencies; also runs in node (tests/test_placer.js).
 */
"use strict";
(function () {
  const NONE = { times: 1, plus: 0 }, FULL = 0.6, GAIN = 0.8, RETRY = 60, AGAIN = 30, SPAN = 5;
  const ledger = {};                                       // processor -> [[end s, ms], ...]: all our tasks on it
  class Placer {
    // deadline: ms a job may take; every: ms between jobs (for the crowding)
    constructor(o) { this.o = Object.assign({ deadline: 1000, every: 1000, retry: RETRY }, o); this.size = 1; this.ways = []; this.cur = null; this.changes = 0; this.why = ""; }
    add(id, proc) { this.ways.push({ id, proc, base: null, n: 0, at: -1e9, last: null, load: NONE, bad: -1e9 }); return this; }
    way(id) { return this.ways.find((w) => w.id === id); }
    remove(id) { this.ways = this.ways.filter((w) => w.id !== id); if (this.cur === id) this.cur = null; }
    expect(w) { return w.base == null ? null : w.base * this.size * w.load.times + w.load.plus; }
    loaded(w, best) { return w.load.times > 2 || w.load.plus > Math.max(5, 2 * this.expect(best)); }
    // Would this job crowd its processor?
    crowded(w, t) { return Placer.share(w.proc, t) + (this.cur === w.id ? 0 : (this.expect(w) || 0) / this.o.every) > FULL; }
    // The way for the next job; t in seconds, loads: {id: load} as just measured
    pick(t, loads = {}, size = 1) {
    this.size = size;
      for (const w of this.ways) if (loads[w.id]) w.load = loads[w.id];
      const ok = this.ways.filter((w) => t - w.bad > AGAIN); if (!ok.length) return null;
      const fresh = ok.find((w) => w.n < 2);                // the first time is slow (starting up): twice
      if (fresh) return this._to(fresh, "being timed");
      const cost = (w) => this.expect(w) + (this.crowded(w, t) && ok.some((q) => q !== w && !this.crowded(q, t) && this.expect(q) < this.o.deadline) ? 1e6 : 0);
      const best = ok.reduce((a, b) => (cost(b) < cost(a) ? b : a)), cur = ok.find((w) => w.id === this.cur);
      const old = ok.find((w) => w !== best && t - w.at > this.o.retry && !this.loaded(w, best) && !this.crowded(w, t));
      if (old) return this._to(old, "being timed again", cur ? cur.id : best.id);
      const back = this.back && ok.find((w) => w.id === this.back); this.back = null;
      const from = back || cur;
      if (from && from !== best && !(cost(best) < GAIN * cost(from))) return this._to(from, "");
      return this._to(best, from && from !== best ? "faster now" : "");
    }
    _to(w, why, back = null) { if (back && back !== w.id) this.back = back; if (this.cur !== w.id) { if (this.cur) this.changes++; this.cur = w.id; } this.why = why; return w.id; }
    // A job took ms (from handing it over to having the answer), and kept the
    // processor busy for as much of it
    note(id, ms, t, size = 1, busy = ms) {
      const w = this.way(id); if (!w) return;
      const base = Math.max(0.01, (ms - w.load.plus) / w.load.times) / size;
      w.base = w.n < 2 ? base : 0.6 * w.base + 0.4 * base; w.n++; w.at = t; w.last = ms; Placer.did(w.proc, busy, t);
    }
    failed(id, t) { const w = this.way(id); if (w) { w.bad = t; if (this.cur === id) this.cur = null; } }
    static did(proc, ms, t) { const l = (ledger[proc] = ledger[proc] || []); l.push([t, ms]); while (l.length && l[0][0] < t - SPAN) l.shift(); }
    static share(proc, t) { return (ledger[proc] || []).reduce((s, [q, ms]) => s + (q > t - SPAN && q <= t ? ms : 0), 0) / (1000 * SPAN); }
  }
  globalThis.Placer = Placer;
})();
