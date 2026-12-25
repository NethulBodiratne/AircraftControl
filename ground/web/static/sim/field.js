/* Simulated flying fields: ground shape, surfaces and everything standing on
 * them. Preloaded ones and random ones; a random field is made from a number,
 * the same number always gives the same field. Metres north / east of the
 * runway's take-off point, heights in metres above it.
 *
 * Kept clear on purpose: the runway strip and its ends, and the circuit side
 * (east, where the plane flies its pattern low): only low things and gentle
 * ground there. That is how a pilot would choose a field; elsewhere anything
 * can stand.
 */
"use strict";
(function () {
  // Rolling resistance, sideways grip of the main wheels and of the tail wheel.
  // Rolling: full-size figures are 0.02 on dry pavement, 0.04-0.06 on short and
  // 0.08-0.12 on long or wet grass (ERAU, Introduction to Aerospace Flight
  // Vehicles, ch. 52); 20 mm wheels roll worse, so about 1.5-2 times that.
  // Grip: estimates. A small tail wheel digs into grass sideways, not into
  // asphalt. Measure the real wheels (docs/simulation.md). sim/sil.py has the
  // same table.
  const SURFACES = {
    asphalt: { name: "Asphalt", roll: 0.03, side: 0.7, tail: 0.8 },
    concrete: { name: "Concrete", roll: 0.025, side: 0.75, tail: 0.85 },
    short: { name: "Short grass", roll: 0.10, side: 0.6, tail: 1.2 },
    long: { name: "Long grass", roll: 0.20, side: 0.5, tail: 1.2 },
    dirt: { name: "Bare soil", roll: 0.08, side: 0.55, tail: 1.0 },
    water: { name: "Water", roll: 1.5, side: 1.5, tail: 1.5 },
  };
  const wetOf = (s) => (s.name === "Water" ? s : s.tail > 0.9 ? { ...s, roll: s.roll * 1.3, side: s.side * 0.65, tail: s.tail * 0.75 } : { ...s, roll: s.roll * 1.15, side: s.side * 0.65, tail: s.tail * 0.65 });
  const KINDS = ["grass", "runway", "road", "path", "water", "crop"];
  const STRIP = { n0: -60, n1: 130, half: 8 };
  const GRID = 6, HALF = 540, M = (2 * HALF) / GRID + 1;       // height grid

  function rng(seed) { let a = (seed * 2654435761 + 12345) >>> 0; return () => { a = (a + 0x6D2B79F5) >>> 0; let t = a; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; }; }
  const smooth = (x) => { x = Math.max(0, Math.min(1, x)); return x * x * (3 - 2 * x); };
  // 0 where the ground must be flat (runway and its ends), 1 far from it
  const away = (n, e) => { const dn = Math.max(STRIP.n0 - 50 - n, n - STRIP.n1 - 50, 0), de = Math.max(Math.abs(e) - 25, 0); return smooth(Math.hypot(dn, de) / 120); };
  // How high the ground may swing there: little on the circuit side
  const room = (n, e) => { const w = Math.max(smooth((-55 - e) / 90), smooth((e - 215) / 110), smooth((Math.abs(n + 45) - 430) / 60)); return 0.16 + 0.84 * w; };

  // Where may a thing of height h and half-size r stand?
  function allowed(n, e, r, h, tower) {
    if (Math.abs(e) < STRIP.half + 6 + r && n > STRIP.n0 - 15 - r && n < STRIP.n1 + 15 + r) return false;                 // the runway
    if (tower && Math.hypot(n - tower[0], e - tower[1]) < r + 6) return false;
    if (h > 2.6) {
      if (Math.abs(e) < 32 + r && n > STRIP.n0 - 330 && n < STRIP.n1 + 260) return false;                                   // approach and climb-out
      if (e > -40 - r && e < 235 + r && n > -470 && n < 380) return false;                                                 // the circuit
    }
    return Math.abs(n) < HALF - 20 && Math.abs(e) < HALF - 20;
  }

  class Field {
    constructor(spec) {
      Object.assign(this, { id: "", name: "", seed: 0, objects: [], walls: [], roads: [], patches: [], hills: 0, tower: [-35, 30], strip: STRIP }, spec);   // strip: the runway; STRIP is the ground kept clear for it
      this.h = null;
      if (this.hills > 0) this._ground();
      for (const o of this.objects) o.z = this.height(o.n, o.e);
    }
    _ground() {
      const R = rng(this.seed + 77), w = Array.from({ length: 9 }, (_, i) => { const L = i < 4 ? 260 + 260 * R() : 90 + 120 * R(), a = 2 * Math.PI * R(); return [Math.cos(a) / L * 2 * Math.PI, Math.sin(a) / L * 2 * Math.PI, 2 * Math.PI * R(), i < 4 ? 1 : 0.25]; });
      const tot = w.reduce((a, q) => a + q[3], 0), h = new Float32Array(M * M);
      for (let i = 0; i < M; i++) for (let j = 0; j < M; j++) {
        const n = i * GRID - HALF, e = j * GRID - HALF; let v = 0; for (const q of w) v += q[3] * Math.sin(q[0] * n + q[1] * e + q[2]);
        v = this.hills * 1.6 * v / tot * away(n, e) * room(n, e);
        for (const p of this.patches) if (p.kind === "pond") { const d = Math.hypot((n - p.n) / p.rn, (e - p.e) / p.re); v = v * smooth((d - 1) / 0.8) + (p.z || 0) * (1 - smooth((d - 1) / 0.8)); }
        h[i * M + j] = v;
      }
      this.h = h;
    }
    // Ground height, m
    height(n, e) {
      if (!this.h) return 0;
      const x = (n + HALF) / GRID, y = (e + HALF) / GRID; if (!(x >= 0 && y >= 0 && x < M - 1 && y < M - 1)) return 0;
      const i = x | 0, j = y | 0, u = x - i, v = y - j, k = i * M + j, h = this.h;
      return (h[k] * (1 - v) + h[k + 1] * v) * (1 - u) + (h[k + M] * (1 - v) + h[k + M + 1] * v) * u;
    }
    // {n, e}: height gained per metre north, east
    slope(n, e) { return this.h ? { n: (this.height(n + 1, e) - this.height(n - 1, e)) / 2, e: (this.height(n, e + 1) - this.height(n, e - 1)) / 2 } : { n: 0, e: 0 }; }
    // What the ground is: runway, road, path, water, crop, grass (from a 1.5 m grid)
    kind(n, e) {
      if (!this.k) {
        const K = this.K = Math.round(2 * HALF / 1.5); this.k = new Uint8Array(K * K);
        if (this.roads.length || this.patches.length) for (let i = 0; i < K; i++) for (let j = 0; j < K; j++) this.k[i * K + j] = KINDS.indexOf(this._kind((i + 0.5) * 1.5 - HALF, (j + 0.5) * 1.5 - HALF));
      }
      { const q = this.strip; if (n >= q.n0 && n <= q.n1 && Math.abs(e) <= q.half) return "runway"; }
      const i = Math.floor((n + HALF) / 1.5), j = Math.floor((e + HALF) / 1.5);
      return i < 0 || j < 0 || i >= this.K || j >= this.K ? "grass" : KINDS[this.k[i * this.K + j]];
    }
    _kind(n, e) {
      for (const r of this.roads) { const dn = r.n2 - r.n1, de = r.e2 - r.e1, L = dn * dn + de * de, u = Math.max(0, Math.min(1, ((n - r.n1) * dn + (e - r.e1) * de) / L)); if (Math.hypot(n - r.n1 - u * dn, e - r.e1 - u * de) < r.w / 2) return r.kind; }
      for (const p of this.patches) {
        const c = Math.cos(p.rot || 0), s = Math.sin(p.rot || 0), x = (n - p.n) * c + (e - p.e) * s, y = -(n - p.n) * s + (e - p.e) * c;
        if (p.kind === "pond" ? (x / p.rn) ** 2 + (y / p.re) ** 2 < 1 : Math.abs(x) < p.rn && Math.abs(y) < p.re) return p.kind === "pond" ? "water" : "crop";
      }
      return "grass";
    }
    surface(n, e, o) {
      const k = this.kind(n, e), s = SURFACES[k === "runway" ? o.runwaySurface || "asphalt" : k === "road" ? "asphalt" : k === "path" ? "dirt" : k === "water" ? "water" : k === "crop" ? "long" : o.grass || "short"];
      return o.wet ? wetOf(s) : s;
    }
    // Hedges, fences and walls as round obstacles for the collision test and the detector
    solids() {
      if (!this._solids) {
        this._solids = this.objects.slice();
        for (const w of this.walls) { const L = Math.hypot(w.n2 - w.n1, w.e2 - w.e1), k = Math.max(1, Math.ceil(L / 6)); for (let i = 0; i < k; i++) { const u = (i + 0.5) / k, n = w.n1 + u * (w.n2 - w.n1), e = w.e1 + u * (w.e2 - w.e1); this._solids.push({ n, e, z: this.height(n, e), h: w.h, r: L / k / 2, cls: w.cls }); } }
      }
      return this._solids;
    }
  }

  // ---- making one ------------------------------------------------------------
  // mix: how much of each (0..1): woods, trees, houses, barns, hedges, fences,
  // poles, roads, paths, ponds, crops; hills in metres.
  function make(seed, name, mix, tower) {
    const R = rng(seed), many = (x, k) => Math.round(x * k * (0.6 + 0.8 * R())), objects = [], walls = [], roads = [], patches = [];
    const spot = (r, h, far = 0) => { for (let i = 0; i < 60; i++) { const n = (R() - 0.45) * 900, e = (R() - 0.5) * 800; if (Math.hypot(n, e) > far && allowed(n, e, r, h, tower) && !objects.some((o) => Math.hypot(o.n - n, o.e - e) < o.r + r + 3)) return [n, e]; } return null; };
    const dry = (n, e, r) => !patches.some((p) => p.kind === "pond" && Math.hypot(n - p.n, e - p.e) < Math.max(p.rn, p.re) + r) && !roads.some((q) => { const dn = q.n2 - q.n1, de = q.e2 - q.e1, u = Math.max(0, Math.min(1, ((n - q.n1) * dn + (e - q.e1) * de) / (dn * dn + de * de))); return Math.hypot(n - q.n1 - u * dn, e - q.e1 - u * de) < q.w / 2 + r; });
    const put = (r, h, cls, extra = {}) => { const p = spot(r, h); if (p && dry(p[0], p[1], r)) objects.push({ n: p[0], e: p[1], h, r, cls, ...extra }); return p; };
    // flat things first: they decide where the rest goes
    for (let i = 0; i < many(mix.roads || 0, 2); i++) {          // roads cross the field beyond the runway's ends or beside it
      const along = R() < 0.5, off = (along ? (R() < 0.6 ? 1 : -1) * (30 + 190 * R()) : R() < 0.5 ? STRIP.n1 + 45 + 160 * R() : STRIP.n0 - 45 - 160 * R()), t = (R() - 0.5) * 0.25;
      roads.push(along ? { n1: -500, e1: off - 500 * t, n2: 500, e2: off + 500 * t, w: 5 + 3 * R(), kind: "road" } : { n1: off - 500 * t, e1: -500, n2: off + 500 * t, e2: 500, w: 5 + 3 * R(), kind: "road" });
    }
    for (let i = 0; i < many(mix.paths || 0, 4); i++) { let n = (R() - 0.5) * 600, e = (R() < 0.5 ? -1 : 1) * (20 + 200 * R()), a = R() * 6.28; for (let k = 0; k < 6; k++) { const n2 = n + 55 * Math.cos(a), e2 = e + 55 * Math.sin(a); if (!(Math.abs(e2) < 12 && n2 > STRIP.n0 - 5 && n2 < STRIP.n1 + 5)) roads.push({ n1: n, e1: e, n2, e2, w: 2, kind: "path" }); n = n2; e = e2; a += (R() - 0.5) * 0.9; } }
    for (let i = 0; i < many(mix.crops || 0, 9); i++) { const rn = 30 + 55 * R(), re = 25 + 45 * R(), n = (R() - 0.5) * 900, e = (R() < 0.5 ? -1 : 1) * (STRIP.half + 14 + re * 1.1 + 330 * R()); patches.push({ kind: "crop", n, e, rn, re, rot: (R() - 0.5) * 0.3, shade: -16 + 34 * R(), rows: R() < 0.5 ? 2.5 + 2 * R() : 0 }); }
    for (let i = 0; i < many(mix.ponds || 0, 2); i++) { const r = 14 + 30 * R(), n = (R() - 0.5) * 700, e = (R() < 0.5 ? -1 : 1) * (45 + r + 230 * R()); if (Math.hypot(n - tower[0], e - tower[1]) > r + 25) patches.unshift({ kind: "pond", n, e, rn: r, re: r * (0.6 + 0.6 * R()), z: 0 }); }
    for (let i = 0; i < many(mix.woods || 0, 10); i++) { const p = spot(26, 14); if (!p) continue; const k = 5 + 6 * R() | 0; for (let j = 0; j < k; j++) { const a = R() * 6.28, d = 24 * Math.sqrt(R()), n = p[0] + d * Math.cos(a), e = p[1] + d * Math.sin(a), h = 9 + 9 * R(); if (allowed(n, e, 5, h, tower) && dry(n, e, 3)) objects.push({ n, e, h, r: 3.5 + 2.5 * R(), cls: "tree" }); } }
    for (let i = 0; i < many(mix.trees || 0, 32); i++) put(2.5 + 2.5 * R(), 6 + 11 * R(), "tree");
    for (let i = 0; i < many(mix.houses || 0, 20); i++) put(5 + 2.5 * R(), 5 + 3.5 * R(), "building", { shade: R() });
    for (let i = 0; i < many(mix.barns || 0, 5); i++) put(9 + 4 * R(), 7 + 3 * R(), "building", { shade: R() });
    for (const q of roads.filter((x) => x.kind === "road")) if (R() < (mix.poles || 0)) { const L = Math.hypot(q.n2 - q.n1, q.e2 - q.e1), s = (R() < 0.5 ? -1 : 1) * (q.w / 2 + 2); for (let d = 20; d < L; d += 45) { const n = q.n1 + d / L * (q.n2 - q.n1) - s * (q.e2 - q.e1) / L, e = q.e1 + d / L * (q.e2 - q.e1) + s * (q.n2 - q.n1) / L; if (allowed(n, e, 0.3, 8, tower)) objects.push({ n, e, h: 8, r: 0.25, cls: "pole" }); } }
    const line = (cls, h, k) => { for (let i = 0; i < k; i++) { const n = (R() - 0.5) * 800, e = (R() < 0.5 ? -1 : 1) * (30 + 300 * R()), a = R() < 0.5 ? 0 : 1.571, L = 40 + 110 * R(), n2 = n + L * Math.cos(a), e2 = e + L * Math.sin(a); let ok = true; for (let u = 0; u <= 1; u += 0.05) ok = ok && allowed(n + u * (n2 - n), e + u * (e2 - e), 1, h, tower) && dry(n + u * (n2 - n), e + u * (e2 - e), 1); if (ok) walls.push({ n1: n, e1: e, n2, e2, h, cls }); } };
    line("hedge", 1.8, many(mix.hedges || 0, 9)); line("fence", 1.2, many(mix.fences || 0, 7));
    return new Field({ id: "", name, seed, objects, walls, roads, patches, hills: mix.hills || 0, tower });
  }

  const CLASSIC = [
    { n: 40, e: -45, h: 14, r: 4, cls: "tree" }, { n: 110, e: -60, h: 18, r: 5, cls: "tree" }, { n: 190, e: -50, h: 15, r: 4, cls: "tree" }, { n: -60, e: -70, h: 16, r: 5, cls: "tree" },
    { n: -20, e: -110, h: 12, r: 9, cls: "building" }, { n: 420, e: 40, h: 18, r: 5, cls: "tree" }, { n: -330, e: 50, h: 10, r: 10, cls: "building" }, { n: 250, e: -90, h: 13, r: 4, cls: "tree" }];
  // Preloaded: fixed numbers, a character each
  const PRESETS = {
    classic: ["Simple field (flat, eight obstacles)", null],
    park: ["Large park", 11, { trees: 1.4, woods: 0.6, paths: 1.2, ponds: 0.8, houses: 0.3, hedges: 0.3, hills: 3 }],
    farm: ["Farmland", 23, { crops: 1.3, hedges: 1.2, fences: 1, barns: 1, trees: 0.4, roads: 0.7, poles: 1, hills: 2 }],
    suburb: ["Edge of a suburb", 35, { houses: 2.2, roads: 1.5, poles: 1, trees: 0.8, fences: 1, paths: 0.5, hills: 1.5 }],
    lake: ["Lakeside", 47, { ponds: 2.6, woods: 0.8, trees: 0.8, paths: 0.8, houses: 0.4, hills: 4 }],
    hills: ["Hill country", 59, { woods: 1, trees: 0.8, crops: 0.6, fences: 0.7, barns: 0.5, paths: 0.5, hills: 11 }],
  };
  function build(which, seed, tower = [-35, 30]) {
    if (which === "none") return new Field({ id: which, name: "Open field, nothing on it", tower });
    if (which === "classic" || which === "field" || which === "path") return new Field({ id: which, name: PRESETS.classic[0], tower, objects: CLASSIC.map((o) => ({ ...o })).concat(which === "path" ? [{ n: 105, e: 2, h: 17, r: 4, cls: "tree" }] : []) });
    if (PRESETS[which]) { const f = make(PRESETS[which][1], PRESETS[which][0], PRESETS[which][2], tower); f.id = which; return f; }
    const R = rng(seed + 9001), x = (p, k) => (R() < p ? k * (0.3 + R()) : 0);
    const f = make(seed, `Random field no. ${seed}`, { woods: x(0.7, 1), trees: 0.3 + R(), houses: x(0.5, 1.2), barns: x(0.4, 1), hedges: x(0.6, 1), fences: x(0.6, 1), roads: x(0.6, 1), poles: x(0.6, 1), paths: x(0.6, 1), ponds: x(0.5, 1.2), crops: x(0.6, 1), hills: x(0.75, 8) }, tower);
    f.id = "random"; return f;
  }
  window.Fields = { build, PRESETS, SURFACES, STRIP, Field, TOWER_H: 2 };
})();
