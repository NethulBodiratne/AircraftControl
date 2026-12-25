/* Runway recognition for consecutive flights (docs/ground-station.md, "The
 * original runway"). The plane starts every flight cold; the ground station
 * remembers one thing for the session: the runway of the first take-off.
 *
 *   on the ground  what the camera sees from the runway (the skyline strip)
 *                  against what it sees now: on it, not on it, or unsure
 *   in the air     a picture of the ground from above, built up from the video
 *                  (Mosaic), matched with the one kept from an earlier flight,
 *                  or searched for a strip: where the runway is, to a few metres
 *
 * Pictures are {w, h, data} greyscale; attitudes and headings in radians;
 * positions in metres north / east. No dependencies; also runs in node.
 */
"use strict";
(function () {
  const self = globalThis;             // a page, a worker or node
  const D2R = Math.PI / 180;
  const wrap = (a) => a - 2 * Math.PI * Math.round(a / (2 * Math.PI));
  // Camera axes (forward, right, down) in north/east/down
  function axes(roll, pitch, yaw) {
    const cr = Math.cos(roll), sr = Math.sin(roll), cp = Math.cos(pitch), sp = Math.sin(pitch), cy = Math.cos(yaw), sy = Math.sin(yaw);
    return [[cp * cy, cp * sy, -sp], [sr * sp * cy - cr * sy, sr * sp * sy + cr * cy, sr * cp], [cr * sp * cy + sr * sy, cr * sp * sy - sr * cy, cr * cp]];
  }
  // Grey value where direction d (north, east, down) falls; NaN outside
  function sample(img, A, f, dn, de, dd) {
    const x = dn * A[0][0] + de * A[0][1] + dd * A[0][2]; if (x < 0.05) return NaN;
    const u = img.w / 2 + f * (dn * A[1][0] + de * A[1][1] + dd * A[1][2]) / x - 0.5, v = img.h / 2 + f * (dn * A[2][0] + de * A[2][1] + dd * A[2][2]) / x - 0.5;
    const i = Math.floor(u), j = Math.floor(v); if (i < 0 || j < 0 || i >= img.w - 1 || j >= img.h - 1) return NaN;
    const a = u - i, b = v - j, k = j * img.w + i, D = img.data;
    return (D[k] * (1 - a) + D[k + 1] * a) * (1 - b) + (D[k + img.w] * (1 - a) + D[k + img.w + 1] * a) * b;
  }
  const focal = (img, hfovDeg) => (img.w / 2) / Math.tan(hfovDeg / 2 * D2R);

  // ---- on the ground: the skyline strip -----------------------------------
  // For each compass direction the height of the edge between ground and sky
  // (degrees above the horizon): trees and buildings. Brightness hardly
  // matters, only where the sky begins.
  const AZ = 0.5;                                    // deg a column
  function skyline(img, att, hfovDeg) {
    const A = axes(att.roll, att.pitch, att.yaw), f = focal(img, hfovDeg), half = Math.floor((hfovDeg / 2 - 3) / AZ), top = [];
    // the sky: the brightest tenth
    const srt = Array.from(img.data).filter((_, i) => i % 7 === 0).sort((a, b) => a - b), sky = srt[Math.floor(0.9 * srt.length)], gnd = srt[Math.floor(0.2 * srt.length)], thr = gnd + 0.6 * (sky - gnd);
    for (let k = -half; k <= half; k++) {
      const az = att.yaw + k * AZ * D2R; let e = NaN, was = NaN;
      for (let el = 24; el >= -3; el -= 0.25) {       // from the sky down
        const v = sample(img, A, f, Math.cos(az), Math.sin(az), -Math.tan(el * D2R)); if (Number.isNaN(v)) continue;
        if (v < thr) { e = Number.isNaN(was) ? el : el + 0.25 * (thr - v) / Math.max(1, was - v); break; }
        was = v;
      }
      top.push(e);
    }
    return { yaw: att.yaw, half, top, contrast: sky - gnd };
  }
  // Several pictures of a plane standing still (skylines): the middle value
  function mergeSkylines(list) {
    const mid = (v) => { v = v.filter((q) => !Number.isNaN(q)).sort((a, b) => a - b); return v.length > list.length / 2 ? v[v.length >> 1] : NaN; };
    const f = list[0], top = f.top.map((_, i) => mid(list.map((l) => l.top[i])));
    return { yaw: f.yaw, half: f.half, top, contrast: mid(list.map((l) => l.contrast)) };
  }
  // Compares two skylines: one slide (heading error) and one tilt (pitch and
  // roll error) for the whole strip. Standing in the same place that fits
  // everywhere; from elsewhere near things have slid more than far ones.
  // relief: how much sticks out of the reference; misfit: how much of that is
  // still there after the best fit (0 the same place, about 1 no match).
  function compareSkylines(ref, cur) {
    if (Math.min(ref.contrast, cur.contrast) < 25) return { why: "the picture is too dark or flat", n: 0 };
    const off = Math.round(wrap(cur.yaw - ref.yaw) / D2R / AZ);
    let best = null;
    for (let d = -16; d <= 16; d++) {                 // +-8 deg
      const x = [], y = [], r = [];
      for (let k = -ref.half; k <= ref.half; k++) {
        const a = ref.top[k + ref.half], b = cur.top[k + d - off + cur.half];
        if (b === undefined || Number.isNaN(a) || Number.isNaN(b)) continue;
        x.push(k); y.push(b - a); r.push(a);
      }
      const n = x.length; if (n < 60) continue;       // 30 deg in common
      const line = (v, w) => {                        // weighted straight line
        let s0 = 0, sx = 0, sy = 0, xx = 0, xy = 0;
        for (let i = 0; i < n; i++) { const q = w ? w[i] : 1; s0 += q; sx += q * x[i]; sy += q * v[i]; xx += q * x[i] * x[i]; xy += q * x[i] * v[i]; }
        const m = (s0 * xy - sx * sy) / Math.max(1e-6, s0 * xx - sx * sx), c = (sy - m * sx) / s0;
        return v.map((q, i) => q - c - m * x[i]);
      };
      const mabs = (v) => v.reduce((p, q) => p + Math.min(4, Math.abs(q)), 0) / n;
      let e = line(y); for (let it = 0; it < 3; it++) e = line(y, e.map((q) => 1 / (0.3 + Math.abs(q))));
      const err = mabs(e); if (!best || err < best.err) best = { err, slide: d * AZ, n, relief: mabs(line(r)) };
    }
    if (!best) return { why: "the plane points another way", n: 0 };
    best.misfit = best.err / Math.max(0.2, best.relief);
    if (best.relief < 0.5) best.why = "nothing sticks out on the horizon";
    return best;
  }
  // ---- in the air: the ground from above -----------------------------------
  // A 1 m grid round the take-off point. Each picture is laid on it with the
  // plane's own attitude, height and position; only ground seen steeply enough
  // counts (at 12 deg below the horizon 1 deg of pitch error already moves a
  // point by 40 % of the height).
  const N = 640, C = N / 2, MIN_DEP = 13 * D2R;
  class Mosaic {
    // cap: how much old pictures count at most (small: follows the newest,
    // which is what the plane's drifting position needs)
    constructor(cap) { this.cap = cap; this.w = new Float32Array(N * N); this.v = new Float32Array(N * N); this.n = 0; }
    // at: {n, e, h (m above ground), roll, pitch, yaw, sd (m, position error)}
    // skip: {n, e, r}, ground not to look at (the dongle's tower)
    add(img, at, hfovDeg, skip) {
      if (!(at.h > 2.5) || at.h > 60 || Math.abs(at.roll) > 45 * D2R) return false;
      const A = axes(at.roll, at.pitch, at.yaw), f = focal(img, hfovDeg), R = Math.min(70, at.h / Math.tan(MIN_DEP));
      const cells = [], ratio = [], q = 1 / (1 + (at.sd || 0) ** 2 / 9), i0 = Math.max(1, Math.ceil(at.n - R + C)), i1 = Math.min(N - 2, Math.floor(at.n + R + C));
      const j0 = Math.max(1, Math.ceil(at.e - R + C)), j1 = Math.min(N - 2, Math.floor(at.e + R + C));
      for (let i = i0; i <= i1; i++) for (let j = j0; j <= j1; j++) {
        const dn = i - C - at.n, de = j - C - at.e, d2 = dn * dn + de * de; if (d2 > R * R) continue;
        if (skip && Math.abs(i - C - skip.n) < skip.r && Math.abs(j - C - skip.e) < skip.r) continue;
        const v = sample(img, A, f, dn, de, at.h); if (Number.isNaN(v)) continue;
        const k = i * N + j; cells.push(k, v, q * at.h * at.h / (d2 + at.h * at.h));
        if (this.w[k] > 0.05) ratio.push(this.v[k] / Math.max(1, v));
      }
      if (cells.length < 300) return false;
      // same brightness as what is already there (the camera sets its own exposure)
      let g; if (ratio.length > 150) { ratio.sort((a, b) => a - b); g = ratio[ratio.length >> 1]; } else { let s = 0; for (let c = 1; c < cells.length; c += 3) s += cells[c]; g = 110 / Math.max(1, s / (cells.length / 3)); }
      for (let c = 0; c < cells.length; c += 3) {
        const k = cells[c], w = cells[c + 2], o = Math.min(this.w[k], this.cap);
        this.v[k] = (this.v[k] * o + cells[c + 1] * g * w) / (o + w); this.w[k] = o + w;
      }
      this.n++; return true;
    }
    // What stands out from its surroundings (value minus the mean within
    // rad m), smoothed; NaN where nothing was seen. Within R of (cn, ce).
    detail(cn, ce, R, rad = 10) {
      const S0 = new Float64Array((N + 1) * (N + 1)), S1 = new Float64Array((N + 1) * (N + 1)), M = N + 1;
      const i0 = Math.max(rad + 2, Math.round(cn + C - R)), i1 = Math.min(N - rad - 3, Math.round(cn + C + R)), j0 = Math.max(rad + 2, Math.round(ce + C - R)), j1 = Math.min(N - rad - 3, Math.round(ce + C + R));
      for (let i = i0 - rad - 1; i <= i1 + rad + 1; i++) for (let j = j0 - rad - 1; j <= j1 + rad + 1; j++) {
        const k = i * N + j, on = this.w[k] > 0.02 ? 1 : 0, m = (i + 1) * M + j + 1;
        S0[m] = on + S0[m - 1] + S0[m - M] - S0[m - M - 1]; S1[m] = (on ? this.v[k] : 0) + S1[m - 1] + S1[m - M] - S1[m - M - 1];
      }
      const box = (S, i, j, r) => S[(i + r + 1) * M + j + r + 1] - S[(i - r) * M + j + r + 1] - S[(i + r + 1) * M + j - r] + S[(i - r) * M + j - r];
      const out = new Float32Array(N * N).fill(NaN); let seen = 0;
      for (let i = i0; i <= i1; i++) for (let j = j0; j <= j1; j++) {
        const a = box(S0, i, j, 1), b = box(S0, i, j, rad); if (a < 6 || b < 0.3 * (2 * rad + 1) ** 2) continue;
        out[i * N + j] = Math.max(-8, Math.min(8, box(S1, i, j, 1) / a - box(S1, i, j, rad) / b)); seen++;
      }
      return { data: out, seen };
    }
  }
  // Adds another picture of the same ground, in the same frame
  Mosaic.prototype.join = function (m) {
    const ratio = []; for (let k = 0; k < N * N; k += 3) if (m.w[k] > 0.02 && this.w[k] > 0.02) ratio.push(this.v[k] / Math.max(1, m.v[k]));
    const g = ratio.length > 100 ? ratio.sort((x, y) => x - y)[ratio.length >> 1] : 1;
    for (let k = 0; k < N * N; k++) { const w = m.w[k]; if (!(w > 0.02)) continue; const o = Math.min(this.w[k], this.cap); this.v[k] = (this.v[k] * o + m.v[k] * g * w) / (o + w); this.w[k] = o + w; }
    this.n += m.n; return this;
  };
  // Where the reference (detail of an earlier flight, points relative to its
  // runway) lies in this flight's picture. want: {n, e, sd} expected place.
  // -> {n, e, rot, score, second, cells}: correlation of the best place and of
  // the best other place more than 8 m away.
  function refPoints(mosaic, rn, re, R = 300) {
    const d = mosaic.detail(rn, re, R), pts = [];
    for (let i = 0; i < N; i++) for (let j = 0; j < N; j++) { const v = d.data[i * N + j]; if (!Number.isNaN(v)) pts.push(i - C - rn, j - C - re, v); }
    return pts;
  }
  // The places tried: the coarse grid (2 m, 2 deg), then round the best one
  const window2 = (want) => Math.max(18, Math.min(50, 3 * want.sd));
  const thinned = (pts) => Math.max(1, Math.round(pts.length / 3 / 2500)) | 1;
  function* matchSteps(pts, mosaic, want, win = 0, least = 700) {
    win = win || window2(want);
    const D = mosaic.detail(want.n, want.e, 300).data, all = [];
    const score = (n, e, rot, step) => {
      const c = Math.cos(rot), s = Math.sin(rot); let m = 0, sa = 0, sb = 0, aa = 0, bb = 0, ab = 0;
      for (let k = 0; k < pts.length; k += 3 * step) {
        const i = Math.round(C + n + pts[k] * c - pts[k + 1] * s), j = Math.round(C + e + pts[k] * s + pts[k + 1] * c);
        if (i < 0 || j < 0 || i >= N || j >= N) continue; const b = D[i * N + j]; if (b !== b) continue;
        const a = pts[k + 2]; m++; sa += a; sb += b; aa += a * a; bb += b * b; ab += a * b;
      }
      if (m * step < least) return null;
      const va = aa - sa * sa / m, vb = bb - sb * sb / m; return { n, e, rot, cells: m * step, score: (ab - sa * sb / m) / Math.sqrt(Math.max(1e-6, va * vb)) };
    };
    const thin = thinned(pts);
    yield;
    for (let r = -6; r <= 6; r += 2) for (let n = -win; n <= win; n += 2) {
      for (let e = -win; e <= win; e += 2) { const q = score(want.n + n, want.e + e, r * D2R, thin); if (q) all.push(q); }
      yield;
    }
    if (!all.length) return null;
    all.sort((a, b) => b.score - a.score); let best = all[0]; const far = all.find((q) => Math.hypot(q.n - best.n, q.e - best.e) > 8);
    const c0 = best; for (let r = -1.5; r <= 1.5; r += 0.5, yield) for (let n = -2; n <= 2; n++) for (let e = -2; e <= 2; e++) { const q = score(c0.n + n, c0.e + e, c0.rot + r * D2R, 3); if (q && (best === c0 || q.score > best.score)) best = q; }
    return { ...best, second: far ? far.score : 0, thin: c0.score };
  }
  const drain = (g) => { let r; do r = g.next(); while (!r.done); return r.value; };
  const matchGround = (...a) => drain(matchSteps(...a));
  const sure = (r) => !!r && r.cells >= 4000 && r.score > 0.3 && r.score - r.second > 0.08;

  // Without a match: a straight strip that differs from both its sides, in the
  // direction of the runway, near where it should be. Gives how far to the
  // side it lies (not how far along). -> {off, width, contrast} or null
  function findStrip(mosaic, want) {
    const c = Math.cos(want.hdg), s = Math.sin(want.hdg), W = Math.max(15, Math.min(40, 2.5 * want.sd)), Y = Math.ceil(W + 18), segs = [];
    for (let x0 = -60; x0 < 130; x0 += 10) {          // profile across, a 10 m piece at a time
      const sum = new Float64Array(2 * Y + 1), cnt = new Float64Array(2 * Y + 1);
      for (let x = x0; x < x0 + 10; x++) for (let y = -Y; y <= Y; y++) {
        const i = Math.round(C + want.n + x * c - y * s), j = Math.round(C + want.e + x * s + y * c); if (i < 0 || j < 0 || i >= N || j >= N) continue;
        const k = i * N + j; if (mosaic.w[k] > 0.02) { sum[y + Y] += mosaic.v[k]; cnt[y + Y]++; }
      }
      segs.push([sum, cnt]);
    }
    // the middle row, so that a painted centre line does not count
    const mean = (g, a, b) => { const v = []; for (let y = a; y <= b; y++) if (g[1][y + Y] >= 4) v.push(g[0][y + Y] / g[1][y + Y]); return v.length > 0.7 * (b - a + 1) ? v.sort((p, q) => p - q)[v.length >> 1] : NaN; };
    let best = null; const all = [];
    for (let w = 4; w <= 20; w += 2) for (let o = -W; o <= W; o++) {
      const h = w / 2, d = [];
      for (const g of segs) { const m = mean(g, Math.ceil(o - h + 0.5), Math.floor(o + h - 0.5)), l = mean(g, Math.floor(o - h - 4), Math.floor(o - h - 1)), r = mean(g, Math.ceil(o + h + 1), Math.ceil(o + h + 4)); if (!Number.isNaN(m + l + r)) d.push([m - l, m - r]); }
      if (d.length < 3) continue;
      const sg = Math.sign(d.reduce((p, q) => p + q[0] + q[1], 0)), v = d.map((q) => Math.min(sg * q[0], sg * q[1])).sort((p, q) => p - q);
      const z = { off: o, width: w, contrast: sg * v[v.length >> 1], low: v[Math.floor(v.length * 0.2)], n: d.length }; all.push(z);
      if (!best || Math.abs(z.contrast) + z.low > Math.abs(best.contrast) + best.low) best = z;
    }
    if (!best || best.low < 4 || Math.abs(best.contrast) < 8) return null;
    return best;
  }

  // ---- one session at the field --------------------------------------------
  // Fed by the page (or a test) with telemetry messages and pictures, both on
  // the plane's clock (t_ms). Never talks to the plane itself: command() says
  // what to send.
  // The live picture is the last 36 s only: over a longer time the plane's
  // position estimate has drifted and the picture would not fit itself.
  const ON = 0.3, NOT = 0.5, MATCH_MS = 4000, PART_MS = 12000, PARTS = 3;
  class Session {
    constructor(opts) {
      this.opts = Object.assign({ land: "takeoff", confirm: true, hfov: 90 }, opts);
      this.ref = null; this.att = []; this.nav = []; this.sky = []; this.pics = []; this.m = {}; this.wasArmed = false;
      this._newFlight();
    }
    _newFlight() {
      this.isRef = false; this.hdg0 = null; this.map = null; this.parts = []; this.partT = 0; this.hits = []; this.weak = []; this.strip = null; this.job = null; this.lastMatch = -1e9; this.tries = 0;
      this.confirmed = false; this.sent = null; this.lastPic = -1e9; this.on = null; this.still = null; this.last = null;
    }
    // Take the original runway afresh: from this flight if it is under way,
    // else from the next take-off.
    retake() {
      this.ref = null; this.hits = []; this.strip = null; this.job = null; this.confirmed = false; this.sent = null;
      if (this.wasArmed) this._makeRef();
    }
    _makeRef() { this.isRef = true; this.ref = { sky: this.still, hdg: this.hdg0, views: [], rel: null }; }
    telemetry(type, d) {
      this.m[type] = d;
      const keep = (l, max) => { if (l.length && d.t_ms < l[l.length - 1].t_ms) l.length = 0; l.push(d); if (l.length > max) l.shift(); };   // shorter clock: the plane restarted
      if (type === "ATT") { keep(this.att, 120); this._pictures(); }
      else if (type === "NAV") { keep(this.nav, 40); this._pictures(); }
      else if (type === "SYS") this._phase(d);
    }
    _phase(s) {
      const armed = !!s.armed, a = this.m.ATT;
      if (armed && !this.wasArmed) {
        const sky = this.sky; this._newFlight(); this.nav = []; this.pics = [];
        this.hdg0 = a ? wrap(a.yaw * D2R) : 0; this.still = sky.length >= 3 ? mergeSkylines(sky) : null; this.map = new Mosaic(1e9);
        if (!this.ref) this._makeRef(); else this.on = this._judge(this.still);
      }
      if (!armed && this.wasArmed) { this._harvest(); this.sky = []; this.pics = []; this.job = null; }
      this.wasArmed = armed;
    }
    // Standing on the original runway? on, not, unsure or unknown (no video)
    _judge(sky) {
      if (!this.ref || !this.ref.sky) return { state: "unknown", why: "no picture of the original runway" };
      if (!sky) return { state: "unknown", why: "no video" };
      const c = compareSkylines(this.ref.sky, sky);
      if (c.why) return { state: "unsure", why: c.why };
      return { state: c.misfit < ON ? "on" : c.misfit > NOT ? "not" : "unsure", why: "", misfit: c.misfit };
    }
    // Standing now, disarmed: is this the original runway? In flight: was it?
    judgeNow() { return this.ref && !this.wasArmed ? this._judge(this.sky.length >= 3 ? mergeSkylines(this.sky) : null) : this.on; }

    picture(t_ms, img) { this.lastPic = t_ms; this.pics.push([t_ms, img]); if (this.pics.length > 12) this.pics.shift(); this._pictures(); }
    video() { const s = this.m.SYS; return !!s && s.t_ms - this.lastPic < 3000; }
    // A picture waits until the attitude and the position on both sides of its
    // time are in (NAV comes every 0.1 to 2 s: at 12 m/s that is up to 24 m).
    _pictures() {
      const s = this.m.SYS, last = (l) => (l.length ? l[l.length - 1].t_ms : -1e9); if (!s) return;
      while (this.pics.length) {
        const [t, img] = this.pics[0]; if (last(this.att) < t || (s.airborne && last(this.nav) < t)) return;
        this.pics.shift(); this._use(t, img);
      }
    }
    _around(l, t) { let i = l.length - 1; while (i > 0 && l[i - 1].t_ms > t) i--; const a = l[i - 1], b = l[i]; return i > 0 && a.t_ms <= t && b.t_ms >= t && b.t_ms - a.t_ms < 2600 ? [a, b, (b.t_ms - a.t_ms) / 1000, (t - a.t_ms) / (b.t_ms - a.t_ms || 1)] : null; }
    _attAt(t) {
      const q = this._around(this.att, t); if (!q || q[2] > 0.6) return null; const [a, b, , u] = q, f = (k, d = b[k] - a[k]) => a[k] + u * d;
      return { roll: f("roll") * D2R, pitch: f("pitch") * D2R, yaw: wrap(f("yaw", b.yaw - a.yaw - 360 * Math.round((b.yaw - a.yaw) / 360)) * D2R), rate: Math.hypot(f("p_dps"), f("q_dps"), f("r_dps")) };
    }
    _navAt(t) {                                        // curve through both positions with their velocities
      const q = this._around(this.nav, t); if (!q || !q[0].mode || !q[1].mode) return null; const [a, b, h, u] = q, u2 = u * u, u3 = u2 * u;
      const f = (p, v) => (2 * u3 - 3 * u2 + 1) * a[p] + (u3 - 2 * u2 + u) * h * a[v] + (3 * u2 - 2 * u3) * b[p] + (u3 - u2) * h * b[v];
      return { n: f("pn", "vn"), e: f("pe", "ve") };
    }
    _use(t, img) {
      const a = this._attAt(t), s = this.m.SYS; if (!a) return;
      if (!s.armed) {                                  // standing: the skyline
        if (a.rate > 15) this.sky = [];                 // being carried or turned
        else if (a.rate < 3) { this.sky.push(skyline(img, a, this.opts.hfov)); if (this.sky.length > 7) this.sky.shift(); }
        return;
      }
      const n = s.airborne && this.map && a.rate < 28 ? this._navAt(t) : null, l = this.m.ALT; if (!n || !l) return;
      if (!this.parts.length || t - this.partT > PART_MS) { if (this.parts.length) this.map.join(this.parts[this.parts.length - 1]); this.parts.push(new Mosaic(1e9)); if (this.parts.length > PARTS) this.parts.shift(); this.partT = t; }
      this.parts[this.parts.length - 1].add(img, { ...a, n: n.n, e: n.e, h: l.agl }, this.opts.hfov, this._tower());
    }
    // The dongle may stand on a small tower. The runway is recognised without
    // it: it can be somewhere else next time. (Known once the radio located it.)
    _tower() { const d = this._dongle(); return d ? { n: d.n, e: d.e, r: Math.min(25, 5 + 1.5 * d.sd) } : null; }
    _dongle() { const l = this.m.LNK; return l && l.dl_st === 3 ? { n: l.dl_n, e: l.dl_e, sd: l.dl_sd } : null; }
    // Where the runway should be by the dongle alone
    _byDongle() { const d = this._dongle(), r = this.ref && this.ref.rel; return d && r && !this.isRef ? { n: d.n + r.n, e: d.e + r.e, sd: Math.hypot(d.sd, r.sd), hdg: this.ref.hdg } : null; }

    // The page has the search done on another processor (runwaywork.js). One at
    // a time; an answer for a flight that is over is thrown away.
    _elsewhere(pts, live, want) {
      const ref = this.ref, parts = this.parts, job = this.job = { away: true };
      this.opts.search(pts, live, want).then((r) => { if (this.job === job && this.ref === ref && this.parts === parts) { this.job = null; this._found(r); } },
        () => { if (this.job === job) this.job = null; });
    }
    _found(r) {
      this.last = r;
      if (sure(r)) { this.hits.push({ n: r.n, e: r.e, rot: r.rot }); if (this.hits.length > 6) this.hits.shift(); this._agree(); } else this._weak(r);
    }

    // Call often; budget: ms of work a call may take
    step(budget = 8) {
      const s = this.m.SYS; if (!s || !this.wasArmed || !this.ref) return;
      if (this.isRef) { const d = this._dongle(); if (d && (!this.ref.rel || d.sd <= this.ref.rel.sd + 1)) this.ref.rel = { n: -d.n, e: -d.e, sd: d.sd }; return; }
      if (!this.job && s.airborne && this.parts.length && s.t_ms - this.lastMatch > MATCH_MS) {
        this.lastMatch = s.t_ms; this.tries++;
        const live = new Mosaic(1e9); for (const p of this.parts) live.join(p);
        const by = this._byDongle(), on = this.on && this.on.state === "on", want = this.hits.length > 1 ? { ...this._hit(), sd: 6 } : by || { n: 0, e: 0, sd: on ? 6 : 17 };
        if (by && this.hits.length < 2) { const f = findStrip(live, { ...want, hdg: this.ref.hdg }); this.strip = f ? { ...f, n: want.n, e: want.e } : this.strip; }
        const V = this.ref.views, pts = V[this.tries % V.length];   // in turn
        if (V.length && live.n >= 20) {
          if (this.opts.search) this._elsewhere(pts, live, want); else this.job = matchSteps(pts, live, want);
        }
      }
      const t = Date.now();
      while (this.job && !this.job.away) {
        const r = this.job.next();
        if (r.done) { this.job = null; this._found(r.value); }
        if (Date.now() - t > budget) break;
      }
    }
    // Circling over one spot can give matches that are each too weak. Six of
    // the last eight pointing at the same place are a find as well.
    _weak(q) {
      this.weak.push(q && q.cells >= 6000 && q.score > 0.25 ? q : null); if (this.weak.length > 8) this.weak.shift(); if (this.hits.length > 1) return;
      const v = this.weak.filter(Boolean); if (v.length < 6) return;
      const mid = (k) => v.map((x) => x[k]).sort((a, b) => a - b)[v.length >> 1], n = mid("n"), e = mid("e"), near = v.filter((x) => Math.hypot(x.n - n, x.e - e) < 6);
      if (near.length >= 6) this.hits = near.slice(-2).map((x) => ({ n: x.n, e: x.e, rot: x.rot }));
    }
    // Two matches that agree make a find; the ones that do not fit the newest go
    _agree() { const h = this.hits, l = h[h.length - 1]; this.hits = h.filter((q) => Math.hypot(q.n - l.n, q.e - l.e) < 12); }
    _hit() { const h = this.hits, m = (k) => h.reduce((a, q) => a + q[k], 0) / h.length; return { n: m("n"), e: m("e"), hdg: wrap(this.ref.hdg + m("rot")) }; }
    // The runway in this flight's frame (m from its take-off point), or null.
    // how: here (this take-off is the original one), video, standing (on it at
    // take-off), strip (dongle, moved sideways onto a strip seen there), dongle
    runway() {
      if (!this.ref || this.hdg0 === null) return null;
      if (this.isRef) return { n: 0, e: 0, hdg: this.ref.hdg, sd: 0, how: "here", found: true };
      const by = this._byDongle();
      if (this.hits.length > 1) {                       // the dongle's word counts a little: its error is another one
        const h = this._hit(), w = by && Math.hypot(by.n - h.n, by.e - h.e) < 3 * by.sd ? 36 / (36 + by.sd * by.sd) : 0;
        return { n: h.n + w * (w && by.n - h.n), e: h.e + w * (w && by.e - h.e), hdg: h.hdg, sd: 5, how: "video", found: true };
      }
      if (this.on && this.on.state === "on" && !(by && Math.hypot(by.n, by.e) > 25 + 2 * by.sd)) return { n: 0, e: 0, hdg: this.ref.hdg, sd: 6, how: "standing", found: true };
      if (!by) return null;
      if (this.strip) { const c = Math.cos(by.hdg), s = Math.sin(by.hdg), o = this.strip.off - (by.n - this.strip.n) * -s - (by.e - this.strip.e) * c; return { ...by, n: by.n - o * s, e: by.e + o * c, how: "strip", found: false }; }
      return { ...by, how: "dongle", found: false };
    }
    // After the landing: what later flights are compared with
    _harvest() {
      const r = this.runway(), d = this._dongle(); if (!r || !this.map) return;
      if (this.parts.length) this.map.join(this.parts[this.parts.length - 1]);
      // The view of the first flight, and of up to two later ones that found
      // the runway: they flew over other parts of the field.
      const V = this.ref.views;
      if (V.length < 3 && (r.how === "here" || r.how === "video" || (r.found && !V.length)) && this.map.n > 40) {
        const p = refPoints(this.map, r.n, r.e); if (p.length >= 3 * 4000) V.push(p);
      }
      if (!this.ref.rel && d && r.found) this.ref.rel = { n: r.n - d.n, e: r.e - d.e, sd: Math.hypot(d.sd, r.sd) };
      if (!this.ref.sky && r.how === "here") this.ref.sky = this.still;
      const t = this.ref.rel, k = this.ref.sky;             // its direction from the runway, out of the skyline kept
      if (this.isRef && k && t) { const a = wrap(Math.atan2(-t.e, -t.n) - k.yaw) / D2R / AZ, w = Math.atan2(5 + 1.5 * t.sd, Math.hypot(t.n, t.e)) / D2R / AZ; k.top = k.top.map((v, i) => (Math.abs(i - k.half - a) < w ? NaN : v)); }
    }

    confirm(yes = true) { this.confirmed = yes; }
    // Land there without asking? Only what was recognised, never the dongle's word alone.
    _ok(r) { return this.isRef || this.confirmed || (!this.opts.confirm && r.found); }
    needsConfirm() { const r = this.runway(); return !!r && this.wasArmed && this.opts.land === "original" && !this._ok(r) && (r.how === "standing" || !!this._dongle()); }
    // Next console command for the plane, or null
    command() {
      const s = this.m.SYS, w = this.m.RWY; if (!s || !this.wasArmed) return null;
      const land = this.opts.land === "original";       // otherwise only told where it is, for a glide with the motor off
      if (/APPRCH|FLARE|ROLLOUT/.test(s.phase)) return null;   // gliding down: too late to move it
      const r = this.runway(), d = this._dongle(); if (!r) return null;
      const ok = land && this._ok(r), near = r.how === "here" || r.how === "standing"; if (near ? !ok : !d) return null;
      const n = near ? 0 : r.n - d.n, e = near ? 0 : r.e - d.e, p = this.sent;
      const c = near ? "runway here" : `runway ${n.toFixed(1)} ${e.toFixed(1)} ${(r.hdg / D2R).toFixed(1)}${ok ? " ok" : ""}`;
      const moved = !p || p.near !== near || p.ok !== ok || Math.hypot(p.n - n, p.e - e) > 1.5;
      const lost = p && w && w.t_ms > p.t + 1500 && (!w.known || !!w.ok !== ok);
      if ((!moved && !lost) || (p && s.t_ms - p.t < 1000)) return null;
      this.sent = { t: s.t_ms, near, ok, n, e };
      return c;
    }
  }
  self.RunwayFinder = { window2, thinned, matchSteps, axes, sample, focal, skyline, mergeSkylines, compareSkylines, wrap, Mosaic, refPoints, matchGround, findStrip, sure, Session, GRID: N };
})();
