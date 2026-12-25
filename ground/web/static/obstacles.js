/* From what the neural network says about each part of the picture to obstacles
 * with a place, for the avoidance planner. No page in it: also runs in node
 * (tests/test_obstacles.js).
 *
 * The network (obstacleworker.js) gives for each of 128 x 72 cells how likely
 * it is sky, ground, building, tree, pole, vehicle, person or fence. It got the
 * picture turned level with the plane's bank angle: trained on level photos, it
 * sees badly in a banked one.
 *
 * Distance: an obstacle stands on the ground. The angle from the horizon down
 * to its foot and the plane's height above the ground give how far off it is.
 * At 8 m height one degree makes a tree 200 m away look 100 m away, so the
 * angle is measured from the horizon in the picture itself (horizon()): the
 * plane's own idea of its pitch can be some degrees off after a manoeuvre.
 * One picture is only roughly right; Tracker puts the obstacles of successive
 * pictures at their place on the ground and averages them.
 */
"use strict";
(function () {
  const D2R = Math.PI / 180, W = 128, H = 72, GROUPS = ["sky", "ground", "building", "tree", "pole", "vehicle", "person", "fence"];
  // Height above ground to work with when the foot is not to be seen, m
  const TALL = { building: 7, tree: 9, pole: 8, vehicle: 1.7, person: 1.7, fence: 1.2 }, FAR = 140, TRACE = 0.2, SURE = 8 * D2R;

  // Where the network sees sky end and ground begin, against where the
  // telemetry's attitude says the horizon is -> {pitch, roll} to work with.
  // Open country: a line through the places where the sky touches the ground.
  // Behind trees or houses only limits: nothing of the ground is above the
  // horizon, nothing of the sky below it.
  function horizon(y, pose, ray) {
    const N = W * H, touch = [], lo = [], hi = [], out = { pitch: pose.pitch, roll: pose.roll || 0, sure: false };
    for (let u = 0; u < W; u++) {
      let s = -1, g = -1;                                    // lowest sky and highest ground in this column
      for (let v = 0; v < H; v++) { if (pose.blank && pose.blank(u, v)) continue; if (y[v * W + u] > -0.5) s = v; else if (g < 0 && y[N + v * W + u] > -0.5) g = v; if (g >= 0 && v > g + 2) break; }
      if (s >= 0) hi.push(ray(u + 0.5, s + 1)[1]);
      if (g >= 0) { const e = ray(u + 0.5, g); lo.push(e[1]); if (s >= 0 && g - s <= 2) { const m = ray(u + 0.5, (s + 1 + g) / 2); touch.push([m[0], m[1]]); } }
    }
    const MAX = 14 * D2R, q = (l, p) => l.sort((a, b) => a - b)[Math.min(l.length - 1, Math.floor(p * l.length))];
    if (touch.length >= 24) {
      // A pitch error shows as a * cos(bearing), a bank error as b * sin(bearing).
      // Fitted three times, each to what lies nearer to it: a hill or a gap
      // between two houses does not count.
      let a = q(touch.map((t) => t[1] / Math.cos(t[0])), 0.5), b = 0;
      for (const lim of [3, 1, 0.7]) {
        let n = 0, cc = 0, cs = 0, ss = 0, ce = 0, se = 0; for (const [az, e] of touch) { const c = Math.cos(az), s = Math.sin(az); if (Math.abs(e - a * c - b * s) > lim * D2R) continue; n++; cc += c * c; cs += c * s; ss += s * s; ce += c * e; se += s * e; }
        if (n < 20) { a = null; break; }
        const det = cc * ss - cs * cs, wide = det > 0.02 * n * n;                     // seen over some width: the bank as well
        if (wide) { a = (ce * ss - se * cs) / det; b = Math.max(-0.12, Math.min(0.12, (se * cc - ce * cs) / det)); } else a = (ce - b * cs) / cc;
        if (lim === 0.7) out.sure = n >= 24 && wide;
      }
      if (a != null && Math.abs(a) < MAX) { out.pitch -= a; out.roll += b; return out; }
    }
    const up = lo.length >= 12 ? q(lo, 0.95) : -1, dn = hi.length >= 12 ? q(hi, 0.05) : 1;     // ground reaches up to, sky reaches down to
    const off = up > 0 && dn > up ? up : dn < 0 && dn > up ? dn : up > 0 || dn < 0 ? (up + dn) / 2 : 0;
    if (Math.abs(off) < MAX) out.pitch -= off;
    return out;
  }

  // y: log-probabilities, 8 x H x W. pose: {roll, pitch: rad, left in the
  // picture; h: camera above the ground, m; hfov: deg}
  // -> [{cls, p, bearing, top, foot, width: rad; dist: m; guess: foot not seen}]
  function find(y, pose) {
    const N = W * H, f = W / 2 / Math.tan(pose.hfov / 2 * D2R), P = new Float32Array(N);
    for (let i = 0; i < N; i++) P[i] = pose.blank && pose.blank(i % W, (i / W) | 0) ? 0 : 1 - Math.exp(y[i]) - Math.exp(y[N + i]);
    // column, row (cells) -> [bearing, elevation], rad
    const rays = (roll, pitch) => { const cr = Math.cos(roll), sr = Math.sin(roll), cp = Math.cos(pitch), sp = Math.sin(pitch); return (u, v) => { const a = (u - W / 2) / f, b = (v - H / 2) / f, r = a * cr - b * sr, d = a * sr + b * cr, x = cp + d * sp, z = d * cp - sp; return [Math.atan2(r, x), -Math.atan2(z, Math.hypot(x, r))]; }; };
    const hor = horizon(y, pose, rays(pose.roll || 0, pose.pitch)), ray = rays(hor.roll, hor.pitch);
    // upright runs of obstacle in each column
    const runs = [];
    for (let u = 0; u < W; u++) for (let v = H - 1; v >= 0; v--) {
      if (P[v * W + u] < 0.5) continue;
      let w = v; while (w > 0 && (P[(w - 1) * W + u] >= 0.5 || (w > 1 && P[(w - 2) * W + u] >= 0.5))) w--;
      // Downwards a thin trunk or post is only half believed: follow it as long
      // as there is a trace, or the foot seems further away than it is.
      // (Only where it goes on for some cells: one cell is the blurred edge,
      // and one cell too low halves the distance of something 200 m away.)
      const v9 = v; while (v < H - 1 && P[(v + 1) * W + u] >= TRACE) v++;
      if (v - v9 < 2) v = v9;
      const edge = (a, b, lim = 0.5) => { const p = P[a * W + u], q = P[b * W + u]; return Math.max(0, Math.min(1, (p - lim) / Math.max(1e-3, p - q))); };    // where between two cells it ends
      const open = v === H - 1, bot = open ? H : v + 0.5 + edge(v, v + 1, v > v9 ? TRACE : 0.5), top = w === 0 ? 0 : w + 0.5 - edge(w, w - 1);
      runs.push({ u, v0: w, v1: v, top: ray(u + 0.5, top), foot: ray(u + 0.5, bot), open, g: -1 });
      v = w;
    }
    // runs that touch belong together
    const at = Array.from({ length: W }, () => []); runs.forEach((r) => at[r.u].push(r));
    const sets = [];
    for (const r of runs) {
      if (r.g >= 0) continue; const g = sets.length, set = [], todo = [r]; r.g = g;
      while (todo.length) { const q = todo.pop(); set.push(q); for (const du of [-1, 1]) for (const n of at[q.u + du] || []) if (n.g < 0 && n.v0 <= q.v1 && n.v1 >= q.v0) { n.g = g; todo.push(n); } }
      sets.push(set);
    }
    const out = [], reach = (e) => (e < -0.004 ? pose.h / Math.tan(-e) : Infinity);
    for (let set of sets) {
      // Nearest foot first: what is about as far away and close beside it is
      // one thing (a crown's own lower edge looks twice as far as its trunk's
      // foot); the rest of the set stands behind.
      for (let turn = 0; set.length && turn < 12; turn++) {
        const feet = set.map((r) => reach(r.foot[1])), d0 = Math.min(...feet), k = feet.indexOf(d0), near = set[k], b0 = near.foot[0];
        let take, dist = d0, guess = false;
        if (!Number.isFinite(d0)) take = set;
        else { const half = Math.max(5 / d0, 1.6 * D2R); take = set.filter((r, i) => Math.abs(r.foot[0] - b0) <= half && feet[i] < 3 * d0 + 5); }
        set = set.filter((r) => !take.includes(r));
        const n = take.reduce((s, r) => s + r.v1 - r.v0 + 1, 0); if (n < 2) continue;
        const sum = new Float64Array(8); let p = 0;
        for (const r of take) for (let v = r.v0; v <= r.v1; v++) { const i = v * W + r.u; p += P[i]; for (let g = 2; g < 8; g++) sum[g] += Math.exp(y[g * N + i]); }
        const cls = GROUPS[sum.indexOf(Math.max(...sum))], top = Math.max(...take.map((r) => r.top[1])), foot = Math.min(...take.map((r) => r.foot[1]));
        if (Number.isFinite(dist) ? dist >= FAR : top - foot < 3 * D2R) continue;      // far away
        if (!Number.isFinite(dist)) {                         // no ground in front of it to be seen
          guess = true; dist = Math.min(FAR, 0.7 * TALL[cls] / Math.max(0.01, Math.tan(top) - Math.tan(foot)));
        }
        if (dist >= FAR) continue;
        const l = Math.min(...take.map((r) => r.foot[0])), r = Math.max(...take.map((q) => q.foot[0]));
        out.push({ cls, p: p / n, bearing: (l + r) / 2, width: r - l + pose.hfov * D2R / W, top, foot, dist: Math.max(1, dist), guess, open: near.open });
      }
    }
    out.horizon = hor;
    return out;
  }

  // Obstacles at their place on the ground, from picture to picture
  class Tracker {
    constructor() { this.list = []; this.id = 0; }
    // pos: {n, e, yaw: rad, h} of the plane when the picture was taken; t: s
    see(found, pos, t) {
      const seen = new Set();
      for (const o of found.slice().sort((a, b) => a.dist - b.dist)) {
        const az = pos.yaw + o.bearing, n = pos.n + o.dist * Math.cos(az), e = pos.e + o.dist * Math.sin(az), top = pos.h + o.dist * Math.tan(o.top), r = Math.max(0.3, o.dist * Math.tan(o.width / 2));
        // along the line of sight it is uncertain, across it hardly
        const sd = 0.5 + 0.05 * o.dist + 0.008 * o.dist * o.dist / Math.max(2, pos.h) + (o.guess ? 0.5 * o.dist : 0), sx = 0.4 + 0.012 * o.dist + 0.3 * r, c = Math.cos(az), s = Math.sin(az);
        let best = null, bd = 9;
        for (const k of this.list) {
          if (seen.has(k)) continue; const dn = n - k.n, de = e - k.e, a = dn * c + de * s, b = -dn * s + de * c, A = this.along(k, c, s), q = a * a / (sd * sd + A[0]) + b * b / (sx * sx + A[1] + 1);
          if (q < bd) { bd = q; best = k; }
        }
        if (!best) { best = { id: ++this.id, n, e, C: [0, 0, 0], first: t, hits: 0, votes: {}, top, r, p: o.p, big: false, tall: false, far: 0 }; this.list.push(best); this.put(best, sd, sx, c, s); }
        else {
          const k = best; k.C[0] += 0.05; k.C[2] += 0.05;              // it may move a little, and so may our position
          const R = this.cov(sd, sx, c, s), S = [k.C[0] + R[0], k.C[1] + R[1], k.C[2] + R[2]], D = S[0] * S[2] - S[1] * S[1], I = [S[2] / D, -S[1] / D, S[0] / D], y0 = n - k.n, y1 = e - k.e;
          const K = [k.C[0] * I[0] + k.C[1] * I[1], k.C[0] * I[1] + k.C[1] * I[2], k.C[1] * I[0] + k.C[2] * I[1], k.C[1] * I[1] + k.C[2] * I[2]];
          k.n += K[0] * y0 + K[1] * y1; k.e += K[2] * y0 + K[3] * y1;
          k.C = [k.C[0] - K[0] * k.C[0] - K[1] * k.C[1], k.C[1] - K[0] * k.C[1] - K[1] * k.C[2], k.C[2] - K[2] * k.C[1] - K[3] * k.C[2]];
          // All of it below the horizon, it may be a patch of ground (a runway,
          // a road): that seems to grow higher the nearer it comes. What
          // stands upright keeps the height it had from further away.
          if (top < k.top || o.top > 0) k.top += 0.35 * (top - k.top);
          k.r += 0.35 * (r - k.r); k.p += 0.3 * (o.p - k.p);
        }
        if (o.top > -0.01) best.tall = true; best.far = Math.max(best.far, o.dist);
        if (o.p > 0.75 && o.top - o.foot > SURE && !o.guess && o.top > -0.01) best.big = true;
        best.hits++; best.t = t; best.votes[o.cls] = (best.votes[o.cls] || 0) + o.p; seen.add(best);
      }
      this.list = this.list.filter((k) => t - k.t < (k.hits < 3 ? 0.7 : k.hits < 6 ? 1.2 : 2.5));
    }
    cov(sd, sx, c, s) { const a = sd * sd, b = sx * sx; return [a * c * c + b * s * s, (a - b) * c * s, a * s * s + b * c * c]; }
    put(k, sd, sx, c, s) { k.C = this.cov(sd, sx, c, s); }
    along(k, c, s) { const C = k.C; return [C[0] * c * c + 2 * C[1] * c * s + C[2] * s * s, C[0] * s * s - 2 * C[1] * c * s + C[2] * c * c]; }
    // As the plane sees them now: seen in two pictures or more (one is enough
    // for something large it is sure of: waiting costs 10 m of flight), not far
    // below and not behind. What lies wholly below the horizon must have been
    // seen well, some times and from further off: else it is a patch of ground. Angles in degrees, like the OBS message.
    // landing: the plane comes down to the runway. The runway itself, a marking
    // or the antenna beside it is then no "building" or "pole" ahead; on the last
    // metres it fills the picture, and only a person or a vehicle counts.
    now(pos, t, landing) {
      const out = [];
      for (const k of this.list) {
        const dn = k.n - pos.n, de = k.e - pos.e, d = Math.max(1, Math.hypot(dn, de)); let b = Math.atan2(de, dn) - pos.yaw; b -= 2 * Math.PI * Math.round(b / (2 * Math.PI));
        if ((k.hits < 2 && !k.big) || d > FAR || k.top < pos.h - 4 || (!k.tall && (k.hits < 4 || k.far < 25 || k.p < 0.6)) || k.p < 0.5 || Math.abs(b) > 1.4) continue;
        const cls = Object.keys(k.votes).reduce((a, c) => (k.votes[c] > k.votes[a] ? c : a)); if (landing && cls !== "vehicle" && cls !== "person" && (pos.h < 4 || (!k.tall && k.top < 3 && cls !== "fence"))) continue;
        const top = Math.atan2(k.top - pos.h, d), foot = Math.atan2(-pos.h, d);
        out.push({ id: k.id, cls, conf: Math.min(0.99, k.p * k.hits / (k.hits + 0.5)), bearing: b / D2R, elev: (top + foot) / 2 / D2R, dist_m: d, top: top / D2R, width: 2 * Math.atan(k.r / d) / D2R, age: t - k.t });
      }
      return out.sort((a, c) => a.dist_m - c.dist_m);
    }
  }
  // Attitude, height and place at time t (ms) between the telemetry around it
  class Poses {
    constructor() { this.q = { ATT: [], ALT: [], NAV: [] }; }
    add(type, d) { const l = this.q[type]; if (!l || (l.length && d.t_ms <= l[l.length - 1].t_ms && d.t_ms > l[l.length - 1].t_ms - 2000)) return; if (l.length && d.t_ms < l[l.length - 1].t_ms) l.length = 0; l.push(d); if (l.length > 60) l.shift(); }
    // null: not known (yet)
    at(t) {
      const near = (l, gap) => { let i = l.length - 1; if (i < 0) return null; while (i > 0 && l[i - 1].t_ms > t) i--; const b = l[i], a = i > 0 ? l[i - 1] : b; if (t - b.t_ms > gap || a.t_ms - t > gap) return null; const u = b === a || t >= b.t_ms ? 1 : Math.max(0, (t - a.t_ms) / (b.t_ms - a.t_ms)); return [a, b, u, Math.max(0, (t - b.t_ms) / 1000)]; };
      const A = near(this.q.ATT, 400), L = near(this.q.ALT, 1500), V = near(this.q.NAV, 2500); if (!A || !L) return null;
      const mix = (m, k) => m[0][k] + (m[1][k] - m[0][k]) * m[2], turn = (m, k) => { let d = m[1][k] - m[0][k]; d -= 360 * Math.round(d / 360); return m[0][k] + d * m[2]; };
      const rate = (k) => (Number.isFinite(A[1][k]) ? A[1][k] : 0) * Math.min(0.3, A[3]), yaw = (turn(A, "yaw") + rate("r_dps")) * D2R, sp = Math.max(0, L[1].airspeed || 0);
      const out = { roll: (turn(A, "roll") + rate("p_dps")) * D2R, pitch: (mix(A, "pitch") + rate("q_dps") * Math.cos(A[1].roll * D2R)) * D2R, yaw, h: Math.max(0.2, mix(L, "agl") + (L[1].vz || 0) * Math.min(1, L[3]) + 0.1) };
      const good = V && Number.isFinite(V[1].pn) && V[1].mode > 0;
      if (good) { const lead = Math.min(2.5, V[3]); out.n = mix(V, "pn") + V[1].vn * lead; out.e = mix(V, "pe") + V[1].ve * lead; this.dr = null; }
      else {                                              // no navigation: its own dead reckoning, good enough for some seconds
        const d = this.dr || (this.dr = { n: 0, e: 0, t }); const dt = Math.max(-2, Math.min(2, (t - d.t) / 1000)); d.n += sp * Math.cos(yaw) * dt; d.e += sp * Math.sin(yaw) * dt; d.t = t; out.n = d.n; out.e = d.e;
      }
      return out;
    }
  }
  globalThis.Obstacles = { find, horizon, Tracker, Poses, GROUPS, W, H, FAR };
})();
