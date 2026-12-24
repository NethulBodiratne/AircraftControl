/* Simulated camera picture for the runway recognition (runway.js): a small
 * greyscale frame ray-traced from the simulator's true position. Unlike the
 * drawn demo picture it has what makes a real one hard: uneven grass, a far
 * tree line, sensor noise, changing exposure and a camera mounted slightly
 * off. Same scene every time for the same field (seeded by world position).
 */
"use strict";
(function () {
  const D2R = Math.PI / 180;
  const hash = (x, y) => { let h = Math.imul(x | 0, 374761393) + Math.imul(y | 0, 668265263); h = Math.imul(h ^ (h >>> 13), 1274126177); return ((h ^ (h >>> 16)) >>> 0) / 4294967296; };
  const vnoise = (x, y) => {
    const xi = Math.floor(x), yi = Math.floor(y), fx = x - xi, fy = y - yi, u = fx * fx * (3 - 2 * fx), v = fy * fy * (3 - 2 * fy);
    const a = hash(xi, yi), b = hash(xi + 1, yi), c = hash(xi, yi + 1), d = hash(xi + 1, yi + 1);
    return a + (b - a) * u + (c - a) * v + (a - b - c + d) * u * v;
  };
  // Grass: patches of 25, 8 and 2.5 m, fading where a pixel covers more
  const grass = (n, e, px) => {
    let g = 0;
    for (const [s, a] of [[25, 26], [8, 22], [2.5, 16]]) g += a * (vnoise(n / s + 17, e / s - 9) - 0.5) * Math.min(1, s / (2 * px + 0.01));
    return 105 + g;
  };
  // strip: {n0, n1, half, look}: "asphalt" (dark, white marks), "mown" (a
  // slightly lighter strip) or "none" (nothing to see: plain grass). Narrower than 7 m: a plain paved path
  function ground(n, e, px, strip) {
    const g = grass(n, e, px);
    if (!strip || strip.look === "none" || n < strip.n0 || n > strip.n1 || Math.abs(e) > strip.half) return g;
    if (strip.look === "mown") return g + 14;
    if (strip.look === "concrete") return 158 + 0.25 * (g - 105);
    if (strip.half < 3.5) return 78 + 0.25 * (g - 105);           // a paved path: no paint
    const mark = (Math.abs(e) < 0.25 && ((n - strip.n0) % 9 + 9) % 9 < 4.5) || (n < strip.n0 + 8 && n > strip.n0 + 2 && Math.floor((e + 50) / 0.45) % 2 === 0);
    return mark && px < 1 ? 225 : 78 + 0.25 * (g - 105);
  }
  const skyline = (az) => 0.012 + 0.05 * vnoise(az * 9 + 40, 3) + 0.03 * vnoise(az * 31 + 11, 7);   // rad above the horizon: trees about 250 m away
  // cam: {hfov deg, dPitch, dYaw, dRoll: mounting errors, rad}. ex: exposure
  // gain. world: a field (field.js) with its hills, roads, water, crops and
  // hedges; without it a flat meadow with the strip and the obstacles given.
  const SHADE = { road: 92, path: 128, water: 62 };
  // The same in WebAssembly (sim/wasm/camera_sim.cpp), ten times faster: used
  // when its module is there. use(exports) hands it over. into: the address
  // there to draw to (default: a picture of up to 320 x 240 of its own).
  let X = null, shown = null;
  const LOOK = { none: 0, mown: 1, concrete: 2, asphalt: 3 }, CLS = { tree: 0, tower: 1, pole: 2, building: 3, fence: 4, hedge: 5 };
  function use(x) { X = x && x.cam_render ? x : null; shown = null; }
  function put(world, obstacles, strip) {
    if (shown && shown[0] === world && shown[1] === obstacles && shown[2] === strip && shown[3] === obstacles.length) return;
    shown = [world, obstacles, strip, obstacles.length];
    const mem = X.memory.buffer, hilly = !!(world && world.h), rough = !!(world && (world.roads.length || world.patches.length));
    if (hilly) new Float32Array(mem, X.cam_heights(), world.h.length).set(world.h);
    if (rough) { world.kind(0, 0); new Uint8Array(mem, X.cam_kinds(), world.k.length).set(world.k); }
    const obj = obstacles.filter((o) => o.cls !== "hedge" && o.cls !== "fence").slice(0, 1200), walls = (world ? world.walls : []).slice(0, 200), crops = (world ? world.patches : []).filter((p) => p.kind === "crop").slice(0, 64);
    const O = new Float32Array(mem, X.cam_objects(), 1200 * 10), W = new Float32Array(mem, X.cam_walls(), 200 * 7), P = new Float32Array(mem, X.cam_crops(), 64 * 7);
    obj.forEach((o, i) => O.set([o.n, o.e, o.h, o.r, o.z || 0, CLS[o.cls] ?? 3, o.shade || 0.2], 10 * i));
    walls.forEach((q, i) => W.set([q.n1, q.e1, q.n2, q.e2, q.h, CLS[q.cls], world.height((q.n1 + q.n2) / 2, (q.e1 + q.e2) / 2)], 7 * i));
    crops.forEach((p, i) => P.set([p.n, p.e, p.rn, p.re, p.rot || 0, p.shade, p.rows || 0], 7 * i));
    X.cam_field(hilly ? 1 : 0, rough ? 1 : 0, obj.length, walls.length, crops.length);
  }
  function render(ac, obstacles, w, h, cam, strip, ex = 1, noise = 4, world = null, top = 0, bottom = h, into = 0) {
    if (X && (into || w * h <= 320 * 240)) {
      put(world, obstacles, strip);
      const qm = FDM.qFromEuler(cam.dRoll || 0, cam.dPitch || 0, cam.dYaw || 0), ax = (i) => { const v = [0, 0, 0]; v[i] = 1; return FDM.qRot(ac.q, FDM.qRot(qm, v)); };
      const s = strip || { n0: 0, n1: 0, half: 0, look: "none" }, at = into || X.cam_pic();
      X.cam_render(at, w, h, (w / 2) / Math.tan(cam.hfov / 2 * D2R), ac.pos[0], ac.pos[1], 0.1 - ac.pos[2], ...ax(0), ...ax(1), ...ax(2), s.n0, s.n1, s.half, LOOK[s.look] ?? 3, ex, noise, Math.min(top, h), Math.min(bottom, h), (Math.random() * 4294967296) >>> 0);
      return { w, h, data: into ? null : new Uint8Array(X.memory.buffer, at, w * h).slice() };
    }
    const out = new Float32Array(w * h), f = (w / 2) / Math.tan(cam.hfov / 2 * D2R), pos = ac.pos, zg = world ? world.height(pos[0], pos[1]) : 0;
    const eye = Math.max(zg + 0.25, -pos[2] + 0.1), hgt = eye;
    const qm = FDM.qFromEuler(cam.dRoll || 0, cam.dPitch || 0, cam.dYaw || 0);
    const R = [0, 1, 2].map((i) => { const v = [0, 0, 0]; v[i] = 1; return FDM.qRot(ac.q, FDM.qRot(qm, v)); });   // camera axes in NED
    const psi = Math.atan2(R[0][1], R[0][0]), seen = (dn, de, r) => { let a = Math.atan2(de, dn) - psi; a -= 2 * Math.PI * Math.round(a / (2 * Math.PI)); return Math.abs(a) < 1.25 || Math.hypot(dn, de) < r + 6; };
    const obs = obstacles.filter((o) => o.cls !== "hedge" && o.cls !== "fence").map((o) => ({ ...o, z: o.z || 0, dn: o.n - pos[0], de: o.e - pos[1] })).map((o) => ({ ...o, d: Math.hypot(o.dn, o.de), az: Math.atan2(o.de, o.dn) }))
      .filter((o) => o.d > o.r + 1 && o.d < 600 && o.r / o.d * f > 0.15 && seen(o.dn, o.de, o.r)).sort((a, b) => a.d - b.d);
    const walls = world ? world.walls.map((q) => ({ ...q, a: q.n1 - pos[0], b: q.e1 - pos[1], c: q.n2 - q.n1, d: q.e2 - q.e1, z: world.height((q.n1 + q.n2) / 2, (q.e1 + q.e2) / 2) })).filter((q) => Math.hypot(q.a + q.c / 2, q.b + q.d / 2) < 260) : [];
    const hilly = world && world.h, rough = world && (world.roads.length || world.patches.length);
    if (top) out.fill(200, 0, top * w);                     // top: first row wanted
    for (let y = top; y < h; y++) for (let x = 0; x < w; x++) {
      const cy = (x + 0.5 - w / 2) / f, cz = (y + 0.5 - h / 2) / f;
      const vn = R[0][0] + cy * R[1][0] + cz * R[2][0], ve = R[0][1] + cy * R[1][1] + cz * R[2][1], vd = R[0][2] + cy * R[1][2] + cz * R[2][2];
      const hor = Math.hypot(vn, ve), el = -vd / hor, az = Math.atan2(ve, vn), un = vn / hor, ue = ve / hor;
      let v = null, t = el < -0.002 ? (eye - (hilly ? zg : 0)) / -el : Infinity;
      if (hilly && el < 0.2) {                                // where the ray meets the ground: step out, then close in
        let a = 0; t = Infinity;
        for (let s = Math.max(4, (eye - zg) * 0.7); s < 520; s *= 1.16) { if (eye + el * s < world.height(pos[0] + un * s, pos[1] + ue * s)) { let b = s; for (let k = 0; k < 5; k++) { const m = (a + b) / 2; if (eye + el * m < world.height(pos[0] + un * m, pos[1] + ue * m)) b = m; else a = m; } t = b; break; } a = s; }
      }
      for (const o of obs) {
        if (o.d - o.r > t) break;
        let da = az - o.az; da -= 2 * Math.PI * Math.round(da / (2 * Math.PI));
        if (da > 1.2 || da < -1.2) continue;
        const side = Math.abs(Math.tan(da)) * o.d; if (side > o.r) continue;
        const z = hgt + el * o.d - o.z;       // height where the ray passes it
        if (z < 0 || z > o.h) continue;
        if (o.cls === "tree") { const c = (z - o.h * 0.65) / (o.h * 0.36), r = side / o.r; if (c * c + r * r > 1 && !(z < o.h * 0.4 && side < 0.3)) continue; v = 55 + 20 * vnoise(da * o.d * 1.2 + o.n, z * 1.2); }
        else if (o.cls === "tower") { if (side > (z > o.h * 0.72 ? 0.32 : 0.09)) continue; v = z > o.h * 0.72 ? 205 : 120; }
        else if (o.cls === "pole") v = 70;
        else v = 140 + 60 * (o.shade || 0.2) + 25 * (Math.floor(z / 3) % 2);
        t = Math.min(t, o.d); break;
      }
      for (const q of walls) {                                // hedges and fences
        const det = un * q.d - ue * q.c; if (Math.abs(det) < 1e-6) continue;
        const s = (q.a * q.d - q.b * q.c) / det, u = (q.a * ue - q.b * un) / det; if (s < 1 || s > t || u < 0 || u > 1) continue;
        const z = eye + el * s - q.z; if (z < 0 || z > q.h || (q.cls === "fence" && Math.floor(z * 5) % 2)) continue;
        v = q.cls === "fence" ? 150 : 60 + 18 * vnoise(u * 40, z * 3); t = s;
      }
      if (v === null) {
        if (t < 520) {
          const n = pos[0] + un * t, e = pos[1] + ue * t, px = t * t / Math.max(0.3, eye - zg) / f;
          v = t > 400 ? 98 : ground(n, e, px, strip);
          if (rough) {
            const k = world.kind(n, e);
            if (SHADE[k]) v = SHADE[k] + 0.3 * (v - 105) + (k === "water" ? 30 * Math.max(0, 0.3 + el) : 0);
            else if (k === "crop") { const p = world.patches.find((c) => c.kind === "crop" && Math.hypot(n - c.n, e - c.e) < Math.hypot(c.rn, c.re)); if (p) v += p.shade + (p.rows ? 9 * Math.min(1, p.rows / (2 * px + 0.01)) * Math.sin(((e - p.e) * Math.cos(p.rot) - (n - p.n) * Math.sin(p.rot)) * 6.283 / p.rows) : 0); }
          }
          if (hilly) { const g = world.slope(n, e); v *= 1 + 0.9 * (0.6 * g.n - 0.8 * g.e); }        // slopes facing the light are brighter
        } else if (!hilly && el < -0.002) v = 98;
        else v = el < skyline(Math.atan2(pos[1] + 250 * ve / hor, pos[0] + 250 * vn / hor)) ? 62 + 14 * vnoise(az * 60, el * 200) : 190 + 40 * Math.min(1, el);
      }
      out[y * w + x] = Math.max(0, Math.min(255, v * ex + noise * FDM.gauss()));
    }
    return { w, h, data: out };
  }
  window.CamSim = { render, use, ground, STRIP: { n0: -60, n1: 130, half: 8, look: "asphalt" } };
})();
