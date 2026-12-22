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
  // slightly lighter strip) or "none" (nothing to see: plain grass)
  function ground(n, e, px, strip) {
    const g = grass(n, e, px);
    if (!strip || strip.look === "none" || n < strip.n0 || n > strip.n1 || Math.abs(e) > strip.half) return g;
    if (strip.look === "mown") return g + 14;
    const mark = (Math.abs(e) < 0.25 && ((n - strip.n0) % 9 + 9) % 9 < 4.5) || (n < strip.n0 + 8 && n > strip.n0 + 2 && Math.floor((e + 50) / 0.45) % 2 === 0);
    return mark && px < 1 ? 225 : 78 + 0.25 * (g - 105);
  }
  const skyline = (az) => 0.012 + 0.05 * vnoise(az * 9 + 40, 3) + 0.03 * vnoise(az * 31 + 11, 7);   // rad above the horizon: trees about 250 m away
  // cam: {hfov deg, dPitch, dYaw, dRoll: mounting errors, rad}. ex: exposure gain
  function render(ac, obstacles, w, h, cam, strip, ex = 1, noise = 4) {
    const out = new Float32Array(w * h), f = (w / 2) / Math.tan(cam.hfov / 2 * D2R), pos = ac.pos, hgt = Math.max(0.25, -pos[2] + 0.1);
    const qm = FDM.qFromEuler(cam.dRoll || 0, cam.dPitch || 0, cam.dYaw || 0);
    const R = [0, 1, 2].map((i) => { const v = [0, 0, 0]; v[i] = 1; return FDM.qRot(ac.q, FDM.qRot(qm, v)); });   // camera axes in NED
    const obs = obstacles.map((o) => ({ ...o, dn: o.n - pos[0], de: o.e - pos[1] })).map((o) => ({ ...o, d: Math.hypot(o.dn, o.de), az: Math.atan2(o.de, o.dn) })).filter((o) => o.d > o.r + 1).sort((a, b) => a.d - b.d);
    for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
      const cy = (x + 0.5 - w / 2) / f, cz = (y + 0.5 - h / 2) / f;
      const vn = R[0][0] + cy * R[1][0] + cz * R[2][0], ve = R[0][1] + cy * R[1][1] + cz * R[2][1], vd = R[0][2] + cy * R[1][2] + cz * R[2][2];
      const hor = Math.hypot(vn, ve), el = -vd / hor, az = Math.atan2(ve, vn);
      let v = null;
      for (const o of obs) {
        let da = az - o.az; da -= 2 * Math.PI * Math.round(da / (2 * Math.PI));
        const side = Math.abs(Math.tan(da)) * o.d; if (Math.abs(da) > 1.2 || side > o.r) continue;
        const z = hgt + el * o.d;       // height where the ray passes it
        if (z < 0 || z > o.h) continue;
        if (o.cls === "tree") { const c = (z - o.h * 0.65) / (o.h * 0.36), r = side / o.r; if (c * c + r * r > 1 && !(z < o.h * 0.4 && side < 0.3)) continue; v = 55 + 20 * vnoise(da * o.d * 1.2 + o.n, z * 1.2); } else v = 150 + 25 * (Math.floor(z / 3) % 2);
        break;
      }
      if (v === null) {
        if (el < -0.002) { const t = hgt / -el; v = t > 400 ? 98 : ground(pos[0] + vn / hor * t, pos[1] + ve / hor * t, t * t / hgt / f, strip); }
        else v = el < skyline(Math.atan2(pos[1] + 250 * ve / hor, pos[0] + 250 * vn / hor)) ? 62 + 14 * vnoise(az * 60, el * 200) : 190 + 40 * Math.min(1, el);
      }
      out[y * w + x] = Math.max(0, Math.min(255, v * ex + noise * FDM.gauss()));
    }
    return { w, h, data: out };
  }
  window.CamSim = { render, ground, STRIP: { n0: -60, n1: 130, half: 8, look: "asphalt" } };
})();
