#!/usr/bin/env node
// From the network's answer to obstacles with a place (ground/web/static/
// obstacles.js), with made-up answers: node tests/test_obstacles.js
"use strict";
require("../ground/web/static/obstacles.js");
const { find, Tracker, Poses, GROUPS, W, H } = Obstacles, D = Math.PI / 180, f = W / 2;   // 90 deg lens
let fails = 0; const check = (c, what) => { if (!c) { fails++; console.log("  FAIL", what); } }, near = (a, b, r) => Math.abs(a - b) <= r;
// What a perfect network would say: things: {cls, d ahead, y right, h, r, trunk}
function answer(things, pose, thin = 0.9) {
  const y = new Float32Array(8 * W * H).fill(Math.log(0.01)), set = (i, g, p) => { for (let k = 0; k < 8; k++) y[k * W * H + i] = Math.log(k === g ? p : (1 - p) / 7); };
  const cp = Math.cos(pose.pitch), sp = Math.sin(pose.pitch), cr = Math.cos(pose.roll || 0), sr = Math.sin(pose.roll || 0);
  for (let v = 0; v < H; v++) for (let u = 0; u < W; u++) {
    const a = (u + 0.5 - W / 2) / f, b = (v + 0.5 - H / 2) / f, r = a * cr - b * sr, d = a * sr + b * cr, x = cp + d * sp, z = d * cp - sp, i = v * W + u;   // ray: x ahead, r right, z down
    set(i, z > 0 ? 1 : 0, 0.97); let best = z > 0 ? pose.h / z * x : 1e9;
    for (const o of things) { const s = o.d / x, py = r * s, up = pose.h - z * s, wide = o.trunk && up < o.h / 3 ? 0.4 : o.r; if (o.d < best && Math.abs(py - o.y) < Math.max(wide, 0.5 * s / f) && up > 0 && up < o.h) { best = o.d; set(i, GROUPS.indexOf(o.cls), o.trunk && up < o.h / 3 ? thin : 0.95); } }
  }
  return y;
}
for (const [h, pitch, roll] of [[8, 0, 0], [8, 4, 0], [15, -3, 5], [5, 2, -6]]) for (const d of [15, 30, 60]) {
  const pose = { h, pitch: pitch * D, roll: roll * D, hfov: 90 }, F = find(answer([{ cls: "building", d, y: 4, h: 12, r: 4 }], pose), pose), o = F[0];
  // (a wide one may come in pieces side by side; the foot must be in the picture)
  if (Math.atan2(h, d) - pitch * D > 26 * D) continue;
  const l = Math.min(...F.map((q) => q.bearing - q.width / 2)), r = Math.max(...F.map((q) => q.bearing + q.width / 2));
  check(F.length >= 1 && F.filter((q) => q.width > 3 * D).every((q) => q.cls === "building" && near(q.dist * Math.cos(q.bearing), d, 0.15 * d + 1) && near(Math.tan(q.top) * q.dist + h, 12, 0.1 * d)) && near(l, 0, 2 * D) && near(r, Math.atan2(8, d), 2 * D), `building ${d} m, height ${h}, pitch ${pitch}, roll ${roll}: ${JSON.stringify(o)}`);
}
{ // a tree whose trunk the network is not sure of stands where its trunk does, not further away
  const pose = { h: 8, pitch: 0, hfov: 90 }, F = find(answer([{ cls: "tree", d: 30, y: 0.2, h: 12, r: 3, trunk: true }], pose, 0.3), pose);
  check(F.length === 1 && F[0].cls === "tree" && near(F[0].dist, 30, 4), "tree with a thin trunk: " + JSON.stringify(F));
  const two = find(answer([{ cls: "tree", d: 25, y: -8, h: 12, r: 3 }, { cls: "pole", d: 50, y: 12, h: 10, r: 0.6 }], pose), pose); check(two.some((q) => q.cls === "tree" && near(q.dist, 26, 4)) && two.some((q) => q.cls === "pole" && near(q.dist, 51, 8)) && two.length <= 3, "two things: " + two.length);
  check(find(answer([], pose), pose).length === 0, "nothing there, nothing found");
  check(find(answer([{ cls: "tree", d: 600, y: 0, h: 20, r: 10 }], pose), pose).length === 0, "far away: left out");
}
{ // The attitude some degrees off: the horizon in the picture puts it right
  const things = [{ cls: "building", d: 40, y: 3, h: 12, r: 4 }], F = (dp, dr) => find(answer(things, { h: 8, pitch: 3 * D, roll: 2 * D, hfov: 90 }), { h: 8, pitch: (3 + dp) * D, roll: (2 + dr) * D, hfov: 90 });
  for (const [dp, dr] of [[0, 0], [5, 0], [-6, 2], [10, -3]]) { const L = F(dp, dr), o = L[0]; check(L.length >= 1 && near(o.dist, 40, 5) && near(L.horizon.pitch / D, 3, 0.5) && near(L.horizon.roll / D, 2, 0.6), `attitude ${dp}/${dr} deg off: ${o && o.dist.toFixed(1)} m, horizon ${(L.horizon.pitch / D).toFixed(2)} ${(L.horizon.roll / D).toFixed(2)}`); }
}
{ // A patch of ground (runway, road) taken for a building: flat from 60 to 90 m. A house 6 m high there: reported.
  const go = (flat, landing) => { const T = new Tracker(); let n = 0; for (let k = 0; k < 24; k++) { const d = 60 - 2.4 * k, h = 8, top = flat ? -Math.atan2(h, d + 30) : Math.atan2(6 - h, d); T.see([{ cls: "building", p: 0.7, bearing: 0.02, width: 0.1, top, foot: -Math.atan2(h, d), dist: d }], { n: 2.4 * k, e: 0, yaw: 0, h }, 0.2 * k); n += T.now({ n: 2.4 * k, e: 0, yaw: 0, h }, 0.2 * k, landing).length; } return n; };
  check(go(true) === 0, "flat ground is no building: " + go(true)); check(go(false) >= 18, "a low house is: " + go(false));
}
{ // tracker: noisy pictures while flying past; far and low ones are left out
  let a = 1; const R = () => ((a = (a * 16807) % 2147483647) / 2147483647 - 0.5) * 2;
  let T = new Tracker(); const see = (k, o) => { const n = 5 * k, dn = 90 - n, de = 6, d = Math.hypot(dn, de); T.see([{ cls: "tree", p: 0.6, bearing: Math.atan2(de, dn) + 0.01 * R(), width: 2 * Math.atan(3 / d), top: Math.atan2(4, d), foot: -Math.atan2(8, d), dist: d * (1 + 0.2 * R()), ...o }], { n, e: 0, yaw: 0, h: 8 }, k * 0.4); return T.now({ n, e: 0, yaw: 0, h: 8 }, k * 0.4); };
  check(see(0, {}).length === 0, "one picture, small and unsure: not yet"); let L = null; for (let k = 1; k < 10; k++) L = see(k, {});
  check(L.length === 1 && L[0].cls === "tree", "one tree: " + JSON.stringify(L));
  const E = []; for (let q = 0; q < 200; q++) { T = new Tracker(); for (let k = 0; k < 10; k++) L = see(k, {}); E.push(L[0].dist_m / Math.hypot(45, 6) - 1); }
  const mean = E.reduce((x, y) => x + y) / 200, sd = Math.sqrt(E.reduce((x, y) => x + (y - mean) ** 2, 0) / 200); console.log(`  distance after ten pictures: ${(100 * mean).toFixed(1)} +- ${(100 * sd).toFixed(1)} %`); check(Math.abs(mean) < 0.05 && sd < 0.09, "averaged");
  const B = new Tracker(); B.see([{ cls: "tree", p: 0.9, bearing: 0, width: 0.2, top: 0.1, foot: -0.15, dist: 50 }], { n: 0, e: 0, yaw: 0, h: 8 }, 0); check(B.now({ n: 0, e: 0, yaw: 0, h: 8 }, 0).length === 1, "large and sure: at once");
  check(T.now({ n: 45, e: 0, yaw: 0, h: 30 }, 3.6).length === 0, "far below the plane: no obstacle");
  T.see([], { n: 45, e: 0, yaw: 0, h: 8 }, 20); check(T.list.length === 0, "forgotten when not seen again");
}
{ // attitude at the picture's time
  const P = new Poses(); for (let t = 0; t <= 1000; t += 100) { P.add("ATT", { t_ms: t, roll: t / 50, pitch: 2, yaw: (355 + t / 100) % 360, p_dps: 20, q_dps: 0, r_dps: 10 }); P.add("ALT", { t_ms: t, agl: 8, vz: 0, airspeed: 12 }); P.add("NAV", { t_ms: t, mode: 1, pn: t * 0.012, pe: 0, vn: 12, ve: 0 }); }
  const q = P.at(750), z = P.at(1100); check(near(q.roll / D, 15, 0.01) && near(q.yaw / D, 2.5, 0.01) && near(q.n, 9, 0.01), "between two messages"); check(near(z.roll / D, 22, 0.1) && near(z.n, 13.2, 0.01), "a little ahead of the last"); check(P.at(3000) === null, "too old: not known");
}
console.log(fails ? `obstacles: ${fails} FAILED` : "obstacles: OK"); process.exit(fails ? 1 : 0);
