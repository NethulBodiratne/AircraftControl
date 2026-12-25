/* Flight plans: the numbers (the page is planpanel.js). A point is a straight-line
 * distance to the dongle, a magnetic angle and a height above the take-off ground,
 * as in firmware core/flight_plan.h. No page needed: tests/test_plan.js runs it in Node.
 */
"use strict";
(function () {
  const D2R = Math.PI / 180, MAX = 24, SPEED = [11.5, 14, 17];       // m/s, slow, normal, fast (as the simulators fly them)
  const LIMITS = { maxAlt: 30, up: 1, reach: 150, flightS: 180, fence: 0, bank: 40 };
  const wrap = (a) => ((a % 360) + 360) % 360;
  const angle180 = (a) => { a = wrap(a); return a > 180 ? a - 360 : a; };

  const NEAR = 20;                                                   // m, the most a point may be passed by
  const blank = () => ({ to: false, laps: 1, near: 0, pts: [] });
  const point = (d, a, h) => ({ d, a, h, spd: 1, r: 0, amt: 1, unit: "t" });
  // The radial from the dongle, whichever way the plan writes its angles.
  const radial = (plan, p) => wrap(plan.to ? p.a + 180 : p.a);
  // Slant distance to distance over the ground, null = no such point.
  const ground = (d, h, up = LIMITS.up) => { const g = d * d - (h - up) * (h - up); return g < 0 ? null : Math.sqrt(g); };
  // Metres north and east of the dongle (magnetic north).
  function xy(plan, p, L = LIMITS) { const g = ground(p.d, p.h, L.up) || 0, a = radial(plan, p) * D2R; return [g * Math.cos(a), g * Math.sin(a)]; }
  // A place on the map as a point at height h, to whole metres and degrees.
  function fromXY(plan, n, e, h, L = LIMITS) {
    const a = Math.atan2(e, n) / D2R;
    return { d: Math.max(1, Math.round(Math.hypot(n, e, h - L.up))), a: Math.round(wrap(plan.to ? a + 180 : a)) % 360 };
  }

  // The flight code's own path finder (core/plan_path.h, compiled for the page):
  // the shortest way through all the points for a plane that cannot turn on the
  // spot. Without it (still loading) the straight lines are shown.
  let core = null; const seen = new Map();                           // the last few answers: the map asks every frame
  const useCore = (x) => { core = x; seen.clear(); };
  function way(plan, L = LIMITS) {
    if (!core || !plan.pts.length) return null;
    const key = JSON.stringify([plan, L]); let r = seen.get(key);
    if (r === undefined) { r = findWay(plan, L); if (seen.size > 7) seen.delete(seen.keys().next().value); seen.set(key, r); }
    return r;
  }
  // legs: [{ i, lap, pts: [[n, e], ...], len }]; inside: points whose corner is
  // turned inside of, to stay out of a no-fly area or the geofence.
  function findWay(plan, L) {
    if (plan.pts.length > MAX || plan.pts.some((p) => ![p.d, p.a, p.h, p.r].every(Number.isFinite))) return null;
    const N = plan.pts.length, laps = Math.max(1, Math.min(20, plan.laps | 0)), areas = L.areas || [];
    plan.pts.forEach((p, i) => { const c = xy(plan, p, L); core.fc_way_point(i, c[0], c[1], p.h, p.r || 0, core.fc_way_radius(p.spd === 2 ? 15 : 12, 0, L.bank || 40)); });
    areas.forEach((a, i) => core.fc_way_area(i, a.n1, a.e1, a.n2, a.e2, a.r, a.top));
    core.fc_way_run(N, laps, clean(plan.near || 0), areas.length, L.margin == null ? 8 : L.margin, L.fence || 0, L.up, L.reach);
    const legs = [];
    for (let lap = 0; lap < laps; lap++) for (let i = lap ? 0 : 1; i < N; i++) {
      const len = core.fc_way_leg(lap, i), pts = [];
      if (lap < 2) { const k = Math.max(1, Math.ceil(len / 3)); for (let q = 0; q <= k; q++) pts.push([core.fc_way_at(len * q / k, 0), core.fc_way_at(len * q / k, 1)]); }
      legs.push({ i, lap, pts, len });
    }
    const inside = plan.pts.map((_, i) => [i, core.fc_way_miss(i)]).filter((x) => x[1] > 0);
    return { legs, inside };
  }

  // The path: lines and circles, with length and time; pts: the way it is really
  // flown, corners included.
  function path(plan, L = LIMITS) {
    const flown = way(plan, L), legs = []; let m = 0, s = 0, from = null;
    for (let lap = 0; lap < plan.laps; lap++) plan.pts.forEach((p, i) => {
      const c = xy(plan, p, L), v = SPEED[p.spd] || SPEED[1];
      let to = c;
      if (p.r && from) {                                             // meets the circle where the line to its middle does
        const dx = from[0] - c[0], dy = from[1] - c[1], k = Math.abs(p.r) / Math.max(Math.hypot(dx, dy), 1); to = [c[0] + dx * k, c[1] + dy * k];
      } else if (p.r) to = [c[0] - Math.abs(p.r), c[1]];
      const g = from && flown ? flown.legs[lap * plan.pts.length + i - 1] : null, line = from ? Math.hypot(to[0] - from[0], to[1] - from[1]) : 0, len = g ? g.len : line;
      if (from) legs.push({ i, lap, a: from, b: to, line, len, pts: g ? g.pts : null });
      m += len; s += len / v;
      if (p.r) { const t = p.unit === "s" ? +p.amt : p.amt * 2 * Math.PI * Math.abs(p.r) / Math.max(v, SPEED[1]); s += t; m += t * Math.max(v, SPEED[1]); }
      from = to;
    });
    return { legs, m, s, inside: flown ? flown.inside : [], total: s + (plan.pts.length ? 95 : 0) };     // + finding the dongle, getting there, landing (95 s in the simulator)
  }

  // What stops the plan (errors) and what to know before flying it (warnings).
  function check(plan, L = LIMITS) {
    const errors = [], warnings = [], far = [], n = plan.pts.length, at = (i) => `Point ${i + 1}`;
    if (!n) errors.push("No points yet.");
    if (n > MAX) errors.push(`At most ${MAX} points.`);
    if (!(plan.laps >= 1 && plan.laps <= 20)) errors.push("1 to 20 rounds.");
    if (!((plan.near || 0) >= 0 && (plan.near || 0) <= NEAR)) errors.push(`Pass within: 0 to ${NEAR} m.`);
    plan.pts.forEach((p, i) => {
      if (![p.d, p.a, p.h, p.r, p.amt].every(Number.isFinite)) { errors.push(`${at(i)}: a number is missing.`); return; }
      if (p.d < 1 || p.d > 1000) errors.push(`${at(i)}: distance 1 to 1000 m.`);
      if (p.h < 3) errors.push(`${at(i)}: at least 3 m high.`);
      if (p.h > L.maxAlt - 1) errors.push(`${at(i)}: above the ceiling, ${L.maxAlt - 1} m (max_alt_m ${L.maxAlt}).`);
      if (ground(p.d, p.h, L.up) === null) errors.push(`${at(i)}: closer to the dongle than it is high.`);
      if (p.r && (Math.abs(p.r) < 30 || Math.abs(p.r) > 200)) errors.push(`${at(i)}: circle radius 30 to 200 m.`);
      if (p.r && !(p.unit === "s" ? p.amt >= 1 && p.amt <= 600 : p.amt >= 0.2 && p.amt <= 50)) errors.push(`${at(i)}: 0.2 to 50 turns, or 1 to 600 s.`);
      if (p.d + Math.abs(p.r) > 0.8 * L.reach) far.push(i + 1);
      if (p.r && Math.abs(p.r) < 45) warnings.push(`${at(i)}: a circle under 45 m drifts in wind.`);
      if (L.fence > 0 && p.d + Math.abs(p.r) > L.fence) errors.push(`${at(i)}: outside the geofence (${L.fence} m round the dongle).`);
    });
    if (errors.length) return { errors, warnings };
    if (far.length) warnings.push(`Point${far.length > 1 ? "s" : ""} ${far.join(", ")}: past ${Math.round(0.8 * L.reach)} m only the camera holds the position. If it is lost, the plane leaves ${far.length > 1 ? "them" : "it"} out.`);
    const P = path(plan, L), over = new Set();
    if (P.inside.length) warnings.push(`There is no way over point ${P.inside.map((x) => x[0] + 1).join(", ")} that keeps clear of the no-fly areas and the geofence, not even a loop. The plane turns inside the corner there and misses ${P.inside.length > 1 ? "them" : "it"} by about ${P.inside.map((x) => Math.round(x[1])).join(", ")} m.`);
    if (L.fence > 0) { const out = [...new Set(P.legs.filter((g) => g.pts && g.pts.some((q) => Math.hypot(q[0], q[1], plan.pts[g.i].h - L.up) > L.fence - 5)).map((g) => g.i + 1))]; if (out.length) warnings.push(`The way to point ${out.join(", ")} comes within 5 m of the geofence or past it. Past it the plane gives up the plan and comes back.`); }
    for (const g of P.legs) {                                        // low over the people at the ground station
      if (g.pts) { if (g.pts.some((q) => Math.hypot(...q) < 15)) over.add(g.i + 1); continue; }
      const dx = g.b[0] - g.a[0], dy = g.b[1] - g.a[1], q = g.len ? Math.max(0, Math.min(1, -(g.a[0] * dx + g.a[1] * dy) / (g.len * g.len))) : 0;
      if (Math.hypot(g.a[0] + q * dx, g.a[1] + q * dy) < 15) over.add(g.i + 1);
    }
    plan.pts.forEach((p, i) => { const c = xy(plan, p, L); if (p.r && Math.abs(Math.hypot(...c) - Math.abs(p.r)) < 15) over.add(i + 1); });
    if (over.size) warnings.push(`The way to point ${[...over].join(", ")} passes over the ground station.`);
    if (P.total > L.flightS) warnings.push(`About ${clock(P.total)} with take-off and landing, longer than the flight-time limit (${clock(L.flightS)}): it would land early.`);
    return { errors, warnings, path: P };
  }
  const clock = (s) => `${Math.floor(s / 60)}:${String(Math.round(s % 60)).padStart(2, "0")} min`;

  // CRC-16/CCITT over the numbers in tenths, as the plane works it out.
  const tenth = (v) => Math.floor(v * 10 + 0.5);
  const clean = (v) => tenth(v) / 10;
  function fields(plan, p) { return [clean(p.d), clean(radial(plan, p)) % 360, clean(p.h), p.spd | 0, clean(p.r || 0), p.r ? clean(p.amt) : 0, p.unit === "s" ? 1 : 0]; }
  function crc(numbers) {
    let c = 0xFFFF;
    for (const v of numbers) for (const b of [(v >> 8) & 255, v & 255]) { c ^= b << 8; for (let k = 0; k < 8; k++) c = (c & 0x8000 ? (c << 1) ^ 0x1021 : c << 1) & 0xFFFF; }
    return c;
  }
  const checksum = (plan) => crc([plan.pts.length, plan.laps, ...(clean(plan.near || 0) > 0 ? [tenth(plan.near)] : []), ...plan.pts.flatMap((p) => { const f = fields(plan, p); return [tenth(f[0]), tenth(f[1]), tenth(f[2]), f[3], tenth(f[4]), tenth(f[5]), f[6]]; })]);
  // The commands that load it: first, then the points, then the check.
  function commands(plan) {
    return { first: `plan new ${plan.pts.length} ${plan.laps}${clean(plan.near || 0) > 0 ? "/" + clean(plan.near) : ""}`,
      points: plan.pts.map((p, i) => { const f = fields(plan, p); return `plan ${i + 1} ${f.slice(0, 6).join("/")}${f[6] ? "s" : "t"}`; }),
      last: `plan ok ${checksum(plan)}` };
  }
  // A plan read from a file: only what is known, numbers as numbers.
  function read(o) {
    if (!o || !Array.isArray(o.pts)) throw new Error("not a flight plan");
    const num = (v, d) => (Number.isFinite(+v) ? +v : d);
    return { to: !!o.to, laps: Math.round(num(o.laps, 1)), near: Math.max(0, Math.min(NEAR, num(o.near, 0))), pts: o.pts.slice(0, MAX).map((p) => ({ d: num(p.d, 50), a: num(p.a, 0), h: num(p.h, 10), spd: Math.max(0, Math.min(2, num(p.spd, 1) | 0)), r: num(p.r, 0), amt: num(p.amt, 1), unit: p.unit === "s" ? "s" : "t" })) };
  }
  // Turns "from" angles into "to" angles or back; the points stay where they are.
  function setTo(plan, to) { if (plan.to !== to) { plan.to = to; for (const p of plan.pts) p.a = Math.round(wrap(p.a + 180) * 10) / 10; } }

  globalThis.FlightPlan = { MAX, NEAR, useCore, SPEED, LIMITS, blank, point, radial, ground, xy, fromXY, path, check, crc, checksum, commands, read, setTo, clock, wrap, angle180 };
})();
