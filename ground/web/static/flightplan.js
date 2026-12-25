/* Flight plans: the numbers (the page is planpanel.js). A point is a straight-line
 * distance to the dongle, a magnetic angle and a height above the take-off ground,
 * as in firmware core/flight_plan.h. No page needed: tests/test_plan.js runs it in Node.
 */
"use strict";
(function () {
  const D2R = Math.PI / 180, MAX = 24, SPEED = [11.5, 14, 17];       // m/s, slow, normal, fast (as the simulators fly them)
  const LIMITS = { maxAlt: 30, up: 1, reach: 150, flightS: 180, fence: 0 };
  const wrap = (a) => ((a % 360) + 360) % 360;
  const angle180 = (a) => { a = wrap(a); return a > 180 ? a - 360 : a; };

  const blank = () => ({ to: false, laps: 1, pts: [] });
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

  // The path: lines and circles, with length and time. Turning corners is not in it.
  function path(plan, L = LIMITS) {
    const legs = []; let m = 0, s = 0, from = null;
    for (let lap = 0; lap < plan.laps; lap++) plan.pts.forEach((p, i) => {
      const c = xy(plan, p, L), v = SPEED[p.spd] || SPEED[1];
      let to = c;
      if (p.r && from) {                                             // meets the circle where the line to its middle does
        const dx = from[0] - c[0], dy = from[1] - c[1], k = Math.abs(p.r) / Math.max(Math.hypot(dx, dy), 1); to = [c[0] + dx * k, c[1] + dy * k];
      } else if (p.r) to = [c[0] - Math.abs(p.r), c[1]];
      const len = from ? Math.hypot(to[0] - from[0], to[1] - from[1]) : 0;
      if (from) legs.push({ i, lap, a: from, b: to, len });
      m += len; s += len / v;
      if (p.r) { const t = p.unit === "s" ? +p.amt : p.amt * 2 * Math.PI * Math.abs(p.r) / Math.max(v, SPEED[1]); s += t; m += t * Math.max(v, SPEED[1]); }
      from = to;
    });
    return { legs, m, s, total: s + (plan.pts.length ? 95 : 0) };     // + finding the dongle, getting there, landing (95 s in the simulator)
  }

  // What stops the plan (errors) and what to know before flying it (warnings).
  function check(plan, L = LIMITS) {
    const errors = [], warnings = [], far = [], n = plan.pts.length, at = (i) => `Point ${i + 1}`;
    if (!n) errors.push("No points yet.");
    if (n > MAX) errors.push(`At most ${MAX} points.`);
    if (!(plan.laps >= 1 && plan.laps <= 20)) errors.push("1 to 20 rounds.");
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
    for (const g of P.legs) {                                        // low over the people at the ground station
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
  function checksum(plan) {
    let c = 0xFFFF;
    const add = (v) => { for (const b of [(v >> 8) & 255, v & 255]) { c ^= b << 8; for (let k = 0; k < 8; k++) c = (c & 0x8000 ? (c << 1) ^ 0x1021 : c << 1) & 0xFFFF; } };
    add(plan.pts.length); add(plan.laps);
    for (const p of plan.pts) { const f = fields(plan, p); add(tenth(f[0])); add(tenth(f[1])); add(tenth(f[2])); add(f[3]); add(tenth(f[4])); add(tenth(f[5])); add(f[6]); }
    return c;
  }
  // The commands that load it: first, then the points, then the check.
  function commands(plan) {
    return { first: `plan new ${plan.pts.length} ${plan.laps}`,
      points: plan.pts.map((p, i) => { const f = fields(plan, p); return `plan ${i + 1} ${f.slice(0, 6).join("/")}${f[6] ? "s" : "t"}`; }),
      last: `plan ok ${checksum(plan)}` };
  }
  // A plan read from a file: only what is known, numbers as numbers.
  function read(o) {
    if (!o || !Array.isArray(o.pts)) throw new Error("not a flight plan");
    const num = (v, d) => (Number.isFinite(+v) ? +v : d);
    return { to: !!o.to, laps: Math.round(num(o.laps, 1)), pts: o.pts.slice(0, MAX).map((p) => ({ d: num(p.d, 50), a: num(p.a, 0), h: num(p.h, 10), spd: Math.max(0, Math.min(2, num(p.spd, 1) | 0)), r: num(p.r, 0), amt: num(p.amt, 1), unit: p.unit === "s" ? "s" : "t" })) };
  }
  // Turns "from" angles into "to" angles or back; the points stay where they are.
  function setTo(plan, to) { if (plan.to !== to) { plan.to = to; for (const p of plan.pts) p.a = Math.round(wrap(p.a + 180) * 10) / 10; } }

  globalThis.FlightPlan = { MAX, SPEED, LIMITS, blank, point, radial, ground, xy, fromXY, path, check, checksum, commands, read, setTo, clock, wrap, angle180 };
})();
