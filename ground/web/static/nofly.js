/* No-fly areas: the numbers (drawn on the Flight plan page, planpanel.js). An area
 * is a line with a distance round it, a tree one with both ends the same; metres
 * north and east (magnetic) of the dongle, as in firmware core/no_fly.h. No page
 * needed: tests/test_plan.js runs it in Node, after flightplan.js.
 */
"use strict";
(function () {
  const MAX = 12, OVER = 4;                                          // m above an area's top is clear of it
  const area = (n, e, r = 8) => ({ n1: Math.round(n), e1: Math.round(e), n2: Math.round(n), e2: Math.round(e), r, top: 0 });
  const tenth = (v) => Math.floor(v * 10 + 0.5), clean = (v) => tenth(v) / 10;
  const fields = (a) => [a.n1, a.e1, a.n2, a.e2, a.r, a.top].map(clean);
  const checksum = (l) => FlightPlan.crc([l.length, ...l.flatMap((a) => fields(a).map(tenth))]);
  const commands = (l) => ({ first: `nofly new ${l.length}`, points: l.map((a, i) => `nofly ${i + 1} ${fields(a).join("/")}`), last: `nofly ok ${checksum(l)}` });
  // From a file or the settings: only what is known, within what the plane takes.
  const num = (v, d, lo, hi) => Math.max(lo, Math.min(hi, Number.isFinite(+v) ? +v : d));
  const read = (l) => (Array.isArray(l) ? l : []).slice(0, MAX).map((a) => ({ n1: num(a.n1, 0, -1000, 1000), e1: num(a.e1, 0, -1000, 1000), n2: num(a.n2, a.n1, -1000, 1000), e2: num(a.e2, a.e1, -1000, 1000), r: num(a.r, 8, 1, 200), top: num(a.top, 0, 0, 120) }));

  // Distance from a point to the area's edge, negative inside.
  function edge(a, n, e) {
    const dn = a.n2 - a.n1, de = a.e2 - a.e1, l2 = dn * dn + de * de, u = l2 > 0.01 ? Math.max(0, Math.min(1, ((n - a.n1) * dn + (e - a.e1) * de) / l2)) : 0;
    return Math.hypot(n - a.n1 - u * dn, e - a.e1 - u * de) - a.r;
  }
  // Past the ranging only the camera holds the position: up to 12 m more margin.
  const far = (n, e, reach = 150) => 12 * Math.max(0, Math.min(1, (Math.hypot(n, e) - 0.8 * reach) / (0.4 * reach)));
  // The plan against the areas. A point inside cannot be reached: an error. A leg
  // or circle through one: the plane goes round it.
  function check(plan, list, L, margin = 8) {
    const errors = [], warnings = [], at = (p) => FlightPlan.xy(plan, p, L), above = (a, h) => a.top > 0 && h > a.top + OVER;
    if (!plan.pts.length || !list.length) return { errors, warnings };
    const P = FlightPlan.path({ ...plan, laps: Math.min(2, plan.laps) }, L).legs;
    list.forEach((a, k) => {
      plan.pts.forEach((p, i) => { if (!p.r && !above(a, p.h) && edge(a, ...at(p)) < margin + far(...at(p), L.reach)) errors.push(`Point ${i + 1} is in or beside no-fly area ${k + 1}${edge(a, ...at(p)) >= margin ? `: so far from the dongle the plane keeps ${Math.round(margin + far(...at(p), L.reach))} m away` : ""}.`); });
      const cross = new Set();
      for (const g of P) {
        const to = plan.pts[g.i], from = plan.pts[(g.i + plan.pts.length - 1) % plan.pts.length]; if (above(a, Math.min(to.h, from.h))) continue;
        if (g.pts) { if (g.pts.some((q) => edge(a, q[0], q[1]) < margin)) cross.add(g.i + 1); continue; }
        for (let s = 0; s <= g.len; s += 2) if (edge(a, g.a[0] + (g.b[0] - g.a[0]) * s / g.len, g.a[1] + (g.b[1] - g.a[1]) * s / g.len) < margin) { cross.add(g.i + 1); break; }
      }
      plan.pts.forEach((p, i) => { if (!p.r || above(a, p.h)) return; const c = at(p); for (let q = 0; q < 72; q++) if (edge(a, c[0] + Math.abs(p.r) * Math.cos(q * Math.PI / 36), c[1] + Math.abs(p.r) * Math.sin(q * Math.PI / 36)) < margin) { cross.add(i + 1); break; } });
      if (cross.size) warnings.push(`The way to point ${[...cross].sort((x, y) => x - y).join(", ")} meets no-fly area ${k + 1}: the plane goes round it.`);
    });
    return { errors, warnings };
  }
  globalThis.NoFlyAreas = { MAX, OVER, far, area, checksum, commands, read, edge, check };
})();
