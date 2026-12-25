/* What the camera saw in flight, kept for the next one. Obstacles the detector
 * was sure of are remembered by their place from the dongle; on the ground the
 * Flight plan page suggests them as no-fly areas, which the plane then keeps out
 * of by itself, without the camera or the link. Nothing is added unasked.
 * No page needed: tests/test_plan.js runs it in Node, after nofly.js.
 */
"use strict";
(function () {
  const MAX = 60, SAME = 9;                                          // m between two sightings of one thing
  const HITS = 5, KINDS = new Set(["tree", "building", "pole", "fence"]);
  // (What stayed below the horizon may be a patch of ground: that looks a metre or two high at most.)
  // k: a track of obstacles.js (metres from the take-off point), dongle: where the
  // dongle is in the same metres. Changes list; true: something new or moved.
  function note(list, k, dongle, flight) {
    const cls = ["tree", ...Object.keys(k.votes)].reduce((a, c) => ((k.votes[c] || 0) > (k.votes[a] || 0) ? c : a));
    if (k.hits < HITS || k.p < 0.6 || !KINDS.has(cls) || !(k.top > (k.tall ? 2.5 : 5)) || (!k.tall && k.hits < 10) || k.far < 12) return false;
    const n = k.n - dongle.n, e = k.e - dongle.e, r = Math.min(25, k.r), top = Math.min(60, k.top);
    const same = list.find((o) => Math.hypot(o.n - n, o.e - e) < SAME + 0.5 * (o.r + r));
    if (!same) { if (list.length >= MAX) return false; list.push({ n, e, r, top, cls, w: k.hits, hits: k.hits, id: k.id, flight, flights: 1 }); return true; }
    if (same.id === k.id && same.flight === flight) {                // the same look at it, better now
      if (k.hits <= same.hits) return false; const old = same.w - same.hits, w = old + k.hits; if (!old) Object.assign(same, { n, e, r, top, cls }); else mix(same, n, e, r, top, (k.hits - same.hits) / w); same.w = w; same.hits = k.hits;
    } else { mix(same, n, e, r, top, k.hits / (same.w + k.hits)); if (same.flight !== flight) same.flights++; Object.assign(same, { w: Math.min(200, same.w + k.hits), hits: k.hits, id: k.id, flight }); }
    return true;
  }
  function mix(o, n, e, r, top, u) { o.n += u * (n - o.n); o.e += u * (e - o.e); o.r += u * (r - o.r); o.top = Math.max(o.top + u * (top - o.top), o.top * 0.8); }
  // As a no-fly area: a little larger than it looked.
  const area = (o) => ({ n1: Math.round(o.n), e1: Math.round(o.e), n2: Math.round(o.n), e2: Math.round(o.e), r: Math.max(3, Math.ceil(o.r + 2)), top: Math.ceil(o.top + 3) });
  // Those no area covers yet, nearest to the way of the plan (legs) first.
  function open(list, areas, legs = []) {
    const pts = legs.flatMap((g) => g.pts || [g.a, g.b]), d = (o) => (pts.length ? Math.min(...pts.map((q) => Math.hypot(q[0] - o.n, q[1] - o.e))) - o.r : Math.hypot(o.n, o.e));
    return list.filter((o) => !areas.some((a) => NoFlyAreas.edge(a, o.n, o.e) < 3)).map((o) => ({ o, d: d(o) })).sort((a, b) => a.d - b.d);
  }
  const num = (v) => Number.isFinite(+v);
  const read = (l) => (Array.isArray(l) ? l : []).filter((o) => o && num(o.n) && num(o.e) && num(o.r) && num(o.top)).slice(0, MAX).map((o) => ({ n: +o.n, e: +o.e, r: +o.r, top: +o.top, cls: KINDS.has(o.cls) ? o.cls : "tree", w: +o.w || 1, hits: +o.hits || 1, id: -1, flight: -1, flights: +o.flights || 1 }));
  globalThis.SeenObstacles = { MAX, note, area, open, read };
})();
