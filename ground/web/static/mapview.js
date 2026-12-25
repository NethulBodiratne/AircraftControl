/* Zoom and move for the maps, and the simulated field drawn on them.
 * Wheel or pinch zooms at the pointer, dragging moves, double-click (or Fit)
 * goes back to showing everything. Globals from app.js.
 */
"use strict";
function mapView(cv) {
  if (cv._view) return cv._view;
  const v = cv._view = { k: 1, n: 0, e: 0, base: 1, pts: new Map(), pinch: 0 };
  const at = (ev) => { const r = cv.getBoundingClientRect(); return [ev.clientX - r.left, ev.clientY - r.top, r.width, r.height]; };
  v.zoom = (f, x, y) => {                                   // keep the place under (x, y) where it is
    const w = cv.clientWidth, h = cv.clientHeight, k = Math.max(0.5, Math.min(60, v.k * f)), s0 = v.base * v.k, s1 = v.base * k; if (x == null) { x = w / 2; y = h / 2; }
    v.e += (x - w / 2) * (1 / s0 - 1 / s1); v.n -= (y - h / 2) * (1 / s0 - 1 / s1); v.k = k;
  };
  v.fit = () => { v.k = 1; v.n = v.e = 0; };
  cv.style.touchAction = "none"; cv.style.cursor = "grab";
  cv.addEventListener("wheel", (ev) => { ev.preventDefault(); const [x, y] = at(ev); v.zoom(Math.exp(-ev.deltaY * (ev.deltaMode ? 0.05 : 0.0016)), x, y); }, { passive: false });
  cv.addEventListener("pointerdown", (ev) => { v.pts.set(ev.pointerId, at(ev)); try { cv.setPointerCapture(ev.pointerId); } catch (e) { /* synthetic event */ } cv.style.cursor = "grabbing"; v.pinch = 0; });
  cv.addEventListener("pointermove", (ev) => {
    const p = v.pts.get(ev.pointerId); if (!p) return; const q = at(ev); v.pts.set(ev.pointerId, q);
    if (v.pts.size === 1) { const s = v.base * v.k; v.e -= (q[0] - p[0]) / s; v.n += (q[1] - p[1]) / s; }
    else if (v.pts.size === 2) { const [a, b] = [...v.pts.values()], d = Math.hypot(a[0] - b[0], a[1] - b[1]); if (v.pinch) v.zoom(d / v.pinch, (a[0] + b[0]) / 2, (a[1] + b[1]) / 2); v.pinch = d; }
  });
  const up = (ev) => { v.pts.delete(ev.pointerId); v.pinch = 0; if (!v.pts.size) cv.style.cursor = "grab"; };
  cv.addEventListener("pointerup", up); cv.addEventListener("pointercancel", up);
  cv.addEventListener("dblclick", v.fit);
  const bar = document.createElement("div"); bar.className = "mapbtns";
  for (const [t, title, f] of [["+", "Zoom in", () => v.zoom(1.5)], ["\u2212", "Zoom out", () => v.zoom(1 / 1.5)], ["Fit", "Show everything", v.fit]]) { const b = document.createElement("button"); b.type = "button"; b.textContent = t; b.title = title; b.onclick = f; bar.appendChild(b); }
  if (cv.parentElement) cv.parentElement.appendChild(bar);
  return v;
}
// r: metres from the middle that must fit. -> scale and the two axes
function mapAxes(cv, w, h, r) {
  const v = mapView(cv); v.base = Math.min(w, h) / 2 / r; const sc = v.base * v.k;
  return { v, sc, X: (e) => w / 2 + (e - v.e) * sc, Y: (n) => h / 2 - (n - v.n) * sc };
}
function mapGrid(ctx, w, h, a) {
  const step = niceStep(Math.min(w, h) / a.sc / 4); ctx.strokeStyle = cssVar("--line"); ctx.lineWidth = 1; ctx.beginPath();
  for (let e = Math.ceil((a.v.e - w / 2 / a.sc) / step) * step; a.X(e) < w; e += step) { ctx.moveTo(a.X(e), 0); ctx.lineTo(a.X(e), h); }
  for (let n = Math.ceil((a.v.n - h / 2 / a.sc) / step) * step; a.Y(n) > 0; n += step) { ctx.moveTo(0, a.Y(n)); ctx.lineTo(w, a.Y(n)); }
  ctx.stroke(); return step;
}
// The simulated field from above. [on, oe]: the map's origin on the field.
function drawFieldMap(ctx, X, Y, sc, on = 0, oe = 0, alpha = 1) {
  if (!sim || !sim.field) return; const F = sim.field, x = (e) => X(e - oe), y = (n) => Y(n - on);
  ctx.save(); ctx.globalAlpha = alpha;
  if (F.h) {                                                // hills: height as light and dark, one picture per field
    if (!F._pic) { const c = document.createElement("canvas"), k = 90; c.width = c.height = k; const g = c.getContext("2d"), im = g.createImageData(k, k); for (let i = 0; i < k; i++) for (let j = 0; j < k; j++) { const z = F.height(540 - (i + 0.5) * 12, (j + 0.5) * 12 - 540), p = 4 * (i * k + j), up = z > 0; im.data[p] = up ? 190 : 40; im.data[p + 1] = up ? 160 : 90; im.data[p + 2] = up ? 90 : 120; im.data[p + 3] = Math.min(110, Math.abs(z) * 12); } g.putImageData(im, 0, 0); F._pic = c; }
    ctx.drawImage(F._pic, x(-540), y(540), 1080 * sc, 1080 * sc);
  }
  for (const p of F.patches) { ctx.save(); ctx.translate(x(p.e), y(p.n)); ctx.rotate(p.rot || 0); ctx.fillStyle = p.kind === "pond" ? "#3f7fae" : "rgba(170,150,70,.35)"; ctx.beginPath(); if (p.kind === "pond") ctx.ellipse(0, 0, p.re * sc, p.rn * sc, 0, 0, 7); else ctx.rect(-p.re * sc, -p.rn * sc, 2 * p.re * sc, 2 * p.rn * sc); ctx.fill(); ctx.restore(); }
  for (const r of F.roads) { ctx.strokeStyle = r.kind === "road" ? "#7a7d82" : "#9c875f"; ctx.lineWidth = Math.max(1, r.w * sc); ctx.beginPath(); ctx.moveTo(x(r.e1), y(r.n1)); ctx.lineTo(x(r.e2), y(r.n2)); ctx.stroke(); }
  for (const q of F.walls) { ctx.strokeStyle = q.cls === "hedge" ? "#3f7a34" : "#9a7b52"; ctx.lineWidth = Math.max(1, sc); ctx.beginPath(); ctx.moveTo(x(q.e1), y(q.n1)); ctx.lineTo(x(q.e2), y(q.n2)); ctx.stroke(); }
  for (const o of F.objects) { ctx.fillStyle = o.cls === "tree" ? "#3fb950" : o.cls === "pole" ? "#8a7250" : "#a8927e"; ctx.beginPath(); const r = Math.max(o.cls === "pole" ? 1 : 2, o.r * sc); if (o.cls === "building") ctx.rect(x(o.e) - r, y(o.n) - r, 2 * r, 2 * r); else ctx.arc(x(o.e), y(o.n), r, 0, 7); ctx.fill(); }
  ctx.restore();
}
