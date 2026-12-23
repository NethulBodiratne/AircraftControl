/* Glide range (GLD, GLP) on the map and in words. Globals from app.js. */
"use strict";
const GLIDE_SRC = ["nothing", "the original runway", "the take-off point", "a spot beside the dongle"];
function glideMsg() { const s = msg("SYS"); return s && s.airborne && fresh("GLD", 6) ? msg("GLD") : null; }
function glideText(active) {
  const g = glideMsg(); if (!g) return "circling down to land";
  if (active) return g.active && g.active < 5 ? `gliding to ${GLIDE_SRC[g.src]}${g.active === 4 ? ", on final" : ""}` : "nothing in glide range: circling down to land";
  return g.src ? `${GLIDE_SRC[g.src]} in glide range` : "no landing spot in glide range";
}
function renderGlide() {
  const g = glideMsg(); setTag("gl-tag", g ? (g.active && g.active < 5 ? "gliding" : g.src ? "in reach" : "out of reach") : "—", g ? (g.src ? "ok" : "warn") : "");
  setText("gl-kv", g ? kv([
    ["With the motor off now", esc(glideText(g.active > 0))],
    ["Height to give away", `${fmt(g.have, 1)} m`], ["Height the path costs", g.need > 0 ? `${fmt(g.need, 1)} m${g.src ? ` over ${fmt(g.len, 0)} m` : " (too much)"}` : "—"],
    ["Glide ratio", `${fmt(g.ld, 1)} : 1 at ${fmt(g.v, 0)} m/s${msg("SYS").phase === "EMLAND" ? ", measured in this glide" : ""}`], ["Straight ahead, still air", `${fmt(Math.max(0, g.have) * g.ld, 0)} m`],
  ]) : `<span class="muted">Shown in flight.</span>`);
}
function drawGlide(ctx, X, Y, compact) {
  const g = glideMsg(), n = fresh("NAV", 3) ? msg("NAV") : null; if (!g || !n || !n.mode || !(g.have > 0)) return;
  const at = navShown(n), col = "#ff8f3f"; ctx.save(); ctx.strokeStyle = ctx.fillStyle = col;
  if (g.active === 0 || g.active === 5) {                   // how far straight ahead, with the wind
    ctx.lineWidth = 1.2; ctx.globalAlpha = 0.75; ctx.setLineDash([5, 5]); ctx.beginPath(); let up = true;
    for (let a = 0; a <= 72; a++) { const d = a * Math.PI / 36, al = n.wn * Math.cos(d) + n.we * Math.sin(d), ac = -n.wn * Math.sin(d) + n.we * Math.cos(d), q = g.v * g.v - ac * ac; if (!(q > 0)) { up = true; continue; } const r = Math.max(0, g.have * g.ld * (Math.sqrt(q) + al) / g.v), x = X(at.pe + r * Math.sin(d)), y = Y(at.pn + r * Math.cos(d)); up ? ctx.moveTo(x, y) : ctx.lineTo(x, y); up = false; }
    ctx.stroke(); ctx.setLineDash([]);
  }
  if (g.src) {
    const p = fresh("GLP", 2) ? msg("GLP") : null, pts = []; if (p && p.raw) { const r = p.raw.map(Number); for (let i = 0; i < r[1]; i++) pts.push([r[2 + 2 * i], r[3 + 2 * i]]); }
    ctx.globalAlpha = g.active ? 1 : 0.7; ctx.lineWidth = g.active ? 3 : 2; ctx.beginPath(); ctx.moveTo(X(at.pe), Y(at.pn));
    if (pts.length) pts.forEach(([a, b]) => ctx.lineTo(X(b), Y(a))); else ctx.lineTo(X(g.e), Y(g.n));
    ctx.stroke(); ctx.beginPath(); ctx.arc(X(g.e), Y(g.n), 4, 0, 7); ctx.fill();
    if (!compact) { ctx.globalAlpha = 1; ctx.font = `11px ${cssVar("--mono")}`; ctx.fillText(g.active ? "gliding here" : "would glide here", X(g.e) + 7, Y(g.n) - 6); }
  }
  ctx.restore();
}
