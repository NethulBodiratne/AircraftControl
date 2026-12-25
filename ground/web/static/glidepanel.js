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

/* The self-tuned speed (ECO, core/eco_speed.h) in words and as a curve. */
const ECO_STATE = ["switched off (eco 0): fixed throttle", "finding out how fast it flies: fixed throttle", "known, not used in this phase", "flying the tuned speed", "too slow for this bank: climb power"];
const ecoPerMetre = (e, v) => (e.p0 + e.p1 * v * v * v / 1000 + e.p2 * 10 / v) / v;   // J/m, level flight, still air
function renderEco() {
  const e = msg("ECO"), live = e && fresh("ECO", 9);
  setTag("eco-tag", !e ? "—" : !live ? "last flight" : ["off", "learning", "ready", "tuned", "slow"][e.st] || "—", live ? (e.st === 4 ? "crit" : e.st === 3 ? "ok" : e.st === 1 ? "warn" : "") : "");
  setText("eco-kv", e ? kv([
    ["State", ECO_STATE[e.st] || "—"],
    ["Airspeed", `${fmt(e.v, 1)} m/s ± ${fmt(e.sd, 1)}`],
    ["Speed it aims for", e.st >= 3 ? `${fmt(e.target, 1)} m/s` : "—"],
    ["Slowest safe speed now", `${fmt(e.floor, 1)} m/s`],
    ["Best for range", e.best > 0 ? `${fmt(e.best, 1)} m/s${e.best < e.floor ? " (the slowest safe speed counts)" : ""}` : "—"],
    ["Learned in flight", ["nothing yet", "airspeed from the wing's angle", "power curve", "airspeed and power curve"][e.known & 3]],
  ]) : `<span class="muted">Shown in flight.</span>`);
  const b = $("#btn-eco-reset"); if (b && !b.onclick) b.onclick = () => sendCmd("eco reset");
  drawEco($("#eco-plot"), e);
}
function drawEco(cv, e) {
  const c = cv && setupCanvas(cv); if (!c) return;
  const { ctx, w, h } = c; ctx.clearRect(0, 0, w, h); if (!e || !(e.p1 > 0) || !(e.p2 > 0)) return;
  const css = getComputedStyle(document.documentElement), col = (n) => css.getPropertyValue(n).trim() || "#888";
  const v0 = 6, v1 = 20, L = 34, R = 8, T = 8, B = 20, pts = []; for (let v = v0; v <= v1; v += 0.25) pts.push([v, ecoPerMetre(e, v)]);
  const top = Math.max(...pts.map((p) => p[1])) * 1.05, low = Math.min(...pts.map((p) => p[1])) * 0.85;
  const X = (v) => L + (v - v0) / (v1 - v0) * (w - L - R), Y = (y) => T + (top - y) / (top - low) * (h - T - B);
  ctx.font = "11px system-ui"; ctx.fillStyle = col("--muted"); ctx.textAlign = "center";
  for (let v = 8; v <= 20; v += 4) ctx.fillText(`${v}`, X(v), h - 6); ctx.textAlign = "left"; ctx.fillText("m/s", L, h - 6);
  ctx.textAlign = "right"; ctx.fillText(top.toFixed(1), L - 4, T + 9); ctx.fillText(low.toFixed(1), L - 4, h - B); ctx.fillText("J/m", L - 4, (T + h - B) / 2);
  if (e.floor > v0) { ctx.globalAlpha = 0.15; ctx.fillStyle = col("--crit"); ctx.fillRect(L, T, X(Math.min(e.floor, v1)) - L, h - T - B); ctx.globalAlpha = 1; }
  ctx.strokeStyle = col("--accent"); ctx.lineWidth = 2; ctx.beginPath(); pts.forEach(([v, y], i) => i ? ctx.lineTo(X(v), Y(y)) : ctx.moveTo(X(v), Y(y))); ctx.stroke();
  if (e.v > v0 && e.v < v1) { ctx.fillStyle = col("--ok"); ctx.beginPath(); ctx.arc(X(e.v), Y(ecoPerMetre(e, e.v)), 5, 0, 7); ctx.fill(); }
}
