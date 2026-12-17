/* Navigation & radio monitor: camera navigation (VIO on the Pi), the
 * navigation filter, the radio link to the ground dongle and FTM ranging, at
 * a glance. Fed only by telemetry (NAV, PI, LNK), so it works the same with
 * the real plane; in the simulator it also draws the truth for comparison.
 *
 *   Developer -> Navigation & radio : status tiles, map, FTM timeline, charts
 *   Pilot screen                    : a compact card (four lamps + mini map)
 *
 * Uses the helpers and state of app.js ($, msg, fresh, S, sim, COLORS ...).
 */
"use strict";

const NAV_MODES = ["OFF", "VIO", "DEAD RECKONING", "LOST"];
const VIO_STATES = ["off", "starting", "tracking", "degraded", "LOST"];
const VIO_REQ = ["off", "standby", "running"];
const NAVM = {
  path: [], lastNavT: null, wasArmed: false,
  ftm: [], prevRun: 0, lastLnkT: null,      // FTM sessions seen in LNK (real plane)
  tiers: [],                                // [t, tier] link tier history
};

// Clock of the timeline: the simulator's own time when simulating (it can run
// faster than real time), the ground station's otherwise.
function navClock() { return S.demo && sim ? sim.t : now(); }

// ---- per-frame bookkeeping (called from app.js frame()) ---------------------
function navUpdate() {
  const t = navClock(), sys = msg("SYS"), n = fresh("NAV", 3) ? msg("NAV") : null, l = fresh("LNK", 4) ? msg("LNK") : null;
  const armed = !!(sys && sys.armed);
  if (armed && !NAVM.wasArmed) { NAVM.path = []; NAVM.ftm = []; }   // the navigation's origin resets at arming
  NAVM.wasArmed = armed;
  if (n && n.t_ms !== NAVM.lastNavT) {
    NAVM.lastNavT = n.t_ms;
    if (n.mode >= 1) {
      const last = NAVM.path[NAVM.path.length - 1];
      if (!last || Math.hypot(n.pn - last[0], n.pe - last[1]) > 1) NAVM.path.push([n.pn, n.pe]);
      if (NAVM.path.length > 3000) NAVM.path.shift();
    }
  }
  if (l && l.t_ms !== NAVM.lastLnkT) {
    NAVM.lastLnkT = l.t_ms;
    NAVM.tiers.push([t, l.tier, l.lr]);
    while (NAVM.tiers.length && NAVM.tiers[0][0] < t - 90) NAVM.tiers.shift();
    // Sessions often run back to back, so a session also ends when the last
    // session's result changes or when it has run past its planned length.
    const dur = ftmSessionS(l.frames, l.period_ms), cur = NAVM.ftm[NAVM.ftm.length - 1];
    const open = cur && cur.ok === null;
    const ended = open && (!l.ftm_run || l.valid_pct !== NAVM.prevValid || t - cur.t0 > (cur.t1 - cur.t0) + 0.8);
    if (ended) { cur.t1 = t; cur.ok = l.range_src === 1 && l.range_age_ms < 3000; }
    if (l.ftm_run && (!open || ended)) NAVM.ftm.push({ t0: t, t1: t + dur, frames: l.frames, period: l.period_ms, ok: null });
    NAVM.prevRun = l.ftm_run; NAVM.prevValid = l.valid_pct;
    while (NAVM.ftm.length && NAVM.ftm[0].t1 < t - 90) NAVM.ftm.shift();
  }
  // Simulator: the truth beside the estimate (the real plane cannot know it).
  if (S.demo && sim && sim.navTruth) {
    const tr = sim.navTruth();
    pushH("true_dist", Math.hypot(tr.pos[0], tr.pos[1]), t);
    if (tr.mode >= 1) pushH("nav_err", Math.hypot(tr.est[0] - tr.pos[0], tr.est[1] - tr.pos[1]), t);
  }
}

// FTM session length: 4 bursts up to 24 frames, 8 above, one burst a period.
function ftmSessionS(frames, periodMs) { return ((frames || 0) <= 24 ? 4 : 8) * (periodMs || 0) / 1000; }

// ---- status of each part ----------------------------------------------------
function navStatus() {
  const sys = msg("SYS"), armed = !!(sys && sys.armed);
  const n = fresh("NAV", 3) ? msg("NAV") : null, p = fresh("PI", 5) ? msg("PI") : null, l = fresh("LNK", 4) ? msg("LNK") : null;
  const out = {};
  // Position
  if (!n) out.pos = { cls: "", v: "no data", s: "no NAV telemetry" };
  else {
    const mode = n.mode | 0;
    out.pos = { cls: ["", "ok", "warn", "crit"][mode] || "", v: NAV_MODES[mode] || "?",
      s: mode ? `±${fmt(n.pos_sd, 0)} m · ${fmt(Math.hypot(n.pn, n.pe), 0)} m from home` : (armed ? "waiting for VIO or lift-off" : "starts when armed") };
    if (S.demo && sim && sim.navTruth && mode) {
      const tr = sim.navTruth(); out.pos.s += ` · true error ${fmt(Math.hypot(tr.est[0] - tr.pos[0], tr.est[1] - tr.pos[1]), 0)} m`;
    }
  }
  // VIO
  if (!n) out.vio = { cls: "", v: "no data", s: "" };
  else {
    const req = p ? p.vio_req | 0 : 0, st = p && p.alive && req !== 2 ? 0 : n.vio_st | 0;
    const cls = st === 2 ? "ok" : st === 4 ? (armed ? "crit" : "warn") : st === 1 || st === 3 ? "warn" : "";
    out.vio = { cls, v: VIO_STATES[st] || "?", feats: n.features | 0,
      s: st ? `scale ×${fmt(n.vio_scale, 2)} · heading offset ${fmt(n.vio_hdg_off, 0)}° · ${num(n.vio_age_ms) && n.vio_age_ms < 60000 ? fmt(n.vio_age_ms, 0) + " ms old" : "no frame yet"}`
        : (req ? "Pi asked to run" : "not running (camera off until armed)") };
  }
  // Pi
  if (!p) out.pi = { cls: "", v: "no data", s: "no PI telemetry" };
  else if (!p.alive) out.pi = { cls: p.vio_req ? "crit" : "warn", v: "NOT ANSWERING", s: p.vio_req ? "camera navigation unavailable" : "off or booting" };
  else out.pi = { cls: p.temp_c >= 75 || p.lag_ms > 150 ? "warn" : "ok", v: `VIO ${VIO_REQ[p.vio_req | 0] || "?"}`,
    s: `CPU ${fmt(p.cpu_pct, 0)} % · ${fmt(p.temp_c, 0)} °C · lag ${fmt(p.lag_ms, 0)} ms${p.dropped ? ` · ${p.dropped} dropped` : ""}` };
  // Radio link
  if (!l) out.link = { cls: "", v: "no dongle", s: "direct Wi-Fi or USB link (no LNK telemetry)" };
  else {
    const tier = l.tier | 0;
    out.link = { cls: ["ok", "warn", "warn", "crit"][tier], v: ["GOOD", "WEAK", "SLIM", "LOST"][tier] + (l.lr ? " · LR" : ""),
      rssi: l.rssi === 127 ? NaN : l.rssi, s: `${l.rssi === 127 ? "—" : l.rssi + " dBm"} · ${fmt(l.loss, 0)} % heartbeats lost${l.lr ? " · long-range mode" : ""}` };
  }
  // FTM
  if (!l) out.ftm = { cls: "", v: "—", s: "" };
  else {
    const reason = FTM_REASONS[l.reason] || "?", paused = !l.ftm_run && [0, 1, 2, 3, 8].includes(l.reason | 0) && (l.reason | 0) !== 8;
    const sess = NAVM.ftm[NAVM.ftm.length - 1], t = navClock();
    const prog = l.ftm_run && sess && sess.ok === null ? clamp((t - sess.t0) / Math.max(0.2, sess.t1 - sess.t0), 0, 1) : 0;
    out.ftm = { cls: l.reason === 3 ? "warn" : paused ? "" : "ok", v: l.ftm_run ? `${l.frames} × ${l.period_ms} ms` : "paused", prog,
      s: `${reason} · session ${fmt(ftmSessionS(l.frames, l.period_ms), 1)} s` +
        (num(l.valid_pct) && l.valid_pct > 0 ? ` · last ${fmt(l.valid_pct, 0)} % valid${num(l.scatter) ? `, ±${fmt(l.scatter, 1)} m` : ""}` : "") };
  }
  // Range to the dongle
  if (!l || !(l.range > 0)) out.rng = { cls: "", v: "—", s: l ? "no range yet" : "" };
  else {
    const src = l.range_src | 0, age = l.range_age_ms / 1000, est = n && n.mode ? Math.hypot(n.pn, n.pe) : NaN;
    out.rng = { cls: age > 10 ? "warn" : src === 1 ? "ok" : "warn", v: `${src === 3 ? "≥ " : ""}${fmt(l.range, 0)} m`,
      s: `${RANGE_SRC[src] || "?"}, ${fmt(age, 1)} s ago${num(est) ? ` · estimate ${fmt(est, 0)} m from home` : ""}` };
  }
  // Airspeed source
  const sen = msg("SEN"), alt = msg("ALT");
  const pitot = sen && sen.airspeed_ok && alt && alt.airspeed >= 0;
  out.aspd = { cls: pitot ? "ok" : n && n.mode ? "ok" : "", v: pitot ? "pitot" : "model",
    s: `${n ? fmt(n.va, 1) + " m/s in the navigation" : "—"}${pitot ? ` · pitot ${fmt(alt.airspeed, 1)} m/s` : " · thrust − drag (no pitot)"}` };
  return out;
}

function tileHtml(id, title, st, extra = "") {
  return `<div class="ntile ${st.cls}" id="nt-${id}"><div class="nt-h">${title}</div><div class="nt-v">${esc(st.v)}</div>${extra}<div class="nt-s">${esc(st.s || "")}</div></div>`;
}
function rssiBar(rssi) {
  // −100 … −30 dBm, marks at the weak (−75) and slim (−85) thresholds and the sensitivity (−90)
  const pos = (d) => clamp((d + 100) / 70 * 100, 0, 100);
  return `<div class="nt-meter"><div class="nt-fill" style="width:${num(rssi) ? pos(rssi) : 0}%"></div>` +
    [[-90, "sens"], [-85, "slim"], [-75, "weak"]].map(([d, k]) => `<i style="left:${pos(d)}%" title="${k} ${d} dBm"></i>`).join("") + `</div>`;
}
function featBar(f) { return `<div class="nt-meter"><div class="nt-fill" style="width:${clamp(f / 150 * 100, 0, 100)}%"></div><i style="left:${30 / 150 * 100}%" title="few features"></i></div><div class="nt-s">${f} features</div>`; }
function progBar(p) { return `<div class="nt-meter"><div class="nt-fill run" style="width:${(p * 100).toFixed(0)}%"></div></div>`; }

function navWorst(st) {
  const order = { crit: 3, warn: 2, ok: 1, "": 0 };
  return Object.values(st).reduce((w, s) => (order[s.cls] > order[w] ? s.cls : w), "");
}

// ---- developer tab -----------------------------------------------------------
function renderNavTab() {
  const st = navStatus();
  setText("nav-tiles",
    tileHtml("pos", "Position", st.pos) +
    tileHtml("vio", "Camera VIO", st.vio, st.vio.feats != null ? featBar(st.vio.feats) : "") +
    tileHtml("pi", "Pi Zero", st.pi) +
    tileHtml("link", "Radio link", st.link, st.link.rssi !== undefined ? rssiBar(st.link.rssi) : "") +
    tileHtml("ftm", "FTM ranging", st.ftm, st.ftm.prog !== undefined ? progBar(st.ftm.prog) : "") +
    tileHtml("rng", "Range to dongle", st.rng) +
    tileHtml("aspd", "Airspeed source", st.aspd));
  drawNavMap($("#nav-map"), false);
  drawFtmTimeline($("#nav-ftm"));
  const n = fresh("NAV", 3) ? msg("NAV") : null;
  setText("nav-kv", n ? kv([
    ["Mode", NAV_MODES[n.mode] || "?"], ["Position N / E", `${fmt(n.pn, 1)} / ${fmt(n.pe, 1)} m`], ["Uncertainty", `±${fmt(n.pos_sd, 1)} m`],
    ["Ground velocity N / E", `${fmt(n.vn, 1)} / ${fmt(n.ve, 1)} m/s`], ["Wind N / E", `${fmt(n.wn, 1)} / ${fmt(n.we, 1)} m/s`],
    ["Airspeed (filter)", `${fmt(n.va, 1)} m/s`], ["VIO height", `${fmt(n.vio_h, 1)} m`], ["VIO scale", `×${fmt(n.vio_scale, 3)}`],
    ["VIO heading offset", `${fmt(n.vio_hdg_off, 1)}°`], ["Rejected updates", n.rejects],
  ]) : `<span class="muted">No NAV telemetry yet.</span>`);
  return navWorst(st);
}

// ---- map: estimate, uncertainty, radio range, (simulator) truth -------------
function drawNavMap(cv, compact) {
  if (!cv || cv.offsetParent === null) return;
  const c = setupCanvas(cv); if (!c) return;
  const { ctx, w, h } = c; ctx.clearRect(0, 0, w, h);
  const n = fresh("NAV", 3) ? msg("NAV") : null, l = fresh("LNK", 4) ? msg("LNK") : null;
  const tr = S.demo && sim && sim.navTruth ? sim.navTruth() : null;
  const pts = NAVM.path.slice();
  if (tr) for (const p of tr.track) pts.push(p);
  if (n && n.mode) pts.push([n.pn + n.pos_sd, n.pe + n.pos_sd], [n.pn - n.pos_sd, n.pe - n.pos_sd]);
  let r = 60; for (const p of pts) if (p) r = Math.max(r, Math.abs(p[0]) * 1.1, Math.abs(p[1]) * 1.1);
  if (l && l.range > 0 && l.range < 3 * r) r = Math.max(r, l.range * 1.05);
  const sc = Math.min(w, h) / 2 / r, X = (e) => w / 2 + e * sc, Y = (nn) => h / 2 - nn * sc;
  const font = (px) => `${px}px ${cssVar("--mono")}`;
  // grid
  ctx.strokeStyle = cssVar("--line"); ctx.lineWidth = 1;
  const step = niceStep(r / 2);
  for (let v = -Math.floor(r / step) * step; v <= r; v += step) { ctx.beginPath(); ctx.moveTo(X(v), 0); ctx.lineTo(X(v), h); ctx.moveTo(0, Y(v)); ctx.lineTo(w, Y(v)); ctx.stroke(); }
  ctx.fillStyle = cssVar("--muted"); ctx.font = font(11); ctx.textAlign = "left";
  if (!compact) ctx.fillText(`grid ${step} m · north up · dongle at the take-off point`, 6, 14);
  paintRunway(ctx, X, Y);
  // home radius (link_home_r_m) and the radio range ring
  const homeR = paramValue("link_home_r_m") || 25;
  ctx.strokeStyle = cssVar("--muted"); ctx.setLineDash([2, 4]); ctx.beginPath(); ctx.arc(X(0), Y(0), homeR * sc, 0, 7); ctx.stroke(); ctx.setLineDash([]);
  if (l && l.range > 0 && l.range_age_ms < 15000) {
    const src = l.range_src | 0, col = src === 1 ? COLORS.c : COLORS.b;
    ctx.strokeStyle = col; ctx.lineWidth = src === 1 ? 2 : 1.5; ctx.globalAlpha = l.range_age_ms > 5000 ? 0.4 : 0.9;
    if (src !== 1) ctx.setLineDash([6, 5]);
    ctx.beginPath(); ctx.arc(X(0), Y(0), l.range * sc, 0, 7); ctx.stroke(); ctx.setLineDash([]); ctx.globalAlpha = 1;
    if (!compact) { ctx.fillStyle = col; ctx.font = font(11); ctx.fillText(`${src === 3 ? "≥ " : ""}${l.range.toFixed(0)} m ${RANGE_SRC[src]}`, X(0) + l.range * sc * 0.7 + 4, Y(0) - l.range * sc * 0.7 - 4); }
  }
  // truth (simulator only)
  if (tr && tr.track.length) {
    ctx.strokeStyle = cssVar("--muted"); ctx.lineWidth = 1.5; ctx.setLineDash([4, 3]); ctx.beginPath();
    tr.track.forEach(([a, b], i) => (i ? ctx.lineTo(X(b), Y(a)) : ctx.moveTo(X(b), Y(a)))); ctx.stroke(); ctx.setLineDash([]);
  }
  // the navigation's own track and estimate
  ctx.strokeStyle = COLORS.a; ctx.lineWidth = 2; ctx.beginPath();
  NAVM.path.forEach(([a, b], i) => (i ? ctx.lineTo(X(b), Y(a)) : ctx.moveTo(X(b), Y(a)))); ctx.stroke();
  if (n && n.mode) {
    const col = n.mode === 1 ? COLORS.a : n.mode === 2 ? COLORS.b : COLORS.e;
    ctx.fillStyle = col; ctx.globalAlpha = 0.15; ctx.beginPath(); ctx.arc(X(n.pe), Y(n.pn), Math.max(3, n.pos_sd * sc), 0, 7); ctx.fill();
    ctx.globalAlpha = 1; ctx.strokeStyle = col; ctx.lineWidth = 1.5; ctx.stroke();
    ctx.beginPath(); ctx.arc(X(n.pe), Y(n.pn), 4, 0, 7); ctx.fillStyle = col; ctx.fill();
    // wind arrow (where the wind blows to), top right
    if (!compact && num(n.wn) && Math.hypot(n.wn, n.we) > 0.3) {
      const cx = w - 40, cy = 40, k = 6, wn = n.wn, we = n.we;
      ctx.strokeStyle = cssVar("--text"); ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(cx - we * k / 2, cy + wn * k / 2); ctx.lineTo(cx + we * k / 2, cy - wn * k / 2); ctx.stroke();
      ctx.beginPath(); ctx.arc(cx + we * k / 2, cy - wn * k / 2, 3, 0, 7); ctx.fillStyle = cssVar("--text"); ctx.fill();
      ctx.font = font(11); ctx.textAlign = "center"; ctx.fillText(`wind ${Math.hypot(wn, we).toFixed(1)} m/s`, cx, cy + 30); ctx.textAlign = "left";
    }
  }
  if (tr) {   // the true plane
    const [, , yaw] = sim.ac.euler();
    ctx.save(); ctx.translate(X(tr.pos[1]), Y(tr.pos[0])); ctx.rotate(yaw);
    ctx.fillStyle = "#ffd33d"; ctx.beginPath(); ctx.moveTo(0, -9); ctx.lineTo(6, 7); ctx.lineTo(0, 3); ctx.lineTo(-6, 7); ctx.closePath(); ctx.fill(); ctx.restore();
  }
  // the dongle
  ctx.fillStyle = COLORS.d; ctx.beginPath(); ctx.moveTo(X(0), Y(0) - 7); ctx.lineTo(X(0) + 6, Y(0) + 4); ctx.lineTo(X(0) - 6, Y(0) + 4); ctx.closePath(); ctx.fill();
  if (!compact) {
    // legend
    const items = [[COLORS.a, "estimate (±uncertainty)", false], [COLORS.c, "FTM range", false], [COLORS.b, "signal-strength range", true], [COLORS.d, "dongle", false]];
    if (tr) items.push([cssVar("--muted"), "true track (simulator)", true]);
    ctx.font = font(11); let y = h - 8 - 15 * (items.length - 1);
    for (const [col, label, dash] of items) {
      ctx.strokeStyle = col; ctx.lineWidth = 2; if (dash) ctx.setLineDash([4, 3]);
      ctx.beginPath(); ctx.moveTo(8, y - 4); ctx.lineTo(26, y - 4); ctx.stroke(); ctx.setLineDash([]);
      ctx.fillStyle = cssVar("--muted"); ctx.fillText(label, 32, y); y += 15;
    }
  } else if (!n || !n.mode) {
    ctx.fillStyle = cssVar("--muted"); ctx.font = "12px " + cssVar("--sans"); ctx.textAlign = "center";
    ctx.fillText(n ? "navigation starts when armed" : "no navigation data", w / 2, 16); ctx.textAlign = "left";
  }
}

// ---- FTM sessions and link tiers over the last 60 s -------------------------
function drawFtmTimeline(cv) {
  if (!cv || cv.offsetParent === null) return;
  const c = setupCanvas(cv); if (!c) return;
  const { ctx, w, h } = c; ctx.clearRect(0, 0, w, h);
  const SPAN = 60, left = 96, right = w - 10, t = navClock(), X = (tt) => left + (right - left) * (1 - (t - tt) / SPAN);
  // In the simulator the exact sessions are known; with the real plane they
  // are read from LNK telemetry (2 Hz), so short ones can merge.
  const sessions = S.demo && sim && sim.navTruth ? sim.navTruth().ftm.map((q) => ({ ...q, frames: "", period: "" })) : NAVM.ftm;
  ctx.font = "11px " + cssVar("--mono"); ctx.fillStyle = cssVar("--muted"); ctx.textAlign = "left";
  ctx.fillText("FTM sessions", 4, 30); ctx.fillText("link tier", 4, h - 24);
  ctx.strokeStyle = cssVar("--line");
  for (let s = 0; s <= SPAN; s += 10) { const x = X(t - s); ctx.beginPath(); ctx.moveTo(x, 6); ctx.lineTo(x, h - 14); ctx.stroke(); ctx.fillText(s ? `−${s} s` : "now", x - (s ? 14 : 20), h - 2); }
  // sessions
  for (const s of sessions) {
    if (s.t1 < t - SPAN) continue;
    const x0 = Math.max(left, X(s.t0)), x1 = Math.min(right, X(Math.min(s.t1, t)));
    ctx.fillStyle = s.ok === null ? COLORS.a : s.ok ? COLORS.c : COLORS.e;
    ctx.globalAlpha = s.ok === null ? 0.55 : 0.85; ctx.fillRect(x0, 18, Math.max(2, x1 - x0 - 1.5), 18); ctx.globalAlpha = 1;
    if (x1 - x0 > 46 && s.frames) { ctx.fillStyle = "#fff"; ctx.fillText(`${s.frames}×${s.period}`, x0 + 3, 31); }
  }
  // link tiers
  const tierCol = [COLORS.c, COLORS.b, "#d97706", COLORS.e];
  for (let i = 0; i < NAVM.tiers.length; i++) {
    const [t0, tier, lr] = NAVM.tiers[i], t1 = i + 1 < NAVM.tiers.length ? NAVM.tiers[i + 1][0] : t;
    if (t1 < t - SPAN) continue;
    const x0 = Math.max(left, X(t0)), x1 = X(t1);
    ctx.fillStyle = tierCol[tier] || COLORS.e; ctx.fillRect(x0, h - 40, Math.max(1, x1 - x0), 12);
    if (lr) { ctx.fillStyle = "#fff"; ctx.fillRect(x0, h - 35, Math.max(1, x1 - x0), 2); }
  }
  ctx.fillStyle = cssVar("--muted");
  ctx.fillText("blue running · green ok · red failed · white line = long range", left, 12);
}

// ---- pilot screen card -------------------------------------------------------
function renderNavCard() {
  const el = $("#s-nav-lamps"); if (!el) return;
  const st = navStatus();
  const lamp = (label, s) => `<div class="lamp ${s.cls}"><span class="dot"></span><b>${label}</b><span class="lv">${esc(s.v)}</span></div>`;
  setText("s-nav-lamps", lamp("Position", st.pos) + lamp("Camera VIO", st.vio) + lamp("Radio", st.link) + lamp("FTM", st.ftm));
  setText("s-nav-sub", esc([st.pos.s, st.rng.v !== "—" ? "range " + st.rng.v : ""].filter(Boolean).join(" · ")));
  drawNavMap($("#s-nav-map"), true);
}
