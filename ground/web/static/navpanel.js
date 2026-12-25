/* Navigation & radio monitor: camera navigation (VIO on the Pi), the
 * navigation filter, the radio link to the ground dongle and FTM ranging, at
 * a glance. Fed only by telemetry (NAV, PI, LNK), so it works the same with
 * the real plane; in the simulator it also draws the truth for comparison.
 *
 *   Developer -> Navigation & radio : status tiles, map, FTM timeline, charts
 *   Pilot screen                    : a compact card (five lamps + mini map)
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
  tiers: [],                                // [t, tier, lr, bw] link tier history
  dlc: [], lastDlcT: null,                  // candidate dongle positions [n, e, w%] (DLC)
  rings: [], lastRngSeq: null,              // ranges round the plane (RNG): {seq, kind, st, n, e, r, lo, hi}
  clock: null,                              // plane-to-ground clock offset (navproject.js)
  airSince: null,                           // ground-station time the plane left the ground
};

// Clock of the timeline: the simulator's own time when simulating (it can run
// faster than real time), the ground station's otherwise.
function navClock() { return S.demo && sim ? sim.t : now(); }

// ---- per-frame bookkeeping (called from app.js frame()) ---------------------
function navUpdate() {
  const t = navClock(), sys = msg("SYS"), n = fresh("NAV", 3) ? msg("NAV") : null, l = fresh("LNK", 4) ? msg("LNK") : null;
  const armed = !!(sys && sys.armed);
  if (armed && !NAVM.wasArmed) { NAVM.path = []; NAVM.ftm = []; NAVM.dlc = []; }   // the navigation's origin resets at arming
  // Rings: the ones measured on the ground before arming are centred on the
  // take-off point and stay; disarming starts the next flight's frame.
  if (!armed && NAVM.wasArmed) NAVM.rings = [];
  const rng = fresh("RNG", 5) ? msg("RNG") : null;
  if (rng && rng.raw) {
    const r = rng.raw.map(Number), k = Math.min(r[1] | 0, Math.floor((r.length - 2) / 7));
    // newest first in the message: add oldest first, skipping ones already seen
    for (let i = k - 1; i >= 0; i--) {
      const q = r.slice(2 + 7 * i, 9 + 7 * i), seq = q[0] | 0;
      if (NAVM.rings.some((g) => g.seq === seq)) continue;
      NAVM.rings.push({ seq, kind: Math.floor(q[1] / 10), st: q[1] % 10, n: q[2], e: q[3], r: q[4], lo: q[5], hi: q[6] });
    }
    while (NAVM.rings.length > 64) NAVM.rings.shift();
  }
  const airborne = !!(sys && sys.airborne);
  if (airborne && NAVM.airSince === null) NAVM.airSince = t;
  if (!airborne) NAVM.airSince = null;
  const dlc = fresh("DLC", 5) ? msg("DLC") : null;
  if (dlc && dlc.raw && dlc.raw[0] !== NAVM.lastDlcT) {
    NAVM.lastDlcT = dlc.raw[0];
    const r = dlc.raw.map(Number), k = r[1] | 0;
    NAVM.dlc = [];
    for (let i = 0; i < k; i++) NAVM.dlc.push([r[2 + 3 * i], r[3 + 3 * i], r[4 + 3 * i]]);
  }
  NAVM.wasArmed = armed;
  if (n && n.t_ms !== NAVM.lastNavT) {
    NAVM.lastNavT = n.t_ms;
    // When it arrived, on the same clock as navClock() (the simulator may
    // run faster than real time), for its age when drawn.
    if (window.NavProject) {
      NAVM.clock = NAVM.clock || new NavProject.NavClock();
      const scale = S.demo && sim ? (sim.opts.timeScale || 1) : 1;
      NAVM.clock.observe(t - (S.age.NAV || 0) * scale, n.t_ms);
    }
    if (n.mode >= 1) {
      const last = NAVM.path[NAVM.path.length - 1];
      if (!last || Math.hypot(n.pn - last[0], n.pe - last[1]) > 1) NAVM.path.push([n.pn, n.pe]);
      if (NAVM.path.length > 3000) NAVM.path.shift();
    }
  }
  if (l && l.t_ms !== NAVM.lastLnkT) {
    NAVM.lastLnkT = l.t_ms;
    NAVM.tiers.push([t, l.tier, l.lr, l.bw || 20]);
    if (l.dl_st !== 2) NAVM.dlc = [];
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
    pushH("true_dist", Math.hypot(tr.pos[0] - tr.dongle[0], tr.pos[1] - tr.dongle[1]), t);
    if (tr.mode >= 1) pushH("nav_err", Math.hypot(tr.est[0] - tr.pos[0], tr.est[1] - tr.pos[1]), t);
    if (tr.dl && tr.dl.st >= 2) pushH("dl_err", Math.hypot(tr.dl.n - tr.dongle[0], tr.dl.e - tr.dongle[1]), t);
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
    out.link = { cls: ["ok", "warn", "warn", "crit"][tier], v: ["GOOD", "WEAK", "SLIM", "LOST"][tier] + (l.lr ? " · LR" : "") + ` · ${l.bw || 20} MHz`,
      rssi: l.rssi === 127 ? NaN : l.rssi, s: `${l.rssi === 127 ? "—" : l.rssi + " dBm"} · ${fmt(l.loss, 0)} % heartbeats lost${l.lr ? " · long-range mode" : ""}` +
        ` · width: ${l.bw_sw ? "changing" : (BW_REASONS[l.bw_reason] || "?")}` };
  }
  // The ground station's position (the dongle), found again every flight
  if (!l) out.dl = { cls: "", v: "—", s: "" };
  else {
    const stt = l.dl_st | 0, airS = NAVM.airSince === null ? 0 : now() - NAVM.airSince;
    const re = l.dl_rechecks ? ` · checked ${l.dl_rechecks}×` : "";
    const note = dongleNote(l, n, !!(sys && sys.airborne));
    if (stt === 3) out.dl = { cls: "ok", v: "LOCATED" + (note ? ` · ${note.v}` : ""), s: `${note ? note.s + " · " : ""}${fmt(Math.hypot(l.dl_n, l.dl_e), 0)} m from the take-off point, ±${fmt(l.dl_sd, 1)} m${l.dl_r0 > 0 ? ` · ring ${fmt(l.dl_r0, 0)} m` : ""}${re}` };
    else if (stt === 2) out.dl = { cls: airS > 90 ? "warn" : "", v: l.dl_clusters >= 2 ? "MIRROR: TURN" : "FINDING BEARING",
      prog: clamp((l.dl_lead || 0) / 97, 0, 1),
      s: `${l.dl_cands} candidates, ${l.dl_clusters} group${l.dl_clusters === 1 ? "" : "s"}, leading ${fmt(l.dl_lead, 0)} % (97 % to lock)` +
        `${l.dl_r0 > 0 ? ` · ring ${fmt(l.dl_r0, 0)} m` : " · no ground ring"}${re} · homing uses the take-off point` };
    else if (stt === 1) out.dl = { cls: "", v: "MEASURING RING", s: `${fmt(l.dl_r0, 1)} m (±${fmt(l.dl_sd, 1)}) from here — keep still until take-off` };
    else out.dl = { cls: "", v: "UNKNOWN", s: armed ? "no FTM range yet: the first range in the air starts the search" : "no FTM range yet (keep the plane still on the ground)" };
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
  if (!l || !(l.range > 0)) out.rng = { cls: "", v: "—", s: !l ? "" : "no range yet (FTM pauses on a slim or long-range link)" };
  else {
    const src = l.range_src | 0, age = l.range_age_ms / 1000, est = n && n.mode ? Math.hypot(n.pn, n.pe) : NaN;
    out.rng = { cls: age > 10 ? "warn" : src === 1 ? "ok" : "warn", v: `${src === 3 ? "≥ " : ""}${fmt(l.range, 0)} m`,
      s: `${RANGE_SRC[src] || "?"}, ${fmt(age, 1)} s ago` + ((l.dl_st | 0) === 3 && n && n.mode ? ` · estimate ${fmt(Math.hypot(n.pn - l.dl_n, n.pe - l.dl_e), 0)} m from the dongle`
        : (l.dl_st | 0) === 2 ? " · finding the dongle with it" : "") };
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
    tileHtml("dl", "Ground station position", st.dl, st.dl.prog !== undefined ? progBar(st.dl.prog) : "") +
    tileHtml("ftm", "FTM ranging", st.ftm, st.ftm.prog !== undefined ? progBar(st.ftm.prog) : "") +
    tileHtml("rng", "Range to dongle", st.rng) +
    tileHtml("aspd", "Airspeed source", st.aspd));
  drawNavMap($("#nav-map"), false);
  drawFtmTimeline($("#nav-ftm")); renderGlide(); renderEco();
  const n = fresh("NAV", 3) ? msg("NAV") : null;
  setText("nav-kv", n ? kv([
    ["Mode", NAV_MODES[n.mode] || "?"], ["Position N / E", `${fmt(n.pn, 1)} / ${fmt(n.pe, 1)} m`], ["Uncertainty", `±${fmt(n.pos_sd, 1)} m`],
    ["Ground velocity N / E", `${fmt(n.vn, 1)} / ${fmt(n.ve, 1)} m/s`], ["Wind N / E", `${fmt(n.wn, 1)} / ${fmt(n.we, 1)} m/s`],
    ["Airspeed (filter)", `${fmt(n.va, 1)} m/s`], ["VIO height", `${fmt(n.vio_h, 1)} m`], ["VIO scale", `×${fmt(n.vio_scale, 3)}`],
    ["VIO heading offset", `${fmt(n.vio_hdg_off, 1)}°`], ["Rejected updates", n.rejects],
    ...(fresh("LNK", 4) ? (() => { const l = msg("LNK"); return [
      ["Dongle", `${DONGLE_STATES[l.dl_st] || "?"}${l.dl_st >= 2 ? ` — N ${fmt(l.dl_n, 1)} / E ${fmt(l.dl_e, 1)} m, ±${fmt(l.dl_sd, 1)} m` : ""}`],
      ["Bearing to the dongle", bearingText(navBearing(n, l, fresh("DFT", 5) ? msg("DFT") : null))],
      ["Ground ring", l.dl_r0 > 0 ? `${fmt(l.dl_r0, 1)} m` : "none"], ["Candidates", `${l.dl_cands} in ${l.dl_clusters} group(s), leading ${fmt(l.dl_lead, 0)} %`],
      ["Position checks this flight", l.dl_rechecks], ["Channel width", `${l.bw || 20} MHz — ${BW_REASONS[l.bw_reason] || "?"}`]]; })() : []),
  ]) : `<span class="muted">No NAV telemetry yet.</span>`);
  return navWorst(st);
}

function navBearing(n, l, dft, at) {
  return window.NavProject && n && n.mode ? NavProject.bearing(at || navShown(n), n, l, dft) : null;
}
function bearingText(b) {
  if (!b) return "—";
  if (b.state === "searching") return `finding, no direction yet${num(b.dist) ? ` · ${fmt(b.dist, 0)} m away` : ""}`;
  return `${String(Math.round(b.brg) % 360).padStart(3, "0")}° ±${fmt(Math.max(1, b.half), 0)}° · ${fmt(b.dist, 0)} m · ${b.state}${b.mirror ? ", mirror?" : ""}${b.approx ? " (dead reckoning)" : ""}`;
}

// Where to draw the plane's estimate: its last report moved forward along
// its turn by the report's age (navproject.js), at most 1 s.
function navShown(n) {
  if (!n || !window.NavProject || !NAVM.clock) return { pn: n.pn, pe: n.pe, age: 0, stale: false };
  const att = fresh("ATT", 1) ? msg("ATT") : null;
  return NavProject.project(n, att ? att.roll : 0, NAVM.clock.age(navClock(), n.t_ms));
}

// ---- map: estimate, uncertainty, radio range, (simulator) truth -------------
function drawNavMap(cv, compact) {
  if (!cv || cv.offsetParent === null) return;
  const c = setupCanvas(cv); if (!c) return;
  const { ctx, w, h } = c; ctx.clearRect(0, 0, w, h);
  const n = fresh("NAV", 3) ? msg("NAV") : null, l = fresh("LNK", 4) ? msg("LNK") : null;
  const tr = S.demo && sim && sim.navTruth ? sim.navTruth() : null;
  const dlSt = l ? l.dl_st | 0 : 0, located = dlSt === 3;
  const pts = NAVM.path.slice();
  if (tr) { for (const p of tr.track) pts.push(p); pts.push(tr.dongle); }
  if (n && n.mode) pts.push([n.pn + n.pos_sd, n.pe + n.pos_sd], [n.pn - n.pos_sd, n.pe - n.pos_sd]);
  if (dlSt >= 2) pts.push([l.dl_n, l.dl_e]);
  for (const c of NAVM.dlc) pts.push(c);
  let r = 60; for (const p of pts) if (p) r = Math.max(r, Math.abs(p[0]) * 1.1, Math.abs(p[1]) * 1.1);
  if (l && l.dl_r0 > 0) r = Math.max(r, l.dl_r0 * 1.1);
  const ax = mapAxes(cv, w, h, r), { sc, X, Y } = ax;
  const font = (px) => `${px}px ${cssVar("--mono")}`;
  // grid
  if (S.demo && sim) { const og = sim.origin || [0, 0]; drawFieldMap(ctx, X, Y, sc, og[0], og[1], 0.45); }
  const step = mapGrid(ctx, w, h, ax);
  ctx.fillStyle = cssVar("--muted"); ctx.font = font(11); ctx.textAlign = "left";
  if (!compact) ctx.fillText(`grid ${step} m · north up · centre = take-off point · the dongle is found in flight`, 6, 14);
  drawRunway(ctx, X, Y, compact);
  if (located && areasOnPlane()) areasDraw(ctx, X, Y, sc, l.dl_n, l.dl_e, compact);
  { const sy = msg("SYS"); if (located && sy && sy.armed && sy.mission === 6) planDraw(ctx, X, Y, sc, l.dl_n, l.dl_e, compact); }
  // home radius (link_home_r_m) and the radio range ring
  const homeR = paramValue("link_home_r_m") || 25;
  ctx.strokeStyle = cssVar("--muted"); ctx.setLineDash([2, 4]); ctx.beginPath(); ctx.arc(X(0), Y(0), homeR * sc, 0, 7); ctx.stroke(); ctx.setLineDash([]);
  // geofence (red): from the take-off point, and radio range round the dongle
  const fr = paramValue("fence_r_m") || 0, fg = paramValue("fence_range_m") || 0;
  ctx.strokeStyle = COLORS.e; ctx.lineWidth = 1.5; ctx.globalAlpha = 0.7; ctx.setLineDash([10, 4]);
  if (fr > 0) { ctx.beginPath(); ctx.arc(X(0), Y(0), fr * sc, 0, 7); ctx.stroke(); }
  if (fg > 0 && located) { ctx.beginPath(); ctx.arc(X(l.dl_e), Y(l.dl_n), fg * sc, 0, 7); ctx.stroke(); }
  ctx.setLineDash([]); ctx.globalAlpha = 1;
  // ground ring: the dongle's distance from the take-off point, measured
  // while the plane sat still before take-off
  if (l && l.dl_r0 > 0) {
    ctx.strokeStyle = COLORS.d; ctx.globalAlpha = 0.45; ctx.lineWidth = 1; ctx.setLineDash([3, 5]);
    ctx.beginPath(); ctx.arc(X(0), Y(0), l.dl_r0 * sc, 0, 7); ctx.stroke(); ctx.setLineDash([]); ctx.globalAlpha = 1;
  }
  // Ranges round the plane: the dongle lies on each circle (at its height),
  // centred where the plane thought it was when the range was measured.
  // FTM as a line, signal strength as a band (its likely spread). Exactly
  // what the navigation had, no filtering; the ranges it rejected or did not
  // use only with the setting on. Not on the pilot's small map.
  if (!compact) {
    const showRej = !!S.settings.map_rings_rejected, nMax = Math.max(0, +S.settings.map_rings || 0);
    const rings = NAVM.rings.filter((g) => g.kind >= 1 && g.kind <= 3 && (g.st === 0 || showRej)).slice(-nMax);
    const bands = rings.filter((g) => g.kind === 2).length, soft = Math.min(1, 3 / Math.max(1, bands));   // many bands: each fainter, the map stays readable
    for (const g of rings) {
      const cx = X(g.e), cy = Y(g.n), used = g.st === 0;
      if (g.kind === 3) {   // weak or lost signal: at least this far (dashed)
        ctx.strokeStyle = used ? COLORS.b : COLORS.e; ctx.lineWidth = 1; ctx.globalAlpha = used ? 0.6 : 0.4; ctx.setLineDash([3, 4]);
        ctx.beginPath(); ctx.arc(cx, cy, g.r * sc, 0, 2 * Math.PI); ctx.stroke(); ctx.setLineDash([]);
      } else if (g.kind === 2) {
        ctx.fillStyle = used ? COLORS.b : COLORS.e; ctx.globalAlpha = (used ? 0.10 : 0.06) * soft;
        ctx.beginPath(); ctx.arc(cx, cy, Math.max(0, g.hi) * sc, 0, 2 * Math.PI); ctx.arc(cx, cy, Math.max(0, g.lo) * sc, 2 * Math.PI, 0, true); ctx.fill("evenodd");
      } else {
        ctx.strokeStyle = used ? COLORS.c : COLORS.e; ctx.lineWidth = 1; ctx.globalAlpha = used ? 0.7 : 0.5;
        if (!used) ctx.setLineDash([5, 4]);
        ctx.beginPath(); ctx.arc(cx, cy, g.r * sc, 0, 2 * Math.PI); ctx.stroke(); ctx.setLineDash([]);
      }
      ctx.globalAlpha = 0.8; ctx.fillStyle = g.kind === 1 ? COLORS.c : COLORS.b;   // where it was measured
      ctx.beginPath(); ctx.arc(cx, cy, 1.8, 0, 7); ctx.fill(); ctx.globalAlpha = 1;
    }
  }
  // where the FTM rings cross (ring fit, DFT): point, 1-sigma ellipse; "?" while the mirror image is not ruled out.
  // After the lock (re-check): the point and ellipse only, red with a line to
  // the located dongle while they disagree.
  const dft = fresh("DFT", 5) ? msg("DFT") : null;
  const recheck = located && dft && dft.ok && (dft.check | 0) > 0;
  if (!compact && S.settings.map_ring_fit !== false && recheck) {
    const fx = X(dft.e), fy = Y(dft.n), bad = (dft.check | 0) === 2, apart = Math.hypot(dft.n - l.dl_n, dft.e - l.dl_e);
    ctx.strokeStyle = bad ? COLORS.e : COLORS.c; ctx.fillStyle = ctx.strokeStyle; ctx.lineWidth = 1.5;
    ctx.save(); ctx.translate(fx, fy); ctx.rotate((dft.ang || 0) * Math.PI / 180 - Math.PI / 2);
    ctx.globalAlpha = bad ? 0.15 : 0.06; ctx.beginPath(); ctx.ellipse(0, 0, Math.max(2, dft.major * sc), Math.max(2, dft.minor * sc), 0, 0, 7); ctx.fill();
    ctx.globalAlpha = bad ? 0.8 : 0.4; ctx.stroke(); ctx.restore();
    ctx.beginPath(); ctx.moveTo(fx - 4, fy); ctx.lineTo(fx + 4, fy); ctx.moveTo(fx, fy - 4); ctx.lineTo(fx, fy + 4); ctx.stroke();
    if (bad) {
      ctx.setLineDash([4, 3]); ctx.beginPath(); ctx.moveTo(fx, fy); ctx.lineTo(X(l.dl_e), Y(l.dl_n)); ctx.stroke(); ctx.setLineDash([]);
      ctx.globalAlpha = 1; ctx.font = font(11);
      ctx.fillText(`rings cross ${apart.toFixed(0)} m from the located dongle — re-checking`, fx + 8, fy + 14);
    }
    ctx.globalAlpha = 1;
  }
  if (!compact && S.settings.map_ring_fit !== false && dlSt === 2 && dft && dft.ok) {
    const fx = X(dft.e), fy = Y(dft.n), clear = dft.mirror >= 25;
    ctx.strokeStyle = COLORS.c; ctx.fillStyle = COLORS.c; ctx.lineWidth = 1.5;
    ctx.save(); ctx.translate(fx, fy); ctx.rotate((dft.ang || 0) * Math.PI / 180 - Math.PI / 2);
    ctx.globalAlpha = 0.12; ctx.beginPath(); ctx.ellipse(0, 0, Math.max(2, dft.major * sc), Math.max(2, dft.minor * sc), 0, 0, 7); ctx.fill();
    ctx.globalAlpha = 0.8; ctx.stroke(); ctx.restore();
    ctx.globalAlpha = 1; ctx.beginPath(); ctx.moveTo(fx - 5, fy); ctx.lineTo(fx + 5, fy); ctx.moveTo(fx, fy - 5); ctx.lineTo(fx, fy + 5); ctx.stroke();
    ctx.font = font(11); ctx.fillText(`rings cross ±${dft.major.toFixed(0)} m · ${dft.used} rings${clear ? "" : " · mirror?"}`, fx + 8, fy + 14);
  }
  // candidate dongle positions (bearing not resolved yet)
  if (dlSt === 2) for (const [cn, ce, wp] of NAVM.dlc) {
    ctx.fillStyle = COLORS.d; ctx.globalAlpha = 0.25 + 0.75 * clamp(wp / 100, 0, 1);
    ctx.beginPath(); ctx.arc(X(ce), Y(cn), 2 + 6 * Math.sqrt(clamp(wp / 100, 0, 1)), 0, 7); ctx.fill(); ctx.globalAlpha = 1;
  }
  // radio range: round the located dongle, or (faint) round the leading
  // candidates while the bearing is being found
  const ringAt = located || (dlSt === 2 && l.dl_lead > 50);
  if (ringAt && l.range > 0 && l.range_age_ms < 15000) {
    if (!located) ctx.globalAlpha = 0.45;
    const src = l.range_src | 0, col = src === 1 ? COLORS.c : COLORS.b, dx = X(l.dl_e), dy = Y(l.dl_n);
    ctx.strokeStyle = col; ctx.lineWidth = src === 1 ? 2 : 1.5; ctx.globalAlpha = (l.range_age_ms > 5000 ? 0.4 : 0.9) * (located ? 1 : 0.5);
    if (src !== 1) ctx.setLineDash([6, 5]);
    ctx.beginPath(); ctx.arc(dx, dy, l.range * sc, 0, 7); ctx.stroke(); ctx.setLineDash([]); ctx.globalAlpha = 1;
    if (!compact) { ctx.fillStyle = col; ctx.font = font(11); ctx.fillText(`${src === 3 ? "≥ " : ""}${l.range.toFixed(0)} m ${RANGE_SRC[src]}`, dx + l.range * sc * 0.7 + 4, dy - l.range * sc * 0.7 - 4); }
  }
  // Bearing to the dongle: a line from the plane with its likely error as a
  // wedge, the whole flight. Dashed while the dongle is still being found.
  if (!compact && S.settings.map_bearing !== false) {
    const sh = n && n.mode ? navShown(n) : null, b = navBearing(n, l, dft, sh);
    if (b && b.state !== "searching") {
      const col = b.state === "located" ? COLORS.d : COLORS.c, x0 = X(sh.pe), y0 = Y(sh.pn), x1 = X(b.e), y1 = Y(b.n);
      const half = Math.min(b.half, 89) * Math.PI / 180, br = b.brg * Math.PI / 180, len = b.dist / Math.cos(Math.min(half, 1.2));
      ctx.fillStyle = ctx.strokeStyle = col;
      ctx.globalAlpha = 0.12; ctx.beginPath(); ctx.moveTo(x0, y0);
      for (const a of [br - half, br + half]) ctx.lineTo(X(sh.pe + len * Math.sin(a)), Y(sh.pn + len * Math.cos(a)));
      ctx.closePath(); ctx.fill();
      ctx.globalAlpha = 1; ctx.lineWidth = 2; if (b.state !== "located") ctx.setLineDash([7, 5]);
      ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1, y1); ctx.stroke(); ctx.setLineDash([]);
    }
    if (b) {   // the numbers, always in the same corner
      ctx.font = `600 13px ${cssVar("--mono")}`; ctx.fillStyle = b.state === "located" ? COLORS.d : b.state === "finding" ? COLORS.c : cssVar("--muted");
      const text = `to dongle: ${bearingText(b)}`, col = ctx.fillStyle;
      ctx.fillStyle = cssVar("--panel"); ctx.globalAlpha = 0.85; ctx.fillRect(2, 18, ctx.measureText(text).width + 8, 20);
      ctx.globalAlpha = 1; ctx.fillStyle = col; ctx.fillText(text, 6, 32);
    }
  }
  // truth (simulator only)
  if (tr && tr.track.length) {
    ctx.strokeStyle = cssVar("--muted"); ctx.lineWidth = 1.5; ctx.setLineDash([4, 3]); ctx.beginPath();
    tr.track.forEach(([a, b], i) => (i ? ctx.lineTo(X(b), Y(a)) : ctx.moveTo(X(b), Y(a)))); ctx.stroke(); ctx.setLineDash([]);
  }
  drawGlide(ctx, X, Y, compact);
  // the navigation's own track and estimate
  ctx.strokeStyle = COLORS.a; ctx.lineWidth = 2; ctx.beginPath();
  NAVM.path.forEach(([a, b], i) => (i ? ctx.lineTo(X(b), Y(a)) : ctx.moveTo(X(b), Y(a)))); ctx.stroke();
  if (n && n.mode) {
    const col = n.mode === 1 ? COLORS.a : n.mode === 2 ? COLORS.b : COLORS.e, sh = navShown(n);
    ctx.fillStyle = col; ctx.globalAlpha = 0.15; ctx.beginPath(); ctx.arc(X(sh.pe), Y(sh.pn), Math.max(3, n.pos_sd * sc), 0, 7); ctx.fill();
    ctx.globalAlpha = 1; ctx.strokeStyle = col; ctx.lineWidth = 1.5; ctx.stroke();
    // A report older than 1 s is shown where it was, hollow (stale).
    ctx.beginPath(); ctx.arc(X(sh.pe), Y(sh.pn), 4, 0, 7);
    if (sh.stale) { ctx.strokeStyle = col; ctx.lineWidth = 2; ctx.stroke(); } else { ctx.fillStyle = col; ctx.fill(); }
    if (sh.stale && !compact) { ctx.fillStyle = col; ctx.font = font(11); ctx.fillText(`${sh.age.toFixed(1)} s old`, X(sh.pe) + 7, Y(sh.pn) - 7); }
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
  // the dongle: where it really is (simulator), and the estimate
  const tri = (e, nn, fill) => {
    ctx.beginPath(); ctx.moveTo(X(e), Y(nn) - 7); ctx.lineTo(X(e) + 6, Y(nn) + 4); ctx.lineTo(X(e) - 6, Y(nn) + 4); ctx.closePath();
    if (fill) ctx.fill(); else ctx.stroke();
  };
  if (tr) { ctx.strokeStyle = cssVar("--text"); ctx.lineWidth = 1.5; tri(tr.dongle[1], tr.dongle[0], false); }
  if (dlSt >= 2 && (located || l.dl_lead > 30)) {
    ctx.fillStyle = COLORS.d; ctx.globalAlpha = located ? 1 : 0.5; tri(l.dl_e, l.dl_n, true);
    if (located) { ctx.strokeStyle = COLORS.d; ctx.lineWidth = 1; ctx.beginPath(); ctx.arc(X(l.dl_e), Y(l.dl_n), Math.max(4, l.dl_sd * sc), 0, 7); ctx.stroke(); }
    ctx.globalAlpha = 1;
  }
  if (!compact) {
    // legend
    const items = [[COLORS.a, "estimate (±uncertainty)", false], [COLORS.c, "FTM range (round the dongle; thin: round the plane)", false],
      [COLORS.b, "signal-strength range (band: round the plane; dashed: at least this far)", true],
      [COLORS.d, "dongle: estimate · candidates · ground ring · bearing (dashed while finding)", false]];
    if (glideMsg()) items.push(["#ff8f3f", "glide range, motor off · path to the landing", true]);
    if (tr) items.push([cssVar("--muted"), "true track · true dongle ▵ (simulator)", true]);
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
    if (s.bw === 40) { ctx.fillStyle = "#a855f7"; ctx.fillRect(x0, 14, Math.max(2, x1 - x0 - 1.5), 3); }
    if (s.acq) { ctx.fillStyle = "#fff"; ctx.fillRect(x0, 34, Math.max(2, x1 - x0 - 1.5), 2); }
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
    if (NAVM.tiers[i][3] === 40) { ctx.fillStyle = "#a855f7"; ctx.fillRect(x0, h - 44, Math.max(1, x1 - x0), 3); }
  }
  ctx.fillStyle = cssVar("--muted");
  ctx.fillText("blue running · green ok · red failed · purple 40 MHz · white acquire / LR", left, 10);
}

// ---- pilot screen card -------------------------------------------------------
function renderNavCard() {
  const el = $("#s-nav-lamps"); if (!el) return;
  const st = navStatus();
  const lamp = (label, s) => `<div class="lamp ${s.cls}"><span class="dot"></span><b>${label}</b><span class="lv">${esc(s.v)}</span></div>`;
  setText("s-nav-lamps", lamp("Position", st.pos) + lamp("Camera VIO", st.vio) + lamp("Radio", st.link) + lamp("Ground stn", st.dl) + lamp("FTM", st.ftm));
  setText("s-nav-sub", esc([st.pos.s, st.rng.v !== "—" ? "range " + st.rng.v : ""].filter(Boolean).join(" · ")));
  drawNavMap($("#s-nav-map"), true);
}
