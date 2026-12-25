/* The original runway on the page: feeds the recogniser (runway.js) with
 * telemetry and pictures, sends the plane what it needs, shows what was found
 * and asks the pilot when that is the setting. Globals from app.js / navpanel.js.
 */
"use strict";
const RWY = {
  ses: null, lastT: {}, lastGrab: 0, cv: null, asked: false, landAsk: 0, note: "",
};
function rwySession() {
  if (!RWY.ses && window.RunwayFinder) RWY.ses = new RunwayFinder.Session();
  if (RWY.ses) Object.assign(RWY.ses.opts, { land: S.settings.land_place === "original" ? "original" : "takeoff", confirm: S.settings.land_confirm !== false, hfov: +S.settings.camera_hfov || 90, search: rworkReady() });
  return RWY.ses;
}
// Every message in the order that matters: positions first, the phase last
function rwyFeed(st) {
  const s = rwySession(); if (!s) return;
  if (OBST.poses) for (const k of ["ATT", "ALT", "NAV"]) for (const d of (st.recent && st.recent[k]) || (st.msgs && st.msgs[k] ? [st.msgs[k]] : [])) OBST.poses.add(k, d);
  for (const k of ["ATT", "NAV", "ALT", "LNK", "RWY", "SYS"]) {
    const list = (st.recent && st.recent[k]) || (st.msgs && st.msgs[k] ? [st.msgs[k]] : []);
    for (const d of list) { const p = RWY.lastT[k]; if (p != null && d.t_ms <= p && d.t_ms > p - 5000) continue; RWY.lastT[k] = d.t_ms; s.telemetry(k, d); }
  }
}
// The plane's clock now, ms
function planeClock() {
  if (S.demo && sim) return sim.t * 1000;
  const n = msg("NAV"), a = msg("ATT");
  if (n && NAVM.clock) return n.t_ms + NAVM.clock.age(navClock(), n.t_ms) * 1000;
  return a ? a.t_ms + (S.age.ATT || 0) * 1000 : null;
}
// A small grey copy of the camera picture: 3 a second in the air (the ground
// from above), 1 a second standing (the skyline, in more detail)
function rwyPicture() {
  const s = rwySession(), sys = msg("SYS"); if (!s || !sys || !fresh("SYS", 3) || S.settings.runway_video === false) return;
  const air = !!sys.airborne, t = S.demo && sim ? sim.t : now(); if (Math.abs(t - RWY.lastGrab) < (air ? 0.3 : 1)) return;
  if (sys.armed && !air) return;                         // rolling: nothing to learn
  RWY.lastGrab = t; const t0 = performance.now(), w = air ? 160 : 320, h = air ? 90 : 180, at = planeClock(); if (at == null) return;
  if (S.demo && sim) {
    if (!window.CamSim || sim.opts.fail.link || sim.opts.cameraVideo === false) return;
    const pic = CamSim.render(sim.ac, sim.obstacles(), w, h, { hfov: sim.camera().hfov, dPitch: 0.012, dYaw: -0.01, dRoll: 0.01 }, sim.field.strip, 1, 4, sim.field); visGround(pic, performance.now() - t0); s.picture(at, pic); return;
  }
  const src = document.querySelector("[data-camview] canvas.h264") || document.querySelector("[data-camview] img");
  if (!src || S.camera.status !== "streaming" || (src.tagName === "IMG" && !src.naturalWidth)) return;
  try {
    const cv = RWY.cv = RWY.cv || document.createElement("canvas"); cv.width = w; cv.height = h;
    const ctx = cv.getContext("2d", { willReadFrequently: true }); ctx.drawImage(src, 0, 0, w, h);
    const p = ctx.getImageData(0, 0, w, h).data, g = new Float32Array(w * h); let max = 0;
    for (let i = 0; i < g.length; i++) { g[i] = 0.3 * p[4 * i] + 0.59 * p[4 * i + 1] + 0.11 * p[4 * i + 2]; if (g[i] > max) max = g[i]; }
    if (max > 8) { const pic = { w, h, data: g }; visGround(pic, performance.now() - t0); s.picture(at - (+S.settings.camera_delay_s || 0) * 1000, pic); }   // (a canvas without a picture yet is black)
  } catch (e) { RWY.note = "camera picture not readable: " + e.message; }
}
// The plane's land_at follows the setting; never touched while armed, and left
// alone while the setting is the plane's normal one (unless it is still at 2).
function rwyLandAt() {
  const sys = msg("SYS"); if (!sys || sys.armed || !fresh("SYS", 3) || !(S.demo || S.link.connected) || now() - RWY.landAsk < 3) return;
  const have = paramValue("land_at"), orig = S.settings.land_place === "original";
  if (have == null) { if (orig) { RWY.landAsk = now(); sendCmd("get land_at"); } return; }
  const want = orig ? 2 : have > 1.5 ? 1 : have; if (want === have) return;
  RWY.landAsk = now(); sendCmd("set land_at " + want); setTimeout(() => sendCmd("get land_at"), 600);
}
function rwyUpdate() {                                    // 10 times a second (app.js frame)
  const s = rwySession(); if (!s) return;
  rwyPicture(); s.step(10); rwyLandAt();
  const c = s.command(); if (c) sendCmd(c);
  const ask = s.needsConfirm(), r = s.runway();
  if (ask && !RWY.asked) { say("Confirm the runway", "rwy", 20); toast(r.found ? "The original runway was found: confirm the landing there" : "The original runway is only known from the dongle: confirm to land there, or wait"); }
  RWY.asked = ask; rwyRender(s, r, ask);
}
const RWY_ON = { on: "on the original runway", not: "NOT on the original runway", unsure: "not sure", unknown: "unknown" };
const RWY_HOW = { here: "this flight's take-off point", video: "found in the video", standing: "took off from it (video)", strip: "from the dongle, moved onto a strip seen there", dongle: "from the dongle only, not seen yet" };
function rwyText(s, r) {
  if (!s.ref) return ["taken at the next take-off", ""];
  if (!s.wasArmed) { const j = s.judgeNow(); return [j ? `standing: ${RWY_ON[j.state]}${j.why ? " (" + j.why + ")" : ""}` : "—", j && j.state === "on" ? "ok" : j && j.state === "not" ? "warn" : ""]; }
  if (!r) return ["not known yet: waiting for the dongle to be located", ""];
  return [`${RWY_HOW[r.how]}${r.how === "here" ? "" : `, ${Math.hypot(r.n, r.e).toFixed(0)} m from this take-off, ±${r.sd.toFixed(0)} m`}`, r.found ? "ok" : "warn"];
}
function rwyRender(s, r, ask) {
  const [text, cls] = rwyText(s, r), w = fresh("RWY", 5) ? msg("RWY") : null, land = s.opts.land === "original";
  for (const id of ["s-rwy-ask", "rwy-ask"]) { const b = document.getElementById(id); if (b) b.classList.toggle("hidden", !ask); }
  setText("s-rwy", `Original runway: <b style="color:${cls === "ok" ? COLORS.c : cls === "warn" ? COLORS.b : "inherit"}">${esc(text)}</b>`);
  if (S.mode !== "dev" || curTab !== "nav") return;
  const stage = w && w.stage ? ["", "to the downwind leg", "downwind", "turning in", "on final"][w.stage] : "";
  setText("rwy-kv", kv([
    ["Runway", esc(text)],
    ["At take-off", s.on ? RWY_ON[s.on.state] + (s.on.why ? ` (${esc(s.on.why)})` : "") : "—"],
    ["Pictures", s.video() ? `arriving; ${s.ref && s.ref.views.length ? s.ref.views.length + " earlier flight(s) to compare with" : "nothing to compare with yet"}` : `none${RWY.note ? " (" + esc(RWY.note) + ")" : ""}`],
    ["Landing", land ? `on the original runway, ${s.opts.confirm ? "when you confirm" : "by itself once found"}` : "at this flight's take-off point"],
    ["The plane says", w ? `${["headings and timers", "take-off point", "named runway"][w.src]}${w.wait ? " — CIRCLING until it is confirmed" : ""}${stage ? ` — ${stage}, ${w.togo.toFixed(0)} m to go, ${Math.abs(w.off).toFixed(1)} m ${w.off > 0 ? "right" : "left"}` : ""}` : "—"],
  ]));
}
function rwyMoved() { if (RWY.ses) { RWY.ses.sky = []; RWY.ses.pics = []; } }     // simulator: carried back
// On the map: where it really is, in this flight's frame (its take-off point
// is the centre); nothing until that is known.
function drawRunway(ctx, X, Y, compact) {
  const s = RWY.ses, r = s && s.runway(), tr = S.demo && sim && sim.navTruth ? sim.navTruth() : null;
  if (tr) {                                               // the simulator's truth, dashed
    const og = sim.origin || [0, 0]; ctx.strokeStyle = cssVar("--muted"); ctx.lineWidth = 1; ctx.setLineDash([4, 3]); ctx.beginPath();
    [[RUNWAY.n0, -RUNWAY.half], [RUNWAY.n1, -RUNWAY.half], [RUNWAY.n1, RUNWAY.half], [RUNWAY.n0, RUNWAY.half]].forEach(([n, e], i) => (i ? ctx.lineTo(X(e - og[1]), Y(n - og[0])) : ctx.moveTo(X(e - og[1]), Y(n - og[0])))); ctx.closePath(); ctx.stroke(); ctx.setLineDash([]);
  }
  if (!s || (s.ref && !r && s.wasArmed) || (s.ref && !s.wasArmed && s.hdg0 === null)) return;
  const at = r || { n: 0, e: 0, hdg: ((msg("ATT") || {}).yaw || 0) * Math.PI / 180, found: true };
  ctx.globalAlpha = at.found ? 1 : 0.45; paintRunway(ctx, (e) => X(e + at.e), (n) => Y(n + at.n), at.hdg);
  if (r && r.sd && !compact) {
    ctx.strokeStyle = r.found ? COLORS.c : COLORS.b; ctx.lineWidth = 1.5; ctx.setLineDash(r.found ? [] : [5, 4]); ctx.beginPath(); ctx.arc(X(r.e), Y(r.n), Math.max(4, r.sd * (X(1) - X(0))), 0, 7); ctx.stroke(); ctx.setLineDash([]);
    ctx.fillStyle = ctx.strokeStyle; ctx.font = `11px ${cssVar("--mono")}`; ctx.fillText(`original runway: ${r.found ? "found" : "expected"}`, X(r.e) + 8, Y(r.n) + 14);
  }
  ctx.globalAlpha = 1;
}
function rwySetup() {
  for (const id of ["btn-rwy-ok", "btn-rwy-ok2"]) { const b = document.getElementById(id); if (b) b.onclick = () => { if (RWY.ses) { RWY.ses.confirm(); flashFeedback("Landing on the original runway confirmed", "ok"); } }; }
  const b = document.getElementById("btn-rwy-take"); if (b) b.onclick = () => { const s = rwySession(); if (s) { s.retake(); toast(s.wasArmed ? "This flight's take-off point is now the original runway" : "The next take-off sets the original runway"); } };
}
