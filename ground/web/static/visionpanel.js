/* Camera & vision tab: the whole vision pipeline, processor by processor: what
 * comes in, what is made of it, what goes out, and how long it takes. In the
 * simulator every picture is the one really worked on (rendered, but by the
 * Pi's own code and the ground station's). On the real plane the pictures and
 * the learned map stay on the Pi; what crosses the radio is shown.
 * Globals from app.js, navpanel.js, runwaypanel.js.
 */
"use strict";
const VIS = { looks: -1, at: null, map: null, mapAt: -1e9, mapLooks: -1, idle: -1e9, fixes: 0, rate: [], flowAt: -1e9, fixN: -1, ground: { n: 0, ms: 0, pic: null, at: 0, rate: [] }, last: 0 };

// Called by runwaypanel.js for every picture the ground station works on
function visGround(pic, grab) {
  const g = VIS.ground, A = window.RunwayFinder && RunwayFinder.Session.prototype;
  if (A && !A.timed) {                                   // the work itself is done once the telemetry for the picture is in
    A.timed = true; const use = A._use;
    A._use = function (t, img) { const t0 = performance.now(); use.call(this, t, img); const ms = performance.now() - t0; Placer.did("CPU", ms, now()); g.ms = g.ms ? 0.8 * g.ms + 0.2 * ms : ms; };
  }
  g.grab = g.grab ? 0.8 * g.grab + 0.2 * grab : grab; Placer.did("CPU", grab, now());
  g.pic = pic; g.at = now(); g.n++; g.rate.push(g.at); while (g.rate.length && g.rate[0] < g.at - 4) g.rate.shift(); }

// ---- drawing ---------------------------------------------------------------
function visGrey(cv, data, w, h) {
  if (cv.width !== w || cv.height !== h) { cv.width = w; cv.height = h; }
  const ctx = cv.getContext("2d"), im = ctx.createImageData(w, h), D = im.data;
  for (let i = 0, k = 0; i < w * h; i++, k += 4) { D[k] = D[k + 1] = D[k + 2] = data[i]; D[k + 3] = 255; }
  ctx.putImageData(im, 0, 0); return ctx;
}
// The runway itself, larger, in the corner: from afar it is a few pixels
function visZoom(ctx, w, h, box, lines) {
  if (!box || !(box[2] > box[0])) return;
  const bw = Math.max(24, (box[2] - box[0]) * 1.8), bh = Math.max(14, (box[3] - box[1]) * 2.4), k = Math.min(0.42 * w / bw, 0.4 * h / bh, 8); if (k < 1.6) return;
  const cx = (box[0] + box[2]) / 2, cy = (box[1] + box[3]) / 2, x = w - bw * k - 4, y = 4;
  ctx.imageSmoothingEnabled = false; ctx.drawImage(ctx.canvas, cx - bw / 2, cy - bh / 2, bw, bh, x, y, bw * k, bh * k);
  ctx.strokeStyle = "#fff"; ctx.lineWidth = 1; ctx.strokeRect(x, y, bw * k, bh * k); ctx.strokeRect(cx - bw / 2, cy - bh / 2, bw, bh);
  ctx.save(); ctx.beginPath(); ctx.rect(x, y, bw * k, bh * k); ctx.clip(); ctx.translate(x, y); ctx.scale(k, k); ctx.translate(bw / 2 - cx, bh / 2 - cy); lines(1.3 / k); ctx.restore();
}
// The learned outline as it would look from pose p, over the picture. Returns
// the part of the picture it takes up.
function visOutline(ctx, w, h, hfov, p, o, color, dash, thick = 1.5) {
  const cr = Math.cos(p.roll), sr = Math.sin(p.roll), cp = Math.cos(p.pitch), sp = Math.sin(p.pitch), cy = Math.cos(p.yaw), sy = Math.sin(p.yaw), f = (w / 2) / Math.tan(hfov * Math.PI / 360);
  const see = (x, y) => {
    const dx = x - p.x, dy = y - p.y, dz = p.h, fx = cp * cy * dx + cp * sy * dy - sp * dz;
    if (fx < 0.4) return null;
    return [w / 2 + f * ((sr * sp * cy - cr * sy) * dx + (sr * sp * sy + cr * cy) * dy + sr * cp * dz) / fx, h / 2 + f * ((cr * sp * cy + sr * sy) * dx + (cr * sp * sy - sr * cy) * dy + cr * cp * dz) / fx];
  };
  const at = (x, side) => see(x, o.centre + o.slope * x + side * o.half), pts = [], K = 16;
  for (let i = 0; i <= K; i++) pts.push(at(o.edge + o.len * i / K, -1));
  for (let i = K; i >= 0; i--) pts.push(at(o.edge + o.len * i / K, 1));
  ctx.strokeStyle = color; ctx.lineWidth = thick; ctx.setLineDash(dash || []); ctx.beginPath(); let pen = false;
  for (const q of pts.concat([pts[0]])) { if (!q) { pen = false; continue; } pen ? ctx.lineTo(q[0], q[1]) : ctx.moveTo(q[0], q[1]); pen = true; }
  ctx.stroke(); ctx.setLineDash([]);
  const q = pts.filter(Boolean); return q.length < 4 ? null : [0, 1].map((i) => Math.min(...q.map((c) => c[i]))).concat([0, 1].map((i) => Math.max(...q.map((c) => c[i]))));
}
const VMAP = { x0: -12, x1: 68, y0: -12, y1: 12, c: 0.4 };
function visMap(X) {                                     // the learned ground from above
  const M = VMAP, W = Math.round((M.x1 - M.x0) / M.c), H = Math.round((M.y1 - M.y0) / M.c), d = new Uint8ClampedArray(W * H);
  for (let j = 0; j < H; j++) for (let i = 0; i < W; i++) { const v = X.rm_at(M.x0 + (i + 0.5) * M.c, M.y0 + (j + 0.5) * M.c); d[j * W + i] = v < 0 ? 18 : v; }
  return { d, W, H };
}
function visEllipse(ctx, X, Y, x, y, sx, sy, color) { ctx.strokeStyle = color; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.ellipse(X(x), Y(y), Math.max(2, Math.abs(X(sx) - X(0))), Math.max(2, Math.abs(Y(sy) - Y(0))), 0, 0, 7); ctx.stroke(); ctx.fillStyle = color; ctx.beginPath(); ctx.arc(X(x), Y(y), 2.5, 0, 7); ctx.fill(); }
function visDrawMap(cv, o, fixes, v) {
  const m = VIS.map, k = 6; if (!m) return;
  const M = VMAP, ctx = visGreyScaled(cv, m, k), X = (x) => (x - M.x0) / M.c * k, Y = (y) => (y - M.y0) / M.c * k;
  if (o) {
    ctx.strokeStyle = COLORS.c; ctx.lineWidth = 2; ctx.beginPath();
    [[o.edge, -1], [o.edge + o.len, -1], [o.edge + o.len, 1], [o.edge, 1]].forEach(([x, s], i) => { const p = [X(x), Y(o.centre + o.slope * x + s * o.half)]; i ? ctx.lineTo(...p) : ctx.moveTo(...p); }); ctx.closePath(); ctx.stroke();
  }
  for (const f of fixes) if (f[1] > M.x0 && f[1] < M.x1) { ctx.fillStyle = COLORS.a; ctx.beginPath(); ctx.arc(X(f[1]), Y(f[2]), 2.5, 0, 7); ctx.fill(); }
  if (v && v.x > M.x0 && v.x < M.x1) visEllipse(ctx, X, Y, v.x, v.y, v.sx, v.sy, COLORS.b);
  ctx.fillStyle = "#fff"; ctx.font = "12px monospace"; for (let x = 0; x < M.x1; x += 10) { ctx.fillRect(X(x), ctx.canvas.height - 6, 1, 6); ctx.fillText(x + " m", X(x) + 3, ctx.canvas.height - 3); }
}
function visGreyScaled(cv, m, k) {
  if (!m.pic) { m.pic = document.createElement("canvas"); visGrey(m.pic, m.d, m.W, m.H); }
  if (cv.width !== m.W * k || cv.height !== m.H * k) { cv.width = m.W * k; cv.height = m.H * k; }
  const ctx = cv.getContext("2d"); ctx.imageSmoothingEnabled = false; ctx.drawImage(m.pic, 0, 0, m.W * k, m.H * k); return ctx;
}
// The ground station's map: what the video showed of the ground, seen from above
function visDrawMosaic(cv, s) {
  const q = s.parts || [], p = q[q.length - 1] && q[q.length - 1].n < 6 && q[q.length - 2] || q[q.length - 1], n = msg("NAV"); if (!p || !p.n || !n) return false;
  const N = 640, C = N / 2, R = 60, W = 2 * R, d = new Uint8ClampedArray(W * W), cn = Math.round(n.pn), ce = Math.round(n.pe);
  for (let i = 0; i < W; i++) for (let j = 0; j < W; j++) { const a = cn + R - i + C, b = ce - R + j + C, k = a * N + b; d[i * W + j] = a >= 0 && b >= 0 && a < N && b < N && p.w[k] > 0.02 ? p.v[k] : 18; }
  const ctx = visGrey(cv, d, W, W); ctx.fillStyle = COLORS.b; ctx.beginPath(); ctx.arc(R + n.pe - ce, R - n.pn + cn, 2, 0, 7); ctx.fill(); return true;
}

// ---- the data path: boxes and arrows, drawn once, only the words change ------
const VF = {
  // id: [x, y, title, where it runs]
  boxes: {
    cam: [14, 196, "Camera", "Pi camera"], vio: [310, 40, "Motion tracking", "Pi CPU"], rec: [310, 196, "Runway recognition", "Pi CPU"], enc: [310, 366, "Video compression", "Pi video chip"],
    fc: [640, 118, "Flight control", "ESP32"], gnd: [1010, 40, "Runway finder", ""], det: [1010, 186, "Obstacle detector", ""], plan: [1010, 332, "Avoidance planner", "ground station CPU"], show: [1010, 478, "Live picture", ""],
  }, W: 204, H: 104,
  // id: [path, words, x, y of the time below the words]
  arrows: {
    cv: ["M116 196 V86 H308", "grey picture", 126, 78], cr: ["M218 248 H308", "grey", 224, 240], ce: ["M116 300 V418 H308", "colour video", 126, 410],
    vr: ["M380 144 V194", "position, attitude", 388, 180], vf: ["M514 70 H740 V116", "position, speed", 524, 62], rf: ["M514 250 H740 V224", "place on the runway", 524, 280], iv: ["M680 118 V96 H516", "gyro, accelerometer", 524, 125],
    ed: ["M514 402 H926 V250 H1008", "video over Wi-Fi", 524, 394], es: ["M412 470 V530 H1008", "the same video", 524, 522], eg: ["M926 270 V112 H1008", "grey copy", 931, 104],
    fg: ["M844 146 H900 V70 H1008", "telemetry", 906, 62], fd: ["M900 146 V212 H1008", "angles, height", 931, 207], dp: ["M1110 290 V330", "obstacles", 1118, 319],
    df: ["M1008 384 H874 V196 H846", "avoid", 934, 379],
  },
  // who waits for whose answer
  next: { cam: ["vio", "rec", "enc"], cv: ["vio"], cr: ["rec"], ce: ["enc"], iv: ["vio"], vio: ["rec", "fc"], vr: ["rec"], vf: ["fc"], rec: ["fc"], rf: ["fc"], enc: ["show", "gnd", "det"], ed: ["show", "gnd", "det"], fd: ["det"], dp: ["plan"], plan: ["fc"], eg: ["gnd"], fg: ["gnd"], det: ["plan"], df: ["fc"], gnd: [], show: [], fc: [] },
  names: { cv: "Picture to the tracking", cr: "Picture to the recognition", ce: "Picture to the compression", vr: "Position to the recognition", vf: "Position to the flight computer", rf: "Runway to the flight computer", iv: "Gyro to the Pi", ed: "Video over Wi-Fi", eg: "Copy for the runway finder", fg: "Telemetry", df: "Avoid command", fd: "Attitude for the obstacle detector", dp: "Obstacles to the planner" },
  held: {},                                                // id -> [until, words]: a miss stays readable for 3 s
};
function visFlow() {                                     // the drawing, once
  const V = VF, box = Object.entries(V.boxes).map(([id, [x, y, t, w]]) => `<g id="vf-${id}" class="vf-box"><rect x="${x}" y="${y}" width="${V.W}" height="${V.H}" rx="8"/><circle cx="${x + V.W - 14}" cy="${y + 16}" r="5"/><text class="t" x="${x + 12}" y="${y + 21}">${t}</text><text class="w" x="${x + 12}" y="${y + 37}">${w}</text><text class="v" x="${x + 12}" y="${y + 56}"></text><text class="v" x="${x + 12}" y="${y + 71}"></text><text class="d" x="${x + 12}" y="${y + 88}"></text><path class="m0" d="M${x + 12} ${y + 96} h${V.W - 24}"/><path class="m" d="M${x + 12} ${y + 96} h0"/></g>`).join("");
  const arr = Object.entries(V.arrows).map(([id, [d, t, x, y]]) => `<g id="va-${id}" class="vf-arrow"><path d="${d}" marker-end="url(#vf-m)"/><text x="${x}" y="${y - 13}">${t}</text><text class="d" x="${x}" y="${y}"></text></g>`).join("");
  document.getElementById("vis-flow").innerHTML = `<svg viewBox="0 0 1228 596" role="img" aria-label="How pictures and results travel from the camera to the flight computer and the ground station, with the time each step takes and may take"><defs><marker id="vf-m" viewBox="0 0 8 8" refX="7" refY="4" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0 0 L8 4 L0 8 z" fill="context-stroke"/></marker></defs>
    <rect class="lane" x="2" y="2" width="860" height="592" rx="10"/><text class="lane-t" x="14" y="22">ON THE PLANE</text><rect class="lane" x="992" y="2" width="234" height="592" rx="10"/><text class="lane-t" x="1006" y="22">GROUND STATION</text>${arr}${box}</svg>`;
}
const visPut = (el, v) => { if (el.textContent !== v) el.textContent = v; };
const visAttr = (el, k, v) => { if (el.getAttribute(k) !== v) el.setAttribute(k, v); };
const visMs = (v) => (v < 0.95 ? "<1" : Math.round(v));
const visTime = (T) => (!T ? "" : T.miss ? T.miss : T.ms == null || !Number.isFinite(T.ms) ? `${T.none || "not measured"} (limit ${visMs(T.due)} ms)` : `${visMs(T.ms)} of ${visMs(T.due)} ms`);
// late: over its time, or, for whatever reason, pictures are left out
const visLate = (T) => !!T && (T.miss || (T.ms != null && T.ms > T.due));
function visBox(id, on, a, b, T, where) {
  const g = document.getElementById("vf-" + id), v = g.querySelectorAll(".v"), late = VF.held[id], wait = !late && on !== "off" && Object.keys(VF.held).some((k) => VF.next[k].includes(id));
  visAttr(g, "class", "vf-box " + (late ? "late" : wait ? "wait" : on)); visPut(v[0], a || ""); visPut(v[1], b || ""); visPut(g.querySelector(".d"), on === "off" ? "" : visTime(T)); if (where) visPut(g.querySelector(".w"), where);
  visAttr(g.querySelector(".m0"), "visibility", T ? "visible" : "hidden"); visAttr(g.querySelector(".m"), "d", `M${VF.boxes[id][0] + 12} ${VF.boxes[id][1] + 96} h${on === "off" || !T || T.ms == null ? 0 : ((VF.W - 24) * Math.min(1, T.ms / T.due)).toFixed(0)}`);
}
function visArrow(id, on, T, t) { const g = document.getElementById("va-" + id), x = g.querySelectorAll("text"); visAttr(g, "class", "vf-arrow" + (VF.held[id] ? " late" : on ? " on" : "")); if (t) visPut(x[0], t); visPut(x[1], on || VF.held[id] ? visTime(T) : ""); }
// What holds the pipeline up: every step that misses its time, and who waits for it
function visHolds(times, t) {
  const H = VF.held, name = (id) => (VF.boxes[id] ? VF.boxes[id][2] : VF.names[id]);
  for (const id of Object.keys(times)) if (visLate(times[id])) H[id] = [t + 3, visTime(times[id])];
  for (const id of Object.keys(H)) if (H[id][0] < t) delete H[id];
  const l = Object.keys(VF.next).filter((id) => H[id]), el = document.getElementById("vis-holds"); el.className = "visholds" + (l.length ? " late" : "");
  const waits = [...new Set(l.flatMap((id) => VF.next[id]))].filter((id) => !H[id]).map(name);
  visPut(el, l.length ? `Holding things up: ${l.map((id) => `${name(id)}, ${H[id][1]}`).join("; ")}.${waits.length ? ` Waiting for it: ${waits.join(", ")}.` : ""}` : "Every step is in time.");
}
// Which processor of this computer does what, and why
function visPlaces(video, demo) {
  const t = now(), row = (name, P, cur, doing) => {
    const none = P.ways.length ? "not timed yet" : "—", ways = P.ways.filter((w) => w.last != null).map((w) => `${w.proc} ${visMs(P.expect(w))} ms${w.load.times > 1.3 || w.load.plus > 5 ? " (busy)" : ""}`).join(", ");
    return `<tr><td>${name}</td><td>${cur}</td><td>${ways || none}</td><td>${doing || "—"}</td></tr>`;
  };
  const R = RWORK.place, D = H264VIEW.place, proc = (P) => { const w = P.way(P.cur); return w ? w.proc : null; };
  const mj = !demo && S.camera && S.camera.live && S.camera.live.codec !== "h264";
  setText("vis-places", `<tr><th>Work</th><th>Done by</th><th>Time expected now</th><th>Why</th></tr>` +
    row("Runway search", R, R.ways.length ? proc(R) || "nothing to search yet" : "CPU, in this page", R.ways.length ? R.why || (R.cur ? "fastest" : "") : "no second thread available") +
    row("Live picture", demo ? { ways: [] } : D, demo ? "drawn by this page" : !video ? "no video" : mj ? "chosen by the browser" : proc(D) || "being set up", demo ? "simulated camera" : mj ? "MJPEG: it cannot be chosen" : D.why || (D.cur ? "fastest" : "")) +
    row("Obstacle detection", obstKind() === "network" ? OBST.place : { ways: [] }, obstKind() === "off" ? "switched off" : obstKind() === "ideal" ? "simulator's own list" : proc(OBST.place) || { loading: "network loading", failed: "network failed" }[OBST.state] || "in flight only", OBST.state === "failed" ? esc(OBST.why.cpu || "") : OBST.place.why || (OBST.place.cur ? (OBST.place.ways.length > 1 ? "fastest" : "nothing else found") : "")) );
  const busy = ["CPU", "GPU", "NPU", "video chip"].map((p) => `${p} ${Math.round(100 * Placer.share(p, t))} %`).join(", "); setText("vis-busy", `Our own work in the last 5 s: ${busy}.`);
}

// ---- the tab ---------------------------------------------------------------
const vf = (v, d = 1, u = "") => (num(v) ? v.toFixed(d) + u : "—");
const vSide = (v) => `${vf(Math.abs(v))} m ${v > 0 ? "right" : "left"}`;
function renderVision() {
  if (S.mode !== "dev" || curTab !== "camera") return;
  const t = now(); if (t - VIS.last < 0.19) return; VIS.last = t;   // 5 a second are enough
  const demo = S.demo && sim, pi = demo ? sim.pi : null, V = demo ? sim.vision : null, X = V && V.X, sys = msg("SYS"), nav = fresh("NAV", 3) ? msg("NAV") : null, P = fresh("PI", 5) ? msg("PI") : null, rwy = fresh("RWY", 5) ? msg("RWY") : null;
  const v = pi && pi.view, live = v && sim.t - v.t < 1.2, landing = sys && /APPRCH|FLARE/.test(sys.phase), on = demo ? pi.runSince != null : !!(P && P.vio_req === 2);
  const edge = -0.65, ready = X && X.rw_ready(), o = ready ? { edge, len: X.rw_length() > 1 ? X.rw_length() : 40, half: X.rw_width() / 2, slope: X.rm_slope(), centre: X.rm_centre() } : null;
  if (pi && VIS.looks !== (pi.looks || 0)) { if ((pi.looks || 0) > VIS.looks) for (let i = Math.max(VIS.looks, 0); i < pi.looks && i < VIS.looks + 20; i++) VIS.rate.push(sim.t); VIS.looks = pi.looks || 0; }
  if (pi) VIS.rate = VIS.rate.filter((q) => q > sim.t - 3 && q <= sim.t);
  const F = pi ? pi.fixes : [], g = VIS.ground, s = RWY.ses;

  // --- the pictures
  const box = document.getElementById("vis-pics");
  document.getElementById("vis-real").classList.toggle("hidden", !!demo); for (const c of box.querySelectorAll(".simonly")) c.classList.toggle("hidden", !demo);
  if (inView(document.getElementById("vis-obst"))) visObst();
  if (demo && V && inView(box)) visPics(pi, V, X, v, live, on, o, F, g, s, sys);

  // --- the data path: twice a second, so that it can be read
  const flow = document.getElementById("vis-flow"); if (!inView(flow) || t - VIS.flowAt < 0.5) return; VIS.flowAt = t;
  if (!flow.firstChild) visFlow();
  const feats = demo ? pi.features : nav && nav.features, track = on && feats > 20, hz = Math.round(VIS.rate.length / 3), last = F[F.length - 1];
  const video = demo ? on && !sim.opts.fail.link : S.camera && S.camera.status === "streaming", lv = !demo && S.camera ? S.camera.live : null, gLive = g.pic && t - g.at < 3, obs = obstOn() && detections.length, d0 = detections[0];
  const st = (a, b) => (a ? (b ? "on" : "wait") : "off"), recOn = on && (demo ? !!live : landing), air = !!(sys && sys.airborne);

  // --- the time every step takes and has. The way from the camera to an avoid
  // command shares out the delay the avoidance plans with (Settings).
  const plan = 1000 * (planCaps().latency_s || 0.35), PIC = P && P.mode & 16 ? 67 : 50, near = { ms: 0.5, due: PIC }, baud = paramValue("pi_baud") || 460800, wire = (bytes, due) => ({ ms: bytes * 1e4 / baud, due });
  const T = {}, piOn = on && P, live0 = P && P.look_ms > 0, out = piOn && P.dropped > 1 ? `${P.dropped} pictures a second left out` : "";
  T.cv = T.ce = near; T.cr = T.vr = { ms: 0.5, due: live0 ? P.look_due_ms : 500 };
  T.vio = piOn ? { ms: P.lag_ms > 0 ? P.lag_ms : null, due: 150, miss: out } : { ms: null, due: 150 };
  if (track && nav.vio_age_ms > 1000 && nav.vio_age_ms < 1e6) T.vio.miss = `no answer for ${vf(nav.vio_age_ms / 1000)} s`;
  T.rec = { ms: live0 ? P.look_ms : null, due: live0 ? P.look_due_ms : 500, none: "nothing to compare" };
  T.enc = { ms: piOn && P.video_ms > 0 ? P.video_ms : null, due: 2 / 7 * plan };
  T.fc = { ms: sys && num(sys.cpu_pct) ? 0.05 * sys.cpu_pct : null, due: 5, none: "not simulated" };
  T.iv = wire(23, 5); T.vf = wire(50, PIC); T.rf = wire(31, T.rec.due);
  T.ed = { ms: !video ? null : demo ? sim.opts.linkDelayMs : lv && num(lv.late_ms) ? Math.max(lv.late_ms, lv.gap_ms - 1000 / Math.max(1, S.camera.fps)) : null, due: plan / 7 };
  if (on && !video && (demo ? sim.opts.fail.link : S.camera && S.camera.live)) T.ed.miss = "no pictures arrive";
  T.eg = { ms: gLive ? g.grab : null, due: air ? 300 : 1000 };
  const at = s ? s.att : [], gap = at.length > 1 ? Math.max(planeClock() - at[at.length - 1].t_ms, ...at.slice(-6).slice(1).map((a, i) => a.t_ms - at.slice(-6)[i].t_ms)) : null;
  T.fg = { ms: gap, due: 600 }; if (sys && !fresh("SYS", 3)) T.fg.miss = "nothing received";
  const wait = RWORK.since ? performance.now() - RWORK.since : 0, srch = wait > 4000 ? wait : RWORK.last && t - RWORK.last.at < 12 ? RWORK.last.ms : null;
  T.gnd = srch != null && srch / 4000 > g.ms / T.eg.due ? { ms: srch, due: 4000 } : { ms: gLive ? g.ms : null, due: T.eg.due };
  const oAge = obstKind() === "network" ? (OBST.last && t - OBST.last.at < 5 ? Math.max(OBST.age, 1000 * (t - OBST.last.at) - 500) : null) : obs ? VIS.obsAge : null;
  T.det = { ms: oAge, due: 6 / 7 * plan, none: OBST.state === "loading" ? "network loading" : "no picture yet" };
  T.fd = { ms: gap, due: 400 }; T.dp = { ms: 0.1, due: 200 }; T.plan = { ms: VIS.plan || null, due: 200 };
  T.df = { ms: demo ? sim.opts.linkDelayMs : null, due: plan / 7 };
  T.show = { ms: demo ? VIS.draw : H264VIEW.ms, due: 50, none: "by the browser" };
  if (!on) for (const k of ["cv", "cr", "ce", "vr", "vf", "rf", "iv", "vio", "rec", "enc"]) delete T[k];
  if (!video) for (const k of ["eg", "show", "det", "dp", "plan", "fd"]) delete T[k];
  visHolds(T, t);
  const where = (P0, none) => { const w = P0.way(P0.cur); return "ground station " + (w ? w.proc : none); };

  const off = !demo && !P ? "no news from the Pi" : "off";
  visBox("cam", st(on, true), on ? `a picture every ${PIC} ms` : off === "off" ? "off until armed" : off);
  visBox("vio", st(on, track), track ? `${feats} points followed` : on ? "waiting for movement" : off, track && nav ? `${vf(Math.hypot(nav.vn, nav.ve))} m/s` : "", T.vio);
  visBox("rec", st(on, recOn && (!v || v.ok || v.learning)), !on ? off : !recOn ? (demo && !ready ? "waiting for the take-off" : "waiting for the approach") : v ? (v.learning ? "learning the runway" : v.ok ? `${vf(edge - v.now.x, 0)} m to the edge, ${vSide(v.now.y)}` : "looking for the runway") : "comparing pictures", recOn && v && !v.learning ? `fits ${vf(100 * v.fit, 0)} %, sure to ±${vf(v.sx)} m` : "", T.rec);
  visBox("enc", st(on, video), video ? (lv ? `${lv.codec === "h264" ? "H.264" : "MJPEG"}, ${vf(lv.kbps, 0)} kbit/s` : "H.264") : on ? "sending, nobody receives" : off, "", T.enc);
  visBox("fc", st(sys && sys.armed, true), landing && rwy ? `${vf(rwy.togo, 0)} m to go, ${vSide(rwy.off)}` : sys ? (PHASES[sys.phase] || [sys.phase])[0] : "—", landing ? "steers by the runway" : sys && sys.armed ? "steers by the tracking" : "", T.fc);
  const queue = s && s.pics.length > 3 ? `${s.pics.length} pictures wait for telemetry` : "";
  visBox("gnd", st(video, gLive), gLive && s ? (rwyText(s, s.runway())[0] || "").replace(/ \(.*/, "").slice(0, 30) : "waiting for pictures", queue || (T.gnd.due === 4000 ? "searching the ground" : gLive ? "adding pictures to its map" : ""), T.gnd, T.gnd.due === 4000 ? where(RWORK.place, "CPU") : "ground station CPU");
  visBox("det", st(video, true), obs ? `${d0.cls}, ${vf(d0.dist_m, 0)} m, ${vf(Math.abs(d0.bearing), 0)}° ${d0.bearing > 0 ? "right" : "left"}` : "nothing in view", [obs > 1 ? `and ${obs - 1} more` : "", OBST.rate.length && obstKind() === "network" ? `${(OBST.rate.length / 3).toFixed(1)} pictures/s` : ""].filter(Boolean).join(", "), T.det, obstKind() === "network" ? where(OBST.place, OBST.state === "loading" ? "(loading)" : "") : demo ? "simulated" : "elsewhere");
  const pl = S.plans && S.plans[0]; visBox("plan", st(video, true), pl && pl.onCourse ? planText(pl).slice(0, 32) : "nothing in the way", autoOn() ? "avoids by itself" : "the pilot decides", T.plan);
  visBox("show", st(video, true), video ? "" : "no video", "", T.show, demo ? "drawn by the simulator" : where(H264VIEW.place, "(browser's choice)"));
  visArrow("cv", on, T.cv, "grey, 20 a second"); visArrow("cr", recOn, T.cr, recOn && hz ? `grey ${hz}/s` : "grey"); visArrow("ce", video, T.ce); visArrow("vr", recOn, T.vr); visArrow("vf", track, T.vf); visArrow("rf", landing && last && live, T.rf); visArrow("iv", on, T.iv);
  visArrow("ed", video, T.ed); visArrow("es", video); visArrow("eg", gLive, T.eg); visArrow("fg", !!sys, T.fg); visArrow("fd", !!sys && video, T.fd); visArrow("dp", !!obs, T.dp); visArrow("df", !!(obs && autoOn()), T.df);
  visPlaces(video, demo);
}
// The network's answer over the picture it got (turned level), and what was made of it
const VIS_COL = [null, null, [235, 90, 70], [60, 210, 90], [255, 214, 60], [200, 110, 255], [90, 220, 255], [235, 160, 90]];
function visObst() {
  const L = OBST.last, cv = document.getElementById("vis-obst"); if (!L || VIS.obstN === OBST.n || !OBST.shot || !OBST.y) { if (!L) setText("vis-obst-t", OBST.state === "failed" ? "The network could not start: " + esc(OBST.why.cpu || "") : "In flight only."); return; }
  VIS.obstN = OBST.n; const c = cv.getContext("2d"), W = Obstacles.W, H = Obstacles.H, y = OBST.y, N = W * H; c.drawImage(OBST.shot, 0, 0, 512, 288);
  const o = VIS.obstC || (VIS.obstC = Object.assign(document.createElement("canvas"), { width: W, height: H })), x = o.getContext("2d"), im = x.createImageData(W, H);
  for (let i = 0; i < N; i++) { let b = 0; for (let g = 1; g < 8; g++) if (y[g * N + i] > y[b * N + i]) b = g; const k = VIS_COL[b]; if (k) { im.data.set(k, 4 * i); im.data[4 * i + 3] = 150; } }
  x.putImageData(im, 0, 0); c.imageSmoothingEnabled = false; c.drawImage(o, 0, 0, 512, 288);
  setText("vis-obst-t", `Turned level first. ${Object.entries({ building: 2, tree: 3, pole: 4, vehicle: 5, person: 6, fence: 7 }).map(([n, k]) => `<span style="color:rgb(${VIS_COL[k]})">■</span> ${n}`).join(" ")}. ${OBST.raw.length} in this picture, ${detections.length} followed that could be hit.`);
}
function visPics(pi, V, X, v, live, on, o, F, g, s, sys) {
  const cv = document.getElementById("vis-in"), hf = sim.camera().hfov;
  if (on && !live && sim.t - VIS.idle > 0.45) {          // nothing compared now: what the tracking gets
    VIS.idle = sim.t; const im = CamSim.render(sim.ac, sim.obstacles(), 320, 180, { hfov: hf }, sim.field.strip, 1, 4, sim.field); visGrey(cv, im.data, 320, 180); VIS.at = null;
    setText("vis-in-t", "Now used for motion tracking only.");
  } else if (live && VIS.at !== v.t) {
    VIS.at = v.t; const ctx = visGrey(cv, V.img(), V.W, V.H);
    if (o && !v.learning) {
      const lines = (k) => { visOutline(ctx, V.W, V.H, hf, v.odo, o, COLORS.b, [4 * k, 3 * k], 1.2 * k); return visOutline(ctx, V.W, V.H, hf, v.now, o, v.ok ? COLORS.c : COLORS.e, null, 1.2 * k); };
      const none = document.createElement("canvas").getContext("2d");                     // where it is, before anything is drawn
      visZoom(ctx, V.W, V.H, visOutline(none, V.W, V.H, hf, v.now, o, "#000"), lines); lines(1);
    }
    setText("vis-in-t", v.learning ? "Take-off: learning the runway." : "Dashed: the runway by motion tracking alone. Green: as recognised in the picture.");
  }
  if (X && VIS.mapLooks !== pi.looks && sim.t - VIS.mapAt > (v && v.learning ? 0.7 : 1e9) || (X && !VIS.map) || (VIS.mapAt > sim.t)) { VIS.mapAt = sim.t; VIS.mapLooks = pi.looks; VIS.map = visMap(X); }
  visDrawMap(document.getElementById("vis-map"), o, F.slice(-40), v && v.now && !v.learning ? { x: v.now.x, y: v.now.y, sx: v.sx, sy: v.sy } : null);
  if (VIS.fixN !== F.length) {                            // always eight lines: nothing moves
    VIS.fixN = F.length; const L = F.slice(-8).reverse(), row = (c) => `<tr>${c.map((x) => `<td class="num">${x}</td>`).join("")}</tr>`, E = -0.65;
    setText("vis-fix", `<tr><th>To the edge</th><th>Beside the middle</th><th>Sure to ±</th><th>True error</th></tr>` + Array.from({ length: 8 }, (_, i) => { const f = L[i]; return f ? row([`${vf(E - f[1])} m`, vSide(f[2]), `${vf(f[3], 2)} / ${vf(f[4], 2)} m`, `${vf(f[1] - f[5], 2)} / ${vf(f[2] - f[6], 2)} m`]) : row(["—", "—", "—", "—"]); }).join(""));
  }
  const gc = document.getElementById("vis-g-in"); if (g.pic && gc.dataset.n !== String(g.n)) { gc.dataset.n = g.n; visGrey(gc, g.pic.data, g.pic.w, g.pic.h); }
  if (s && sys && sys.airborne && VIS.gm !== g.n) { VIS.gm = g.n; visDrawMosaic(document.getElementById("vis-g-map"), s); }
}
