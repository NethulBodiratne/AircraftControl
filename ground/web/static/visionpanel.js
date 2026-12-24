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
function visGround(pic) {
  const g = VIS.ground, A = window.RunwayFinder && RunwayFinder.Session.prototype;
  if (A && !A.timed) {                                   // the work itself is done once the telemetry for the picture is in
    A.timed = true; const use = A._use;
    A._use = function (t, img) { const t0 = performance.now(); use.call(this, t, img); const ms = performance.now() - t0; g.ms = g.ms ? 0.8 * g.ms + 0.2 * ms : ms; };
  }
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
    cam: [14, 196, "Camera", "Pi camera"], vio: [272, 40, "Motion tracking", "Pi CPU"], rec: [272, 196, "Runway recognition", "Pi CPU"], enc: [272, 366, "Video compression", "Pi video chip"],
    fc: [560, 118, "Flight control", "ESP32"], gnd: [930, 40, "Runway finder", "ground station CPU"], det: [930, 196, "Obstacle detector", "ground station NPU, GPU or CPU"], show: [930, 366, "Live picture", "ground station GPU or CPU"],
  }, W: 204, H: 92,
  // id: [path, words, x, y, where they start]
  arrows: {
    cv: ["M116 196 V86 H270", "grey picture", 126, 76], cr: ["M218 242 H270", "grey", 222, 234], ce: ["M116 288 V412 H270", "colour video", 126, 404],
    vr: ["M340 132 V194", "position, attitude", 348, 168], vf: ["M476 70 H640 V116", "position, speed", 486, 62], rf: ["M476 250 H640 V212", "place on the runway", 486, 268], iv: ["M600 118 V96 H478", "gyro, accelerometer", 486, 112],
    ed: ["M476 396 H850 V250 H928", "video over Wi-Fi", 486, 388], es: ["M476 430 H928", "", 0, 0], eg: ["M850 270 V112 H928", "grey copy", 858, 104],
    fg: ["M764 146 H820 V70 H928", "telemetry", 832, 62], df: ["M928 222 H800 V190 H766", "avoid", 806, 214],
  },
};
function visFlow() {                                     // the drawing, once
  const V = VF, box = Object.entries(V.boxes).map(([id, [x, y, t, w]]) => `<g id="vf-${id}" class="vf-box"><rect x="${x}" y="${y}" width="${V.W}" height="${V.H}" rx="8"/><circle cx="${x + V.W - 14}" cy="${y + 16}" r="5"/><text class="t" x="${x + 12}" y="${y + 21}">${t}</text><text class="w" x="${x + 12}" y="${y + 37}">${w}</text><text class="v" x="${x + 12}" y="${y + 60}"></text><text class="v" x="${x + 12}" y="${y + 78}"></text></g>`).join("");
  const arr = Object.entries(V.arrows).map(([id, [d, t, x, y]]) => `<g id="va-${id}" class="vf-arrow"><path d="${d}" marker-end="url(#vf-m)"/><text x="${x}" y="${y}">${t}</text></g>`).join("");
  document.getElementById("vis-flow").innerHTML = `<svg viewBox="0 0 1148 476" role="img" aria-label="How pictures and results travel from the camera to the flight computer and the ground station"><defs><marker id="vf-m" viewBox="0 0 8 8" refX="7" refY="4" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0 0 L8 4 L0 8 z" fill="context-stroke"/></marker></defs>
    <rect class="lane" x="2" y="2" width="778" height="472" rx="10"/><text class="lane-t" x="14" y="22">ON THE PLANE</text><rect class="lane" x="912" y="2" width="234" height="472" rx="10"/><text class="lane-t" x="926" y="22">GROUND STATION</text>${arr}${box}</svg>`;
}
const visPut = (el, v) => { if (el.textContent !== v) el.textContent = v; };
function visBox(id, on, a, b) { const g = document.getElementById("vf-" + id), v = g.querySelectorAll(".v"), c = "vf-box " + on; if (g.getAttribute("class") !== c) g.setAttribute("class", c); visPut(v[0], a || ""); visPut(v[1], b || ""); }
function visArrow(id, on, t) { const g = document.getElementById("va-" + id), c = "vf-arrow" + (on ? " on" : ""); if (g.getAttribute("class") !== c) g.setAttribute("class", c); if (t) visPut(g.querySelector("text"), t); }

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
  document.getElementById("vis-real").classList.toggle("hidden", !!demo); box.classList.toggle("hidden", !demo);
  if (demo && V && inView(box)) visPics(pi, V, X, v, live, on, o, F, g, s, sys);

  // --- the data path: twice a second, so that it can be read
  const flow = document.getElementById("vis-flow"); if (!inView(flow) || t - VIS.flowAt < 0.5) return; VIS.flowAt = t;
  if (!flow.firstChild) visFlow();
  const feats = demo ? pi.features : nav && nav.features, track = on && feats > 20, hz = Math.round(VIS.rate.length / 3), last = F[F.length - 1];
  const video = demo ? on && !sim.opts.fail.link : S.camera && S.camera.status === "streaming", lv = !demo && S.camera ? S.camera.live : null, gLive = g.pic && t - g.at < 3, obs = fresh("OBS", 1.5) && detections.length, d0 = detections[0];
  const st = (a, b) => (a ? (b ? "on" : "wait") : "off"), recOn = on && (demo ? !!live : landing);
  visBox("cam", st(on, true), on ? "" : "off until armed");
  visBox("vio", st(on, track), track ? `${feats} points followed` : on ? "waiting for movement" : "off", track && nav ? `${vf(Math.hypot(nav.vn, nav.ve))} m/s` : "");
  visBox("rec", st(on, recOn && (!v || v.ok || v.learning)), !on ? "off" : !recOn ? (demo && !ready ? "waiting for the take-off" : "waiting for the approach") : v ? (v.learning ? "learning the runway" : v.ok ? `${vf(edge - v.now.x, 0)} m to the edge, ${vSide(v.now.y)}` : "looking for the runway") : "comparing pictures", recOn && v && !v.learning ? `fits ${vf(100 * v.fit, 0)} %, sure to ±${vf(v.sx)} m` : "");
  visBox("enc", st(on, video), video ? (lv ? `${lv.codec === "h264" ? "H.264" : "MJPEG"}, ${vf(lv.kbps, 0)} kbit/s` : "H.264") : "off");
  visBox("fc", st(sys && sys.armed, true), landing && rwy ? `${vf(rwy.togo, 0)} m to go, ${vSide(rwy.off)}` : sys ? (PHASES[sys.phase] || [sys.phase])[0] : "—", landing ? "steers by the runway" : sys && sys.armed ? "steers by the tracking" : "");
  visBox("gnd", st(video, gLive), gLive && s ? (rwyText(s, s.runway())[0] || "").replace(/ \(.*/, "").slice(0, 30) : "waiting for pictures", g.ms >= 0.5 ? `${vf(g.ms, 0)} ms a picture` : "");
  visBox("det", st(video, obs), obs ? `${d0.cls}, ${vf(d0.dist_m, 0)} m, ${vf(Math.abs(d0.bearing), 0)}° ${d0.bearing > 0 ? "right" : "left"}` : "nothing in view", obs > 1 ? `and ${obs - 1} more` : "");
  visBox("show", st(video, true), video ? "" : "no video", "");
  visArrow("cv", on, "grey, 20 a second"); visArrow("cr", recOn, recOn && hz ? `grey ${hz}/s` : "grey"); visArrow("ce", video, "colour video"); visArrow("vr", recOn); visArrow("vf", track); visArrow("rf", landing && last && live, "place on the runway"); visArrow("iv", on);
  visArrow("ed", video); visArrow("es", video); visArrow("eg", gLive); visArrow("fg", !!sys); visArrow("df", !!(obs && AUTO.on), "avoid");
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
