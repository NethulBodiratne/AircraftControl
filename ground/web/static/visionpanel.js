/* Camera & vision tab: the whole vision pipeline, processor by processor: what
 * comes in, what is made of it, what goes out, and how long it takes. In the
 * simulator every picture is the one really worked on (rendered, but by the
 * Pi's own code and the ground station's). On the real plane the pictures and
 * the learned map stay on the Pi; what crosses the radio is shown.
 * Globals from app.js, navpanel.js, runwaypanel.js.
 */
"use strict";
const VIS = { looks: -1, at: null, map: null, mapAt: -1e9, mapLooks: -1, idle: -1e9, fixes: 0, rate: [], gpu: undefined, ground: { n: 0, ms: 0, pic: null, at: 0, rate: [] }, last: 0 };

function visGpu() {                                      // which graphics chip draws this page
  if (VIS.gpu !== undefined) return VIS.gpu;
  VIS.gpu = null;
  try {
    const gl = document.createElement("canvas").getContext("webgl"), x = gl && gl.getExtension("WEBGL_debug_renderer_info");
    if (gl) VIS.gpu = String(gl.getParameter(x ? x.UNMASKED_RENDERER_WEBGL : gl.RENDERER)).replace(/^ANGLE \((.*)\)$/, "$1");
    const lose = gl && gl.getExtension("WEBGL_lose_context"); if (lose) lose.loseContext();
  } catch (e) { /* none */ }
  return VIS.gpu;
}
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

// ---- the tab ---------------------------------------------------------------
const VS = (st, text) => `<span class="tag ${st}">${text}</span>`;
const vf = (v, d = 1, u = "") => (num(v) ? v.toFixed(d) + u : "—");
function visRow(where, chip, job, state, input, output, rate, time) {
  return `<tr><td><b>${where}</b><div class="muted">${chip}</div></td><td>${job}<div style="margin-top:3px">${state}</div></td><td>${input}</td><td>${output}</td><td class="num">${rate}</td><td class="num">${time}</td></tr>`;
}
function renderVision() {
  if (S.mode !== "dev" || curTab !== "camera") return;
  const t = now(); if (t - VIS.last < 0.19) return; VIS.last = t;   // 5 a second are enough
  const demo = S.demo && sim, pi = demo ? sim.pi : null, V = demo ? sim.vision : null, X = V && V.X, sys = msg("SYS"), nav = fresh("NAV", 3) ? msg("NAV") : null, alt = msg("ALT"), out = msg("OUT"), P = fresh("PI", 5) ? msg("PI") : null, rwy = fresh("RWY", 5) ? msg("RWY") : null;
  const v = pi && pi.view, live = v && sim.t - v.t < 1.2, landing = sys && /APPRCH|FLARE/.test(sys.phase), on = demo ? pi.runSince != null : !!(P && P.vio_req === 2);
  const ready = X && X.rw_ready(), o = ready ? { edge: -0.65, len: X.rw_length() > 1 ? X.rw_length() : 40, half: X.rw_width() / 2, slope: X.rm_slope(), centre: X.rm_centre() } : null;
  // rates
  if (pi && VIS.looks !== (pi.looks || 0)) { if ((pi.looks || 0) > VIS.looks) for (let i = Math.max(VIS.looks, 0); i < pi.looks && i < VIS.looks + 20; i++) VIS.rate.push(sim.t); VIS.looks = pi.looks || 0; }
  if (pi) VIS.rate = VIS.rate.filter((q) => q > sim.t - 3 && q <= sim.t);
  const hz = VIS.rate.length / 3, F = pi ? pi.fixes : [], last = F[F.length - 1];
  const vioTxt = nav ? `position ${vf(nav.pn)}, ${vf(nav.pe)} m (±${vf(nav.pos_sd)}), speed ${vf(Math.hypot(nav.vn, nav.ve))} m/s` : "—", feats = demo ? pi.features : nav && nav.features;
  const rec = !on ? VS("", "camera off") : v && live ? (v.learning ? VS("ok", "learning the runway") : v.ok ? VS("ok", X.rw_following() ? "following it" : "found it") : VS("warn", "looking for it")) : landing ? VS("warn", "no picture compared") : VS("", ready ? "waits for the approach" : "waits for the take-off");
  const g = VIS.ground, s = RWY.ses, gLive = g.pic && t - g.at < 3, gHz = g.rate.filter((q) => q > t - 4).length / 4, obs = fresh("OBS", 1.5), nObs = detections.length, gpu = visGpu();
  const bits = !demo && S.camera && S.camera.live ? S.camera.live : null, streaming = demo ? on && !sim.opts.fail.link : S.camera && S.camera.status === "streaming";
  const simNote = (q) => (demo ? `<span class="muted">${q}</span>` : "");
  setText("vis-table", `<tr><th>Processor</th><th>Job</th><th>What goes in</th><th>What comes out</th><th>A second</th><th>Time each</th></tr>` + [
    visRow("Plane: camera", "Camera Module 3 Wide, its own sensor and the Pi's image processor (ISP)", "take pictures", on ? VS("ok", "on") : VS("", "off (disarmed)"), "light", `grey picture ${V ? `${V.W} × ${V.H}` : "376 × 212"} for the two jobs below; colour 1280 × 720 for the video`, on ? "20" : "0", "2 ms exposure at most") ,
    visRow("Plane: Pi, CPU", "4 × Cortex-A53; Basalt on two cores", "odometry: how the plane moves (VIO)", !on ? VS("", "off") : feats > 20 ? VS("ok", "tracking") : VS("warn", "starting or lost"), `grey pictures + 200 gyro and accelerometer readings a second from the ESP32`, `${feats ?? "—"} points followed → way flown, speed, heading ${simNote("(simulator: worked out from the true motion with its usual errors, not from the picture)")}`, on ? "20" : "0", demo ? "must stay under 50 ms; not measured yet" : P ? `lag ${vf(P.lag_ms, 0)} ms` : "—"),
    visRow("Plane: Pi, CPU", "a third core, behind the odometry", "runway recognition: where the runway is", rec, "one grey picture + the odometry's place and attitude + the runway learned at take-off", !v ? "—" : v.learning ? `map of the ground; runway ${ready ? `${vf(X.rw_width())} m wide, ${X.rw_length() > 1 ? vf(X.rw_length()) + " m long" : "far end not seen"}` : "not made out yet"}` : last ? `plane at ${vf(last[1])} m along, ${vf(last[2])} m beside the runway (±${vf(last[3], 2)} / ${vf(last[4], 2)}); picture fits ${vf(100 * v.fit, 0)} %` : "not found yet", demo ? vf(hz) : landing ? "2 – 8" : "0", v ? `${vf(v.ms)} ms in this browser; the Pi about ten times that` : "—"),
    visRow("Plane: Pi, video encoder", "a fixed circuit in its VideoCore GPU chip", "compress the video", streaming ? VS("ok", "sending") : VS("", "off"), "colour pictures", bits ? `${bits.codec === "h264" ? "H.264" : "MJPEG"}, ${vf(bits.kbps, 0)} kbit/s to the ground station` : `H.264, about 1 Mbit/s ${simNote("(simulator: not compressed)")}`, bits ? vf(S.camera.fps, 0) : streaming ? "15" : "0", "about 10 ms"),
    visRow("Plane: ESP32-S3", "flight computer", "steer by it", sys && sys.armed ? VS("ok", landing ? "landing by it" : "flying") : VS("", "disarmed"), `odometry, runway position, rangefinder ${alt && alt.range_valid ? vf(alt.range_m, 2, " m") : "(out of range)"}, gyro, barometer`, `${vioTxt}; ${rwy && rwy.stage === 4 ? `${vf(rwy.togo, 0)} m to go, ${vf(Math.abs(rwy.off))} m ${rwy.off > 0 ? "right" : "left"} of the line; ` : ""}elevator ${vf(out && out.elev, 0)}°, throttle ${vf(out && out.throttle * 100, 0)} %`, "200", "0.05 ms, no pictures"),
    visRow("Dongle: ESP32", "on the ground station's USB port", "radio only", VS("", "no vision work"), "telemetry frames", "the same frames; the video goes past it over Wi-Fi", "—", "—"),
    visRow("Ground station: CPU", `this computer${navigator.hardwareConcurrency ? `, ${navigator.hardwareConcurrency} threads` : ""}`, "runway recognition outside the landing: is it the original runway, where is it", gLive ? VS("ok", sys && sys.airborne ? "building the map" : "watching the skyline") : VS("", streaming ? "waiting" : "no video"), g.pic ? `grey picture ${g.pic.w} × ${g.pic.h} + attitude and position from telemetry` : "small grey copy of the video", s ? rwyText(s, s.runway())[0] : "—", vf(gLive ? gHz : 0), g.n ? `${vf(g.ms)} ms` : "—"),
    visRow("Ground station: CPU or GPU", "wherever the detector program runs: it is a program of its own", "obstacle detector", obs ? VS("ok", `${nObs} in view`) : VS("", "nothing reported"), "video pictures, 512 × 288 or larger", `${nObs ? esc(detections[0].cls) + ` ${vf(detections[0].dist_m, 0)} m away, ${vf(Math.abs(detections[0].bearing), 0)}° ${detections[0].bearing > 0 ? "right" : "left"}` : "kind, bearing, distance, size of each"} ${simNote("(simulator: from the true positions with a camera's errors; no picture and no chip used)")}`, obs ? "5" : "0", "5–15 ms on a GPU, 30–80 ms on a CPU"),
    visRow("Ground station: GPU", gpu ? esc(gpu.slice(0, 90)) : "not found", "unpack and draw the video, draw this page", gpu ? (/swiftshader|llvmpipe|software/i.test(gpu) ? VS("warn", "software only: the CPU does it") : VS("ok", "in use")) : VS("warn", "none: the CPU draws"), demo ? "drawing commands" : "H.264 video", "the picture you see", demo ? "10" : bits ? vf(S.camera.fps, 0) : "10", "—"),
    visRow("Ground station: NPU", "browsers do not tell whether there is one", "none", VS("", "not used"), "—", "—", "0", "—"),
  ].join(""));

  // --- the pictures
  const box = document.getElementById("vis-pics"); if (!inView(box)) return;
  document.getElementById("vis-real").classList.toggle("hidden", !!demo); box.classList.toggle("hidden", !demo);
  if (!demo || !V) return;
  const cv = document.getElementById("vis-in"), hf = sim.camera().hfov;
  if (on && !live && sim.t - VIS.idle > 0.45) {          // nothing compared now: what the odometry gets
    VIS.idle = sim.t; const im = CamSim.render(sim.ac, sim.obstacles(), 320, 180, { hfov: hf }, sim.field.strip, 1, 4, sim.field); visGrey(cv, im.data, 320, 180); VIS.at = null;
    setText("vis-in-t", "What the odometry gets now. The recognition compares pictures on take-off and on the way in.");
  } else if (live && VIS.at !== v.t) {
    VIS.at = v.t; const ctx = visGrey(cv, V.img(), V.W, V.H);
    if (o && !v.learning) {
      const lines = (k) => { visOutline(ctx, V.W, V.H, hf, v.odo, o, COLORS.b, [4 * k, 3 * k], 1.2 * k); return visOutline(ctx, V.W, V.H, hf, v.now, o, v.ok ? COLORS.c : COLORS.e, null, 1.2 * k); };
      const none = document.createElement("canvas").getContext("2d");                     // where it is, before anything is drawn
      visZoom(ctx, V.W, V.H, visOutline(none, V.W, V.H, hf, v.now, o, "#000"), lines); lines(1);
    }
    setText("vis-in-t", v.learning ? "Take-off: the ground in this picture goes onto the map." : `Dashed: where the runway would be by the odometry alone. Solid: moved until it covers the runway in the picture. The shift, ${vf(Math.hypot(v.now.x - v.odo.x, v.now.y - v.odo.y))} m, is the odometry's error.`);
  }
  if (X && VIS.mapLooks !== pi.looks && sim.t - VIS.mapAt > (v && v.learning ? 0.7 : 1e9) || (X && !VIS.map) || (VIS.mapAt > sim.t)) { VIS.mapAt = sim.t; VIS.mapLooks = pi.looks; VIS.map = visMap(X); }
  visDrawMap(document.getElementById("vis-map"), o, F.slice(-40), v && v.now && !v.learning ? { x: v.now.x, y: v.now.y, sx: v.sx, sy: v.sy } : null);
  setText("vis-fix", !F.length ? `<tr><td class="muted">no answers yet in this flight</td></tr>` : `<tr><th>To the edge</th><th>Beside the middle</th><th>Sure to ±</th><th>True error</th></tr>` + F.slice(-8).reverse().map((f) => `<tr><td class="num">${vf(-0.65 - f[1])} m</td><td class="num">${vf(Math.abs(f[2]))} m ${f[2] > 0 ? "right" : "left"}</td><td class="num">${vf(f[3], 2)} / ${vf(f[4], 2)} m</td><td class="num">${vf(f[1] - f[5], 2)} / ${vf(f[2] - f[6], 2)} m</td></tr>`).join(""));
  if (X && pi.runSince != null) setText("vis-bel", kv([["Position off by", `${vf(X.rw_belief(0))} m along, ${vf(X.rw_belief(1))} m across`], ["Heading off by", `${vf(X.rw_belief(6) * 57.3, 1)}°`], ["Camera tilted by", `${vf(X.rw_belief(5) * 57.3, 1)}° up, ${vf(X.rw_belief(4) * 57.3, 1)}° sideways`], ["Metres too long by", `${vf(X.rw_belief(2) * 100)} %`], ["Height off by", `${vf(X.rw_belief(3), 2)} m`]]));
  const gc = document.getElementById("vis-g-in"); if (g.pic && gc.dataset.n !== String(g.n)) { gc.dataset.n = g.n; visGrey(gc, g.pic.data, g.pic.w, g.pic.h); }
  if (s && sys && sys.airborne && VIS.gm !== g.n) { VIS.gm = g.n; visDrawMosaic(document.getElementById("vis-g-map"), s); }
}
