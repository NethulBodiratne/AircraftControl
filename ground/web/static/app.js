/* AircraftControl ground station - browser side.
 *
 * Receives decoded telemetry from ground/gcs.py over a WebSocket (or makes
 * runs the in-browser simulator), draws the screens and sends commands back.
 * Message and field names match docs/telemetry-protocol.md.
 * No external libraries: it must work at the field without internet.
 */
"use strict";

// ===========================================================================
// Constants
// ===========================================================================
const PHASES = {
  BOOT: ["Starting up", ""], CALIB: ["Calibrating", "Keep the plane still and level"],
  DISARM: ["Disarmed", "Safe: motor cannot run"], ARMING: ["Arming", "Keep clear of the propeller"],
  TAXI: ["Taxiing", ""], TOROLL: ["Take-off roll", "Accelerating on the runway"],
  CLIMB: ["Climbing", "Climbing to the cruise altitude"], CRUISE: ["Cruising", "Flying the mission"],
  ORBIT: ["Circling", "Constant-bank orbit, holding altitude"],
  APPRCH: ["Approach", "Descending to land"], FLARE: ["Flare", "About to touch down"],
  ROLLOUT: ["Roll-out", "Slowing down after landing"], RECOVER: ["Recovering", "Levelling after an upset"],
  EMLAND: ["EMERGENCY LANDING", "Motor off: gliding to a landing place in reach, else down in circles (powered descending orbit if glide_failsafe = 0)"],
  GLIDEFS: ["IMU FAILED - GLIDING", "Motor off, surfaces at trim"],
  MANUAL: ["Manual control", "A pilot is flying"], LANDED: ["Landed", ""],
  TUNE: ["Calibrating in flight", "Racetrack while learning trims and gains"],
  LNKWAIT: ["LINK LOST - WAITING", "Climbing and flying home; take control again, or it circles and lands"],
  WAITRDY: ["Getting ready", "Motor off: waiting until everything is ready, then a countdown"],
  PLAN: ["Flying the plan", "Following the points of the flight plan"],
  SEARCH: ["Searching", "Circling where FTM ranging can locate the ground station; the mission follows"],
};
const FLYING = new Set(["TOROLL", "CLIMB", "CRUISE", "ORBIT", "TUNE", "APPRCH", "FLARE", "RECOVER", "EMLAND", "GLIDEFS", "MANUAL", "LNKWAIT", "SEARCH", "PLAN"]);
const MISSIONS = ["None (bench)", "Calibrate", "Taxi", "Circuit", "Orbit", "Calibrate in flight", "Flight plan"];
// RDY.unmet bits (firmware core/readiness.h)
const READY_ITEMS = ["Pi: camera navigation not ready", "Rangefinder not reading the ground", "Landing gear not confirmed down",
  "Ground link lost or too weak", "Flight log not working (does not block)"];
const FAULTS = [
  ["IMU", "IMU failed or not responding", "crit"],
  ["BARO", "Barometer failed", "warn"],
  ["RANGE", "Rangefinder failed", "warn"],
  ["AIRSPEED", "Airspeed sensor failed", "warn"],
  ["BATT_LOW", "Battery low (flight controller)", "warn"],
  ["BATT_CRIT", "Battery critical (flight controller) - landing", "crit"],
  ["RC_LOST", "Pilot control lost while flying manually", "crit"],
  ["UPSET", "Attitude upset (very large bank or pitch)", "crit"],
  ["TAKEOFF_ABORT", "Take-off aborted", "crit"],
  ["FLIGHT_TIME", "Maximum flight time reached", "warn"],
  ["CONFIG", "Parameter set is invalid", "crit"],
  ["NOT_LEVEL", "Not level enough to calibrate or arm", "warn"],
  ["LOW_ENERGY", "Low energy: elevator at full nose-up, stall risk", "crit"],
  ["IMU_BACKUP", "Main IMU failed - flying on the backup IMU", "warn"],
  ["BARO_BACKUP", "Static barometer failed - altitude from the pitot barometer", "warn"],
  ["MAG", "No usable compass - heading from the gyro only (drifts)", "warn"],
  ["MOTOR", "Motor/ESC failure: throttle up but no current - gliding down", "crit"],
  ["DISAGREE", "Redundant sensors disagree - check them before flying", "warn"],
];
const DEFAULT_SETTINGS = {
  plans: {},              // saved flight plans by name (planpanel.js)
  battery_cells: 3, battery_mah: 1000, warn_cell_v: 3.5, crit_cell_v: 3.3,
  motor_kv: 1400, prop_diameter_in: 8.0, prop_pitch_in: 6.0,
  camera_source: "url", camera_video_port: 5600, camera_stream_url: "", camera_snapshot_url: "", speech: true,
  stall_speed: 7.4, vne: 25, bank_limit: 45, g_limit: 3.0, max_alt_m: 120, sink_limit: 3.0, callouts: true,
  camera_hfov: 90, plan_latency_s: 0.35, plan_climb_rate: 2.4, plan_margin_h: 6, plan_margin_v: 4,
  map_rings: 10, map_rings_rejected: false, map_ring_fit: true, map_bearing: true,
  land_place: "takeoff", land_confirm: true, runway_video: true, camera_delay_s: 0.15, obst_detector: "network", plan_auto_avoid: true,
};
const SETTING_INFO = {
  battery_cells: ["Battery cells (S)", "3 for a 3S LiPo (11.1 V nominal)"],
  battery_mah: ["Battery capacity (mAh)", ""],
  warn_cell_v: ["Low-battery warning (V per cell)", "under load; 3.5 V is a common choice"],
  crit_cell_v: ["Critical battery (V per cell)", "land immediately below this"],
  motor_kv: ["Motor Kv (RPM per volt)", "for the estimated RPM / thrust"],
  prop_diameter_in: ["Propeller diameter (inch)", ""],
  prop_pitch_in: ["Propeller pitch (inch)", ""],
  camera_source: ["Camera source", "the Pi program pushes its video here; a URL is pulled from the camera"],
  camera_video_port: ["Live video port (Pi program)", "UDP and TCP; the Pi's live_port"],
  camera_stream_url: ["Camera stream URL", "ESP32-CAM: http://<camera-ip>:81/stream"],
  camera_snapshot_url: ["Camera photo URL (optional)", "ESP32-CAM: http://<camera-ip>/capture"],
  speech: ["Spoken alarms", "reads warnings aloud"],
  stall_speed: ["Stall speed, wings level (m/s)", "from Developer → Calibration → Weight & balance"],
  vne: ["Never-exceed speed (m/s)", "OVERSPEED warning above this"],
  bank_limit: ["Bank angle warning (°)", ""],
  g_limit: ["Load factor limit (g)", "3D-printed structure: be conservative"],
  max_alt_m: ["Maximum altitude (m)", "120 m (400 ft) is the legal limit in many countries"],
  sink_limit: ["Sink-rate caution (m/s)", "below 50 m above ground"],
  callouts: ["Altitude callouts on landing", "ten, five, three, two, one"],
  camera_hfov: ["Camera field of view (°, horizontal)", "for drawing detections on the video"],
  plan_latency_s: ["Vision + link delay (s)", "camera, detection and command delay used by the avoidance planner"],
  plan_climb_rate: ["Avoidance climb rate (m/s)", "what the plane achieves; measure it with 'avoid climb' in the simulator or in flight"],
  plan_margin_h: ["Side clearance (m)", "how far beside an obstacle counts as clear"],
  plan_margin_v: ["Top clearance (m)", "how far above an obstacle counts as clear"],
  land_place: ["Landing place", "used by missions that land by themselves; sent to the plane (land_at) while it is disarmed"],
  land_confirm: ["Ask before landing on the original runway", "off: the plane lands there by itself once the video has recognised it; known only from the dongle, it always asks"],
  runway_video: ["Look for the original runway in the video", ""],
  camera_delay_s: ["Camera picture delay (s)", "from the lens to this screen; pairs each picture with the plane's attitude at that moment"],
  obst_detector: ["Obstacle detector", "the network runs on this computer: NPU, GPU or CPU, whichever is quickest at the moment"],
  plan_auto_avoid: ["Automatic avoidance during flight plans", "the plane dodges what the camera sees, by itself; it needs the camera and the link to this computer"],
  map_rings: ["Range rings on the navigation map", "the latest ranges, each drawn round where the plane thought it was: FTM as a line, signal strength as a band"],
  map_rings_rejected: ["Show rejected ranges", "also draw the ranges the navigation rejected or did not use (red, dashed)"],
  map_ring_fit: ["Show where the FTM rings cross", "the ring fit while the ground station is being found: its point and error ellipse"],
  map_bearing: ["Show the bearing to the ground station", "a line from the plane to the dongle with degrees, distance and likely error, the whole flight; dashed while the dongle is still being found"],
};
const SETTING_CHOICES = {
  land_place: [["takeoff", "This flight's take-off point"], ["original", "The original runway (first take-off of the session)"]],
  obst_detector: [["network", "Neural network on this computer"], ["ideal", "Simulator's own list (simulator only)"], ["off", "Off"]],
  camera_source: [["url", "MJPEG stream from a URL (ESP32-CAM, picamera2)"], ["pi", "Pi program live video (H.264 or MJPEG, UDP or TCP)"]],
};
// Resting LiPo voltage per cell vs. charge (%), approximate.
const LIPO = [[3.27, 0], [3.61, 5], [3.69, 10], [3.71, 15], [3.73, 20], [3.75, 25], [3.77, 30],
  [3.79, 35], [3.8, 40], [3.82, 45], [3.84, 50], [3.85, 55], [3.87, 60], [3.91, 65], [3.95, 70],
  [3.98, 75], [4.02, 80], [4.08, 85], [4.11, 90], [4.15, 95], [4.2, 100]];
const COLORS = { a: "#4ea8ff", b: "#f0a52a", c: "#3fb950", sp: "#ff4fd8", d: "#a78bfa", e: "#ff6b6b" };
const HISTORY_S = 60;

// ===========================================================================
// State
// ===========================================================================
const S = {
  msgs: {}, age: {}, link: {}, camera: {}, settings: { ...DEFAULT_SETTINGS },
  backend: false, demo: false, ws: null, lastT: {}, events: [], params: {},
  flightStart: null, flightTime: 0, wasArmed: false, mode: "simple", muted: false,
};
// History: key -> Ring of (t, v), oldest first. A fixed ring instead of
// push + shift, which copied the whole array (up to 3,000 points) per sample.
class Ring {
  constructor(cap = 4096) { this.ts = new Float64Array(cap); this.vs = new Float64Array(cap); this.cap = cap; this.start = 0; this.length = 0; }
  t(i) { return this.ts[(this.start + i) % this.cap]; }
  v(i) { return this.vs[(this.start + i) % this.cap]; }
  push(t, v) {
    if (this.length === this.cap) { this.start = (this.start + 1) % this.cap; this.length--; }
    const j = (this.start + this.length) % this.cap; this.ts[j] = t; this.vs[j] = v; this.length++;
  }
  dropBefore(t0) { while (this.length && this.ts[this.start] < t0) { this.start = (this.start + 1) % this.cap; this.length--; } }
  last() { return this.length ? this.v(this.length - 1) : NaN; }
  // the newest n values, oldest first
  tail(n) { const k = Math.min(n, this.length), out = new Array(k); for (let i = 0; i < k; i++) out[i] = this.v(this.length - k + i); return out; }
  // first index with t >= t0
  from(t0) { let lo = 0, hi = this.length; while (lo < hi) { const m = (lo + hi) >> 1; if (this.t(m) < t0) lo = m + 1; else hi = m; } return lo; }
}
const NO_DATA = new Ring(1);
const H = {};

function store(k, v) { try { localStorage.setItem("acgcs." + k, JSON.stringify(v)); } catch (e) { /* no storage */ } }
function load(k, d) { try { const v = localStorage.getItem("acgcs." + k); return v == null ? d : JSON.parse(v); } catch (e) { return d; } }

const $ = (sel, root = document) => root.querySelector(sel);
const $$ = (sel, root = document) => Array.from(root.querySelectorAll(sel));
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const num = (v) => typeof v === "number" && isFinite(v);
function fmt(v, d = 1, unit = "") { return num(v) ? v.toFixed(d) + (unit ? " " + unit : "") : "—"; }
function esc(s) { return String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c])); }
function now() { return performance.now() / 1000; }
function msg(t) { return S.msgs[t]; }
function fresh(t, maxAge = 2.5) { return S.msgs[t] && (S.age[t] ?? 99) < maxAge; }

function pushH(key, v, t) {
  if (!num(v)) return;
  const a = H[key] || (H[key] = new Ring());
  a.push(t, v);
  a.dropBefore(t - HISTORY_S);
  const f = FLIGHTS.now; if (!f) return;                  // highest and lowest of this flight
  const x = f.ext[key]; if (!x) f.ext[key] = [v, v]; else { if (v < x[0]) x[0] = v; if (v > x[1]) x[1] = v; }
}
// Every flight since the page was opened (armed to disarmed), with the lowest
// and highest value of everything that is drawn.
const FLIGHTS = { list: [], now: null, show: -1 };        // show: index, -1 = the newest
function flightsUpdate(armed) {
  if (armed && !FLIGHTS.now) { FLIGHTS.now = { no: FLIGHTS.list.length + 1, ext: {} }; FLIGHTS.list.push(FLIGHTS.now); FLIGHTS.show = -1; if (FLIGHTS.list.length > 50) FLIGHTS.list.shift(); }
  if (!armed) FLIGHTS.now = null;
}
function flightShown() { const L = FLIGHTS.list; return L[FLIGHTS.show < 0 ? L.length - 1 : Math.min(FLIGHTS.show, L.length - 1)] || null; }
function flightStep(d) { const L = FLIGHTS.list, i = (FLIGHTS.show < 0 ? L.length - 1 : FLIGHTS.show) + d; FLIGHTS.show = i >= L.length - 1 ? -1 : Math.max(0, i); }
// Under each graph: lowest and highest of the flight shown
function chartExtremes(el, def) {
  let box = el.nextElementSibling;
  if (!box || !box.classList.contains("chart-ext")) {
    box = document.createElement("div"); box.className = "chart-ext"; el.after(box);
    box.onclick = (e) => { const b = e.target.closest("[data-fl]"); if (b) flightStep(+b.dataset.fl); };
  }
  const f = flightShown(), L = FLIGHTS.list, i = f ? L.indexOf(f) : 0, u = def.unit === "°" ? "°" : def.unit ? " " + def.unit : "";
  const fmtX = (v) => { const a = Math.abs(v); return (a >= 1000 ? v.toFixed(0) : a >= 100 ? v.toFixed(1) : v.toFixed(a >= 10 ? 1 : 2)); };
  const rows = f ? def.s.filter(([k, , , dash]) => f.ext[k]).map(([k, label, col]) => `<span><i style="background:${col}"></i>${label} <b>min ${fmtX(f.ext[k][0])}${u}</b> <b>max ${fmtX(f.ext[k][1])}${u}</b></span>`).join("") : "";
  const html = !f ? `<span class="muted">min and max of each flight appear here once armed</span>`
    : `<span class="fl"><button data-fl="-1" title="Earlier flight" ${i <= 0 ? "disabled" : ""}>‹</button>Flight ${f.no}${f === FLIGHTS.now ? " (now)" : ""}<button data-fl="1" title="Later flight" ${i >= L.length - 1 ? "disabled" : ""}>›</button></span>${rows || `<span class="muted">nothing recorded</span>`}`;
  if (box.innerHTML !== html && !box.matches(":active")) box.innerHTML = html;
}

// ===========================================================================
// Derived values
// ===========================================================================
function battInfo() {
  const sys = msg("SYS");
  const cells = Math.max(1, +S.settings.battery_cells || 3);
  const v = sys ? sys.batt_v : NaN;
  if (!num(v) || v < 1) return null;
  const cell = v / cells;
  let pct = 0;
  for (let i = 1; i < LIPO.length; i++) {
    if (cell <= LIPO[i][0]) {
      const [v0, p0] = LIPO[i - 1], [v1, p1] = LIPO[i];
      pct = p0 + (p1 - p0) * clamp((cell - v0) / (v1 - v0), 0, 1);
      break;
    }
    pct = 100;
  }
  if (cell < LIPO[0][0]) pct = 0;
  const warnV = S.settings.warn_cell_v * cells, critV = S.settings.crit_cell_v * cells;
  const f = sys.faults || 0;
  let level = "ok";
  if (v < warnV || (f & (1 << 4))) level = "warn";
  if (v < critV || (f & (1 << 5))) level = "crit";
  return { v, cell, cells, pct, level, warnV, critV, fcWarn: sys.batt_warn_v, fcCrit: sys.batt_crit_v };
}

function motorInfo() {
  const out = msg("OUT"), sys = msg("SYS"), escm = fresh("ESC", 3) ? msg("ESC") : null;
  const thr = out ? out.throttle : NaN;
  const v = sys ? sys.batt_v : NaN;
  const kv = +S.settings.motor_kv, D = S.settings.prop_diameter_in * 0.0254;
  const pd = S.settings.prop_pitch_in / Math.max(S.settings.prop_diameter_in, 0.1);
  let rpm = num(thr) && num(v) ? kv * v * thr * 0.85 : NaN, measured = false;
  if (escm && num(escm.rpm)) { rpm = escm.rpm; measured = true; }
  const ct = 0.08 + 0.06 * pd;                // rough static thrust coefficient
  const n = rpm / 60;
  const thrustN = ct * 1.225 * n * n * Math.pow(D, 4);
  return { thr, rpm, thrustN, thrustG: thrustN / 9.81 * 1000, measured, esc: escm, us: out ? out.us_esc : NaN };
}

function airspeedAvailable() {
  const a = msg("ALT"), sen = msg("SEN");
  return a && num(a.airspeed) && a.airspeed >= 0 && (!sen || sen.airspeed_ok);
}

// ===========================================================================
// Incoming data
// ===========================================================================
// When a frame was sent, on this page's clock. The plane's own clock gives the
// spacing; frames arrive up to 20-100 ms late, so placing them by their arrival
// makes a smooth curve ragged. The offset between the clocks is the smallest
// delay seen, let up slowly (50 ms a second) as the two drift.
const PCLK = { off: null, t: 0 };
function planeTime(ms, lastMs, t) {
  if (S.demo && sim && sim.opts.timeScale !== 1) return t - (lastMs - ms) / 1000 / sim.opts.timeScale;   // the simulator runs faster or slower than this clock
  const o = t - lastMs / 1000;
  if (PCLK.off == null || Math.abs(o - PCLK.off) > 0.5) PCLK.off = o;
  else PCLK.off = Math.min(o, PCLK.off + 0.05 * Math.max(0, t - PCLK.t));
  PCLK.t = t;
  return ms / 1000 + PCLK.off;
}
function onState(st) {
  rwyFeed(st);
  { const y = st.msgs && st.msgs.SYS; if (y) flightsUpdate(!!y.armed); }
  S.msgs = st.msgs || {};
  S.age = st.age || {};
  S.link = st.link || {};
  S.camera = st.camera || {};
  const t = now();
  const m = S.msgs;
  // History. With "recent" every frame received since the last update goes
  // in, placed in time by the aircraft's own t_ms; otherwise (demo) only the
  // latest frame of each type, when it is new.
  const frames = (k) => {
    const r = st.recent && st.recent[k];
    if (r && r.length) {
      // t_ms going far backwards = the aircraft restarted: take it as new.
      const prev = S.lastT[k];
      const fresh = r.filter((f) => f.t_ms == null || prev == null || f.t_ms > prev || f.t_ms < prev - 5000);
      if (!fresh.length) return [];
      const lastMs = fresh[fresh.length - 1].t_ms;
      S.lastT[k] = lastMs;
      return fresh.map((f) => [f, num(f.t_ms) && num(lastMs) ? planeTime(f.t_ms, lastMs, t) : t]);
    }
    if (st.recent) return [];  // nothing new of this type
    return m[k] && m[k].t_ms !== S.lastT[k] && (S.lastT[k] = m[k].t_ms, true) ? [[m[k], t]] : [];
  };
  for (const [a, ft] of frames("ATT"))
    for (const k of ["roll", "pitch", "yaw", "roll_sp", "pitch_sp", "p_dps", "q_dps", "r_dps"]) pushH(k, a[k], ft);
  for (const [a, ft] of frames("IMU")) for (const k of ["ax", "ay", "az", "gx", "gy", "gz", "vib"]) pushH(k, a[k], ft);
  for (const [a, ft] of frames("ALT")) {
    for (const k of ["alt", "alt_sp", "agl", "vz"]) pushH(k, a[k], ft);
    if (a.airspeed >= 0) pushH("airspeed", a.airspeed, ft);
    if (a.range_valid) pushH("range_m", a.range_m, ft);
  }
  for (const [a, ft] of frames("SEN")) pushH("baro_pa", a.baro_pa, ft);
  for (const [a, ft] of frames("RED")) {
    pushH("gyro_diff", a.gyro_diff, ft);
    if (a.mag1_ok && a.mag2_ok) pushH("hdg_diff", a.hdg_diff, ft);
    if (a.mag_act) pushH("mag_hdg", (a.mag_hdg + 360) % 360, ft);
  }
  const outs = frames("OUT");
  for (const [o, ft] of outs) {
    pushH("thr_pct", o.throttle * 100, ft);
    for (const k of ["ail_l", "ail_r", "elev", "rud"]) pushH(k, o[k], ft);
  }
  if (outs.length) { const mi = motorInfo(); pushH("rpm", mi.rpm, t); pushH("thrust_g", mi.thrustG, t); }
  for (const [a, ft] of frames("SYS")) { pushH("batt_v", a.batt_v, ft); pushH("loop_ms", a.loop_ms, ft); }
  for (const [a, ft] of frames("GPS")) pushH("gs", a.gs, ft);
  const lk = msg("LNK");
  for (const [a, ft] of frames("NAV")) {
    if (a.mode >= 1) {
      pushH("pos_sd", a.pos_sd, ft);
      // Distance to the dongle where it has been located (what the radio
      // range measures); before that, nothing to compare.
      if (lk && lk.dl_st === 3) pushH("est_dist", Math.hypot(a.pn - lk.dl_n, a.pe - lk.dl_e), ft);
    }
    pushH("vio_feat", a.features, ft);
  }
  for (const [a, ft] of frames("LNK")) {
    if (a.rssi !== 127) pushH("rssi", a.rssi, ft);
    pushH("hb_loss", a.loss, ft);
    if (a.range > 0 && a.range_age_ms < 3000) pushH("radio_rng", a.range, ft);
    if (a.dl_st >= 2) pushH("dl_sd", a.dl_sd, ft);
  }

  // Flight timer
  const armed = !!(m.SYS && m.SYS.armed);
  const tp = m.SYS && m.SYS.t_ms > 0 ? m.SYS.t_ms / 1000 : t;   // the plane's own clock (right at any simulator speed)
  if (armed && !S.wasArmed) S.flightStart = tp;
  if (armed && S.flightStart != null) S.flightTime = Math.max(0, tp - S.flightStart);
  if (!armed) S.flightStart = null;
  S.wasArmed = armed;
}

function onEvent(e) {
  S.events.push({ wall: new Date(), ...e });
  if (S.events.length > 1000) S.events.shift();
  const tb = $("#ev-table tbody");
  if (tb) {
    const tr = document.createElement("tr");
    const lvl = ["info", "warn", "crit"][e.level] || "info";
    tr.innerHTML = `<td class="mono">${(e.t_ms / 1000).toFixed(2)} s</td><td class="${lvl === "info" ? "muted" : lvl}">${["INFO", "WARN", "ERROR"][e.level] || e.level}</td><td>${esc(e.text)}</td>`;
    tb.prepend(tr);
    while (tb.children.length > 500) tb.lastChild.remove();
  }
  consoleLine(`[${(e.t_ms / 1000).toFixed(2)}] ${["", "WARN ", "ERROR "][e.level] || ""}${e.text}`, e.level ? "bad" : "");
  if (e.level >= 1) flashFeedback(e.text, e.level === 2 ? "crit" : "warn");
}

function consoleLine(text, cls = "") {
  const out = $("#console-out");
  if (!out) return;
  const div = document.createElement("div");
  if (cls) div.className = cls;
  div.textContent = text;
  out.appendChild(div);
  while (out.children.length > 1500) out.firstChild.remove();
  if (out.scrollHeight - out.scrollTop - out.clientHeight < 80) out.scrollTop = out.scrollHeight;
  // Parameter listing ("name = value   # description")
  const pm = /^\s*([a-z][a-z0-9_]*)\s*=\s*(-?[\d.]+(?:e-?\d+)?)\s*(?:#\s*(.*))?$/i.exec(text);
  if (pm) { S.params[pm[1]] = { value: +pm[2], desc: pm[3] || S.params[pm[1]]?.desc || "" }; renderParams(); }
}

let feedbackTimer = null;
function flashFeedback(text, cls = "") {
  const el = $("#cmd-feedback");
  if (!el) return;
  el.textContent = text;
  el.className = "group " + (cls || "muted");
  clearTimeout(feedbackTimer);
  feedbackTimer = setTimeout(() => { el.className = "group muted"; }, 6000);
}
function toast(text) {
  const d = document.createElement("div");
  d.className = "toast"; d.textContent = text;
  document.body.appendChild(d);
  setTimeout(() => d.remove(), 3500);
}

// ===========================================================================
// Transport: backend WebSocket or the in-browser simulator
// ===========================================================================
function connectBackend() {
  // Only ground/gcs.py sets this flag; anywhere else (opened from disk, the
  // published page) there is no backend to talk to.
  if (!window.GCS_BACKEND || location.protocol === "file:") { noBackend(); return; }
  let ws;
  try { ws = new WebSocket((location.protocol === "https:" ? "wss://" : "ws://") + location.host + "/ws"); }
  catch (e) { noBackend(); return; }
  let opened = false;
  ws.onopen = () => { opened = true; S.backend = true; S.ws = ws; };
  ws.onmessage = (ev) => {
    let d; try { d = JSON.parse(ev.data); } catch (e) { return; }
    if (S.demo && d.type === "state") return;  // demo overrides live data
    switch (d.type) {
      case "hello": S.settings = { ...DEFAULT_SETTINGS, ...d.settings }; buildSettings(); if (!S.link.connected) setTimeout(() => { if (!S.link.connected && !S.demo) openConnection(); }, 600); break;
      case "state": onState(d); break;
      case "evt": onEvent(d.data); break;
      case "ack": flashFeedback(`✓ ${d.data.cmd}`, "ok"); break;
      case "console": consoleLine(d.text); maybeCommandReply(d.text); break;
      case "bad": consoleLine("damaged frame: " + d.text, "bad"); break;
      case "status": flashFeedback(d.text); consoleLine("# " + d.text, "frame"); break;
      case "sent": if (!d.ok) flashFeedback("Not sent: no link", "warn"); break;
      case "camera": toast(d.text); break;
      case "settings": S.settings = { ...DEFAULT_SETTINGS, ...d.values }; $("#set-msg").textContent = "saved"; break;
      case "error": toast(d.text); break;
    }
  };
  ws.onclose = () => {
    S.ws = null;
    if (!opened) { noBackend(); return; }
    S.backend = false;
    S.link = { connected: false, status: "ground station program stopped" };
    setTimeout(connectBackend, 2000);
  };
}

function noBackend() {
  S.backend = false;
  // No ground-station program: start the in-browser simulator straight away
  // so everything can be tried at once (Connection… explains the live set-up).
  if (!S.demo) startSim();
}

function wsSend(o) {
  if (S.ws && S.ws.readyState === 1) { S.ws.send(JSON.stringify(o)); return true; }
  return false;
}

// Commands carry an id ("#17 arm yes") and are re-sent until the aircraft
// acknowledges them; the aircraft executes each id once. (With the Python
// ground station, gcs.py does this; here it is for the in-browser simulator.)
const CMDQ = { id: 0, pending: new Map(), RETRY_S: 0.8, TRIES: 4 };
function cmdRetry() {
  const t = now();
  for (const [id, p] of CMDQ.pending) {
    if (t - p.sent < CMDQ.RETRY_S) continue;
    if (p.tries >= CMDQ.TRIES) { CMDQ.pending.delete(id); onEvent({ t_ms: 0, level: 2, text: "command not acknowledged: " + p.text }); continue; }
    p.tries++; p.sent = t; simSend(p.line);
  }
}
function sendCmd(text) {
  consoleLine("> " + text, "tx");
  if (S.demo) {
    CMDQ.id = CMDQ.id % 9999 + 1;
    const line = Protocol.command(`#${CMDQ.id} ${text}`);
    CMDQ.pending.set(CMDQ.id, { text, line, sent: now(), tries: 1 });
    simSend(line); flashFeedback("Sent: " + text); return true;
  }
  if (!wsSend({ type: "cmd", text })) { flashFeedback("Not connected", "warn"); return false; }
  if (!S.link.connected) { flashFeedback("No telemetry link - open Connection…", "warn"); return false; }
  flashFeedback("Sent: " + text);
  return true;
}
function maybeCommandReply(text) {
  if (/refused|rejected|unknown/i.test(text)) flashFeedback(text, "warn");
  else if (/^(mission|arm|ok|saved|defaults|telemetry)/i.test(text)) flashFeedback(text, "ok");
}

// ===========================================================================
// ===========================================================================
// In-browser simulator link: the real flight code (WebAssembly) flying the
// stand-in plane, spoken to through the telemetry protocol (sim/*.js).
// ===========================================================================
let sim = null, simTimer = null;
const local = { latest: {}, recent: {}, rxT: {}, cnt: {}, rateCnt: {}, rateT: 0, rates: {}, lines: 0, bad: 0, tx: 0, hb: 0, lastRx: 0 };
function simLine(line) {
  local.lines++;
  local.lastRx = now();
  let type, data;
  try { [type, data] = Protocol.parseLine(line); }
  catch (e) { local.bad++; consoleLine("damaged frame: " + e.message, "bad"); return; }
  if (type === "console") { const t = data.trim(); if (t) { consoleLine(t); maybeCommandReply(t); } return; }
  local.latest[type] = data;
  if (type !== "EVT" && type !== "ACK") { const r = local.recent[type] || (local.recent[type] = []); if (r.length < 64) r.push(data); }
  local.rxT[type] = local.lastRx;
  local.rateCnt[type] = (local.rateCnt[type] || 0) + 1;
  if (type === "EVT") onEvent(data);
  else if (type === "ACK") {
    const m = /^#(\d+)\s+(.*)$/.exec(data.cmd || "");
    if (m) { if (!CMDQ.pending.delete(+m[1])) return; data.cmd = m[2]; }
    flashFeedback(`✓ ${data.cmd}`, "ok");
  }
}
function simSend(line) {
  if (!sim) return;
  local.tx++;
  sim.rx(line);
}
async function startSim() {
  if (!window.BrowserSim || !window.FC_WASM_B64) { toast("Simulator files missing"); return; }
  if (S.ws) wsSend({ type: "disconnect" });
  S.demo = true;
  closeModal();
  try { sim = await BrowserSim.create(simLine, (e) => { S.simCrash = e.text; consoleLine("SIM: " + e.text, "bad"); }); }
  catch (e) { S.demo = false; toast("Could not start the simulator: " + e.message); return; }
  S.simCrash = null; sim.onCarry = () => { rwyMoved(); mapTrack.length = 0; }; fieldInit();
  Object.keys(local.latest).forEach((k) => delete local.latest[k]);
  $("#demo-pill").classList.remove("hidden");
  $("#btn-sim").classList.remove("hidden");
  buildSimPanel();
  buildCalibration();
  consoleLine("# simulator: the real flight software flying a stand-in plane in your browser", "frame");
  flashFeedback("Simulator: choose mission 3 (circuit), Set, then Hold to ARM. 🧪 Simulator (top bar) = weather, failures, plane changes.");
  let last = now(), hbT = 0;
  clearInterval(simTimer);
  simTimer = setInterval(() => {
    const t = now(), dt = t - last; last = t;
    sim.advance(dt);
    if (t - hbT > 0.5) { hbT = t; simSend(Protocol.heartbeat(local.hb++)); }
    if (t - local.rateT >= 2) {
      const span = local.rateT ? t - local.rateT : 2;
      local.rates = Object.fromEntries(Object.entries(local.rateCnt).map(([k, v]) => [k, v / span]));
      local.rateCnt = {}; local.rateT = t;
    }
    const age = {};
    for (const k in local.rxT) age[k] = t - local.rxT[k];
    const recent = local.recent; local.recent = {};
    onState({ msgs: local.latest, recent, age, camera: { status: "streaming", fps: 15, recording: S.simRec ? { seconds: t - S.simRec, frames: 0 } : null, photos: S.simPhotos || 0 },
      link: { connected: true, kind: "sim", description: "Simulator (browser)", status: "simulator", last_rx_age: local.lastRx ? t - local.lastRx : null,
        rates: local.rates, bad_frames: local.bad, lines: local.lines, tx: local.tx, log: null } });
  }, 20);
}
function stopSim() {
  S.demo = false; clearInterval(simTimer); sim = null;
  $("#demo-pill").classList.add("hidden");
  $("#btn-sim").classList.add("hidden");
  $("#simpanel").classList.add("hidden");
}

// ===========================================================================
// Charts (tiny canvas line charts)
// ===========================================================================
const CHARTS = {
  att: { s: [["roll", "roll", COLORS.a], ["roll_sp", "roll sp", COLORS.a, true], ["pitch", "pitch", COLORS.b], ["pitch_sp", "pitch sp", COLORS.b, true]], unit: "°" },
  roll: { s: [["roll", "roll", COLORS.a], ["roll_sp", "setpoint", COLORS.sp, true]], unit: "°" },
  pitch: { s: [["pitch", "pitch", COLORS.b], ["pitch_sp", "setpoint", COLORS.sp, true]], unit: "°" },
  yaw: { s: [["yaw", "yaw", COLORS.c]], unit: "°", min: 0, max: 360 },
  rates: { s: [["p_dps", "p (roll)", COLORS.a], ["q_dps", "q (pitch)", COLORS.b], ["r_dps", "r (yaw)", COLORS.c]], unit: "°/s" },
  accel: { s: [["ax", "x fwd", COLORS.a], ["ay", "y right", COLORS.b], ["az", "z down", COLORS.c]], unit: "m/s²" },
  gyro: { s: [["gx", "x (roll)", COLORS.a], ["gy", "y (pitch)", COLORS.b], ["gz", "z (yaw)", COLORS.c]], unit: "rad/s" },
  alt: { s: [["alt", "altitude", COLORS.a], ["alt_sp", "setpoint", COLORS.sp, true], ["agl", "AGL", COLORS.c]], unit: "m" },
  vz: { s: [["vz", "climb rate", COLORS.b]], unit: "m/s", zero: true },
  baro: { s: [["baro_pa", "pressure", COLORS.d]], unit: "Pa" },
  range: { s: [["range_m", "distance", COLORS.c]], unit: "m", min: 0 },
  aspd: { s: [["airspeed", "airspeed", COLORS.a]], unit: "m/s", min: 0 },
  batt: { s: [["batt_v", "voltage", COLORS.c]], unit: "V", lines: () => { const b = battInfo(); return b ? [[b.warnV, COLORS.b, "warn"], [b.critV, COLORS.e, "critical"]] : []; } },
  thr: { s: [["thr_pct", "throttle", COLORS.b]], unit: "%", min: 0, max: 100 },
  thrust: { s: [["thrust_g", "thrust", COLORS.d]], unit: "g", min: 0 },
  srf: { s: [["ail_l", "aileron L", COLORS.a], ["ail_r", "aileron R", COLORS.c], ["elev", "elevator", COLORS.b], ["rud", "rudder", COLORS.d]], unit: "°", zero: true },
  loop: { s: [["loop_ms", "loop", COLORS.a]], unit: "ms", min: 0 },
  gyrodiff: { s: [["gyro_diff", "main vs backup", COLORS.a]], unit: "°/s", min: 0, lines: () => [[14.3, COLORS.e, "disagree"]] },
  hdgdiff: { s: [["hdg_diff", "boom − backup", COLORS.d]], unit: "°", zero: true, lines: () => [[20, COLORS.e, ""], [-20, COLORS.e, ""]] },
  hdg: { s: [["yaw", "estimated yaw", COLORS.c], ["mag_hdg", "compass", COLORS.b, true]], unit: "°", min: 0, max: 360 },
  navsd: { s: [["pos_sd", "position ±", COLORS.a], ["dl_sd", "dongle ±", COLORS.d], ["nav_err", "true error (simulator)", COLORS.e, true],
    ["dl_err", "dongle true error (sim)", COLORS.b, true]], unit: "m", min: 0 },
  navdist: { s: [["est_dist", "estimate (dongle located)", COLORS.a], ["radio_rng", "radio range", COLORS.c], ["true_dist", "true (simulator)", COLORS.d, true]], unit: "m", min: 0 },
  rssi: { s: [["rssi", "signal median", COLORS.a]], unit: "dBm", lines: () => [[-75, COLORS.b, "weak"], [-85, "#d97706", "slim"], [-90, COLORS.e, "sensitivity"]] },
  viofeat: { s: [["vio_feat", "VIO features", COLORS.c], ["hb_loss", "heartbeats lost %", COLORS.e]], unit: "", min: 0 },
};

// What is worth drawing: sizes and whether it is in view are told by the
// browser when they change (asking every time makes it lay out the page).
const VIEW = {
  is: new WeakMap(), sees: null, sizes: null,
  of(el) {
    let v = this.is.get(el); if (v) return v;
    v = { on: true, w: el.clientWidth, h: el.clientHeight }; this.is.set(el, v);
    if (window.IntersectionObserver && window.ResizeObserver) {
      this.sees = this.sees || new IntersectionObserver((l) => l.forEach((x) => { const q = this.is.get(x.target); if (q) q.on = x.isIntersecting; }), { rootMargin: "80px" });
      this.sizes = this.sizes || new ResizeObserver((l) => l.forEach((x) => { const q = this.is.get(x.target); if (q) { q.w = x.target.clientWidth; q.h = x.target.clientHeight; } }));
      this.sees.observe(el); this.sizes.observe(el); v.told = true;
    }
    return v;
  },
};
const inView = (el) => VIEW.of(el).on;
function setupCanvas(cv) {
  const dpr = window.devicePixelRatio || 1, v = VIEW.of(cv);
  if (!v.on) return null;
  const w = v.told ? v.w : cv.clientWidth, h = v.told ? v.h : cv.clientHeight;
  if (!w || !h) return null;
  if (cv.width !== Math.round(w * dpr) || cv.height !== Math.round(h * dpr)) {
    cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr);
  }
  const ctx = cv.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, w, h };
}
const CSSVARS = {};                                        // emptied when the colours change
function cssVar(n) { return CSSVARS[n] || (CSSVARS[n] = getComputedStyle(document.body).getPropertyValue(n).trim()); }

// Hover over a chart: a cursor line with every series' value at that moment.
// Click: pause all charts (click again to resume) to read them at leisure.
const CHART_UI = { el: null, x: 0, y: 0, frozenAt: null };
function chartHook(el) {
  if (el._hooked) return; el._hooked = true;
  el.style.position = el.style.position || "relative";
  el.addEventListener("mousemove", (e) => { const r = el.getBoundingClientRect(); CHART_UI.el = el; CHART_UI.x = e.clientX - r.left; CHART_UI.y = e.clientY - r.top; });
  el.addEventListener("mouseleave", () => { if (CHART_UI.el === el) CHART_UI.el = null; const tip = el.querySelector(".chart-tip"); if (tip) tip.remove(); });
  el.addEventListener("click", () => { CHART_UI.frozenAt = CHART_UI.frozenAt == null ? now() : null; });
}
// value of a series at time t (linear between samples; none across gaps > 1.5 s)
function seriesAt(data, t) {
  const n = data.length;
  if (!n || t < data.t(0) - 0.5 || t > data.t(n - 1) + 0.5) return null;
  let lo = 0, hi = n - 1;
  while (hi - lo > 1) { const m = (lo + hi) >> 1; if (data.t(m) <= t) lo = m; else hi = m; }
  const ta = data.t(lo), va = data.v(lo), tb = data.t(hi), vb = data.v(hi);
  if (tb - ta > 1.5) return Math.abs(t - ta) < Math.abs(t - tb) ? va : vb;
  return tb === ta ? va : va + (vb - va) * (t - ta) / (tb - ta);
}
function drawChart(el, def) {
  let cv = el.querySelector("canvas");
  if (!cv) { cv = document.createElement("canvas"); cv.className = "fill"; el.appendChild(cv); }
  chartHook(el);
  const c = setupCanvas(cv); if (!c) return;
  const { ctx, w, h } = c;
  const text = cssVar("--muted"), grid = cssVar("--line"), fg = cssVar("--text");
  ctx.clearRect(0, 0, w, h);
  const t1 = CHART_UI.frozenAt != null ? CHART_UI.frozenAt : now(), win = 30, t0 = t1 - win;
  const L = 52, R = 10, T = 22, B = 20, pw = w - L - R, ph = h - T - B;
  let lo = Infinity, hi = -Infinity, any = false;
  for (const [k] of def.s) {
    const d = H[k] || NO_DATA;
    for (let i = d.from(t0); i < d.length; i++) { const v = d.v(i); if (v < lo) lo = v; if (v > hi) hi = v; any = true; }
  }
  const lines = def.lines ? def.lines() : [];
  for (const [v] of lines) { lo = Math.min(lo, v); hi = Math.max(hi, v); }
  if (def.zero) { lo = Math.min(lo, 0); hi = Math.max(hi, 0); }
  if (def.min != null) lo = def.min; if (def.max != null) hi = def.max;
  if (!any && !lines.length) { lo = 0; hi = 1; }
  if (hi - lo < 1e-6) { hi += 0.5; lo -= 0.5; }
  const pad = (hi - lo) * 0.08; if (def.min == null) lo -= pad; if (def.max == null) hi += pad;
  const X = (t) => L + (t - t0) / win * pw, Y = (v) => T + (1 - (v - lo) / (hi - lo)) * ph;
  // grid + labels: a line about every 30 px, vertical lines every 5 s, zero line darker
  ctx.font = "12px " + cssVar("--mono"); ctx.fillStyle = text; ctx.strokeStyle = grid; ctx.lineWidth = 1;
  const step = niceStep((hi - lo) / Math.max(3, Math.min(8, ph / 30)));
  for (let v = Math.ceil(lo / step) * step; v <= hi + 1e-9; v += step) {
    const y = Math.round(Y(v)) + 0.5;
    ctx.globalAlpha = Math.abs(v) < step * 1e-6 ? 1 : 0.6;
    ctx.beginPath(); ctx.moveTo(L, y); ctx.lineTo(w - R, y); ctx.stroke(); ctx.globalAlpha = 1;
    ctx.textAlign = "right"; ctx.fillText(Math.abs(v) < step * 1e-6 ? "0" : +v.toPrecision(6) + "", L - 5, y + 4);
  }
  ctx.textAlign = "center"; ctx.globalAlpha = 0.35;
  for (let s = 5; s < win; s += 5) { const x = Math.round(X(t0 + s)) + 0.5; ctx.beginPath(); ctx.moveTo(x, T); ctx.lineTo(x, T + ph); ctx.stroke(); }
  ctx.globalAlpha = 1;
  for (let s = 0; s <= win; s += 5) ctx.fillText(s === win ? (CHART_UI.frozenAt != null ? "paused" : "now") : `-${win - s}s`, X(t0 + s), h - 5);
  for (const [v, col, label] of lines) {
    ctx.strokeStyle = col; ctx.setLineDash([3, 3]); ctx.beginPath(); ctx.moveTo(L, Y(v)); ctx.lineTo(w - R, Y(v)); ctx.stroke(); ctx.setLineDash([]);
    ctx.fillStyle = col; ctx.textAlign = "left"; ctx.fillText(label, L + 4, Y(v) - 3);
  }
  // unit above the y-axis labels, then the legend
  ctx.fillStyle = text; ctx.textAlign = "right"; ctx.font = "11px " + cssVar("--sans");
  ctx.fillText(def.unit || "", L - 5, 12);
  let lx = L + 4;
  ctx.textAlign = "left"; ctx.font = "12px " + cssVar("--sans");
  for (const [k, label, col, dash] of def.s) {
    const data = H[k] || NO_DATA;
    ctx.strokeStyle = col; ctx.lineWidth = 2; ctx.lineJoin = "round"; ctx.setLineDash(dash ? [5, 4] : []);
    ctx.beginPath(); let started = false, prev = null;
    for (let i = data.from(t0); i < data.length; i++) {
      const t = data.t(i), v = data.v(i);
      const x = X(t), y = Y(clamp(v, lo - (hi - lo), hi + (hi - lo)));
      if (!started || (prev != null && t - prev > 1.5)) { ctx.moveTo(x, y); started = true; } else ctx.lineTo(x, y);
      prev = t;
    }
    ctx.stroke(); ctx.setLineDash([]);
    const last = data.last();
    const lab = `${label} ${num(last) ? (+last.toFixed(Math.abs(last) >= 100 ? 0 : 2)) + (def.unit === "°" ? "°" : " " + (def.unit || "")) : "—"}`;
    ctx.fillStyle = col; ctx.fillRect(lx, 6, 10, 3);
    ctx.fillStyle = fg; ctx.fillText(lab, lx + 14, 12);
    lx += ctx.measureText(lab).width + 30;
  }
  // hover: cursor line, a dot on each series, and their values in a box
  let tip = el.querySelector(".chart-tip");
  if (CHART_UI.el !== el || CHART_UI.x < L || CHART_UI.x > w - R) { if (tip) tip.remove(); return; }
  const tc = t0 + (CHART_UI.x - L) / pw * win;
  ctx.strokeStyle = fg; ctx.globalAlpha = 0.6; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(CHART_UI.x + 0.5, T); ctx.lineTo(CHART_UI.x + 0.5, T + ph); ctx.stroke(); ctx.globalAlpha = 1;
  const fmtV = (v) => (Math.abs(v) >= 1000 ? v.toFixed(0) : Math.abs(v) >= 100 ? v.toFixed(1) : Math.abs(v) >= 10 ? v.toFixed(2) : v.toFixed(3));
  const u = def.unit === "°" ? "°" : " " + (def.unit || "");
  let rows = `<b>${(t1 - tc).toFixed(1)} s ago</b>`;
  for (const [k, label, col] of def.s) {
    const v = seriesAt(H[k] || NO_DATA, tc);
    if (v != null) { ctx.fillStyle = col; ctx.beginPath(); ctx.arc(CHART_UI.x, Y(clamp(v, lo, hi)), 3.5, 0, 7); ctx.fill(); }
    rows += `<br><span class="sw" style="background:${col}"></span>${label}: ${v == null ? "—" : fmtV(v) + u}`;
  }
  if (CHART_UI.y >= T && CHART_UI.y <= T + ph) rows += `<br><span style="opacity:.7">cursor: ${fmtV(lo + (1 - (CHART_UI.y - T) / ph) * (hi - lo)) + u}</span>`;
  if (!tip) { tip = document.createElement("div"); tip.className = "chart-tip"; el.appendChild(tip); }
  tip.innerHTML = rows;
  const tw = tip.offsetWidth || 160;
  tip.style.left = (CHART_UI.x + 14 + tw > w ? CHART_UI.x - 14 - tw : CHART_UI.x + 14) + "px";
  tip.style.top = Math.max(0, Math.min(h - (tip.offsetHeight || 60), CHART_UI.y - 20)) + "px";
}
function niceStep(x) {
  const p = Math.pow(10, Math.floor(Math.log10(Math.max(x, 1e-9)))), f = x / p;
  return (f < 1.5 ? 1 : f < 3 ? 2 : f < 7 ? 5 : 10) * p;
}

// ===========================================================================
// Primary flight display
// ===========================================================================
function drawPFD(cv) {
  const c = setupCanvas(cv); if (!c) return;
  const { ctx, w, h } = c;
  const att = msg("ATT"), alt = msg("ALT"), sys = msg("SYS");
  const ok = fresh("ATT");
  const tapeW = Math.max(58, Math.min(80, w * 0.12)), hdgH = 34;
  const ax = tapeW, aw = w - 2 * tapeW, ah = h - hdgH;
  const cx = ax + aw / 2, cy = ah / 2;
  const roll = ok ? att.roll : 0, pitch = ok ? att.pitch : 0;
  const ppd = ah / 50;  // pixels per degree of pitch
  const D2R = Math.PI / 180;
  ctx.clearRect(0, 0, w, h);
  // --- attitude
  ctx.save();
  ctx.beginPath(); ctx.rect(ax, 0, aw, ah); ctx.clip();
  ctx.translate(cx, cy); ctx.rotate(-roll * D2R); ctx.translate(0, pitch * ppd);
  const big = Math.hypot(w, h) * 2;
  ctx.fillStyle = ok ? "#2f6fb5" : "#3a4350"; ctx.fillRect(-big, -big, 2 * big, big);
  ctx.fillStyle = ok ? "#7a4f2a" : "#2b3038"; ctx.fillRect(-big, 0, 2 * big, big);
  ctx.strokeStyle = "#fff"; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(-big, 0); ctx.lineTo(big, 0); ctx.stroke();
  // pitch ladder
  ctx.fillStyle = "#fff"; ctx.font = "bold 12px " + cssVar("--mono"); ctx.lineWidth = 1.5;
  for (let p = -40; p <= 40; p += 5) {
    if (p === 0) continue;
    const y = -p * ppd, len = p % 10 === 0 ? aw * 0.16 : aw * 0.07;
    ctx.beginPath(); ctx.moveTo(-len, y); ctx.lineTo(len, y); ctx.stroke();
    if (p % 10 === 0) { ctx.textAlign = "right"; ctx.fillText(Math.abs(p), -len - 4, y + 4); ctx.textAlign = "left"; ctx.fillText(Math.abs(p), len + 4, y + 4); }
  }
  // flight-director: where the autopilot wants the aircraft symbol to be
  if (ok && num(att.roll_sp) && sys && sys.armed && sys.phase !== "MANUAL") {
    ctx.save(); ctx.translate(0, -att.pitch_sp * ppd); ctx.rotate(att.roll_sp * D2R);
    ctx.strokeStyle = "#ff4fd8"; ctx.lineWidth = 3;
    ctx.beginPath(); ctx.moveTo(-aw * 0.22, 0); ctx.lineTo(-aw * 0.06, 0); ctx.moveTo(aw * 0.06, 0); ctx.lineTo(aw * 0.22, 0); ctx.stroke();
    ctx.restore();
  }
  ctx.restore();
  // roll scale
  ctx.save(); ctx.beginPath(); ctx.rect(ax, 0, aw, ah); ctx.clip();
  const rr = Math.min(aw, ah) * 0.42;
  ctx.translate(cx, cy); ctx.strokeStyle = "#fff"; ctx.fillStyle = "#fff"; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.arc(0, 0, rr, (-90 - 60) * D2R, (-90 + 60) * D2R); ctx.stroke();
  for (const a of [-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60]) {
    const l = a % 30 === 0 ? 12 : 7; ctx.save(); ctx.rotate(a * D2R);
    ctx.beginPath(); ctx.moveTo(0, -rr); ctx.lineTo(0, -rr - l); ctx.stroke(); ctx.restore();
  }
  ctx.save(); ctx.rotate(-roll * D2R);
  ctx.beginPath(); ctx.moveTo(0, -rr + 2); ctx.lineTo(-8, -rr + 14); ctx.lineTo(8, -rr + 14); ctx.closePath(); ctx.fill();
  ctx.restore();
  ctx.fillStyle = "#ffd33d"; ctx.beginPath(); ctx.moveTo(0, -rr - 2); ctx.lineTo(-7, -rr - 14); ctx.lineTo(7, -rr - 14); ctx.closePath(); ctx.fill();
  // aircraft symbol
  ctx.strokeStyle = "#111"; ctx.fillStyle = "#ffd33d"; ctx.lineWidth = 1.5;
  const s = Math.max(40, aw * 0.13);
  for (const sg of [-1, 1]) { ctx.beginPath(); ctx.rect(sg > 0 ? s * 0.35 : -s * 1.35, -3, s, 6); ctx.fill(); ctx.stroke(); }
  ctx.beginPath(); ctx.moveTo(-s * 0.35, -3); ctx.lineTo(0, 10); ctx.lineTo(s * 0.35, -3); ctx.lineTo(s * 0.35, 3); ctx.lineTo(0, 16); ctx.lineTo(-s * 0.35, 3); ctx.closePath(); ctx.fill(); ctx.stroke();
  ctx.fillRect(-3, -3, 6, 6);
  ctx.restore();
  // bank-angle limit marks
  { const bl = (+S.settings.bank_limit || 45) * D2R; ctx.save(); ctx.translate(cx, cy); ctx.strokeStyle = "#e5484d"; ctx.lineWidth = 3;
    for (const sg of [-1, 1]) { ctx.save(); ctx.rotate(sg * bl); ctx.beginPath(); ctx.moveTo(0, -rr - 2); ctx.lineTo(0, -rr - 16); ctx.stroke(); ctx.restore(); }
    ctx.restore(); }
  // readouts on the horizon
  ctx.font = "bold 13px " + cssVar("--mono"); ctx.fillStyle = "#fff"; ctx.textAlign = "left";
  const rp = ok ? `ROLL ${roll.toFixed(0)}°  PITCH ${pitch.toFixed(0)}°` : "NO ATTITUDE DATA";
  ctx.fillStyle = "rgba(0,0,0,.45)"; ctx.fillRect(ax, 0, ctx.measureText(rp).width + 16, 26);
  ctx.fillStyle = "#fff"; ctx.fillText(rp, ax + 8, 18);
  if (sys) {
    ctx.textAlign = "right";
    ctx.fillStyle = sys.gcs_manual ? "#ffd33d" : "#fff";
    ctx.fillText(sys.gcs_manual ? "MANUAL (GCS)" : (PHASES[sys.phase] ? sys.phase : ""), ax + aw - 8, 18);
  }
  if (!ok) { ctx.fillStyle = "rgba(0,0,0,.35)"; ctx.fillRect(ax, 0, aw, ah); }
  // the most important warning, written large like a glass cockpit
  const pw = typeof pfdWarning === "function" ? pfdWarning() : null;
  if (pw && (pw.level === "caution" || Math.floor(now() * 2.5) % 2 === 0)) {
    const txt = pw.pfd, fs = Math.max(22, Math.min(46, aw / 9));
    ctx.font = `900 ${fs}px ${cssVar("--sans")}`; ctx.textAlign = "center";
    const tw = ctx.measureText(txt).width + 30;
    ctx.fillStyle = "rgba(0,0,0,.65)"; ctx.fillRect(cx - tw / 2, ah * 0.62 - fs, tw, fs * 1.35);
    ctx.fillStyle = pw.level === "warning" ? "#ff3b3b" : "#ffb020"; ctx.fillText(txt, cx, ah * 0.62 + fs * 0.1);
  }
  // --- tapes
  const bg = "rgba(10,14,20,.88)";
  const aspd = airspeedAvailable() ? alt.airspeed : null;
  const vs0 = +S.settings.stall_speed || 7.4, vsB = vs0 / Math.sqrt(Math.max(0.2, Math.cos(Math.abs(roll) * D2R)));
  drawTape(ctx, 0, 0, tapeW, ah, aspd, 1, 5, "m/s", "AIRSPEED", bg, null, "left",
    [[-99, vsB, "#e5484d"], [vsB, vsB * 1.25, "#f0a52a"], [+S.settings.vne || 25, 999, "#e5484d"]]);
  drawTape(ctx, w - tapeW, 0, tapeW, ah, alt && fresh("ALT") ? alt.alt : null, 1, 5, "m", "ALT", bg, alt && sys && sys.armed ? alt.alt_sp : null, "right");
  // vertical speed
  if (alt && fresh("ALT")) {
    ctx.fillStyle = "#fff"; ctx.font = "bold 12px " + cssVar("--mono"); ctx.textAlign = "center";
    const vz = alt.vz;
    ctx.fillText(`${vz >= 0 ? "↑" : "↓"}${Math.abs(vz).toFixed(1)}`, w - tapeW / 2, ah - 24);
    ctx.font = "11px " + cssVar("--sans"); ctx.fillStyle = "#ccc"; ctx.fillText(`AGL ${fmt(alt.agl, 1)}`, w - tapeW / 2, ah - 8);
  }
  // --- heading tape
  ctx.fillStyle = bg; ctx.fillRect(0, ah, w, hdgH);
  const yaw = ok ? att.yaw : null;
  ctx.save(); ctx.beginPath(); ctx.rect(tapeW, ah, w - 2 * tapeW, hdgH); ctx.clip();
  if (yaw != null) {
    const pxd = (w - 2 * tapeW) / 90; ctx.strokeStyle = "#fff"; ctx.fillStyle = "#fff"; ctx.font = "11px " + cssVar("--mono"); ctx.textAlign = "center";
    for (let d = Math.floor(yaw - 50); d <= yaw + 50; d++) {
      if (d % 5) continue;
      const x = cx + (d - yaw) * pxd, dd = ((d % 360) + 360) % 360;
      ctx.beginPath(); ctx.moveTo(x, ah); ctx.lineTo(x, ah + (d % 10 ? 5 : 9)); ctx.stroke();
      if (d % 30 === 0) ctx.fillText(String(dd).padStart(3, "0"), x, ah + 22);
    }
  }
  ctx.restore();
  ctx.fillStyle = "#ffd33d"; ctx.beginPath(); ctx.moveTo(cx, ah + 1); ctx.lineTo(cx - 6, ah - 7); ctx.lineTo(cx + 6, ah - 7); ctx.closePath(); ctx.fill();
  ctx.fillStyle = "#fff"; ctx.font = "bold 12px " + cssVar("--mono"); ctx.textAlign = "left";
  ctx.fillText(yaw != null ? `HDG ${(((yaw % 360) + 360) % 360).toFixed(0).padStart(3, "0")}°` : "HDG —", 6, ah + 21);
  ctx.textAlign = "right"; ctx.fillStyle = "#aaa"; ctx.font = "11px " + cssVar("--sans");
  ctx.fillText(fresh("GPS", 3) ? "GPS" : "REL", w - 6, ah + 21);
  // landing gear annunciator (retractable gear): green down, amber moving, red not confirmed
  const tk = msg("TKO");
  if (tk && tk.gear >= 2) {
    const G = { 2: ["GEAR UP", "#9aa4b2"], 3: ["GEAR ⇅", "#ffb020"], 4: ["GEAR DN", "#3fb950"], 5: ["GEAR ?", "#ff3b3b"] }[tk.gear] || ["GEAR ?", "#ff3b3b"];
    ctx.font = "bold 12px " + cssVar("--mono"); const tw = ctx.measureText(G[0]).width + 10, gx = w - tapeW - 8 - tw, gy = ah - 22;
    ctx.fillStyle = "rgba(0,0,0,.55)"; ctx.fillRect(gx, gy, tw, 17);
    ctx.strokeStyle = G[1]; ctx.lineWidth = 1.5; ctx.strokeRect(gx + 0.5, gy + 0.5, tw - 1, 16);
    ctx.fillStyle = G[1]; ctx.textAlign = "left"; ctx.fillText(G[0], gx + 5, gy + 13);
  }
}

function drawTape(ctx, x, y, w, h, val, minor, major, unit, title, bg, bug, side, bands) {
  ctx.fillStyle = bg; ctx.fillRect(x, y, w, h);
  const mid = y + h / 2;
  ctx.fillStyle = "#aaa"; ctx.font = "10px " + cssVar("--sans"); ctx.textAlign = "center";
  ctx.fillText(title + " " + unit, x + w / 2, y + 12);
  if (val == null) {
    ctx.fillStyle = "#888"; ctx.font = "bold 11px " + cssVar("--sans");
    ctx.fillText(title === "AIRSPEED" ? "no sensor" : "no data", x + w / 2, mid);
    return;
  }
  const ppu = h / 30;  // pixels per unit: shows ±15
  ctx.save(); ctx.beginPath(); ctx.rect(x, y + 16, w, h - 16); ctx.clip();
  for (const [lo, hi, col] of bands || []) {   // stall / caution / overspeed bands
    const y1 = mid - (hi - val) * ppu, y2 = mid - (lo - val) * ppu;
    ctx.fillStyle = col; ctx.fillRect(side === "left" ? x + w - 5 : x, y1, 5, y2 - y1);
  }
  ctx.strokeStyle = "#ddd"; ctx.fillStyle = "#ddd"; ctx.font = "11px " + cssVar("--mono"); ctx.lineWidth = 1;
  for (let v = Math.floor(val - 16); v <= val + 16; v += minor) {
    const yy = mid - (v - val) * ppu, isMaj = v % major === 0;
    const x0 = side === "left" ? x + w - (isMaj ? 12 : 6) : x, x1 = side === "left" ? x + w : x + (isMaj ? 12 : 6);
    ctx.beginPath(); ctx.moveTo(x0, yy); ctx.lineTo(x1, yy); ctx.stroke();
    if (isMaj) { ctx.textAlign = side === "left" ? "right" : "left"; ctx.fillText(v, side === "left" ? x + w - 15 : x + 15, yy + 4); }
  }
  if (bug != null && num(bug)) {
    const yy = clamp(mid - (bug - val) * ppu, y + 18, y + h - 4);
    ctx.fillStyle = "#ff4fd8";
    const bx = side === "left" ? x + w - 8 : x;
    ctx.fillRect(bx, yy - 6, 8, 12);
  }
  ctx.restore();
  // current value box
  ctx.fillStyle = "#000"; ctx.strokeStyle = "#fff"; ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.rect(x + 3, mid - 13, w - 6, 26); ctx.fill(); ctx.stroke();
  ctx.fillStyle = "#fff"; ctx.font = "bold 15px " + cssVar("--mono"); ctx.textAlign = "center";
  ctx.fillText(val.toFixed(Math.abs(val) < 100 ? 1 : 0), x + w / 2, mid + 5);
}

function drawCompass(cv, yaw) {
  const c = setupCanvas(cv); if (!c) return;
  const { ctx, w, h } = c, r = Math.min(w, h) / 2 - 3;
  ctx.clearRect(0, 0, w, h);
  ctx.save(); ctx.translate(w / 2, h / 2);
  ctx.strokeStyle = cssVar("--line"); ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(0, 0, r, 0, 2 * Math.PI); ctx.stroke();
  if (num(yaw)) {
    ctx.rotate(-yaw * Math.PI / 180);
    ctx.fillStyle = cssVar("--muted"); ctx.font = "bold 10px " + cssVar("--sans"); ctx.textAlign = "center";
    const lab = fresh("GPS", 3) ? ["N", "E", "S", "W"] : ["0", "90", "180", "270"];
    for (let i = 0; i < 4; i++) { ctx.save(); ctx.rotate(i * Math.PI / 2); ctx.fillText(lab[i], 0, -r + 12); ctx.restore(); }
    for (let a = 0; a < 360; a += 30) { ctx.save(); ctx.rotate(a * Math.PI / 180); ctx.strokeStyle = cssVar("--line"); ctx.beginPath(); ctx.moveTo(0, -r); ctx.lineTo(0, -r + 5); ctx.stroke(); ctx.restore(); }
  }
  ctx.restore();
  ctx.save(); ctx.translate(w / 2, h / 2); ctx.fillStyle = cssVar("--accent");
  ctx.beginPath(); ctx.moveTo(0, -r * 0.55); ctx.lineTo(r * 0.3, r * 0.35); ctx.lineTo(0, r * 0.18); ctx.lineTo(-r * 0.3, r * 0.35); ctx.closePath(); ctx.fill();
  ctx.restore();
}

// ===========================================================================
// Control-surface diagram (top view, nose up)
// ===========================================================================
function surfaceSVG(o) {
  const d = (v) => (num(v) ? (v > 0 ? "+" : "") + v.toFixed(1) + "°" : "—");
  const col = (v) => (!num(v) || Math.abs(v) < 0.5 ? "var(--panel-2)" : v > 0 ? "rgba(240,165,42," + clamp(0.25 + Math.abs(v) / 25, 0, 1) + ")" : "rgba(78,168,255," + clamp(0.25 + Math.abs(v) / 25, 0, 1) + ")");
  const tag = (v) => (!num(v) || Math.abs(v) < 0.5 ? "" : v > 0 ? "TE ▼" : "TE ▲");
  const rud = o ? clamp(o.rud, -30, 30) : 0;
  return `<svg viewBox="0 0 440 230" role="img" aria-label="Control surfaces">
    <rect class="body" x="205" y="10" width="30" height="200" rx="14"/>
    <path class="body" d="M20 70 L420 70 L410 104 L30 104 Z"/>
    <rect x="34" y="104" width="120" height="16" rx="3" fill="${col(o && o.ail_l)}" stroke="var(--muted)"/>
    <rect x="286" y="104" width="120" height="16" rx="3" fill="${col(o && o.ail_r)}" stroke="var(--muted)"/>
    <path class="body" d="M140 172 L300 172 L294 192 L146 192 Z"/>
    <rect x="150" y="192" width="140" height="12" rx="3" fill="${col(o && o.elev)}" stroke="var(--muted)"/>
    <g transform="rotate(${rud * 1.5} 220 196)"><rect x="216" y="196" width="8" height="30" rx="2" fill="${col(o && o.rud)}" stroke="var(--muted)"/></g>
    <text x="94" y="140" text-anchor="middle">${d(o && o.ail_l)}</text><text class="lbl" x="94" y="154" text-anchor="middle">left aileron ${tag(o && o.ail_l)}</text>
    <text x="346" y="140" text-anchor="middle">${d(o && o.ail_r)}</text><text class="lbl" x="346" y="154" text-anchor="middle">right aileron ${tag(o && o.ail_r)}</text>
    <text x="120" y="207" text-anchor="end">${d(o && o.elev)}</text><text class="lbl" x="120" y="221" text-anchor="end">elevator ${tag(o && o.elev)}</text>
    <text x="320" y="207">${d(o && o.rud)}</text><text class="lbl" x="320" y="221">rudder ${num(o && o.rud) && Math.abs(o.rud) >= 0.5 ? (o.rud > 0 ? "TE ◀" : "TE ▶") : ""}</text>
    <text class="lbl" x="220" y="32" text-anchor="middle">▲</text>
    <text class="lbl" x="245" y="30">nose</text>
    <rect x="20" y="16" width="12" height="9" fill="rgba(240,165,42,.8)"/><text class="lbl" x="38" y="25">trailing edge down</text>
    <rect x="20" y="34" width="12" height="9" fill="rgba(78,168,255,.8)"/><text class="lbl" x="38" y="43">trailing edge up</text>
  </svg>`;
}

// ===========================================================================
// Alerts
// ===========================================================================
let audioCtx = null;
function beep(freq = 880, dur = 0.18, times = 1) {
  if (S.muted || !S.gesture) return;
  try {
    audioCtx = audioCtx || new (window.AudioContext || window.webkitAudioContext)();
    for (let i = 0; i < times; i++) {
      const o = audioCtx.createOscillator(), g = audioCtx.createGain();
      o.frequency.value = freq; o.type = "square"; g.gain.value = 0.08;
      o.connect(g); g.connect(audioCtx.destination);
      const t = audioCtx.currentTime + i * (dur + 0.08);
      o.start(t); o.stop(t + dur);
    }
  } catch (e) { /* audio unavailable */ }
}
// ===========================================================================
// Rendering
// ===========================================================================
function put(el, what, v) { if (el[what] !== v) el[what] = v; }   // (writing the same again costs a new layout)
function setText(id, html) { const el = document.getElementById(id); if (el && el.shownText !== html) { el.innerHTML = html; el.shownText = html; } }
function setTag(id, text, cls) { const el = document.getElementById(id); if (!el || (el.shownText === text && el.shownCls === cls)) return; el.shownText = text; el.shownCls = cls; el.textContent = text; el.className = "tag " + (cls || ""); }
function kv(rows) { return rows.map(([k, v]) => `<span class="k">${k}</span><span class="v">${v}</span>`).join(""); }

function renderTop() {
  const L = S.link, sys = msg("SYS");
  const lp = $("#link-pill");
  let cls = "", text = "Not connected";
  if (S.demo) { cls = "ok"; text = "Simulator"; }
  else if (!S.backend) { cls = "crit"; text = "No ground-station program"; }
  else if (L.connected) {
    const age = L.last_rx_age;
    if (age == null || age > 2) { cls = "crit"; text = `${L.description} · no data`; }
    else if (age > 0.7) { cls = "warn"; text = `${L.description} · slow`; }
    else { cls = "ok"; text = L.description; }
  }
  put(lp, "className", "pill " + cls); put($("#link-text"), "textContent", text);
  const ph = sys ? sys.phase : null;
  put($("#phase-short"), "textContent", ph ? (PHASES[ph] ? PHASES[ph][0] : ph) : "—");
  put($("#phase-pill"), "className", "pill " + (ph === "EMLAND" || ph === "GLIDEFS" || ph === "RECOVER" || ph === "LNKWAIT" ? "crit" : ph === "MANUAL" ? "warn" : ""));
  const ap = $("#armed-pill"), waiting = ph === "WAITRDY";
  put(ap, "textContent", sys && sys.armed ? "ARMED" : waiting ? "STARTING" : "DISARMED"); put(ap, "className", "pill " + (sys && sys.armed ? "armed" : waiting ? "warn" : ""));
  renderReady(ph);
  // landing gear: always visible when it retracts
  const tkg = msg("TKO"), gp = $("#gear-pill");
  if (tkg && tkg.gear >= 1) {
    const G = { 1: ["GEAR FIXED", ""], 2: ["GEAR UP", ""], 3: ["GEAR MOVING", "gear-move"], 4: ["GEAR DOWN", "gear-down"], 5: ["GEAR NOT CONFIRMED", "gear-bad"] }[tkg.gear] || ["GEAR ?", "gear-bad"];
    put(gp, "textContent", G[0] + (tkg.gear >= 2 && tkg.gear_pos != null && tkg.gear_pos <= 100 ? ` ${tkg.gear_pos}%` : ""));
    put(gp, "className", "pill " + G[1]);
    gp.classList.toggle("hidden", false);
  } else gp.classList.add("hidden");
  const ps = !!(sys && sys.psave), idle = sys && sys.psave === 2;
  $("#psave-pill").classList.toggle("hidden", !ps);
  put($("#psave-pill"), "textContent", idle ? "GROUND IDLE" : "⚡ SAVING");
  put($("#psave-pill"), "title", idle ? "Nothing armed or running: sensors at their slowest rates until a mission starts" : "Power saving on");
  $("#btn-psave").classList.toggle("on", sys && sys.psave === 1);
  put($("#btn-psave"), "textContent", sys && sys.psave === 1 ? "⚡ Power saving ON" : "⚡ Power saving");
  const b = battInfo(), bp = $("#batt-pill");
  if (b) {
    put($("#batt-text"), "textContent", `${b.v.toFixed(2)} V · ${b.pct.toFixed(0)}%`);
    $("#batt-fill").style.width = b.pct + "%";
    bp.style.color = b.level === "crit" ? "var(--crit)" : b.level === "warn" ? "var(--warn)" : "var(--ok)";
    put(bp, "className", "pill batt" + (b.level === "crit" ? " crit" : ""));
  } else { put($("#batt-text"), "textContent", "— V"); $("#batt-fill").style.width = "0"; bp.style.color = ""; }
  const ft = S.flightTime || 0;
  put($("#flight-time"), "textContent", `⏱ ${String(Math.floor(ft / 60)).padStart(2, "0")}:${String(Math.floor(ft % 60)).padStart(2, "0")}`);
  put($("#btn-manual"), "className", "small" + (manual.engaged ? " warnbtn" : ""));
}

// What the take-off waits for, the countdown, and the Pi's power.
const READY = { beeps: null };
// The only sound before a take-off: short, short, long, and as the long one
// ends the motor starts. left: s until then; null: called off, be quiet.
function countdownBeeps(left) {
  if (left == null) { if (READY.beeps) { try { READY.beeps.disconnect(); } catch (e) { /* gone */ } READY.beeps = null; } return; }
  if (READY.beeps || S.muted || !S.gesture) return;
  try {
    audioCtx = audioCtx || new (window.AudioContext || window.webkitAudioContext)();
    const out = READY.beeps = audioCtx.createGain(); out.gain.value = 0.08; out.connect(audioCtx.destination);
    for (const [before, dur] of [[3, 0.15], [2, 0.15], [1, 1]]) {
      const at = left - before; if (at + dur < 0.05) continue;
      const o = audioCtx.createOscillator(), t = audioCtx.currentTime + Math.max(0, at); o.type = "square"; o.frequency.value = 880; o.connect(out); o.start(t); o.stop(audioCtx.currentTime + at + dur);
    }
  } catch (e) { /* audio unavailable */ }
}
function renderReady(ph) {
  const r = fresh("RDY", 5) ? msg("RDY") : null, pi = fresh("PI", 5) ? msg("PI") : null;
  const pw = r ? r.pi_pwr : 3, box = $("#ready-panel");
  const mode = pi && pi.alive ? pi.mode || 0 : 0;
  setText("pi-power", pw === 0 ? "Pi off" : pw === 2 ? "Pi shutting down" : pw === 1 ? (pi && pi.alive ? "Pi on" : "Pi booting or not answering") : "");
  $("#btn-prepare").disabled = pw === 3 && !S.demo;
  const on = !!r && r.stage > 0 && (ph === "WAITRDY" || ph === "ARMING");
  box.classList.toggle("hidden", !on);
  if (!on) { if (ph !== "TOROLL") countdownBeeps(null); return; }
  const left = Math.max(0, r.left_s), items = READY_ITEMS.filter((_, i) => r.unmet & (1 << i));
  if ((r.unmet & 1) && (mode & 0x80)) items[0] = "Pi: camera or its calibration missing";
  setText("ready-title", r.stage === 2 ? `TAKE-OFF in ${Math.ceil(left)} s: keep clear of the propeller` : "Waiting, motor off");
  setText("ready-sub", r.stage === 2 ? (r.skipped ? "Override: not waiting for the items listed. " : "") + "DISARM stops it." : `Gives up in ${Math.ceil(left)} s. DISARM stops it.`);
  setText("ready-list", items.map((t) => `<li class="warn">${esc(t)}</li>`).join("") || `<li class="ok">Everything ready</li>`);
  $("#btn-override").classList.toggle("hidden", r.stage !== 1);
  if (r.stage !== 2) countdownBeeps(null); else if (left > 0.3 && left < 3.4) countdownBeeps(left - (S.age.RDY || 0));
}

function renderSimple() {
  renderNavCard();
  const alt = msg("ALT"), att = msg("ATT"), sys = msg("SYS"), out = msg("OUT"), gps = fresh("GPS", 3) ? msg("GPS") : null;
  // speed
  if (airspeedAvailable()) {
    setText("s-speed", `${alt.airspeed.toFixed(1)}<small>m/s</small>`);
    setText("s-speed-sub", `${(alt.airspeed * 3.6).toFixed(0)} km/h airspeed` + (gps ? ` · ground ${gps.gs.toFixed(1)} m/s` : " · ground speed needs GPS"));
    setTag("spd-tag", "airspeed (pitot)", "ok");
  } else if (fresh("NAV", 3) && msg("NAV").mode >= 1 && num(msg("NAV").va)) {
    const va = msg("NAV").va;
    setText("s-speed", `${va.toFixed(1)}<small>m/s</small>`);
    setText("s-speed-sub", `${(va * 3.6).toFixed(0)} km/h airspeed from the thrust–drag model (no pitot)`);
    setTag("spd-tag", "airspeed (model)", "est");
  } else if (gps) {
    setText("s-speed", `${gps.gs.toFixed(1)}<small>m/s</small>`);
    setText("s-speed-sub", `${(gps.gs * 3.6).toFixed(0)} km/h ground speed (GPS) · no airspeed sensor`);
    setTag("spd-tag", "ground speed (GPS)", "warn");
  } else {
    setText("s-speed", `—<small>m/s</small>`);
    setText("s-speed-sub", "No pitot: the airspeed model shows here once the navigation runs (armed).");
    setTag("spd-tag", "not fitted", "");
  }
  // direction
  const yaw = gps ? gps.track : att ? ((att.yaw % 360) + 360) % 360 : null;
  setText("s-heading", `${num(yaw) ? yaw.toFixed(0).padStart(3, "0") : "—"}<small>°</small>`);
  setText("s-heading-sub", gps ? `GPS track · heading ${att ? (((att.yaw % 360) + 360) % 360).toFixed(0) : "—"}° (relative)` : "relative to power-up, from the gyro (drifts slowly; no compass/GPS)");
  setTag("hdg-tag", gps ? "GPS track" : "relative", gps ? "ok" : "");
  drawCompass($("#compass"), yaw);
  // altitude
  if (alt) {
    setText("s-alt", `${alt.alt.toFixed(1)}<small>m</small>`);
    const vz = alt.vz;
    setText("s-alt-sub", `${vz >= 0 ? "▲ climbing" : "▼ descending"} ${Math.abs(vz).toFixed(1)} m/s · above ground ${fmt(alt.agl, 1, "m")}` + (sys && sys.armed ? ` · target ${fmt(alt.alt_sp, 0, "m")}` : ""));
    setTag("alt-tag", alt.range_valid ? "baro + laser" : "barometer", "ok");
  }
  // battery
  const b = battInfo();
  if (b) {
    setText("s-batt", `${b.v.toFixed(2)}<small>V · ${b.pct.toFixed(0)}%</small>`);
    const bar = $("#s-batt-bar"); bar.style.width = b.pct + "%"; bar.style.background = `var(--${b.level === "ok" ? "ok" : b.level})`;
    setText("s-batt-sub", `${b.cell.toFixed(2)} V per cell (${b.cells}S) · warning below ${b.warnV.toFixed(1)} V, critical below ${b.critV.toFixed(1)} V`);
    setTag("batt-tag", b.level === "ok" ? "OK" : b.level === "warn" ? "LOW" : "CRITICAL", b.level);
    $("#s-batt-card").style.borderColor = b.level === "ok" ? "" : `var(--${b.level})`;
  }
  // motor
  const mi = motorInfo();
  if (num(mi.thr)) {
    setText("s-thr", `${(mi.thr * 100).toFixed(0)}<small>% throttle</small>`);
    $("#s-thr-bar").style.width = mi.thr * 100 + "%";
    setText("s-motor-sub", `${mi.measured ? "" : "≈ "}${fmt(mi.rpm, 0)} RPM · ${mi.measured ? "" : "≈ "}${fmt(mi.thrustG, 0)} g thrust (static) · ESC ${fmt(mi.us, 0, "µs")}`);
  }
  // status
  if (sys) {
    const p = PHASES[sys.phase] || [sys.phase, ""];
    setText("s-phase", esc(p[0]) + (sys.gcs_manual ? " (from this screen)" : ""));
    setText("s-status-sub", `${p[1] ? esc(p[1]) + " · " : ""}mission ${sys.armed ? sys.mission : sys.mission_select} (${MISSIONS[sys.armed ? sys.mission : sys.mission_select] || "?"})${sys.airborne ? " · airborne" : ""}${sys.calibrated ? "" : " · NOT CALIBRATED"}`);
    const f = FAULTS.filter((_, i) => sys.faults & (1 << i));
    setText("s-faults", f.length ? f.map(([, t, l]) => `<li class="${l}">${esc(t)}</li>`).join("") : `<li class="ok">No faults</li>`);
    const ms = $("#mission-sel");
    if (document.activeElement !== ms && !ms.dataset.touched) ms.value = String(sys.mission_select);
  }
  setText("s-surfaces", surfaceSVG(out));
  drawPFD($("#pfd"));
}

// ---- developer tabs --------------------------------------------------------
const TABS = [
  ["sep", "Flight"], ["overview", "Overview"], ["checklist", "Checklist"], ["attitude", "Attitude"], ["takeoff", "Take-off & landing"], ["plan", "Flight plan & no-fly areas"], ["nav", "Navigation & radio"],
  ["sep", "Sensors"], ["imu", "IMU"], ["redundancy", "Redundancy & compass"], ["altitude", "Altitude & baro"], ["range", "Rangefinder"], ["airspeed", "Airspeed"], ["battery", "Battery"], ["gps", "GPS & map"], ["camera", "Camera & vision"],
  ["sep", "Outputs"], ["motor", "Motor & ESC"], ["surfaces", "Control surfaces"], ["rc", "RC & manual input"],
  ["sep", "System"], ["calibration", "Calibration"], ["deadreckon", "Dead reckoning"], ["health", "Health & faults"], ["events", "Events"], ["console", "Console"], ["params", "Parameters"], ["link", "Link"], ["settings", "Settings"],
];
let curTab = load("tab", "overview");
function buildTabs() {
  const nav = $("#tabs");
  nav.innerHTML = TABS.map(([id, label]) => id === "sep" ? `<div class="sep">${label}</div>` : `<button data-tab="${id}">${label}<span class="st" id="st-${id}"></span></button>`).join("");
  nav.addEventListener("click", (e) => { const b = e.target.closest("button[data-tab]"); if (b) showTab(b.dataset.tab); });
  // Narrow window: the list opens from a button and closes on a choice, a click elsewhere or Escape.
  const open = (on) => { $("#dev").classList.toggle("tabs-open", on); $("#tabs-btn").setAttribute("aria-expanded", String(on)); if (on) { const b = $("#tabs button.on"); if (b) b.scrollIntoView({ block: "nearest" }); } };
  $("#tabs-btn").onclick = () => open(!$("#dev").classList.contains("tabs-open"));
  nav.addEventListener("click", (e) => { if (e.target.closest("button[data-tab]")) open(false); });
  document.addEventListener("pointerdown", (e) => { if (!e.target.closest("#tabs, #tabs-btn")) open(false); });
  document.addEventListener("keydown", (e) => { if (e.key === "Escape") open(false); });
  showTab(curTab);
}
function showTab(id) {
  if (id !== curTab) $("#panels").scrollTop = 0;
  curTab = id; store("tab", id);
  { const t = TABS.find((x) => x[0] === id); $("#tabs-now").textContent = t ? t[1] : "Pages"; }
  $$("#tabs button").forEach((b) => b.classList.toggle("on", b.dataset.tab === id));
  $$(".panel").forEach((p) => p.classList.toggle("on", p.dataset.tab === id));
  if ((id === "params" || id === "takeoff") && !Object.keys(S.params).length && (S.link.connected || S.demo)) sendCmd("params");
  if (id === "calibration" && !$("#cal-body").innerHTML) buildCalibration();
  if (id === "checklist") { buildChecklist(); if (paramValue("mass_kg") == null && (S.link.connected || S.demo)) sendCmd("params"); }
  if (id === "plan") buildPlan();
  if (id === "deadreckon" && !$("#dr-body").innerHTML) buildDeadReckoning();
}
function tabStatus(id, cls) { const el = document.getElementById("st-" + id), c = "st " + (cls || ""); if (el && el.className !== c) { el.className = c;
  const w = ["crit", "warn", "ok"].find((k) => $("#tabs .st." + k)), b = $("#tabs-st"); if (b) b.className = "st " + (w || ""); } }
function sensorTag(id, okFlag, present, labelOk = "OK") {
  if (!present) { setTag(id, "no data", ""); return ""; }
  if (okFlag) { setTag(id, labelOk, "ok"); return "ok"; }
  setTag(id, "FAULT / not fitted", "warn"); return "warn";
}

function renderDev() {
  const m = S.msgs, att = m.ATT, imu = m.IMU, alt = m.ALT, sen = m.SEN, out = m.OUT, sys = m.SYS, rc = m.RC;
  const gps = fresh("GPS", 3) ? m.GPS : null;
  // status dots on every tab
  tabStatus("imu", sensorTag("imu-tag", imu && imu.imu_ok, !!imu));
  tabStatus("altitude", sensorTag("baro-tag", sen && sen.baro_ok, !!sen));
  tabStatus("range", sensorTag("range-tag", sen && sen.range_ok, !!sen));
  tabStatus("airspeed", sensorTag("aspd-tag", sen && sen.airspeed_ok, !!sen));
  const b = battInfo();
  tabStatus("battery", b ? (b.level === "ok" ? "ok" : b.level) : "");
  setTag("batt-tag2", b ? b.level.toUpperCase() : "no data", b ? b.level : "");
  tabStatus("gps", gps ? "ok" : ""); setTag("gps-tag", gps ? `${gps.sats} satellites, fix ${gps.fix}` : "not fitted", gps ? "ok" : "");
  tabStatus("camera", S.camera.status === "streaming" ? "ok" : "");
  tabStatus("health", sys ? (sys.faults ? (FAULTS.some(([, , l], i) => l === "crit" && sys.faults & (1 << i)) ? "crit" : "warn") : "ok") : "");
  tabStatus("link", S.link.connected ? (S.link.last_rx_age < 1 ? "ok" : "crit") : "");
  tabStatus("rc", rc && rc.rc_ok ? "ok" : "");
  tabStatus("overview", sys ? "ok" : ""); tabStatus("attitude", att ? "ok" : "");
  { const ns = navStatus(), worst = navWorst(ns); tabStatus("nav", worst);
    setTag("nav-tag", ns.pos.v + (ns.link.v !== "no dongle" ? " · link " + ns.link.v : ""), worst); }
  tabStatus("motor", out && out.armed ? "warn" : out ? "ok" : ""); tabStatus("surfaces", out ? "ok" : "");

  const panel = $(".panel.on"); if (!panel) return;
  // charts in the visible panel only
  $$(".chart[data-chart]", panel).forEach((el) => { drawChart(el, CHARTS[el.dataset.chart]); chartExtremes(el, CHARTS[el.dataset.chart]); });
  const mi = motorInfo();
  switch (curTab) {
    case "overview":
      drawPFD($("#pfd2"));
      setText("ov-kv", kv([
        ["Phase", sys ? esc(sys.phase) + " — " + esc((PHASES[sys.phase] || [""])[0]) : "—"],
        ["Armed / airborne", sys ? `${sys.armed ? "ARMED" : "disarmed"} / ${sys.airborne ? "yes" : "no"}` : "—"],
        ["Mission (latched / switch)", sys ? `${sys.mission} / ${sys.mission_select}` : "—"],
        ["Roll / pitch / yaw", att ? `${fmt(att.roll)}° / ${fmt(att.pitch)}° / ${fmt(att.yaw)}°` : "—"],
        ["Setpoint roll / pitch", att ? `${fmt(att.roll_sp)}° / ${fmt(att.pitch_sp)}°` : "—"],
        ["Altitude / setpoint / AGL", alt ? `${fmt(alt.alt, 2)} / ${fmt(alt.alt_sp)} / ${fmt(alt.agl, 2)} m` : "—"],
        ["Climb rate", alt ? fmt(alt.vz, 2, "m/s") : "—"],
        ["Airspeed", airspeedAvailable() ? fmt(alt.airspeed, 1, "m/s") : "no sensor"],
        ["Battery", b ? `${b.v.toFixed(2)} V (${b.cell.toFixed(2)} V/cell, ~${b.pct.toFixed(0)}%)` : "—"],
        ["Throttle / ESC", out ? `${(out.throttle * 100).toFixed(0)} % / ${out.us_esc} µs` : "—"],
        ["Surfaces ail L/R, elev, rud", out ? `${fmt(out.ail_l)} / ${fmt(out.ail_r)}, ${fmt(out.elev)}, ${fmt(out.rud)} °` : "—"],
        ["Faults", sys ? (sys.faults ? FAULTS.filter((_, i) => sys.faults & (1 << i)).map((f) => f[0]).join(", ") : "none") : "—"],
        ["Loop time / CPU", sys ? `${fmt(sys.loop_ms, 2, "ms")} / ${num(sys.cpu_pct) ? sys.cpu_pct.toFixed(0) + " %" : "n/a in simulator"}` : "—"],
        ["RC / GCS manual", sys ? `${sys.rc_ok ? "signal" : "none"} / ${sys.gcs_manual ? "ACTIVE" : "off"}` : "—"],
      ]));
      break;
    case "attitude":
      setText("att-kv", kv([["roll", fmt(att && att.roll) + "°"], ["pitch", fmt(att && att.pitch) + "°"], ["yaw", fmt(att && att.yaw) + "°"],
        ["p", fmt(att && att.p_dps) + " °/s"], ["q", fmt(att && att.q_dps) + " °/s"], ["r", fmt(att && att.r_dps) + " °/s"]]));
      break;
    case "imu": {
      const mag = imu ? Math.hypot(imu.ax, imu.ay, imu.az) : NaN;
      setText("imu-table", `<tr><th>Axis</th><th>Accel (m/s²)</th><th>Gyro (rad/s)</th><th>Gyro (°/s)</th></tr>` +
        ["x (forward)", "y (right wing)", "z (down)"].map((n, i) => {
          const a = imu ? imu[["ax", "ay", "az"][i]] : NaN, g = imu ? imu[["gx", "gy", "gz"][i]] : NaN;
          return `<tr><td>${n}</td><td class="num">${fmt(a, 2)}</td><td class="num">${fmt(g, 3)}</td><td class="num">${fmt(g * 57.2958, 1)}</td></tr>`;
        }).join("") + `<tr><td>|a| magnitude</td><td class="num">${fmt(mag, 2)}</td><td colspan="2" class="muted">${num(mag) ? (mag / 9.81).toFixed(2) + " g" : ""}</td></tr><tr><td>Vibration</td><td class="num">${fmt(imu && imu.vib, 2)}</td><td colspan="2" class="muted">m/s² rms, warning above 4</td></tr>`);
      break;
    }
    case "altitude":
      setText("alt-kv", kv([["Altitude (fused)", fmt(alt && alt.alt, 2, "m")], ["Setpoint", fmt(alt && alt.alt_sp, 1, "m")], ["AGL", fmt(alt && alt.agl, 2, "m")],
        ["Climb rate", fmt(alt && alt.vz, 2, "m/s")], ["Static pressure", fmt(sen && sen.baro_pa, 1, "Pa")], ["Baro temperature", fmt(sen && sen.baro_temp_c, 1, "°C")],
        ["Barometer healthy", sen ? (sen.baro_ok ? "yes" : "NO") : "—"]]));
      break;
    case "range":
      setText("range-type", rangeName());
      setText("range-kv", kv([["Distance (slant)", fmt(alt && alt.range_m, 2, "m")], ["Reading valid", alt ? (alt.range_valid ? "yes" : "no (out of range or tilted)") : "—"],
        ["Device healthy", sen ? (sen.range_ok ? "yes" : "no / not fitted") : "—"], ["AGL used by autopilot", fmt(alt && alt.agl, 2, "m")]]));
      break;
    case "airspeed": {
      const dp = sen ? sen.diff_pa : NaN;
      setText("aspd-kv", kv([["Airspeed", airspeedAvailable() ? fmt(alt.airspeed, 1, "m/s") + ` (${(alt.airspeed * 3.6).toFixed(0)} km/h)` : "not available"],
        ["Differential pressure", fmt(dp, 1, "Pa")], ["Sensor healthy", sen ? (sen.airspeed_ok ? "yes" : "no / not fitted") : "—"],
        ["From Δp (ρ = 1.225)", num(dp) && dp > 0 ? fmt(Math.sqrt(2 * dp / 1.225), 1, "m/s") : "—"]]));
      break;
    }
    case "battery":
      setText("batt-kv", kv(b ? [["Voltage", b.v.toFixed(2) + " V"], ["Per cell", b.cell.toFixed(3) + ` V (${b.cells}S)`], ["Charge (approx.)", b.pct.toFixed(0) + " %"],
        ["GCS warning / critical", `${b.warnV.toFixed(2)} / ${b.critV.toFixed(2)} V`], ["Flight controller warning / critical", `${fmt(b.fcWarn, 2)} / ${fmt(b.fcCrit, 2)} V`],
        ["Flight controller flags", (sys.faults & 32 ? "CRITICAL " : "") + (sys.faults & 16 ? "LOW" : "") || "none"], ["Capacity (setting)", S.settings.battery_mah + " mAh"],
        ["Current", num(sys.batt_a) && sys.batt_a >= 0 ? sys.batt_a.toFixed(2) + " A" : "no current sensor"],
        ["Power", num(sys.batt_a) && sys.batt_a >= 0 ? (sys.batt_a * b.v).toFixed(1) + " W" : "—"],
        ["Power saving", sys.psave === 2 ? "ground idle (slowest rates until a mission starts)" : sys.psave ? "ON (slow sensors and telemetry)" : "off"]] : [["Battery", "no data"]]));
      break;
    case "motor":
      setText("motor-kv", kv([["Throttle", out ? (out.throttle * 100).toFixed(1) + " %" : "—"], ["ESC pulse", fmt(out && out.us_esc, 0, "µs")],
        [mi.measured ? "RPM (ESC telemetry)" : "RPM (estimated)", fmt(mi.rpm, 0)], ["Static thrust (estimated)", `${fmt(mi.thrustG, 0)} g (${fmt(mi.thrustN, 2)} N)`],
        ["Motor / prop (settings)", `${S.settings.motor_kv} Kv, ${S.settings.prop_diameter_in}×${S.settings.prop_pitch_in} in`],
        ["ESC current / temp", mi.esc ? `${fmt(mi.esc.current_a, 1)} A / ${fmt(mi.esc.temp_c, 0)} °C` : "no ESC telemetry"]]));
      break;
    case "surfaces":
      setText("d-surfaces", surfaceSVG(out));
      setText("srf-table", `<tr><th>Surface</th><th>Deflection</th><th>Servo pulse</th><th>Meaning</th></tr>` + (out ? [
        ["Left aileron", out.ail_l, out.us_ail_l], ["Right aileron", out.ail_r, out.us_ail_r], ["Elevator", out.elev, out.us_elev], ["Rudder", out.rud, out.us_rud],
      ].map(([n, d, u], i) => `<tr><td>${n}</td><td class="num">${fmt(d, 1)}°</td><td class="num">${u} µs</td><td class="muted">${Math.abs(d) < 0.5 ? "centred" : i === 3 ? (d > 0 ? "trailing edge left → nose left" : "trailing edge right → nose right") : i === 2 ? (d > 0 ? "trailing edge down → nose down" : "trailing edge up → nose up") : d > 0 ? "trailing edge down" : "trailing edge up"}</td></tr>`).join("") : ""));
      break;
    case "rc": {
      setTag("rc-tag", rc ? (rc.rc_ok ? (sys && sys.gcs_manual ? "ground station flying" : "signal") : "no signal") : "no data", rc && rc.rc_ok ? "ok" : "");
      const names = ["1 · roll", "2 · pitch", "3 · throttle", "4 · yaw", "5 · mode (>1700 manual)", "6 · aux"];
      setText("rc-bars", names.map((n, i) => {
        const v = rc ? rc["ch" + (i + 1)] : 1500, p = clamp((v - 1000) / 10, 0, 100);
        return `<div class="rcbar"><span>${n}</span><div class="track"><div class="mid"></div><div class="knob" style="left:${p}%"></div></div><span class="mono">${v}</span></div>`;
      }).join(""));
      break;
    }
    case "gps": {
      setText("gps-kv", kv(gps ? [["Fix / satellites", `${gps.fix} / ${gps.sats}`], ["Latitude", gps.lat.toFixed(6)], ["Longitude", gps.lon.toFixed(6)], ["Altitude MSL", fmt(gps.alt_msl, 1, "m")], ["Ground speed", fmt(gps.gs, 1, "m/s")], ["Track", fmt(gps.track, 0, "°")]] : [["GPS", "not fitted / no data"]]));
      drawMap();
      setText("gps-note", gps ? (S.demo ? "The simulator is simulating a GPS (Simulator panel → Sensors fitted). <b>v1 hardware has no GPS</b>: on the real plane this tab stays empty until one is added." : "GPS data is arriving: position, ground speed and track are shown on every screen.") :
        S.demo ? "No GPS fitted (as in v1). The map shows the <b>simulator's true position</b>, which the real plane cannot know; switch on GPS in the Simulator panel to see what it would add." :
        "No GPS is fitted in v1. Without it the plane knows its attitude and height but not where it is, so <b>ground speed, track and position are unavailable</b> and wind will drift the landing point. This tab fills in automatically when a GPS module is added (GPS message).");
      break;
    }
    case "camera": renderObs(); renderVision(); break;
    case "health": renderHealth(); break;
    case "redundancy": renderRedundancy(); break;
    case "takeoff": renderTakeoff(); break;
    case "nav": renderNavTab(); break;
    case "checklist": renderChecklist(); break;
    case "plan": renderPlan(); break;
    case "link": {
      const L = S.link;
      setText("link-kv", kv([["Link", S.demo ? "demo (in browser)" : L.connected ? esc(L.description) : "not connected"], ["Status", esc(L.status || "—")],
        ["Last frame", L.last_rx_age != null ? L.last_rx_age.toFixed(2) + " s ago" : "—"], ["Lines received", L.lines ?? "—"], ["Damaged frames", L.bad_frames ?? "—"],
        ["Frames sent", L.tx ?? "—"], ["Log file", L.log ? "ground/" + esc(L.log) : "—"]]));
      const expect = { SYS: [2, 4], ATT: [10, 25], ALT: [5, 10], OUT: [5, 10], IMU: [5, 25], RC: [2, 5], SEN: [1, 2] };
      setText("rate-table", `<tr><th>Message</th><th>Rate (Hz)</th><th>Expected radio / USB</th><th>Age</th></tr>` +
        Object.keys({ ...expect, ...(L.rates || {}) }).map((k) => `<tr><td class="mono">${k}</td><td class="num">${fmt((L.rates || {})[k] ?? 0, 1)}</td><td class="num">${expect[k] ? expect[k].join(" / ") : "—"}</td><td class="num">${S.age[k] != null ? S.age[k].toFixed(1) + " s" : "—"}</td></tr>`).join(""));
      renderRadio();
      break;
    }
  }
}

// Take-off speeds, runway, landing gear, last touchdown.
const GEAR_TXT = ["none (hand launch)", "fixed", "UP", "moving", "DOWN, locked", "NOT CONFIRMED"];
function renderTakeoff() {
  const k = msg("TKO");
  if (!k) { setText("tko-kv", kv([["Take-off data", "none yet (needs firmware with the TKO message)"]])); return; }
  setText("tko-kv", kv([
    ["VS stall", `${fmt(k.vs, 1)} m/s`], ["V1 decision", `${fmt(k.v1, 1)} m/s`], ["VR rotate", `${fmt(k.vr, 1)} m/s`], ["V2 climb", `${fmt(k.v2, 1)} m/s`],
    ["Runway needed", `${fmt(k.d_req, 1)} of ${fmt(k.runway, 0)} m ${k.rwy_ok ? "" : "— <b>TOO SHORT</b>"}`],
    ["Acceleration at start", `${fmt(k.accel0, 1)} m/s²`],
    ["Last roll", k.dist > 0 ? `${fmt(k.dist, 1)} m, ${fmt(k.v_roll, 1)} m/s; thrust ${k.a_ratio ? Math.round(k.a_ratio * 100) + " % of the data" : "—"}` : "—"],
  ]));
  const p = (n) => paramValue(n);
  setText("tko-ac", kv([["Mass", fmtP(p("mass_kg"), 3, " kg")], ["Wing area", fmtP(p("wing_area_m2"), 3, " m²")], ["CL max", fmtP(p("cl_max"), 2, "")],
    ["Static thrust", fmtP(p("static_thrust_n"), 1, " N")],
    ["Braking", p("esc_3d") > 0.5 ? (p("brake_mps2") > 0 ? `reverse thrust as needed, up to ${Math.round(p("brake_rev") * 100)} %` : `reverse thrust ${Math.round(p("brake_rev") * 100)} %`) + (p("brake_spoiler_deg") > 0.5 ? " + spoilers" : "") : (p("brake_spoiler_deg") > 0.5 ? "spoilers only (normal ESC)" : "none")], ["Tail wheel", p("tail_dragger") == null ? "—" : (p("tail_dragger") > 0.5 ? "yes" : "no (nose wheel)")]]));
  setText("gear-kv", kv([["Gear", GEAR_TXT[k.gear] || "?"], ["Servo position", k.gear_pos == null || k.gear_pos > 100 ? "no feedback (timed)" : `${k.gear_pos} % down`],
    ["Last touchdown", k.td_vz ? `${fmt(-k.td_vz, 2)} m/s sink` : "—"]]));
  const len = $("#rwy-len"); if (len && document.activeElement !== len && !len.dataset.touched) len.value = k.runway;
}
function fmtP(v, d, unit) { return v == null ? "—" : (+v).toFixed(d) + unit; }
// Which rangefinder: the simulator's choice, else the fitted one (hardware.md)
function rangeName() { return S.demo && sim && sim.opts.rangeType === "tfluna" ? "TF-Luna lidar" : "VL53L1X time of flight"; }
function paramValue(name) { return S.params && S.params[name] ? S.params[name].value : null; }

// Redundant sensors: which one flies, health, cross-checks, compass procedures.
function renderRedundancy() {
  const r = msg("RED");
  if (!r) { setText("red-kv", kv([["Redundancy data", "none yet (needs firmware with the RED message)"]])); return; }
  const okTxt = (v) => v === 1 ? "OK" : v === 2 ? "not fitted" : "FAILED";
  const imuAct = ["NONE", "main (ICM-42688-P)", "BACKUP (ICM-20948)"][r.imu_act] || "?";
  const baroAct = ["NONE", "static barometer", "PITOT barometer (backup)"][r.baro_src] || "?";
  const magAct = ["gyro only", "boom compass", "backup compass (IMU)"][r.mag_act] || "?";
  setText("red-kv", kv([
    ["IMU in use", esc(imuAct)], ["Main / backup IMU", `${okTxt(r.imu1_ok)} / ${okTxt(r.imu2_ok)}`],
    ["Gyro difference", `${fmt(r.gyro_diff, 1)} °/s ${r.imu_dis ? "— <b>DISAGREE</b>" : ""}`],
    ["Altitude from", esc(baroAct)], ["Static / pitot barometer", `${okTxt(r.baro1_ok)} / ${okTxt(r.baro2_ok)}`],
    ["Airspeed from", r.as_src ? "pitot barometer − static barometer" : "differential sensor"],
    ["Heading from", esc(magAct) + (r.mag_act ? ` — ${fmt((r.mag_hdg + 360) % 360, 0)}°` : "")],
    ["Boom / backup compass", `${r.mag1_ok ? "OK" : "—"} (field ×${fmt(r.mag1_n, 2)}) / ${r.mag2_ok ? "OK" : "—"} (×${fmt(r.mag2_n, 2)})`],
    ["Compass heading difference", r.mag1_ok && r.mag2_ok ? `${fmt(r.hdg_diff, 1)}° ${r.mag_dis ? "— <b>DISAGREE</b>" : ""}` : "—"],
  ]));
  const st = ["idle", "turning…", "done", "FAILED"];
  setText("magcal-state", `Compass calibration: <b>${st[r.magcal]}</b>${r.magcal === 1 ? ` — directions covered ${r.magcal_pct}%` : ""}<br>` +
    `Motor test: <b>${["idle", "running…", "done", "stopped"][r.magmot]}</b>${r.magmot === 1 ? ` — ${r.magmot_pct}%` : ""}`);
  const p = $("#magcal-bar"); if (p) p.style.width = (r.magcal === 1 ? r.magcal_pct : r.magcal === 2 ? 100 : 0) + "%";
}

const LINK_TIERS = ["good", "WEAK", "SLIM (essentials only)", "LOST"];
const FTM_REASONS = ["off", "no link", "command pending", "backing off", "fixed setting", "position needed: fast", "position good: slow",
  "overhead: slow", "weak link: little airtime", "power save", "poor quality: more frames", "on the ground: measuring the ring",
  "finding the dongle: fastest", "channel width changing"];
const BW_REASONS = ["20 MHz only (radio_bw 0)", "waiting for a strong link", "strong, clean link", "signal weak", "packets lost",
  "link tier / long range", "FTM worse at 40 MHz", "dongle did not answer", "backing off after a fall-back", "hand-flown: no change"];
const DONGLE_STATES = ["unknown", "measuring the ring", "finding the bearing", "located"];
const RANGE_SRC = ["none", "FTM", "RSSI", "RSSI lower bound"];

function renderRadio() {
  const l = msg("LNK");
  if (!l) { setText("radio-kv", kv([["Radio link", "no LNK message (USB/Wi-Fi link without the dongle, or older firmware)"]])); return; }
  setText("radio-kv", kv([
    ["Link tier", `<b>${esc(LINK_TIERS[l.tier] || "?")}</b>${l.lr ? " — long-range mode" : ""}`],
    ["Signal (median)", l.rssi === 127 ? "—" : `${l.rssi} dBm`], ["Heartbeats lost", `${fmt(l.loss, 0)} %`],
    ["FTM", l.ftm_run ? `${l.frames} frames, ${l.period_ms} ms apart` : "paused"], ["FTM reason", esc(FTM_REASONS[l.reason] || "?")],
    ["Last session", num(l.valid_pct) ? `${fmt(l.valid_pct, 0)} % valid, ±${fmt(l.scatter, 1)} m per frame` : "—"],
    ["Range to dongle", l.range > 0 ? `${fmt(l.range, 1)} m (${esc(RANGE_SRC[l.range_src] || "?")}, ${fmt(l.range_age_ms / 1000, 1)} s ago)` : "—"],
    ["Channel width", `<b>${l.bw || 20} MHz</b>${l.bw_sw ? " (changing)" : ""} — ${esc(BW_REASONS[l.bw_reason] || "?")}`],
    ["Dongle position", `${esc(DONGLE_STATES[l.dl_st] || "?")}` + (l.dl_st === 3 ? ` — ${fmt(Math.hypot(l.dl_n, l.dl_e), 0)} m from the take-off point, ±${fmt(l.dl_sd, 1)} m`
      : l.dl_st === 2 ? ` — ${l.dl_cands} candidates in ${l.dl_clusters} group(s), leading ${fmt(l.dl_lead, 0)} %` : l.dl_r0 > 0 ? ` — ring ${fmt(l.dl_r0, 0)} m` : "")
      + (l.dl_rechecks ? ` · checked ${l.dl_rechecks}×${(l.reach_st | 0) & 4 ? " (checking now)" : ""}` : "")],
  ]));
}

function navHealth() {
  if (!fresh("NAV", 3) && !fresh("PI", 5)) return [];
  const st = navStatus(), cls = (c) => c || "muted";
  return [["Navigation", cls(st.pos.cls), `${st.pos.v} — ${st.pos.s}`], ["Camera VIO", cls(st.vio.cls), `${st.vio.v}${st.vio.feats != null ? ", " + st.vio.feats + " features" : ""}`],
    ["Pi Zero", cls(st.pi.cls), `${st.pi.v} — ${st.pi.s}`]];
}

function linkHealth() {
  const l = msg("LNK"); if (!l) return [];
  const st = navStatus();
  return [["Radio link", l.tier === 0 ? "ok" : l.tier === 1 ? "warn" : "crit", `${LINK_TIERS[l.tier] || "?"}${l.lr ? " (long range)" : ""}, ${l.rssi === 127 ? "—" : l.rssi + " dBm"}, ${l.bw || 20} MHz`],
    ["Ground station position", st.dl.cls || "muted", `${st.dl.v} — ${st.dl.s}`]];
}

function redundancyHealth() {
  const r = msg("RED"); if (!r) return [];
  const row = (name, v, okLabel) => [name, v === 1 ? "ok" : v === 2 ? "" : "warn", v === 1 ? okLabel : v === 2 ? "not fitted" : "FAILED"];
  return [row("Backup IMU", r.imu2_ok, r.imu_act === 2 ? "IN USE" : "standing by"), row("Pitot barometer", r.baro2_ok, "OK"),
    ["Compass", r.mag_act ? "ok" : (r.mag1_ok || r.mag2_ok) ? "warn" : "", r.mag_act ? (r.mag_act === 1 ? "boom" : "backup") : (r.mag1_ok || r.mag2_ok) ? "not calibrated / disagree" : "none"]];
}

function renderHealth() {
  const sen = msg("SEN"), sys = msg("SYS"), rc = msg("RC"), b = battInfo();
  const h = [
    ["Telemetry link", S.link.connected || S.demo ? (S.link.last_rx_age < 1 ? "ok" : "crit") : "", S.link.connected || S.demo ? `${fmt(S.link.last_rx_age, 1)} s` : "not connected"],
    ["IMU", sen ? (sen.imu_ok ? "ok" : "crit") : "", sen ? (sen.imu_ok ? "OK" : "FAILED") : "—"],
    ["Barometer", sen ? (sen.baro_ok ? "ok" : "warn") : "", sen ? (sen.baro_ok ? "OK" : "fault / missing") : "—"],
    ["Rangefinder", sen ? (sen.range_ok ? "ok" : "") : "", sen ? (sen.range_ok ? "OK" : "not fitted") : "—"],
    ["Airspeed", sen ? (sen.airspeed_ok ? "ok" : "") : "", sen ? (sen.airspeed_ok ? "OK" : "not fitted") : "—"],
    ["Battery", b ? (b.level === "ok" ? "ok" : b.level) : "", b ? b.v.toFixed(2) + " V" : "—"],
    ["RC / GCS control", rc ? (rc.rc_ok ? "ok" : "") : "", rc ? (rc.rc_ok ? (sys && sys.gcs_manual ? "GCS flying" : "signal") : "none") : "—"],
    ["Calibrated", sys ? (sys.calibrated ? "ok" : "warn") : "", sys ? (sys.calibrated ? "yes" : "NO") : "—"],
    ["GPS", fresh("GPS", 3) ? "ok" : "", fresh("GPS", 3) ? "fix" : "not fitted"],
    ...redundancyHealth(),
    ...linkHealth(),
    ...navHealth(),
    ["Flight computer load", sys && num(sys.cpu_pct) ? (sys.cpu_pct < 60 ? "ok" : "warn") : "", sys && num(sys.cpu_pct) ? sys.cpu_pct.toFixed(0) + " % of each 5 ms cycle" : "n/a"],
    ["Camera", S.camera.status === "streaming" ? "ok" : "", esc(S.camera.status || "off")],
  ];
  setText("health", h.map(([n, c, t]) => `<div class="h ${c}"><b>${n}</b><span class="muted">${t}</span></div>`).join(""));
  setText("fault-table", `<tr><th>Bit</th><th>Flag</th><th>Meaning</th><th>State</th></tr>` + FAULTS.map(([n, t], i) => {
    const on = sys && sys.faults & (1 << i);
    return `<tr class="${on ? "active" : ""}"><td class="num">${i}</td><td class="mono">${n}</td><td>${t}</td><td>${on ? "ACTIVE" : "—"}</td></tr>`;
  }).join(""));
}

function drawMap() {
  const cv = $("#map"), c = setupCanvas(cv); if (!c) return;
  const { ctx, w, h } = c;
  ctx.clearRect(0, 0, w, h);
  if (S.demo && sim && !mapTrack.length) { drawTruthMap(ctx, w, h); return; }
  if (!mapTrack.length) { ctx.fillStyle = cssVar("--muted"); ctx.font = "13px " + cssVar("--sans"); ctx.textAlign = "center"; ctx.fillText("No GPS position yet", w / 2, h / 2); return; }
  let r = 30; for (const [n, e] of mapTrack) r = Math.max(r, Math.abs(n) * 1.15, Math.abs(e) * 1.15);
  const ax = mapAxes(ctx.canvas, w, h, r), { sc, X, Y } = ax, st = mapGrid(ctx, w, h, ax);
  ctx.font = "11px " + cssVar("--mono"); ctx.fillStyle = cssVar("--muted");
  ctx.fillText(`grid ${st} m · N up`, 6, 14);
  paintRunway(ctx, X, Y, takeoffHeading(mapTrack));
  ctx.strokeStyle = COLORS.a; ctx.lineWidth = 2; ctx.beginPath();
  mapTrack.forEach(([n, e], i) => (i ? ctx.lineTo(X(e), Y(n)) : ctx.moveTo(X(e), Y(n)))); ctx.stroke();
  ctx.fillStyle = COLORS.c; ctx.beginPath(); ctx.arc(X(0), Y(0), 5, 0, 7); ctx.fill();
  const [n, e] = mapTrack[mapTrack.length - 1], g = msg("GPS");
  ctx.save(); ctx.translate(X(e), Y(n)); ctx.rotate((g ? g.track : 0) * Math.PI / 180);
  ctx.fillStyle = "#ffd33d"; ctx.beginPath(); ctx.moveTo(0, -10); ctx.lineTo(7, 8); ctx.lineTo(0, 4); ctx.lineTo(-7, 8); ctx.closePath(); ctx.fill(); ctx.restore();
}
// Simulator only: the true track (the real plane cannot know this without GPS)
function drawTruthMap(ctx, w, h) {
  const tr = sim.track, t = sim.truth();
  let r = 60; for (const [n, e] of tr) r = Math.max(r, Math.abs(n) * 1.15, Math.abs(e) * 1.15);
  const ax = mapAxes(ctx.canvas, w, h, r), { sc, X, Y } = ax, og = sim.origin || [0, 0];
  drawFieldMap(ctx, X, Y, sc, 0, 0, 0.9);
  const st = mapGrid(ctx, w, h, ax);
  ctx.fillStyle = cssVar("--muted"); ctx.font = "11px " + cssVar("--mono");
  ctx.fillText(`SIMULATOR TRUTH (no GPS on the plane) · grid ${st} m · north up`, 6, 14);
  paintRunway(ctx, X, Y);
  ctx.strokeStyle = COLORS.a; ctx.lineWidth = 2; ctx.setLineDash([4, 3]); ctx.beginPath();
  tr.forEach(([n, e], i) => (i ? ctx.lineTo(X(e + og[1]), Y(n + og[0])) : ctx.moveTo(X(e + og[1]), Y(n + og[0])))); ctx.stroke(); ctx.setLineDash([]);
  ctx.fillStyle = "#ffd33d"; ctx.save(); ctx.translate(X(t.pos[1]), Y(t.pos[0])); ctx.rotate(t.yaw * Math.PI / 180);
  ctx.beginPath(); ctx.moveTo(0, -10); ctx.lineTo(7, 8); ctx.lineTo(0, 4); ctx.lineTo(-7, 8); ctx.closePath(); ctx.fill(); ctx.restore();
  ctx.fillStyle = COLORS.c; ctx.fillRect(X(0) - 3, Y(0) - 3, 6, 6);
}
const mapTrack = []; let mapOrigin = null, mapLastT = 0;
function updateTrack() {
  const g = fresh("GPS", 3) ? msg("GPS") : null; if (!g || g.fix < 2) return;
  if (!mapOrigin) mapOrigin = [g.lat, g.lon];
  if (g.t_ms === mapLastT) return; mapLastT = g.t_ms;
  const n = (g.lat - mapOrigin[0]) * 111320, e = (g.lon - mapOrigin[1]) * 111320 * Math.cos(mapOrigin[0] * Math.PI / 180);
  const last = mapTrack[mapTrack.length - 1];
  if (!last || Math.hypot(n - last[0], e - last[1]) > 1) mapTrack.push([n, e]);
  if (mapTrack.length > 3000) mapTrack.shift();
}

// ---- obstacle detections ---------------------------------------------------
const detections = [];
function updateDetections() {
  const mine = obstDetections();                         // this computer's own detector (obstaclework.js)
  if (mine) { detections.length = 0; detections.push(...mine); VIS.obsAge = OBST.age; return; }
  const o = fresh("OBS", 1.5) ? msg("OBS") : null;       // or one elsewhere that sends OBS messages
  const t = now();
  if (o && !detections.some((d) => d.t_ms === o.t_ms && d.cls === o.cls && d.bearing === o.bearing)) { detections.push({ ...o, seen: t }); VIS.obsAge = Math.max(0, planeClock() - o.t_ms); }   // camera to answer
  // keep only the latest batch (one detection per object), dropping old frames
  const newest = detections.reduce((m, d) => Math.max(m, d.t_ms), 0);
  for (let i = detections.length - 1; i >= 0; i--) {
    if (detections[i].t_ms < newest - 250 || detections[i].seen < t - 1.5) detections.splice(i, 1);
  }
}
function renderObs() {
  const t0 = performance.now(), plans = currentPlans(); VIS.plan = 0.8 * (VIS.plan || 0) + 0.2 * (performance.now() - t0);
  S.plans = plans; const on = obstOn(), kind = obstKind();
  setTag("obs-tag", on ? (kind === "network" ? "neural network" : S.demo ? "simulator's own list" : "OBS messages") : kind === "off" ? "switched off" : { loading: "network loading", failed: "network failed" }[OBST.state] || "in flight only", on ? "ok" : OBST.state === "failed" && kind === "network" ? "warn" : "");
  setText("obs-table", `<tr><th>Object</th><th>Distance</th><th>Bearing</th><th>Top vs plane</th><th>Impact in</th><th>Plan</th></tr>` + (plans.length ? plans.map((p) => {
    const d = p.det, cls = p.urgency === "critical" || p.urgency === "now" ? "crit" : p.onCourse ? "warn" : "muted";
    return `<tr><td>${esc(d.cls)} <span class="muted">${(d.conf * 100).toFixed(0)}%</span></td><td class="num">${d.dist_m.toFixed(0)} m</td>
      <td class="num">${d.bearing > 0 ? "R" : "L"} ${Math.abs(d.bearing).toFixed(0)}°</td><td class="num">${p.topRel >= 0 ? "+" : ""}${p.topRel.toFixed(0)} m</td>
      <td class="num">${p.onCourse ? p.tHit.toFixed(1) + " s" : "—"}</td><td class="${cls}">${esc(planText(p))}</td></tr>`;
  }).join("") : `<tr><td colspan="6" class="muted">nothing detected</td></tr>`));
  const top = plans[0];
  setText("cam-detect-s", top ? `<span class="tag ${top.onCourse ? "warn" : ""}">${top.onCourse ? "⚠ " : ""}${esc(top.det.cls)} ${top.det.dist_m.toFixed(0)} m: ${esc(planText(top))}</span>` : "");
  const autoBox = $("#av-auto"); if (autoBox && autoBox.checked !== autoOn()) autoBox.checked = autoOn();
  drawPlanView(top);
  autoAvoid(plans);
  seenStep();
}

// Side and top views of the most urgent plan: the obstacle and the three manoeuvres.
function drawPlanView(p) {
  const cv = $("#plan-view"); if (!cv || cv.offsetParent === null) return;
  const c = setupCanvas(cv); if (!c) return;
  const { ctx, w, h } = c; ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = cssVar("--muted"); ctx.font = "12px " + cssVar("--sans");
  if (!p || !p.onCourse) { ctx.fillText(p ? "Nearest obstacle is not on the flight path." : "No obstacle ahead.", 10, 20); setText("plan-note", ""); return; }
  const caps = planCaps(), D2R = Math.PI / 180, g = 9.81, V = p.V;
  const range = Math.max(30, p.x + 25), sx = (w / 2 - 20) / range;
  // top view (left half): plane at the bottom, going up
  const T = (x, y) => [w / 4 + y * sx, h - 14 - x * sx * (h - 30) / (w / 2 - 20)];
  const yScale = (h - 30) / range;
  const TV = (x, y) => [w / 4 + y * yScale, h - 14 - x * yScale];
  ctx.strokeStyle = cssVar("--line"); ctx.strokeRect(4, 4, w / 2 - 8, h - 8);
  ctx.fillText("top view", 10, 18);
  const [ox, oy] = TV(p.x, p.y); ctx.fillStyle = "#3fb950"; ctx.beginPath(); ctx.arc(ox, oy, Math.max(3, p.r * yScale), 0, 7); ctx.fill();
  const cols = { climb: COLORS.c, left: COLORS.a, right: COLORS.b };
  for (const kind of ["left", "right", "none"]) {
    let x = 0, y = 0, psi = 0, phi = 0, t = 0; const side = kind === "left" ? -1 : kind === "right" ? 1 : 0;
    ctx.strokeStyle = kind === "none" ? "#e5484d" : cols[kind]; ctx.setLineDash(kind === "none" ? [4, 3] : []); ctx.lineWidth = 2; ctx.beginPath();
    let pt = TV(0, 0); ctx.moveTo(pt[0], pt[1]);
    while (x < p.x + 15 && t < 20) {
      if (side && t > caps.latency_s) {
        const want = Math.abs(psi) < caps.turn_deg * D2R ? caps.bank_deg * D2R : 0;
        phi += Math.max(-caps.roll_rate * D2R * 0.05, Math.min(caps.roll_rate * D2R * 0.05, want - phi));
        psi += side * g * Math.tan(phi) / V * 0.05;
      }
      x += V * Math.cos(psi) * 0.05; y += V * Math.sin(psi) * 0.05; t += 0.05;
      pt = TV(x, y); ctx.lineTo(pt[0], pt[1]);
    }
    ctx.stroke(); ctx.setLineDash([]);
  }
  // side view (right half): height vs distance
  ctx.strokeStyle = cssVar("--line"); ctx.strokeRect(w / 2 + 4, 4, w / 2 - 8, h - 8);
  ctx.fillStyle = cssVar("--muted"); ctx.fillText("side view", w / 2 + 10, 18);
  const hMax = Math.max(15, p.topRel + caps.climb_m + 5), groundRel = -(msg("ALT") ? msg("ALT").agl : 8);
  const SV = (x, z) => [w / 2 + 14 + x / range * (w / 2 - 28), h - 14 - (z - groundRel) / (hMax - groundRel) * (h - 34)];
  ctx.strokeStyle = "#7a4f2a"; ctx.beginPath(); let a = SV(0, groundRel), b = SV(range, groundRel); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
  a = SV(p.x, groundRel); b = SV(p.x, p.topRel); ctx.strokeStyle = "#3fb950"; ctx.lineWidth = Math.max(4, p.r * 2 / range * (w / 2 - 28)); ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
  ctx.lineWidth = 2;
  for (const kind of ["climb", "none"]) {
    let x = 0, z = 0, vz = 0, t = 0; ctx.strokeStyle = kind === "none" ? "#e5484d" : cols.climb; ctx.setLineDash(kind === "none" ? [4, 3] : []); ctx.beginPath();
    let pt = SV(0, 0); ctx.moveTo(pt[0], pt[1]);
    while (x < range && t < 20) {
      if (kind === "climb" && t > caps.latency_s) vz += ((z < caps.climb_m ? caps.climb_rate : 0) - vz) * Math.min(1, 0.05 / caps.pitch_lag);
      x += V * 0.05; z += vz * 0.05; t += 0.05; pt = SV(x, z); ctx.lineTo(pt[0], pt[1]);
    }
    ctx.stroke(); ctx.setLineDash([]);
  }
  ctx.font = "11px " + cssVar("--sans");
  [["climb", cols.climb], ["left", cols.left], ["right", cols.right], ["no action", "#e5484d"]].forEach(([n, c2], i) => { ctx.fillStyle = c2; ctx.fillText(n, w / 2 + 14 + i * 62, h - 2); });
  setText("plan-note", p.options.map((o) => `<b>${o.kind}</b>: ${o.ok ? `clears, ${o.margin.toFixed(1)} s to spare` : "does not clear"}`).join(" · ") +
    ` — speed ${V.toFixed(1)} m/s, delay ${caps.latency_s} s, climb ${caps.climb_rate} m/s up to +${caps.climb_m} m, turns at ${caps.bank_deg}° bank.`);
}

// ===========================================================================
// Camera view
// ===========================================================================
function renderCamera() {
  const cam = S.camera || {};
  const streaming = cam.status === "streaming";
  for (const box of $$("[data-camview]")) {
    if (S.demo && !inView(box)) continue;
    if (S.demo) {
      let cv = box.querySelector("canvas.demo");
      if (!cv) { box.innerHTML = ""; cv = document.createElement("canvas"); cv.className = "demo"; cv.width = 640; cv.height = 360; box.appendChild(cv); }
      const t0 = performance.now(); drawDemoCamera(cv); VIS.draw = 0.9 * (VIS.draw || 0) + 0.1 * (performance.now() - t0);
    } else if (S.backend && streaming && cam.codec === "h264") {
      if (!box.querySelector("canvas.h264"))
        box.innerHTML = `<canvas class="h264" width="640" height="360"></canvas><canvas class="overlay" width="640" height="360"></canvas>`;
      H264VIEW.attach(box.querySelector("canvas.h264"));   // (re)connects if the stream dropped
    } else if (S.backend && streaming) {
      if (!box.querySelector("img")) box.innerHTML = `<img src="camera/stream" alt="camera"><canvas class="overlay" width="640" height="360"></canvas>`;
    } else {
      const txt = !S.backend ? "Camera needs the ground-station program." : cam.status && cam.status !== "off" ? esc(cam.status) : "Camera off. Set its address in Settings, then Start camera (Developer → Camera).";
      if (!box.querySelector(".camnone") || box.querySelector(".camnone").innerHTML !== txt) box.innerHTML = `<div class="camnone">${txt}</div>`;
    }
    let rd = box.querySelector(".recdot");
    if (cam.recording && !rd) { rd = document.createElement("div"); put(rd, "className", "recdot"); box.appendChild(rd); }
    if (rd) { if (cam.recording) put(rd, "textContent", `● REC ${cam.recording.seconds.toFixed(0)} s`); else rd.remove(); }
    const ov = box.querySelector("canvas.overlay");
    if (ov) drawDetections(ov.getContext("2d"), ov.width, ov.height);
  }
  if (!(S.backend && streaming && cam.codec === "h264")) H264VIEW.stop();
  const tag = S.demo ? "demo picture" : cam.status === "streaming" ? `${fmt(cam.fps, 0)} fps${cam.live ? " " + (cam.live.codec === "h264" ? "H.264" : "MJPEG") + "/" + (cam.live.transport || "").toUpperCase() : ""}` : cam.status || "off";
  setTag("cam-tag", tag, streaming ? "ok" : ""); setTag("cam-tag-s", tag, streaming ? "ok" : "");
  const rec = !!cam.recording;
  for (const id of ["btn-rec", "btn-rec2"]) { const b = document.getElementById(id); if (b) { put(b, "textContent", rec ? "⏹ Stop recording" : "⏺ Record"); put(b, "className", rec ? "danger" : ""); } }
  const lv = cam.live && cam.status === "streaming" ? cam.live : null;
  const liveTxt = lv ? ` · ${lv.codec === "h264" ? "H.264" : "MJPEG"} over ${(lv.transport || "?").toUpperCase()}: ${fmt(lv.kbps, 0)} kbit/s, ${fmt(cam.fps, 0)} fps, ${lv.lost} frames lost, jitter ${fmt(lv.jitter_ms, 0)} ms${H264VIEW.note ? " · " + esc(H264VIEW.note) : ""}` : "";
  setText("cam-info", S.demo ? "Demo: synthetic picture drawn from the simulated attitude." : `Status: ${esc(cam.status || "off")}${liveTxt} · photos this session: ${cam.photos ?? 0}${cam.ffmpeg === false ? " · ffmpeg not found: videos stay as .mjpeg / .h264 (VLC plays them)" : ""}`);
}

// H.264 live video (Pi program, live_codec h264): the ground station sends
// one access unit per WebSocket message, starting at a key frame; the
// browser's own decoder (WebCodecs) turns them into pictures. One decoder feeds
// every H.264 canvas on the page. Where the computer has both a video chip and
// a software decoder, both are timed and the quicker one is used (placer.js);
// a change is only possible at a key frame.
const H264VIEW = {
  ws: null, dec: null, canvases: new Set(), note: "", waitKey: true, ts: 0,
  place: new Placer({ deadline: 50, every: 50, retry: 300 }), ways: null, way: null, t0: new Map(), took: [], shown: -1, ms: null,
  // Which of the two there are, once per stream
  async look(codec) {
    this.ways = []; this.place.ways = []; this.place.cur = null;
    for (const [id, proc, hardwareAcceleration] of [["chip", "video chip", "prefer-hardware"], ["cpu", "CPU", "prefer-software"]]) {
      try { if ((await VideoDecoder.isConfigSupported({ codec, optimizeForLatency: true, hardwareAcceleration })).supported) this.place.add(id, proc); } catch (e) { /* not this one */ }
    }
  },
  mid() { const v = this.took.slice().sort((a, b) => a - b); return v.length ? v[v.length >> 1] : null; },
  // A key frame comes: the pictures since the last one say how quick this way is
  next() {
    const m = this.mid(); if (this.way && this.took.length >= 5) this.place.note(this.way, m, now(), 1, this.took.reduce((a, b) => a + b, 0));
    this.took = []; return this.place.ways.length ? this.place.pick(now()) : null;
  },
  attach(cv) {
    this.canvases.add(cv);
    if (this.ws) return;
    if (typeof VideoDecoder === "undefined") { this.note = "this browser cannot decode H.264 (no WebCodecs): use Chrome, Edge or Safari 16.4+, or live_codec mjpeg"; return; }
    this.note = "";
    this.ws = new WebSocket((location.protocol === "https:" ? "wss://" : "ws://") + location.host + "/camera/h264");
    this.ws.binaryType = "arraybuffer";
    this.ws.onmessage = (e) => this.feed(new Uint8Array(e.data));
    this.ws.onclose = () => { this.ws = null; if (this.dec && this.dec.state !== "closed") this.dec.close(); this.dec = null; this.ways = null; this.way = null; this.ms = null; this.t0.clear(); };
  },
  stop() {
    this.canvases.clear();
    if (this.ws) this.ws.close();
  },
  // NAL unit types and the SPS (for the codec string) of an Annex-B access unit
  scan(au) {
    const types = []; let sps = null;
    for (let i = 0; i + 3 < au.length; i++) {
      if (au[i] === 0 && au[i + 1] === 0 && au[i + 2] === 1) {
        const t = au[i + 3] & 31; types.push(t);
        if (t === 7 && i + 6 < au.length) sps = au.subarray(i + 4, i + 7);
        i += 2;
      }
    }
    return { types, sps };
  },
  feed(au) {
    const { types, sps } = this.scan(au), key = types.includes(5);
    let to = this.way;
    if (key && sps && this.dec && this.dec.state !== "closed") {
      to = this.next();
      if (to !== this.way) { const old = this.dec; this.dec = null; old.flush().then(() => old.close(), () => {}); }   // what it still holds is shown first
    }
    if (!this.dec || this.dec.state === "closed") {
      if (!sps) return;     // wait for a key frame with its SPS
      if (this.dec && this.way) { const w = this.place.way(this.way); if (w && !w.n && !this.took.length) this.place.remove(this.way); else this.place.failed(this.way, now()); to = this.place.pick(now()); }
      const hex = (b) => b.toString(16).padStart(2, "0");
      const codec = `avc1.${hex(sps[0])}${hex(sps[1])}${hex(sps[2])}`;
      if (!this.ways) this.look(codec);
      this.way = to; this.took = [];
      const dec = this.dec = new VideoDecoder({
        output: (frame) => {
          const t = this.t0.get(frame.timestamp); this.t0.delete(frame.timestamp);
          if (t && dec === this.dec) { const ms = performance.now() - t; this.took.push(ms); if (this.took.length > 200) this.took.shift(); this.ms = this.ms == null ? ms : 0.9 * this.ms + 0.1 * ms; }
          if (frame.timestamp <= this.shown) { frame.close(); return; }     // the decoder before this one, late
          this.shown = frame.timestamp; this.note = "";
          for (const cv of this.canvases) { if (cv.width !== frame.displayWidth) { cv.width = frame.displayWidth; cv.height = frame.displayHeight; } cv.getContext("2d").drawImage(frame, 0, 0); } frame.close();
        },
        error: (e) => { if (dec !== this.dec) return; this.note = "H.264 decoder: " + e.message; this.waitKey = true; },
      });
      // No description: the decoder expects Annex B (start codes), as sent.
      this.dec.configure({ codec, optimizeForLatency: true, hardwareAcceleration: to === "chip" ? "prefer-hardware" : to === "cpu" ? "prefer-software" : "no-preference" });
      this.waitKey = true;
    }
    if (this.waitKey && !key) return;
    this.waitKey = false;
    if (this.dec.decodeQueueSize > 10) { this.waitKey = true; return; }   // falling behind: skip to the next key frame
    this.ts += 50000; this.t0.set(this.ts, performance.now()); if (this.t0.size > 60) this.t0.delete(this.t0.keys().next().value);
    try { this.dec.decode(new EncodedVideoChunk({ type: key ? "key" : "delta", timestamp: this.ts, data: au })); }
    catch (e) { this.note = "H.264 decoder: " + e.message; this.waitKey = true; }
  },
};
// Detection box on the picture: bearing / angles -> pixels, accounting for
// the plane's bank and pitch (camera fixed along the nose, wide angle).
function projectAngles(bearingDeg, elevDeg, rollDeg, pitchDeg, w, h, hfov) {
  const D2R = Math.PI / 180, f = (w / 2) / Math.tan(hfov / 2 * D2R);
  const b = bearingDeg * D2R, e = elevDeg * D2R;
  let v = [Math.cos(e) * Math.cos(b), Math.cos(e) * Math.sin(b), -Math.sin(e)];   // heading-horizon frame
  const th = pitchDeg * D2R, ph = rollDeg * D2R;
  v = [v[0] * Math.cos(th) - v[2] * Math.sin(th), v[1], v[0] * Math.sin(th) + v[2] * Math.cos(th)];  // undo pitch
  v = [v[0], v[1] * Math.cos(ph) + v[2] * Math.sin(ph), -v[1] * Math.sin(ph) + v[2] * Math.cos(ph)]; // undo roll
  if (v[0] < 0.05) return null;
  return [w / 2 + f * v[1] / v[0], h / 2 + f * v[2] / v[0], f / v[0]];
}
function drawDetections(ctx, w, h) {
  const att = msg("ATT"), hfov = +S.settings.camera_hfov || 90;
  const roll = att ? att.roll : 0, pitch = att ? att.pitch : 0;
  if (!ctx.canvas.classList.contains("demo")) ctx.clearRect(0, 0, w, h);
  const list = detections.slice().sort((p, q) => p.dist_m - q.dist_m);
  list.forEach((d, i) => {
    const c = projectAngles(d.bearing, d.elev, roll, pitch, w, h, hfov);
    if (c) {
      const half = Math.tan((d.width || 4) / 2 * Math.PI / 180) * c[2];
      const top = projectAngles(d.bearing, d.top != null ? d.top : d.elev + 5, roll, pitch, w, h, hfov);
      const hh = top ? Math.max(8, Math.abs(c[1] - top[1]) * 2) : 20;
      ctx.strokeStyle = "#ffd33d"; ctx.lineWidth = 2;
      ctx.strokeRect(c[0] - Math.max(4, half), c[1] - hh / 2, Math.max(8, 2 * half), hh);
    }
    const lab = `${d.cls} ${(d.conf * 100).toFixed(0)}% ${d.dist_m.toFixed(0)} m ${d.bearing > 0 ? "R" : "L"}${Math.abs(d.bearing).toFixed(0)}°`;
    ctx.font = "bold 11px monospace";
    ctx.fillStyle = "rgba(0,0,0,.6)"; ctx.fillRect(4, 4 + i * 15, ctx.measureText(lab).width + 8, 14);
    ctx.fillStyle = "#ffd33d"; ctx.fillText(lab, 8, 15 + i * 15);
  });
}

// Simulated camera (simulator only): what a forward camera on the plane would
// see, drawn from the simulator's true position: sky, ground grid, runway,
// trees and buildings, in perspective.
function hull(pts) {
  pts = pts.slice().sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  const cr = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const lo = [], up = [];
  for (const p of pts) { while (lo.length >= 2 && cr(lo[lo.length - 2], lo[lo.length - 1], p) <= 0) lo.pop(); lo.push(p); }
  for (const p of pts.reverse()) { while (up.length >= 2 && cr(up[up.length - 2], up[up.length - 1], p) <= 0) up.pop(); up.push(p); }
  return lo.slice(0, -1).concat(up.slice(0, -1));
}
// hdg: runway direction (rad from north), taken from the start of the take-off roll on the live map
function paintRunway(ctx, X, Y, hdg = 0) {
  const c = Math.cos(hdg), sn = Math.sin(hdg), rot = ([n, e]) => [n * c - e * sn, n * sn + e * c];
  for (const r of RUNWAY.paint()) { ctx.fillStyle = r.fill; ctx.beginPath(); r.pts.map(rot).forEach(([n, e], i) => (i ? ctx.lineTo(X(e), Y(n)) : ctx.moveTo(X(e), Y(n)))); ctx.closePath(); ctx.fill(); }
}
function takeoffHeading(track) {
  for (const [n, e] of track) if (Math.hypot(n, e) > 15) return Math.atan2(e, n);
  return 0;
}
// Runway: north from the take-off point (the arming position and heading), asphalt with a dashed
// centre line and threshold bars at both ends.
const RUNWAY = {
  get now() { return (S.demo && sim && sim.field && sim.field.strip) || { n0: -0.65, n1: Math.max((msg("TKO") || {}).runway || 0, 10) - 0.65, half: 1.5 }; },
  get n0() { return this.now.n0; }, get n1() { return this.now.n1; }, get half() { return this.now.half; },
  paint() {
    const { n0, n1, half } = this, out = [{ fill: "#5d5f61", pts: [[n0, -half], [n1, -half], [n1, half], [n0, half]] }];
    if (half < 3.5) return out;                              // a paved path: no paint
    for (let n = n0 + 12; n < n1 - 12; n += 9) out.push({ fill: "#e8e8e8", pts: [[n, -0.15], [n + 4.5, -0.15], [n + 4.5, 0.15], [n, 0.15]] });
    for (const [a, b] of [[n0 + 2, n0 + 8], [n1 - 8, n1 - 2]])
      for (let e = -half + 0.6; e < half - 0.5; e += 0.9) out.push({ fill: "#e8e8e8", pts: [[a, e], [b, e], [b, e + 0.45], [a, e + 0.45]] });
    for (const s of [-1, 1]) out.push({ fill: "#d8d8d8", pts: [[n0, s * (half - 0.2)], [n1, s * (half - 0.2)], [n1, s * half], [n0, s * half]] });
    return out;
  },
};
// The simulated field in perspective, far things first: ground in tiles (with
// its hills), roads, water, crops, the runway, then what stands on it.
const camAt = () => [sim.ac.pos[0], sim.ac.pos[1], sim.ac.pos[2] - 0.1];   // the camera, 0.1 m above the centre of gravity (camsim.js has it there too)
function drawSimWorld(ctx, w, h, f, P) {
  const F = sim.field, q = sim.ac.q, pos = camAt(), list = [], cam = FDM.qRot(q, [1, 0, 0]), hilly = !!F.h;
  const H = (n, e) => F.height(n, e);
  // A flat polygon on the ground, cut just in front of the camera. (Standing,
  // the camera is 0.2 m up: cut at 0.3 m the runway ended in front of it, like
  // its near edge.)
  const NEAR = 0.03;
  const poly = (pts, fill, lift = 0) => {
    const c = pts.map(([n, e, z]) => FDM.qRotT(q, [n - pos[0], e - pos[1], -(z ?? H(n, e)) - lift - pos[2]])), out = [];
    for (let i = 0; i < c.length; i++) {
      const a = c[i], b = c[(i + 1) % c.length], ina = a[0] >= NEAR, inb = b[0] >= NEAR;
      if (ina) out.push(a);
      if (ina !== inb) { const t = (NEAR - a[0]) / (b[0] - a[0]); out.push([NEAR, a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2])]); }
    }
    if (out.length < 3) return;
    ctx.fillStyle = fill; ctx.beginPath(); out.forEach((p, i) => { const x = w / 2 + f * p[1] / p[0], y = h / 2 + f * p[2] / p[0]; i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); }); ctx.closePath(); ctx.fill();
  };
  const ahead = (n, e, r) => { const dn = n - pos[0], de = e - pos[1], d = Math.hypot(dn, de); return d < r + 15 || (dn * cam[0] + de * cam[1]) > d * 0.3 - r; };
  const S0 = 20, REACH = hilly ? 260 : 200, cn = Math.round(pos[0] / S0) * S0, ce = Math.round(pos[1] / S0) * S0;
  for (let i = -REACH; i <= REACH; i += S0) for (let j = -REACH; j <= REACH; j += S0) {
    const n = cn + i, e = ce + j; if (!ahead(n, e, S0)) continue;
    if (Math.abs(i) > 120 || Math.abs(j) > 120) {            // further out one tile for four
      if (((n / S0) & 1) || ((e / S0) & 1)) continue;
      const m = n + 10, k = e + 10, g = F.slope(m, k), light = 1 + 1.3 * (0.6 * g.n - 0.8 * g.e), c = (v) => Math.round(Math.max(0, Math.min(255, v * light)));
      list.push([Math.hypot(m - pos[0], k - pos[1]) + 28, () => poly([[m - 20.6, k - 20.6], [m + 20.6, k - 20.6], [m + 20.6, k + 20.6], [m - 20.6, k + 20.6]], `rgb(${c(104)},${c(142)},${c(78)})`)]);
      continue;
    }
    const g = F.slope(n, e), light = 1 + 1.3 * (0.6 * g.n - 0.8 * g.e) + ((((n / S0) ^ (e / S0)) & 1) ? 0.03 : -0.03), c = (v) => Math.round(Math.max(0, Math.min(255, v * light)));
    list.push([Math.hypot(n - pos[0], e - pos[1]) + 14, () => poly([[n - 10.3, e - 10.3], [n + 10.3, e - 10.3], [n + 10.3, e + 10.3], [n - 10.3, e + 10.3]], `rgb(${c(104)},${c(142)},${c(78)})`)]);
  }
  for (const p of F.patches) {
    if (Math.hypot(p.n - pos[0], p.e - pos[1]) > 420) continue;
    const co = Math.cos(p.rot || 0), si = Math.sin(p.rot || 0), at = (x, y) => [p.n + x * co - y * si, p.e + x * si + y * co];
    if (p.kind === "pond") { const pts = Array.from({ length: 20 }, (_, i) => at(p.rn * Math.cos(i * 0.314), p.re * Math.sin(i * 0.314))); list.push([Math.max(0, Math.hypot(p.n - pos[0], p.e - pos[1]) - p.rn), () => poly(pts.map((q) => [q[0], q[1], (p.z || 0) + 0.05]), "#4d7fa8")]); continue; }
    const k = 4, col = p.shade > 8 ? "#c9b458" : p.shade > -4 ? "#7fa04a" : "#8a6a45";
    for (let a = 0; a < k; a++) for (let b = 0; b < k; b++) { const x0 = -p.rn + 2 * p.rn * a / k, x1 = x0 + 2 * p.rn / k, y0 = -p.re + 2 * p.re * b / k, y1 = y0 + 2 * p.re / k, m = at((x0 + x1) / 2, (y0 + y1) / 2); if (!ahead(m[0], m[1], p.rn / 2)) continue; list.push([Math.hypot(m[0] - pos[0], m[1] - pos[1]) - 1, () => poly([at(x0, y0), at(x1, y0), at(x1, y1), at(x0, y1)], col, 0.04)]); }
  }
  for (const r of F.roads) {
    const L = Math.hypot(r.n2 - r.n1, r.e2 - r.e1), k = Math.max(1, Math.ceil(L / 25)), un = (r.n2 - r.n1) / L, ue = (r.e2 - r.e1) / L;
    for (let i = 0; i < k; i++) { const a = L * i / k, b = L * (i + 1) / k, n = r.n1 + un * (a + b) / 2, e = r.e1 + ue * (a + b) / 2, d = Math.hypot(n - pos[0], e - pos[1]); if (d > 330 || !ahead(n, e, 15)) continue; const c = (s, y) => [r.n1 + un * s - ue * y, r.e1 + ue * s + un * y]; list.push([d - 2, () => poly([c(a, -r.w / 2), c(b, -r.w / 2), c(b, r.w / 2), c(a, r.w / 2)], r.kind === "road" ? "#6b6d70" : "#b7a078", 0.06)]); }
  }
  // the runway lies flat: all of it at the distance of its nearest point
  const rn = Math.max(RUNWAY.n0, Math.min(RUNWAY.n1, pos[0]));
  const strip = { asphalt: "#5d5f61", concrete: "#a5a6a2", short: "#7fa25c", long: "#7c9a4c" }[sim.opts.runwaySurface] || "#5d5f61";
  list.push([Math.max(0, Math.hypot(rn - pos[0], pos[1]) - RUNWAY.half - 4), () => { RUNWAY.paint().forEach((r, i) => poly(r.pts, i ? r.fill : strip)); }]);
  for (const o of F.walls) {
    const d = Math.hypot((o.n1 + o.n2) / 2 - pos[0], (o.e1 + o.e2) / 2 - pos[1]); if (d > 300) continue;
    const z1 = H(o.n1, o.e1), z2 = H(o.n2, o.e2);
    if (o.cls === "hedge") list.push([d, () => poly([[o.n1, o.e1, z1], [o.n2, o.e2, z2], [o.n2, o.e2, z2 + o.h], [o.n1, o.e1, z1 + o.h]], "#3f6b32")]);
    else list.push([d, () => { for (const z of [0.45, 0.95]) poly([[o.n1, o.e1, z1 + z], [o.n2, o.e2, z2 + z], [o.n2, o.e2, z2 + z + 0.13], [o.n1, o.e1, z1 + z + 0.13]], "#8a6f4d"); }]);
  }
  const things = F.objects.concat(sim.opts.fitDongle && sim.opts.obstacles !== "none" ? [sim.tower()] : []);
  for (const o of things) {
    const d = Math.hypot(o.n - pos[0], o.e - pos[1]), z = o.z || 0; if (d > 550 || !ahead(o.n, o.e, o.r)) continue;
    list.push([d, () => {
      const base = P(o.n, o.e, -z), crown = P(o.n, o.e, -z - o.h * 0.68), top = P(o.n, o.e, -z - o.h);
      if (!base || !crown || !top) return;
      if (o.cls === "tree") {
        const tt = P(o.n, o.e, -z - o.h * 0.45) || crown;
        ctx.strokeStyle = "#5b3a1e"; ctx.lineWidth = Math.max(1, f * 0.4 / base[2]); ctx.beginPath(); ctx.moveTo(base[0], base[1]); ctx.lineTo(tt[0], tt[1]); ctx.stroke();
        const rad = f * o.r / crown[2], ry = f * o.h * 0.33 / crown[2];
        ctx.fillStyle = "#2f6b2a"; ctx.beginPath(); ctx.ellipse(crown[0], crown[1], Math.max(1, rad), Math.max(1, ry), 0, 0, 7); ctx.fill();
        ctx.fillStyle = "rgba(255,255,255,.08)"; ctx.beginPath(); ctx.ellipse(crown[0] - rad * 0.3, crown[1] - ry * 0.3, Math.max(1, rad * 0.5), Math.max(1, ry * 0.5), 0, 0, 7); ctx.fill();
      } else if (o.cls === "pole") {
        ctx.strokeStyle = "#6a5a48"; ctx.lineWidth = Math.max(1, f * 0.25 / base[2]); ctx.beginPath(); ctx.moveTo(base[0], base[1]); ctx.lineTo(top[0], top[1]); ctx.stroke();
      } else if (o.cls === "tower") {                        // the dongle: a 2 m control tower with a small dish
        const at = (hh) => P(o.n, o.e, -z - hh), cab = at(1.45), roof = at(1.75), k = f / base[2]; if (!cab || !roof) return;
        const upx = roof[0] - base[0], upy = roof[1] - base[1], L = Math.hypot(upx, upy) || 1, sx = -upy / L * k, sy = upx / L * k;
        const quad = (a, b, r1, r2, col) => { ctx.fillStyle = col; ctx.beginPath(); ctx.moveTo(a[0] - sx * r1, a[1] - sy * r1); ctx.lineTo(a[0] + sx * r1, a[1] + sy * r1); ctx.lineTo(b[0] + sx * r2, b[1] + sy * r2); ctx.lineTo(b[0] - sx * r2, b[1] - sy * r2); ctx.closePath(); ctx.fill(); };
        quad(base, cab, 0.16, 0.12, "#d9dde2"); quad(cab, roof, 0.3, 0.36, "#5fb0d9"); quad(roof, at(1.82) || roof, 0.4, 0.34, "#c0392b");
        ctx.strokeStyle = "#e8ecf0"; ctx.lineWidth = Math.max(1, 0.05 * k); ctx.beginPath(); ctx.moveTo(roof[0], roof[1]); ctx.lineTo(top[0], top[1]); ctx.stroke();
        ctx.fillStyle = "#f2f4f6"; ctx.beginPath(); ctx.arc(top[0], top[1], Math.max(1, 0.14 * k), 0, 7); ctx.fill();
      } else {
        const pts = []; for (const dn of [-o.r, o.r]) for (const de of [-o.r * 0.8, o.r * 0.8]) for (const dd of [0, -o.h]) { const p = P(o.n + dn, o.e + de, dd - z); if (p) pts.push(p); }
        if (pts.length < 8) return;
        const hl = hull(pts.map((p) => [p[0], p[1]])), g = o.shade == null ? 0.4 : o.shade;
        ctx.fillStyle = `hsl(${20 + 25 * g},${18 + 14 * g}%,${50 + 18 * g}%)`; ctx.beginPath(); hl.forEach((p, i) => (i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1]))); ctx.closePath(); ctx.fill();
        ctx.strokeStyle = "#6b625a"; ctx.lineWidth = 1; ctx.stroke();
      }
    }]);
  }
  list.sort((a, b) => b[0] - a[0]); for (const x of list) x[1]();
}
// The bare picture (what the obstacle network gets) and the one shown
function drawDemoCamera(cv) {
  if (!sim) return; const ctx = cv.getContext("2d"), w = cv.width, h = cv.height, tr = sim.truth(); drawSimPicture(cv);
  drawDetections(ctx, w, h);
  ctx.fillStyle = "rgba(0,0,0,.5)"; ctx.fillRect(0, h - 18, w, 18);
  ctx.fillStyle = "#fff"; ctx.font = "11px monospace";
  ctx.fillText(`SIM CAMERA ${sim.camera().hfov}° wide  alt ${tr.agl.toFixed(1)} m  ${tr.V.toFixed(1)} m/s`, 6, h - 5);
}
function drawSimPicture(cv) {
  const ctx = cv.getContext("2d"), w = cv.width, h = cv.height;
  const D2R = Math.PI / 180, tr = sim.truth(), cam = sim.camera(), q = sim.ac.q, pos = camAt();
  const f = (w / 2) / Math.tan(cam.hfov / 2 * D2R);
  const P = (n, e, d) => {
    const b = FDM.qRotT(q, [n - pos[0], e - pos[1], d - pos[2]]);
    return b[0] < 0.3 ? null : [w / 2 + f * b[1] / b[0], h / 2 + f * b[2] / b[0], b[0]];
  };
  // sky and ground: the horizon follows bank and pitch
  ctx.save(); ctx.translate(w / 2, h / 2); ctx.rotate(-tr.roll * D2R); ctx.translate(0, Math.tan(tr.pitch * D2R) * f);
  const sky = ctx.createLinearGradient(0, -h * 1.2, 0, 0); sky.addColorStop(0, "#4f86cf"); sky.addColorStop(1, "#cfe2f7");
  ctx.fillStyle = sky; ctx.fillRect(-w * 2, -h * 3, w * 4, h * 3);
  const gr = ctx.createLinearGradient(0, 0, 0, h * 1.5); gr.addColorStop(0, "#8aa36f"); gr.addColorStop(1, "#4d7a35");
  ctx.fillStyle = gr; ctx.fillRect(-w * 2, 0, w * 4, h * 3);
  ctx.restore();
  drawSimWorld(ctx, w, h, f, P);
}
function cameraAction(action) {
  if (S.demo) {
    if (action === "photo") { S.simPhotos = (S.simPhotos || 0) + 1; toast("Simulator: photo taken (nothing saved)"); }
    if (action === "rec_start") { S.simRec = now(); toast("Simulator: recording (nothing saved)"); }
    if (action === "rec_stop") { S.simRec = null; toast("Simulator: recording stopped"); }
    return;
  }
  if (!wsSend({ type: "camera", action })) toast("Camera needs the ground-station program");
}

// ===========================================================================
// Manual control (keyboard / gamepad / on-screen sticks)
// ===========================================================================
const manual = {
  engaged: false, confirmed: false, releaseUntil: 0, roll: 0, pitch: 0, yaw: 0, thr: 0,
  keys: new Set(), touch: { l: null, r: null }, source: "—", rate: 0.5,
  payload() {
    return { enable: this.engaged, roll: this.roll * this.rate, pitch: this.pitch * this.rate, yaw: this.yaw * this.rate, throttle: this.thr };
  },
};
function manualEngage() {
  const sys = msg("SYS");
  if (!S.demo && !(S.link.connected && S.link.last_rx_age < 1.5)) { toast("No live telemetry link - cannot take control"); return; }
  if (!sys || !sys.armed) { toast("The plane must be armed (and flying) before you can take control"); return; }
  const go = () => {
    manual.confirmed = true;
    manual.thr = msg("OUT") ? msg("OUT").throttle : 0;  // no throttle jump on take-over
    manual.roll = manual.pitch = manual.yaw = 0;
    manual.engaged = true;
    beep(660, 0.1, 1);
    renderManualPanel();
  };
  if (manual.confirmed) { go(); return; }
  modal(`<h2>Take manual control?</h2>
    <p>Your inputs go straight to the control surfaces and motor, like an RC transmitter (no stabilisation). Use small, smooth inputs.</p>
    <ul><li><b>Esc</b> or <b>Space</b> gives control back to the autopilot (it then circles and holds altitude).</li>
    <li>If this window loses focus or the browser stops sending, control returns to the autopilot within 0.5 s.</li>
    <li>If the whole telemetry link is lost while you are flying, the plane does its failsafe landing.</li>
    <li>A real RC transmitter, if switched on, always has priority — keep it as your safety pilot.</li>
    <li>Telemetry radios add delay (often 50–200 ms). Practise in the simulator first: <span class="mono">sim/sil.py --gcs</span>.</li></ul>
    <div class="row"><button class="primary" id="m-go">Take control</button><button id="m-cancel">Cancel</button></div>`);
  $("#m-go").onclick = () => { closeModal(); go(); };
  $("#m-cancel").onclick = closeModal;
}
function manualRelease(reason) {
  if (!manual.engaged) return;
  manual.engaged = false;
  manual.releaseUntil = now() + 1.0;  // keep sending "enable 0" for a second
  if (reason) toast("Control returned to the autopilot: " + reason);
  renderManualPanel();
}
function manualTick() {
  const t = now(), dt = 0.05;
  // gamepad
  let gp = null;
  try { gp = (navigator.getGamepads ? Array.from(navigator.getGamepads()) : []).find((g) => g && g.connected); } catch (e) { gp = null; }
  const dz = (v) => (Math.abs(v) < 0.08 ? 0 : v);
  let src = manual.touch.l || manual.touch.r ? "touch" : manual.keys.size ? "keyboard" : "—";
  if (gp) {
    const ax = gp.axes;
    const any = ax.some((v) => Math.abs(v) > 0.1);
    if (any || src === "—") {
      src = "gamepad";
      manual.yaw = dz(ax[0] || 0);
      manual.thr = clamp(manual.thr - dz(ax[1] || 0) * 0.5 * dt, 0, 1);  // left stick up = more throttle
      manual.roll = dz(ax[2] || 0);
      manual.pitch = dz(ax[3] || 0);  // stick back (down on the pad) = nose up
    }
  }
  if (src === "keyboard") {
    const k = manual.keys, ramp = (cur, plus, minus) => {
      const target = (k.has(plus) ? 1 : 0) - (k.has(minus) ? 1 : 0);
      return cur + clamp(target - cur, -dt * 4, dt * 4);
    };
    manual.roll = ramp(manual.roll, "d", "a");
    manual.pitch = ramp(manual.pitch, "s", "w");   // S = pull back = nose up
    manual.yaw = ramp(manual.yaw, "e", "q");
    if (k.has("r")) manual.thr = clamp(manual.thr + 0.4 * dt, 0, 1);
    if (k.has("f")) manual.thr = clamp(manual.thr - 0.4 * dt, 0, 1);
  } else if (src === "—") {
    manual.roll *= 0.7; manual.pitch *= 0.7; manual.yaw *= 0.7;
  }
  manual.source = src;
  if (manual.engaged || manual.releaseUntil > t) {
    const m = manual.payload();
    if (S.demo) simSend(Protocol.manual(m.enable, m.roll, m.pitch, m.yaw, m.throttle));
    else wsSend({ type: "manual", ...m });
  }
  if (!$("#manual").classList.contains("hidden")) renderManualPanel();
}
function renderManualPanel() {
  const sys = msg("SYS"), panel = $("#manual");
  panel.classList.toggle("engaged", manual.engaged);
  const active = sys && sys.gcs_manual;
  setTag("man-tag", manual.engaged ? (active ? "YOU HAVE CONTROL" : "requesting…") : "autopilot", manual.engaged ? (active ? "warn" : "") : "ok");
  const tk = msg("TKO");
  if (tk) {
    put($("#btn-fbw-stab"), "className", "small" + (tk.fbw ? " on" : ""));
    put($("#btn-fbw-direct"), "className", "small" + (tk.fbw ? "" : " warnbtn"));
    const gb = $("#btn-man-gear");
    gb.classList.toggle("hidden", !(tk.gear >= 2));
    gb.textContent = tk.gear === 4 ? "Gear up" : tk.gear === 2 ? "Gear down" : "Gear …";
  }
  const eb = $("#btn-man-engage");
  eb.textContent = manual.engaged ? "Give control back (Esc)" : "Take control";
  eb.className = manual.engaged ? "danger" : "primary";
  const knob = (el, x, y) => { const k = el.querySelector(".knob"); k.style.left = (50 + x * 42) + "%"; k.style.top = (50 + y * 42) + "%"; };
  knob($("#stick-l"), manual.yaw, 1 - 2 * manual.thr);
  knob($("#stick-r"), manual.roll, manual.pitch);
  setText("man-kv", kv([["roll", (manual.roll * manual.rate * 100).toFixed(0) + "%"], ["pitch", (manual.pitch * manual.rate * 100).toFixed(0) + "%"],
    ["yaw", (manual.yaw * manual.rate * 100).toFixed(0) + "%"], ["throttle", (manual.thr * 100).toFixed(0) + "%"], ["input", manual.source], ["RC ch5", msg("RC") ? msg("RC").ch5 : "—"]]));
  setText("man-note", manual.engaged ? "Sending at 20 Hz." : "The autopilot is flying. Arm and take off first, then take control here if needed.");
}
function setupSticks() {
  for (const [id, side] of [["stick-l", "l"], ["stick-r", "r"]]) {
    const el = document.getElementById(id);
    const upd = (e) => {
      const r = el.getBoundingClientRect();
      const x = clamp(((e.clientX - r.left) / r.width - 0.5) / 0.42, -1, 1), y = clamp(((e.clientY - r.top) / r.height - 0.5) / 0.42, -1, 1);
      manual.touch[side] = { x, y };
      if (side === "l") { manual.yaw = x; manual.thr = clamp((1 - y) / 2, 0, 1); } else { manual.roll = x; manual.pitch = y; }
    };
    el.addEventListener("pointerdown", (e) => { el.setPointerCapture(e.pointerId); upd(e); });
    el.addEventListener("pointermove", (e) => { if (manual.touch[side]) upd(e); });
    const end = () => { manual.touch[side] = null; if (side === "l") manual.yaw = 0; else { manual.roll = 0; manual.pitch = 0; } };
    el.addEventListener("pointerup", end); el.addEventListener("pointercancel", end);
  }
}

// ===========================================================================
// Modal dialogs: connection, generic
// ===========================================================================
function modal(html) { $("#modal-body").innerHTML = html; $("#modal").classList.remove("hidden"); }
function closeModal() { $("#modal").classList.add("hidden"); }

async function openConnection() {
  if (!S.backend) {
    modal(`<h2>Connect</h2>
      <p>The live screen needs the small ground-station program, which talks to the USB port, the telemetry radio or the simulator:</p>
      <pre class="mono" style="background:var(--panel-2);padding:10px;border-radius:8px;white-space:pre-wrap">pip install -r ground/requirements.txt
python3 ground/gcs.py</pre>
      <p class="muted">It then opens this page at http://localhost:8080.</p>
      <h3>Try it now without anything</h3>
      <p>The simulator runs <b>the real flight software</b> (compiled for the browser) flying a stand-in plane with wind, sensor noise and failures you can switch on. Arm it, fly a circuit, take manual control, run the in-flight calibration and trigger every warning.</p>
      <div class="row"><button class="primary" id="c-demo">Start the simulator</button><button id="c-close">Close</button></div>`);
    $("#c-demo").onclick = startSim; $("#c-close").onclick = closeModal;
    return;
  }
  let info = { ports: [], logs: [], pyserial: true };
  try { info = await (await fetch("api/ports")).json(); } catch (e) { /* offline */ }
  const L = S.link;
  modal(`<h2>Connection</h2>
    <p class="muted">${L.connected ? "Connected: <b>" + esc(L.description) + "</b>" : "Not connected."}</p>
    <h3>Aircraft over USB or telemetry radio</h3>
    ${info.pyserial ? "" : `<p class="warn">pyserial is not installed: pip install pyserial</p>`}
    <div class="row"><select id="c-port" style="min-width:220px">${info.ports.map((p) => `<option value="${esc(p.device)}">${esc(p.device)} — ${esc(p.description)}</option>`).join("") || "<option value=''>no serial ports found</option>"}</select>
      <select id="c-baud"><option value="115200">115200 (USB cable)</option><option value="57600">57600 (telemetry radio)</option></select>
      <button class="primary" id="c-serial">Connect</button><button class="small" id="c-refresh">↻</button></div>
    <p class="note">USB: the flight controller starts sending telemetry as soon as the ground station says hello. Radio: set <b>TELEM_UART 1</b> in board_config.h.</p>
    <h3>Simulator (or an aircraft on Wi-Fi)</h3>
    <div class="row"><button id="c-udp">Listen on UDP 14560</button><span class="muted">then run <span class="mono">python3 sim/sil.py --gcs</span></span></div>
    <h3>Replay a recorded flight</h3>
    <div class="row"><select id="c-log" style="min-width:260px">${info.logs.slice().reverse().map((l) => `<option>${esc(l)}</option>`).join("") || "<option value=''>no logs yet</option>"}</select>
      <select id="c-speed"><option value="1">1×</option><option value="2">2×</option><option value="5">5×</option></select><button id="c-replay">Replay</button></div>
    <h3>Simulator in this browser</h3>
    <div class="row"><button id="c-demo">${S.demo ? "Stop the simulator" : "Start the simulator (real flight code, stand-in plane)"}</button></div>
    <div class="row" style="margin-top:14px;justify-content:flex-end">${L.connected ? `<button class="warnbtn" id="c-disc">Disconnect</button>` : ""}<button id="c-close">Close</button></div>`);
  const conn = (spec) => { if (S.demo) stopSim(); wsSend({ type: "connect", spec }); closeModal(); flashFeedback("Connecting " + spec + " …"); };
  $("#c-serial").onclick = () => { const p = $("#c-port").value; if (p) conn(`serial:${p}@${$("#c-baud").value}`); };
  $("#c-refresh").onclick = openConnection;
  $("#c-udp").onclick = () => conn("udp:14560");
  $("#c-replay").onclick = () => { const l = $("#c-log").value; if (l) conn(`replay:${l.startsWith("/") ? l : "ground/" + l}@${$("#c-speed").value}`); };
  $("#c-demo").onclick = () => { if (S.demo) { stopSim(); closeModal(); } else startSim(); };
  $("#c-close").onclick = closeModal;
  if ($("#c-disc")) $("#c-disc").onclick = () => { wsSend({ type: "disconnect" }); closeModal(); };
}

function buildSettings() {
  const f = $("#settings-form"); if (!f) return;
  f.innerHTML = Object.entries(SETTING_INFO).map(([k, [label, hint]]) => {
    const v = S.settings[k];
    const input = SETTING_CHOICES[k] ? `<select data-set="${k}">${SETTING_CHOICES[k].map(([o, t]) => `<option value="${o}" ${o === v ? "selected" : ""}>${esc(t)}</option>`).join("")}</select>`
      : typeof DEFAULT_SETTINGS[k] === "boolean" ? `<input type="checkbox" data-set="${k}" ${v ? "checked" : ""}>`
      : typeof DEFAULT_SETTINGS[k] === "number" ? `<input type="number" step="any" data-set="${k}" value="${v}">`
        : `<input type="text" data-set="${k}" value="${esc(v)}" style="width:100%">`;
    return `<div class="field"><label>${label}</label><div>${input} <span class="muted" style="font-size:12px">${hint}</span></div></div>`;
  }).join("") + `<p class="note">Camera: the Pi program (pi/vio) pushes live video to this computer when its config has <code>live = 1</code> and <code>live_host</code> set to this computer's address: choose "Pi program" above. <code>live_codec</code> (h264 or mjpeg) and <code>live_transport</code> (udp or tcp) are set on the Pi; this screen takes whichever arrives and shows its bit rate, lost frames and jitter under the picture, so the four combinations can be compared in the field. H.264 needs a browser with WebCodecs (Chrome, Edge, Safari 16.4+). An ESP32-CAM running the <b>CameraWebServer</b> example works with "MJPEG stream from a URL". The ground station keeps the only connection to the camera and shares it with every screen and the recorder.</p>`;
}
function saveSettings() {
  const vals = {};
  $$("[data-set]").forEach((el) => { const k = el.dataset.set; vals[k] = el.type === "checkbox" ? el.checked : el.type === "number" ? +el.value : el.value; });
  if (vals.camera_source && vals.camera_source !== S.settings.camera_source && S.camera && S.camera.status && S.camera.status !== "off")
    setTimeout(() => cameraAction("start"), 300);   // restart the camera on the new source
  S.settings = { ...S.settings, ...vals };
  store("settings", S.settings);
  if (!wsSend({ type: "settings", values: vals })) $("#set-msg").textContent = "saved in this browser";
}

function renderParams() {
  const tb = $("#par-table tbody"); if (!tb) return;
  const rows = Object.entries(S.params);
  tb.innerHTML = rows.length ? rows.map(([k, p]) => `<tr><td class="mono">${k}</td><td class="num">${p.value}</td><td><input type="number" step="any" data-par="${k}" placeholder="${p.value}"> <button class="small" data-parset="${k}">Set</button></td><td class="muted">${esc(p.desc)}</td></tr>`).join("")
    : `<tr><td colspan="4" class="muted">Press "Read all" (the flight controller lists its parameters on the console).</td></tr>`;
}

// ===========================================================================
// Wiring
// ===========================================================================
function setMode(m) {
  S.mode = m; store("mode", m);
  $("#simple").classList.toggle("hidden", m !== "simple");
  $("#dev").classList.toggle("hidden", m !== "dev");
  $("#mode-simple").classList.toggle("on", m === "simple");
  $("#mode-dev").classList.toggle("on", m === "dev");
}

function setupUI() {
  buildTabs(); buildSettings(); renderParams(); setupSticks(); buildCalibration(); buildDeadReckoning();
  setMode(load("mode", "simple"));
  if (load("theme", "dark") === "sun") document.body.classList.add("sun");
  S.settings = { ...S.settings, ...load("settings", {}) };
  $("#mode-simple").onclick = () => setMode("simple");
  $("#mode-dev").onclick = () => setMode("dev");
  $("#btn-theme").onclick = () => { document.body.classList.toggle("sun"); for (const k in CSSVARS) delete CSSVARS[k]; store("theme", document.body.classList.contains("sun") ? "sun" : "dark"); };
  $("#btn-mute").onclick = () => { S.muted = !S.muted; $("#btn-mute").textContent = S.muted ? "🔕" : "🔔"; if (S.muted) try { speechSynthesis.cancel(); } catch (e) { /* none */ } else unlockSpeech(); };
  $("#btn-connect").onclick = openConnection;
  $("#btn-manual").onclick = () => { $("#manual").classList.toggle("hidden"); renderManualPanel(); };
  $("#btn-man-close").onclick = () => { manualRelease(manual.engaged ? "panel closed" : ""); $("#manual").classList.add("hidden"); };
  $("#btn-man-engage").onclick = () => (manual.engaged ? manualRelease("") : manualEngage());
  $("#man-rate").oninput = (e) => { manual.rate = e.target.value / 100; $("#man-rate-v").textContent = e.target.value + "%"; };
  $("#mission-sel").onchange = (e) => { e.target.dataset.touched = "1"; };
  $("#btn-plan").onclick = () => { setMode("dev"); showTab("plan"); };
  $("#btn-mission").onclick = () => { if ($("#mission-sel").value === "6" && planGet().pts.length && !(planOnPlane() && planOnPlane().crc === FlightPlan.checksum(planGet()))) { planSend(); delete $("#mission-sel").dataset.touched; return; } sendCmd("mission " + $("#mission-sel").value); delete $("#mission-sel").dataset.touched; };
  $("#btn-calib").onclick = () => sendCmd("calib");
  $("#btn-fence").onclick = () => {
    const r = +$("#fence-r").value || 0, g = +$("#fence-range").value || 0;
    sendCmd(`set fence_r_m ${r}`); sendCmd(`set fence_range_m ${g}`);
    setTimeout(() => { sendCmd("get fence_r_m"); sendCmd("get fence_range_m"); }, 400);
    if (S.params.fence_r_m) S.params.fence_r_m.value = r;
    if (S.params.fence_range_m) S.params.fence_range_m.value = g;
    setText("fence-msg", r || g ? `geofence ${r ? r + " m from take-off" : ""}${r && g ? ", " : ""}${g ? g + " m radio range" : ""} (send 'save' to keep it after a restart)` : "geofence off");
  };
  for (const [id, k] of [["#fence-r", "fence_r_m"], ["#fence-range", "fence_range_m"]])
    $(id).onfocus = () => { if ($(id).value === "") $(id).value = paramValue(k) ?? 0; };
  $("#btn-disarm").onclick = () => sendCmd("disarm");
  // Two clicks instead of a question box: some browsers block those.
  const twice = (id, ask, go) => { const b = $(id), text = b.textContent; let t = null; const back = () => { clearTimeout(t); t = null; b.textContent = text; };
    b.onclick = () => { if (t) { back(); go(); } else { b.textContent = ask; t = setTimeout(back, 3500); } }; };
  twice("#btn-glide", "Motor off now?", () => sendCmd("glide"));
  twice("#btn-return", "End the flight?", () => { if (manual.engaged) manualRelease("returning to land"); sendCmd("return"); });
  $("#btn-check").onclick = () => { setMode("dev"); showTab("checklist"); };
  $("#btn-magcal").onclick = () => sendCmd("magcal start");
  $("#rwy-len").oninput = () => { $("#rwy-len").dataset.touched = "1"; };
  $("#btn-rwy").onclick = () => {
    const L = +$("#rwy-len").value;
    if (L >= 2 && L <= 1000) { sendCmd("set runway_length_m " + L); delete $("#rwy-len").dataset.touched; }
    sendCmd("set runway_mu " + $("#rwy-surf").value);
  };
  $("#btn-rwy-save").onclick = () => sendCmd("save");
  $("#btn-gear-up").onclick = () => sendCmd("gear up");
  $("#btn-gear-down").onclick = () => sendCmd("gear down");
  $("#btn-fbw-stab").onclick = () => sendCmd("fbw stab");
  twice("#btn-fbw-direct", "No stabilization. Sure?", () => sendCmd("fbw direct"));
  $("#btn-man-gear").onclick = () => { const k = msg("TKO"); sendCmd(k && k.gear === 4 ? "gear up" : "gear down"); };
  $("#btn-magcal-stop").onclick = () => sendCmd("magcal stop");
  twice("#btn-magmot", "PROPELLER WILL SPIN: hold the plane, hands clear. Start?", () => sendCmd("magmot start"));
  $("#btn-magmot-stop").onclick = () => sendCmd("magmot stop");
  $("#btn-aszero").onclick = () => sendCmd("aszero");
  $("#btn-nav-more").onclick = () => { setMode("dev"); showTab("nav"); };
  $("#btn-psave").onclick = () => { const on = !(msg("SYS") && msg("SYS").psave); sendCmd("powersave " + (on ? "on" : "off")); };
  $("#btn-prepare").onclick = () => sendCmd("prepare");
  // Hold-to-arm, and hold to take off without waiting
  const holdButton = (btn, done) => {
    const prog = btn.querySelector(".prog");
    let holdT = null, holdRaf = null;
    const cancel = () => { holdT = null; prog.style.width = "0"; cancelAnimationFrame(holdRaf); };
    const tick = () => {
      if (holdT == null) return;
      const f = (performance.now() - holdT) / 1500; prog.style.width = clamp(f, 0, 1) * 100 + "%";
      if (f >= 1) { cancel(); done(); return; }
      holdRaf = requestAnimationFrame(tick);
    };
    btn.addEventListener("pointerdown", () => { holdT = performance.now(); tick(); });
    ["pointerup", "pointerleave", "pointercancel"].forEach((ev) => btn.addEventListener(ev, cancel));
  };
  holdButton($("#btn-arm"), () => { if (checkArm()) sendCmd("arm yes"); });
  holdButton($("#btn-override"), () => sendCmd("arm override"));
  // camera
  $("#btn-photo").onclick = $("#btn-photo2").onclick = () => cameraAction("photo");
  $("#btn-rec").onclick = $("#btn-rec2").onclick = () => cameraAction(S.camera && S.camera.recording ? "rec_stop" : "rec_start");
  $("#btn-cam-start").onclick = () => cameraAction("start");
  $("#av-climb").onclick = () => { noteAvoid("climb"); sendCmd("avoid climb"); };
  $("#av-left").onclick = () => { noteAvoid("left"); sendCmd("avoid left"); };
  $("#av-right").onclick = () => { noteAvoid("right"); sendCmd("avoid right"); };
  $("#av-auto").onchange = (e) => { AUTO.on = e.target.checked; AUTO.off = !AUTO.on; toast(AUTO.on ? "Automatic avoidance ON: the ground station sends avoid commands" : "Automatic avoidance off"); };
  $("#btn-cam-stop").onclick = () => cameraAction("stop");
  // console
  $("#con-form").onsubmit = (e) => {
    e.preventDefault(); const v = $("#con-in").value.trim(); if (!v) return;
    consoleLine("> " + v, "tx");
    if (S.demo) simSend(v + "\n"); else if (!wsSend({ type: "raw", text: v })) consoleLine("not connected", "bad");
    $("#con-in").value = "";
  };
  $$("[data-quick]").forEach((b) => (b.onclick = () => sendCmd(b.dataset.quick)));
  $("#btn-con-clear").onclick = () => ($("#console-out").innerHTML = "");
  $("#btn-ev-clear").onclick = () => { S.events = []; $("#ev-table tbody").innerHTML = ""; };
  $("#btn-ev-save").onclick = () => {
    const txt = S.events.map((e) => `${(e.t_ms / 1000).toFixed(3)}\t${["INFO", "WARN", "ERROR"][e.level]}\t${e.text}`).join("\n");
    const a = document.createElement("a"); a.href = URL.createObjectURL(new Blob([txt], { type: "text/plain" })); a.download = "events.txt"; a.click();
  };
  $("#btn-par-read").onclick = () => { S.params = {}; renderParams(); sendCmd("params"); };
  $("#btn-par-save").onclick = () => sendCmd("save");
  $("#par-table").addEventListener("click", (e) => {
    const b = e.target.closest("[data-parset]"); if (!b) return;
    const k = b.dataset.parset, inp = $(`[data-par="${k}"]`);
    if (inp.value !== "") { sendCmd(`set ${k} ${inp.value}`); setTimeout(() => sendCmd(`get ${k}`), 400); S.params[k].value = +inp.value; }
  });
  $("#btn-set-save").onclick = saveSettings;
  $("#master-warning").onclick = () => ackAll("warning");
  $("#master-caution").onclick = () => ackAll("caution");
  $("#btn-sim").onclick = () => { const p = $("#simpanel"); p.classList.toggle("hidden"); if (!p.classList.contains("hidden")) buildSimPanel(); };
  // keyboard (manual control)
  const MKEYS = new Set(["w", "a", "s", "d", "q", "e", "r", "f"]);
  window.addEventListener("keydown", (e) => {
    if (e.target.tagName === "INPUT" || e.target.tagName === "SELECT") return;
    const k = e.key.toLowerCase();
    if ((k === "escape" || k === " ") && manual.engaged) { manualRelease("key"); e.preventDefault(); return; }
    if (MKEYS.has(k) && !$("#manual").classList.contains("hidden")) { manual.keys.add(k); e.preventDefault(); }
  });
  window.addEventListener("keyup", (e) => manual.keys.delete(e.key.toLowerCase()));
  window.addEventListener("blur", () => { manual.keys.clear(); manualRelease("window lost focus"); });
  document.addEventListener("visibilitychange", () => { if (document.hidden) manualRelease("window hidden"); });
  // first click unlocks audio
  window.addEventListener("pointerdown", () => {
    S.gesture = true;
    try { audioCtx = audioCtx || new (window.AudioContext || window.webkitAudioContext)(); audioCtx.resume(); } catch (e) { /* none */ }
    unlockSpeech();
  }, { once: true });
  $("#btn-test-alerts").onclick = () => { S.gesture = true; testAlerts(); };
}

// Every number column's header takes the same alignment as its numbers.
function alignTables() {
  for (const t of document.querySelectorAll("table.t")) {
    const rows = t.rows; if (rows.length < 2) continue;
    const head = Array.from(rows).find((r) => r.querySelector("th")); if (!head) continue;
    const data = Array.from(rows).find((r) => r.querySelector("td"));
    if (!data) continue;
    Array.from(data.cells).forEach((c, i) => { const h = head.cells[i]; if (h) h.classList.toggle("num", c.classList.contains("num")); });
  }
}

let frames = 0;
function frame() {
  if (S.demo) cmdRetry();
  try {
    updateTrack(); obstStep(); updateDetections(); navUpdate(); planUpdate(); checkUpdate(); rwyUpdate(); fieldTick();
    renderTop(); renderWarnings(); renderCamera(); renderSimPanel();
    if (S.mode === "dev" && curTab === "calibration") renderCalibration();
    if (S.mode === "dev" && curTab === "deadreckon") renderDeadReckoning();
    if (S.mode === "simple") renderSimple(); else renderDev();
    if (S.mode === "simple" || curTab !== "camera") renderObs();
    if (!(++frames % 10)) alignTables();
  } catch (e) { console.error(e); }
}

setupUI();
rwySetup();
connectBackend();
// Redraw at 10 Hz in step with the screen; nothing is drawn while the tab
// is hidden (requestAnimationFrame pauses), unlike a plain interval.
function frameLoop(ts) {
  frame();
  // (Asking for every screen refresh makes the browser commit the whole page
  // 60 times a second for nothing.)
  setTimeout(() => requestAnimationFrame(frameLoop), Math.max(0, 90 - (performance.now() - ts)));
}
requestAnimationFrame(frameLoop);
setInterval(manualTick, 50);
