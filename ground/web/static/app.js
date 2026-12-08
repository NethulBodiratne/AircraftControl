/* AircraftControl ground station - browser side.
 *
 * Receives decoded telemetry from ground/gcs.py over a WebSocket (or makes
 * its own in demo mode), draws the screens and sends commands back.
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
  EMLAND: ["EMERGENCY LANDING", "Descending orbit to the ground"],
  GLIDEFS: ["IMU FAILED - GLIDING", "Motor off, surfaces at trim"],
  MANUAL: ["Manual control", "A pilot is flying"], LANDED: ["Landed", ""],
};
const FLYING = new Set(["TOROLL", "CLIMB", "CRUISE", "ORBIT", "APPRCH", "FLARE", "RECOVER", "EMLAND", "GLIDEFS", "MANUAL"]);
const MISSIONS = ["None (bench)", "Calibrate", "Taxi", "Circuit", "Orbit"];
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
];
const DEFAULT_SETTINGS = {
  battery_cells: 3, battery_mah: 1000, warn_cell_v: 3.5, crit_cell_v: 3.3,
  motor_kv: 1000, prop_diameter_in: 9.0, prop_pitch_in: 4.5,
  camera_stream_url: "", camera_snapshot_url: "", speech: true,
};
const SETTING_INFO = {
  battery_cells: ["Battery cells (S)", "3 for a 3S LiPo (11.1 V nominal)"],
  battery_mah: ["Battery capacity (mAh)", ""],
  warn_cell_v: ["Low-battery warning (V per cell)", "under load; 3.5 V is a common choice"],
  crit_cell_v: ["Critical battery (V per cell)", "land immediately below this"],
  motor_kv: ["Motor Kv (RPM per volt)", "for the estimated RPM / thrust"],
  prop_diameter_in: ["Propeller diameter (inch)", ""],
  prop_pitch_in: ["Propeller pitch (inch)", ""],
  camera_stream_url: ["Camera stream URL", "ESP32-CAM: http://<camera-ip>:81/stream"],
  camera_snapshot_url: ["Camera photo URL (optional)", "ESP32-CAM: http://<camera-ip>/capture"],
  speech: ["Spoken alarms", "reads warnings aloud"],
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
const H = {};  // history: key -> [[t, v], ...]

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
  const a = H[key] || (H[key] = []);
  a.push([t, v]);
  while (a.length && a[0][0] < t - HISTORY_S) a.shift();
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
function onState(st) {
  S.msgs = st.msgs || {};
  S.age = st.age || {};
  S.link = st.link || {};
  S.camera = st.camera || {};
  const t = now();
  const m = S.msgs;
  // History: only when a message is new (t_ms changed).
  const isNew = (k) => m[k] && m[k].t_ms !== S.lastT[k] && (S.lastT[k] = m[k].t_ms, true);
  if (isNew("ATT")) {
    const a = m.ATT;
    for (const k of ["roll", "pitch", "yaw", "roll_sp", "pitch_sp", "p_dps", "q_dps", "r_dps"]) pushH(k, a[k], t);
  }
  if (isNew("IMU")) for (const k of ["ax", "ay", "az", "gx", "gy", "gz"]) pushH(k, m.IMU[k], t);
  if (isNew("ALT")) {
    const a = m.ALT;
    for (const k of ["alt", "alt_sp", "agl", "vz"]) pushH(k, a[k], t);
    if (a.airspeed >= 0) pushH("airspeed", a.airspeed, t);
    if (a.range_valid) pushH("range_m", a.range_m, t);
  }
  if (isNew("SEN")) pushH("baro_pa", m.SEN.baro_pa, t);
  if (isNew("OUT")) {
    const o = m.OUT;
    pushH("thr_pct", o.throttle * 100, t);
    for (const k of ["ail_l", "ail_r", "elev", "rud"]) pushH(k, o[k], t);
    const mi = motorInfo();
    pushH("rpm", mi.rpm, t); pushH("thrust_g", mi.thrustG, t);
  }
  if (isNew("SYS")) { pushH("batt_v", m.SYS.batt_v, t); pushH("loop_ms", m.SYS.loop_ms, t); }
  if (isNew("GPS")) { pushH("gs", m.GPS.gs, t); }

  // Flight timer
  const armed = !!(m.SYS && m.SYS.armed);
  if (armed && !S.wasArmed) S.flightStart = t;
  if (armed && S.flightStart != null) S.flightTime = t - S.flightStart;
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
// Transport: backend WebSocket or in-browser demo
// ===========================================================================
function connectBackend() {
  if (location.protocol === "file:") { noBackend(); return; }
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
  if (!S.demo) openConnection();
}

function wsSend(o) {
  if (S.ws && S.ws.readyState === 1) { S.ws.send(JSON.stringify(o)); return true; }
  return false;
}

function sendCmd(text) {
  consoleLine("> " + text, "tx");
  if (S.demo) { demo.command(text); return true; }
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
// Demo aircraft (browser only) - plausible numbers to try the screen without
// any hardware. For real testing use the simulator: sim/sil.py --gcs
// ===========================================================================
class DemoAircraft {
  constructor() { this.reset(); }
  reset() {
    Object.assign(this, {
      t: 0, phase: "DISARM", armed: 0, armReq: false, mission: 3, latched: 0, airborne: 0,
      calibrated: 1, faults: 0, phaseT: 0, alt: 0, vz: 0, V: 0, roll: 0, pitch: 0, yaw: 0,
      rollSp: 0, pitchSp: 0, altSp: 0, thr: 0, usedMah: 0, cap: 800, battLowT: 0, x: 0, y: 0,
      ail: 0, elev: 0, rud: 0, man: null, manT: -9, manualSeen: false, gcsManual: 0,
      legT: 0, turning: false, turnStart: 0, missionT: 0, gyro: [0, 0, 0], acc: [0, 0, -9.81],
      lastV: 0, lastPhase: "", photos: 0, rec: false, recT: 0, battV: 12.6,
    });
  }
  ev(level, text) { onEvent({ t_ms: Math.round(this.t * 1000), level, text }); }
  setPhase(p) { if (p !== this.phase) { this.phase = p; this.phaseT = 0; this.ev(0, "phase -> " + p); } }
  reply(text) { consoleLine(text); maybeCommandReply(text); }
  command(text) {
    const [cmd, a1, a2] = text.trim().split(/\s+/);
    if (cmd === "arm") {
      if (a1 !== "yes") return this.reply("type 'arm yes' to confirm");
      if (this.mission === 0) return this.reply("refused: mission 0 is bench mode (never arms)");
      if (this.mission === 1) { this.setPhase("CALIB"); return this.reply("calibrating"); }
      this.armReq = true; this.reply("arm requested - PROPELLER WILL SPIN after the warning");
    } else if (cmd === "disarm") {
      this.armReq = false;
      if (this.airborne) return this.reply("refused: airborne (it will land by itself)");
      if (this.armed) { this.armed = 0; this.thr = 0; this.ev(0, "DISARMED"); this.setPhase("DISARM"); }
    } else if (cmd === "mission" && a1 != null) {
      const m = +a1;
      if (this.armed || !(m >= 0 && m <= 4)) return this.reply("refused");
      this.mission = m; this.reply("mission " + m);
    } else if (cmd === "calib") { if (!this.armed) this.setPhase("CALIB"); }
    else if (cmd === "status") this.reply(`board DEMO  phase ${this.phase}  armed ${this.armed}  mission ${this.mission}  calibrated 1`);
    else if (cmd === "help") ["commands:", "  status | sensors | calib | mission N | arm yes | disarm", "  params | get NAME | set NAME VALUE | save"].forEach((l) => this.reply(l));
    else if (cmd === "params") Object.entries(DEMO_PARAMS).forEach(([k, [v, d]]) => this.reply(`${k} = ${v.toFixed(4)}   # ${d}`));
    else if (cmd === "set" && a1 && a2 != null) {
      if (this.armed) return this.reply("refused while armed");
      if (!(a1 in DEMO_PARAMS)) return this.reply("unknown parameter or out of range");
      DEMO_PARAMS[a1][0] = +a2; this.reply("ok (not saved - use 'save')");
    } else if (cmd === "save") this.reply("saved");
    else if (cmd === "sensors") this.reply("accel m/s2 " + this.acc.map((v) => v.toFixed(2)).join(" "));
    else this.reply("unknown command - type help");
  }
  manual(m) { this.man = m; this.manT = this.t; if (m.enable) this.manualSeen = true; }

  step(dt) {
    this.t += dt; this.phaseT += dt;
    const g = 9.81, D2R = Math.PI / 180;
    // --- battery (3S, small pack so the warning shows up in a demo flight)
    const I = 0.4 + 18 * Math.pow(this.thr, 1.6);
    this.usedMah += I * dt / 3.6;
    const soc = clamp(1 - this.usedMah / this.cap, 0, 1);
    const cell = soc > 0.2 ? 3.7 + (soc - 0.5) * 1.0 : 3.3 + soc * 2.0;
    this.battV += (cell * 3 - I * 0.06 - this.battV) * Math.min(1, dt * 2);
    if (this.armed && this.battV < 10.5) {
      this.battLowT += dt;
      if (this.battLowT > 2 && !(this.faults & 16)) { this.faults |= 16; this.ev(1, "BATTERY LOW " + this.battV.toFixed(3)); }
      if (this.battV < 9.9 && this.battLowT > 4 && !(this.faults & 32)) {
        this.faults |= 32; this.ev(2, "BATTERY CRITICAL; landing " + this.battV.toFixed(3));
        if (this.airborne && this.phase !== "MANUAL") this.setPhase("EMLAND");
      }
    }
    // --- manual control through the "RC path" (same rules as the firmware)
    const linkAlive = this.t - this.manT < 1.0, manFresh = this.t - this.manT < 0.5;
    const wantMan = this.armed && this.manualSeen && linkAlive && manFresh && this.man && this.man.enable;
    this.gcsManual = wantMan ? 1 : 0;
    if (wantMan && this.phase !== "MANUAL") { this.ev(0, "pilot override ON"); this.setPhase("MANUAL"); }
    if (!wantMan && this.phase === "MANUAL") {
      if (!linkAlive) { this.faults |= 64; this.ev(2, "RC lost"); }
      this.ev(0, "pilot override OFF"); this.altSp = clamp(this.alt, 5, 60);
      this.setPhase(this.airborne ? (linkAlive ? "ORBIT" : "EMLAND") : "ROLLOUT");
      this.missionT = 0;
    }
    // --- state machine
    if (this.armReq && !this.armed && ["DISARM", "LANDED"].includes(this.phase)) {
      this.armed = 1; this.latched = this.mission; this.faults &= ~(64 | 256 | 512);
      this.usedMah = Math.max(this.usedMah, 0); this.ev(0, "ARMED; mission " + this.mission); this.setPhase("ARMING");
    }
    let thrCmd = 0;
    switch (this.phase) {
      case "CALIB": if (this.phaseT > 3) { this.ev(0, "calibration done"); this.setPhase("DISARM"); } break;
      case "ARMING": if (this.phaseT > 1.5) this.setPhase(this.latched === 2 ? "TAXI" : "TOROLL"); break;
      case "TAXI": thrCmd = this.phaseT < 8 ? 0.3 : 0; if (this.phaseT > 12) this.finish(); break;
      case "TOROLL": thrCmd = 1; this.pitchSp = 0; if (this.V > 10) { this.airborne = 1; this.alt = 0.1; this.vz = 1.5; this.pitch = Math.max(this.pitch, 8); this.ev(0, "liftoff; airspeed/agl " + this.V.toFixed(2)); this.setPhase("CLIMB"); } break;
      case "CLIMB": thrCmd = 0.85; this.altSp = 30; this.pitchSp = 10; this.rollSp = 0; if (this.alt > 27) { this.missionT = 0; this.setPhase(this.latched === 4 ? "ORBIT" : "CRUISE"); } break;
      case "CRUISE": this.cruise(dt); thrCmd = this.holdAlt(0.55); break;
      case "ORBIT": this.missionT += dt; this.rollSp = 20; thrCmd = this.holdAlt(0.6); if (this.missionT > 70) this.setPhase("APPRCH"); break;
      case "APPRCH": thrCmd = 0.3; this.rollSp = 0; this.pitchSp = -3 + clamp((-1.3 - this.vz) * 3, -4, 4); if (this.alt < 1.6) this.setPhase("FLARE"); break;
      case "EMLAND": thrCmd = 0.25; this.rollSp = 20; this.pitchSp = -2 + clamp((-1.5 - this.vz) * 3, -4, 4); if (this.alt < 1.6) this.setPhase("FLARE"); break;
      case "FLARE": thrCmd = 0; this.rollSp = 0; this.pitchSp = 5; if (!this.airborne) this.setPhase("ROLLOUT"); break;
      case "ROLLOUT": thrCmd = 0; if (this.V < 0.8) { this.setPhase("LANDED"); } break;
      case "LANDED": if (this.armed && this.phaseT > 2) this.finish(); break;
      case "RECOVER": thrCmd = 0.6; this.rollSp = 0; this.pitchSp = 3; if (this.phaseT > 3) this.setPhase("ORBIT"); break;
      case "MANUAL": thrCmd = this.man ? this.man.throttle : 0; break;
    }
    if (!this.armed) thrCmd = 0;
    this.thr += (thrCmd - this.thr) * Math.min(1, dt * 3);

    // --- very simple flight dynamics
    const prevV = this.V;
    const thrust = 9.0 * this.thr * Math.max(0, 1 - this.V / 26);
    const drag = 0.5 * 1.225 * this.V * this.V * 0.25 * (0.05 + (this.airborne ? 0.01 * Math.abs(this.pitch) / 5 : 0)) + (this.airborne ? 0 : 0.6 * (this.V > 0.1));
    const gamma = this.airborne ? Math.asin(clamp(this.vz / Math.max(this.V, 1), -1, 1)) : 0;
    this.V = Math.max(0, this.V + ((thrust - drag) / 0.9 - g * Math.sin(gamma)) * dt);
    if (this.phase === "MANUAL" && this.man) {
      const m = this.man;
      this.roll += m.roll * 160 * dt - this.roll * 0.15 * dt;
      this.pitch += m.pitch * 70 * dt + (this.airborne ? -0.4 * (this.pitch - 2) * dt : 0);
      this.yaw += m.yaw * 25 * dt;
    } else {
      this.roll += (this.rollSp - this.roll) * Math.min(1, dt * 2.5);
      this.pitch += (this.pitchSp - this.pitch) * Math.min(1, dt * 2.0);
    }
    this.roll = ((this.roll + 180) % 360 + 360) % 360 - 180;
    this.pitch = clamp(this.pitch, -60, 60);
    if (this.airborne) {
      const stall = this.V < 7.5;
      const vzT = this.V * Math.sin((this.pitch - 3) * D2R) * Math.cos(this.roll * D2R) - (stall ? 3 : 0) - (Math.abs(this.roll) > 60 ? 2 : 0);
      this.vz += (vzT - this.vz) * Math.min(1, dt * 2);
      if (stall) this.pitch -= 15 * dt;
      this.yaw += (g * Math.tan(clamp(this.roll, -80, 80) * D2R) / Math.max(this.V, 5)) / D2R * dt;
      this.alt += this.vz * dt;
      if (this.alt <= 0) {
        if (this.vz < -2.5 || Math.abs(this.roll) > 30) this.ev(2, `touchdown too hard (${this.vz.toFixed(1)} m/s) - demo resets`);
        this.alt = 0; this.vz = 0; this.airborne = 0;
        if (this.phase !== "FLARE") this.setPhase("ROLLOUT");
      }
      if (this.phase !== "MANUAL" && this.phase !== "RECOVER" && Math.abs(this.roll) > 70) { this.faults |= 128; this.ev(2, "attitude upset; recovering"); this.setPhase("RECOVER"); }
    } else {
      this.roll *= 0.9; this.pitch += (0 - this.pitch) * Math.min(1, dt * 3); this.vz = 0;
    }
    this.yaw = (this.yaw + 360) % 360;
    const windE = 2.0;  // 2 m/s wind from the west
    this.x += this.V * Math.cos(this.yaw * D2R) * dt;
    this.y += (this.V * Math.sin(this.yaw * D2R) + (this.airborne ? windE : 0)) * dt;
    // surfaces (deg, standard convention) from the control errors
    if (this.phase === "MANUAL" && this.man) {
      this.ail = -this.man.roll * 20; this.elev = -this.man.pitch * 20; this.rud = -this.man.yaw * 20;
    } else if (this.armed) {
      this.ail = clamp(-(this.rollSp - this.roll) * 0.8, -20, 20);
      this.elev = clamp(-(this.pitchSp - this.pitch) * 1.2 - 1, -20, 20);
      this.rud = clamp(-this.ail * 0.2, -20, 20);
    } else { this.ail *= 0.9; this.elev *= 0.9; this.rud *= 0.9; }
    // IMU (body FRD, specific force)
    const r = this.roll * D2R, p = this.pitch * D2R, n = () => (Math.random() - 0.5) * (0.05 + 0.5 * this.thr);
    const dV = (this.V - prevV) / dt;
    this.acc = [dV + g * Math.sin(p) + n(), n(), -g * Math.cos(p) / Math.max(0.3, Math.cos(this.airborne ? r : 0)) + n()];
    const rr = this.airborne ? g * Math.tan(r) / Math.max(this.V, 5) : 0;
    this.gyro = [n() * 0.1, n() * 0.1 + (this.pitchSp - this.pitch) * 0.01, rr + n() * 0.1];
  }
  holdAlt(base) {
    const e = this.altSp - this.alt;
    this.pitchSp = clamp(e * 0.6 - this.vz * 1.0 + 2, -8, 12);
    return clamp(base + e * 0.03, 0.2, 1);
  }
  cruise(dt) {
    this.missionT += dt;
    // rectangle-ish circuit: 12 s legs, 180 deg turns at 25 deg bank
    if (!this.turning) { this.rollSp = 0; this.legT += dt; if (this.legT > 12) { this.turning = true; this.turnStart = this.yaw; } }
    else {
      this.rollSp = 25;
      const turned = ((this.yaw - this.turnStart) + 360) % 360;
      if (turned > 175 && turned < 300) { this.turning = false; this.legT = 0; }
    }
    if (this.missionT > 75 && !this.turning) this.setPhase("APPRCH");
  }
  finish() { this.ev(0, "mission complete"); this.armed = 0; this.armReq = false; this.thr = 0; this.ev(0, "DISARMED"); this.setPhase("DISARM"); this.airborne = 0; this.faults &= ~(128); }

  messages() {
    const T = Math.round(this.t * 1000), m = {};
    const alt = this.alt, V = this.V;
    const agl = alt / Math.max(0.3, Math.cos(this.roll * Math.PI / 180) * Math.cos(this.pitch * Math.PI / 180));
    const us = (deg) => Math.round(1500 + deg * 500 / 30);
    m.ATT = { t_ms: T, roll: this.roll, pitch: this.pitch, yaw: this.yaw, roll_sp: this.rollSp, pitch_sp: this.pitchSp, p_dps: this.gyro[0] * 57.3, q_dps: this.gyro[1] * 57.3, r_dps: this.gyro[2] * 57.3 };
    m.IMU = { t_ms: T, ax: this.acc[0], ay: this.acc[1], az: this.acc[2], gx: this.gyro[0], gy: this.gyro[1], gz: this.gyro[2], imu_ok: 1 };
    m.ALT = { t_ms: T, alt, alt_sp: this.altSp, agl: alt, vz: this.vz, airspeed: V, range_m: agl, range_valid: agl < 8 && Math.abs(this.roll) < 40 ? 1 : 0 };
    m.SEN = { t_ms: T, baro_pa: 101325 * Math.pow(1 - 2.25577e-5 * (alt + 70), 5.25588) + (Math.random() - .5) * 2, baro_temp_c: 14.6, baro_ok: 1, range_ok: 1, diff_pa: 0.5 * 1.225 * V * V, airspeed_ok: 1, battery_ok: 1, imu_ok: 1 };
    m.OUT = { t_ms: T, armed: this.armed, throttle: this.thr, ail_l: this.ail, ail_r: -this.ail, elev: this.elev, rud: this.rud, us_ail_l: us(this.ail), us_ail_r: us(-this.ail), us_elev: us(this.elev), us_rud: us(this.rud), us_esc: Math.round(1000 + 1000 * this.thr) };
    m.SYS = { t_ms: T, phase: this.phase, mission: this.latched, mission_select: this.mission, armed: this.armed, airborne: this.airborne, calibrated: 1, faults: this.faults, batt_v: this.battV, batt_warn_v: 10.5, batt_crit_v: 9.9, loop_ms: 5 + Math.random() * 0.1, rc_ok: this.manualSeen && this.t - this.manT < 1 ? 1 : 0, gcs_manual: this.gcsManual };
    const mm = this.man && this.t - this.manT < 1 ? this.man : null;
    m.RC = { t_ms: T, rc_ok: m.SYS.rc_ok, ch1: mm ? 1500 + 500 * mm.roll : 1500, ch2: mm ? 1500 + 500 * mm.pitch : 1500, ch3: mm ? 1000 + 1000 * mm.throttle : 1000, ch4: mm ? 1500 + 500 * mm.yaw : 1500, ch5: mm && mm.enable ? 2000 : 1000, ch6: 1500 };
    // Hardware that v1 does not have yet - shown so you can see these screens.
    const lat0 = 45.0, lon0 = -75.0;
    m.GPS = { t_ms: T, fix: 3, sats: 11, lat: lat0 + this.x / 111320, lon: lon0 + this.y / (111320 * Math.cos(lat0 * Math.PI / 180)), alt_msl: 70 + alt, gs: V + (this.airborne ? 2 * Math.sin(this.yaw * Math.PI / 180) : 0), track: this.yaw };
    const rpm = 1000 * this.battV * this.thr * 0.85;
    m.ESC = { t_ms: T, rpm, current_a: 0.4 + 18 * Math.pow(this.thr, 1.6), temp_c: 25 + 20 * this.thr, esc_v: this.battV };
    // Pretend obstacle detector: two trees near the field.
    for (const [tx, ty, cls] of [[90, 40, "tree"], [-40, 120, "building"]]) {
      const dx = tx - this.x, dy = ty - this.y, d = Math.hypot(dx, dy);
      const brg = ((Math.atan2(dy, dx) * 180 / Math.PI - this.yaw + 540) % 360) - 180;
      if (Math.abs(brg) < 30 && d < 110) m.OBS = { t_ms: T, cls, conf: clamp(1 - d / 160, 0.3, 0.95), bearing: brg, elev: Math.atan2(-alt + 6, d) * 180 / Math.PI, dist_m: d };
    }
    m.CAM = { t_ms: T, recording: this.rec ? 1 : 0, photos: this.photos, free_mb: 3500 };
    return m;
  }
}
const DEMO_PARAMS = {
  roll_kp: [1.2, "roll angle -> aileron gain"], roll_kd: [0.12, "roll rate damping"],
  pitch_kp: [1.4, "pitch angle -> elevator gain"], pitch_kd: [0.15, "pitch rate damping"],
  target_alt_m: [30, "cruise altitude above take-off"], cruise_throttle: [0.55, "cruise throttle"],
  batt_warn_v: [10.5, "battery warning voltage"], batt_crit_v: [9.9, "battery critical voltage"],
};

let demo = null, demoTimer = null, demoT0 = 0;
function startDemo() {
  S.demo = true;
  demo = new DemoAircraft();
  closeModal();
  $("#demo-pill").classList.remove("hidden");
  consoleLine("# demo mode: simulated aircraft in the browser (try: mission 3, then Hold to ARM)", "frame");
  flashFeedback("Demo: choose mission 3 (circuit) and hold ARM to take off.");
  let last = now(), sinceUi = 0;
  const counts = {};
  clearInterval(demoTimer);
  demoTimer = setInterval(() => {
    const t = now(); let dt = Math.min(0.1, t - last); last = t;
    while (dt > 0) { const h = Math.min(dt, 0.02); demo.step(h); dt -= h; }
    sinceUi += 1;
    if (manual.engaged || manual.releaseUntil > t) demo.manual(manual.payload());
    if (sinceUi >= 1) {
      sinceUi = 0;
      const msgs = demo.messages(), age = {};
      for (const k in msgs) { age[k] = 0.02; counts[k] = (counts[k] || 0) + 1; }
      onState({ msgs, age, link: { connected: true, kind: "demo", description: "demo (in browser)", status: "demo", last_rx_age: 0.02, rates: Object.fromEntries(Object.keys(msgs).map((k) => [k, 20])), bad_frames: 0, lines: 0, tx: 0, log: null }, camera: { status: "streaming", fps: 15, recording: demo.rec ? { file: "demo", seconds: demo.t - demo.recT, frames: 0 } : null, photos: demo.photos } });
    }
  }, 50);
}
function stopDemo() {
  S.demo = false; clearInterval(demoTimer); demo = null;
  $("#demo-pill").classList.add("hidden");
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
};

function setupCanvas(cv) {
  const dpr = window.devicePixelRatio || 1;
  const w = cv.clientWidth, h = cv.clientHeight;
  if (!w || !h) return null;
  if (cv.width !== Math.round(w * dpr) || cv.height !== Math.round(h * dpr)) {
    cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr);
  }
  const ctx = cv.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, w, h };
}
function cssVar(n) { return getComputedStyle(document.body).getPropertyValue(n).trim(); }

function drawChart(el, def) {
  let cv = el.querySelector("canvas");
  if (!cv) { cv = document.createElement("canvas"); cv.className = "fill"; el.appendChild(cv); }
  const c = setupCanvas(cv); if (!c) return;
  const { ctx, w, h } = c;
  const text = cssVar("--muted"), grid = cssVar("--line"), fg = cssVar("--text");
  ctx.clearRect(0, 0, w, h);
  const t1 = now(), win = 30, t0 = t1 - win;
  const L = 46, R = 8, T = 20, B = 18, pw = w - L - R, ph = h - T - B;
  let lo = Infinity, hi = -Infinity, any = false;
  for (const [k] of def.s) for (const [t, v] of H[k] || []) if (t >= t0) { lo = Math.min(lo, v); hi = Math.max(hi, v); any = true; }
  const lines = def.lines ? def.lines() : [];
  for (const [v] of lines) { lo = Math.min(lo, v); hi = Math.max(hi, v); }
  if (def.zero) { lo = Math.min(lo, 0); hi = Math.max(hi, 0); }
  if (def.min != null) lo = def.min; if (def.max != null) hi = def.max;
  if (!any && !lines.length) { lo = 0; hi = 1; }
  if (hi - lo < 1e-6) { hi += 0.5; lo -= 0.5; }
  const pad = (hi - lo) * 0.08; if (def.min == null) lo -= pad; if (def.max == null) hi += pad;
  const X = (t) => L + (t - t0) / win * pw, Y = (v) => T + (1 - (v - lo) / (hi - lo)) * ph;
  // grid + labels
  ctx.font = "11px " + cssVar("--mono"); ctx.fillStyle = text; ctx.strokeStyle = grid; ctx.lineWidth = 1;
  const step = niceStep((hi - lo) / 4);
  for (let v = Math.ceil(lo / step) * step; v <= hi + 1e-9; v += step) {
    const y = Math.round(Y(v)) + 0.5;
    ctx.beginPath(); ctx.moveTo(L, y); ctx.lineTo(w - R, y); ctx.stroke();
    ctx.textAlign = "right"; ctx.fillText(+v.toFixed(4) + "", L - 5, y + 4);
  }
  ctx.textAlign = "center";
  for (let s = 0; s <= win; s += 10) ctx.fillText(s === win ? "now" : `-${win - s}s`, X(t0 + s), h - 4);
  for (const [v, col, label] of lines) {
    ctx.strokeStyle = col; ctx.setLineDash([3, 3]); ctx.beginPath(); ctx.moveTo(L, Y(v)); ctx.lineTo(w - R, Y(v)); ctx.stroke(); ctx.setLineDash([]);
    ctx.fillStyle = col; ctx.textAlign = "left"; ctx.fillText(label, L + 4, Y(v) - 3);
  }
  // series
  let lx = L;
  ctx.textAlign = "left"; ctx.font = "12px " + cssVar("--sans");
  for (const [k, label, col, dash] of def.s) {
    const data = H[k] || [];
    ctx.strokeStyle = col; ctx.lineWidth = 1.6; ctx.setLineDash(dash ? [5, 4] : []);
    ctx.beginPath(); let started = false, prev = null;
    for (const [t, v] of data) {
      if (t < t0) continue;
      const x = X(t), y = Y(clamp(v, lo - (hi - lo), hi + (hi - lo)));
      if (!started || (prev != null && t - prev > 1.5)) { ctx.moveTo(x, y); started = true; } else ctx.lineTo(x, y);
      prev = t;
    }
    ctx.stroke(); ctx.setLineDash([]);
    const last = data.length ? data[data.length - 1][1] : NaN;
    const lab = `${label} ${num(last) ? (+last.toFixed(Math.abs(last) >= 100 ? 0 : 2)) : "—"}`;
    ctx.fillStyle = col; ctx.fillRect(lx, 6, 10, 3);
    ctx.fillStyle = fg; ctx.fillText(lab, lx + 14, 12);
    lx += ctx.measureText(lab).width + 30;
  }
  ctx.fillStyle = text; ctx.textAlign = "right"; ctx.font = "11px " + cssVar("--sans"); ctx.fillText(def.unit || "", w - R, 12);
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
  // --- tapes
  const bg = "rgba(10,14,20,.88)";
  const aspd = airspeedAvailable() ? alt.airspeed : null;
  drawTape(ctx, 0, 0, tapeW, ah, aspd, 1, 5, "m/s", "AIRSPEED", bg, null, "left");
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
  ctx.fillText(yaw != null ? `HDG ${yaw.toFixed(0).padStart(3, "0")}°` : "HDG —", 6, ah + 21);
  ctx.textAlign = "right"; ctx.fillStyle = "#aaa"; ctx.font = "11px " + cssVar("--sans");
  ctx.fillText(fresh("GPS", 3) ? "GPS" : "REL", w - 6, ah + 21);
}

function drawTape(ctx, x, y, w, h, val, minor, major, unit, title, bg, bug, side) {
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
const alertState = { acked: {}, lastBeep: {}, spoken: {} };
let audioCtx = null;
function beep(freq = 880, dur = 0.18, times = 1) {
  if (S.muted) return;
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
function speak(text) {
  if (S.muted || !S.settings.speech || !window.speechSynthesis) return;
  try { const u = new SpeechSynthesisUtterance(text); u.rate = 1.05; speechSynthesis.speak(u); } catch (e) { /* ignore */ }
}

function computeAlerts() {
  const a = [];
  const L = S.link, sys = msg("SYS");
  const armed = sys && sys.armed;
  if (!S.backend && !S.demo) a.push({ id: "nobackend", level: "info", text: "Ground-station program not running. Start it with: python3 ground/gcs.py  — or try Demo mode (Connection…)." });
  else if (!L.connected && !S.demo) a.push({ id: "nolink", level: "info", text: "No telemetry link. Click Connection… to choose the USB port, radio or simulator." });
  else if (L.connected && L.last_rx_age != null && L.last_rx_age > 2) a.push({ id: "linklost", level: armed ? "crit" : "warn", text: `Telemetry lost for ${L.last_rx_age.toFixed(0)} s` + (armed ? " — the plane continues its mission on its own" : ""), say: "Telemetry lost" });
  else if (L.connected && !sys && L.lines > 0) a.push({ id: "nosys", level: "info", text: "Receiving text but no telemetry frames — is the firmware up to date?" });
  const b = battInfo();
  if (b && b.level === "crit") a.push({ id: "battcrit", level: "crit", text: `BATTERY CRITICAL ${b.v.toFixed(2)} V (${b.cell.toFixed(2)} V/cell) — LAND NOW`, say: "Battery critical. Land now.", flash: true });
  else if (b && b.level === "warn") a.push({ id: "battlow", level: "warn", text: `Battery low ${b.v.toFixed(2)} V (${b.cell.toFixed(2)} V/cell) — plan to land`, say: "Battery low" });
  if (sys) {
    FAULTS.forEach(([n, t, lvl], i) => {
      if (i === 4 || i === 5) return; // battery shown above
      if (sys.faults & (1 << i)) a.push({ id: "f" + n, level: lvl, text: t, say: lvl === "crit" ? t : null });
    });
    if (sys.phase === "EMLAND") a.push({ id: "emland", level: "crit", text: "Emergency landing in progress", say: "Emergency landing", flash: true });
    if (sys.phase === "GLIDEFS") a.push({ id: "glide", level: "crit", text: "IMU failed — motor off, gliding down", say: "I M U failed. Gliding.", flash: true });
  }
  if (manual.engaged && sys && sys.rc_ok && !sys.gcs_manual && msg("RC") && msg("RC").ch5 < 1700 && !S.demo)
    a.push({ id: "rcprio", level: "info", text: "You requested manual control, but the plane is not in manual yet (a real RC receiver has priority, or the link is slow)." });
  if (S.camera && S.camera.recording) a.push({ id: "rec", level: "info", text: `● Recording video ${S.camera.recording.seconds.toFixed(0)} s` });
  return a;
}

function renderAlerts() {
  const list = computeAlerts();
  const box = $("#alerts"), t = now();
  const active = new Set(list.map((x) => x.id));
  for (const id in alertState.acked) if (!active.has(id)) delete alertState.acked[id];
  for (const id in alertState.spoken) if (!active.has(id)) delete alertState.spoken[id];
  const order = { crit: 0, warn: 1, info: 2 };
  list.sort((x, y) => order[x.level] - order[y.level]);
  box.innerHTML = list.slice(0, 5).map((x) => `<div class="alert ${x.level} ${x.flash && !alertState.acked[x.id] ? "flash" : ""}">
    <span class="icon">${x.level === "crit" ? "⛔" : x.level === "warn" ? "⚠" : "ℹ"}</span><span class="msg">${esc(x.text)}</span>
    ${x.level !== "info" ? `<button class="small" data-ack="${x.id}">${alertState.acked[x.id] ? "silenced" : "Silence"}</button>` : ""}</div>`).join("");
  for (const x of list) {
    if (x.level === "info" || alertState.acked[x.id]) continue;
    const period = x.level === "crit" ? 2.5 : 12;
    if (!alertState.lastBeep[x.id] || t - alertState.lastBeep[x.id] > period) {
      alertState.lastBeep[x.id] = t;
      beep(x.level === "crit" ? 1200 : 760, 0.15, x.level === "crit" ? 3 : 2);
    }
    if (x.say && !alertState.spoken[x.id]) { alertState.spoken[x.id] = true; speak(x.say); }
  }
}

// ===========================================================================
// Rendering
// ===========================================================================
function setText(id, html) { const el = document.getElementById(id); if (el && el.innerHTML !== html) el.innerHTML = html; }
function setTag(id, text, cls) { const el = document.getElementById(id); if (!el) return; el.textContent = text; el.className = "tag " + (cls || ""); }
function kv(rows) { return rows.map(([k, v]) => `<span class="k">${k}</span><span class="v">${v}</span>`).join(""); }

function renderTop() {
  const L = S.link, sys = msg("SYS");
  const lp = $("#link-pill");
  let cls = "", text = "Not connected";
  if (S.demo) { cls = "ok"; text = "Demo"; }
  else if (!S.backend) { cls = "crit"; text = "No ground-station program"; }
  else if (L.connected) {
    const age = L.last_rx_age;
    if (age == null || age > 2) { cls = "crit"; text = `${L.description} · no data`; }
    else if (age > 0.7) { cls = "warn"; text = `${L.description} · slow`; }
    else { cls = "ok"; text = L.description; }
  }
  lp.className = "pill " + cls; $("#link-text").textContent = text;
  const ph = sys ? sys.phase : null;
  $("#phase-short").textContent = ph ? (PHASES[ph] ? PHASES[ph][0] : ph) : "—";
  $("#phase-pill").className = "pill " + (ph === "EMLAND" || ph === "GLIDEFS" || ph === "RECOVER" ? "crit" : ph === "MANUAL" ? "warn" : "");
  const ap = $("#armed-pill");
  ap.textContent = sys && sys.armed ? "ARMED" : "DISARMED"; ap.className = "pill " + (sys && sys.armed ? "armed" : "");
  const b = battInfo(), bp = $("#batt-pill");
  if (b) {
    $("#batt-text").textContent = `${b.v.toFixed(2)} V · ${b.pct.toFixed(0)}%`;
    $("#batt-fill").style.width = b.pct + "%";
    bp.style.color = b.level === "crit" ? "var(--crit)" : b.level === "warn" ? "var(--warn)" : "var(--ok)";
    bp.className = "pill batt" + (b.level === "crit" ? " crit" : "");
  } else { $("#batt-text").textContent = "— V"; $("#batt-fill").style.width = "0"; bp.style.color = ""; }
  const ft = S.flightTime || 0;
  $("#flight-time").textContent = `⏱ ${String(Math.floor(ft / 60)).padStart(2, "0")}:${String(Math.floor(ft % 60)).padStart(2, "0")}`;
  $("#btn-manual").className = "small" + (manual.engaged ? " warnbtn" : "");
}

function renderSimple() {
  const alt = msg("ALT"), att = msg("ATT"), sys = msg("SYS"), out = msg("OUT"), gps = fresh("GPS", 3) ? msg("GPS") : null;
  // speed
  if (airspeedAvailable()) {
    setText("s-speed", `${alt.airspeed.toFixed(1)}<small>m/s</small>`);
    setText("s-speed-sub", `${(alt.airspeed * 3.6).toFixed(0)} km/h airspeed` + (gps ? ` · ground ${gps.gs.toFixed(1)} m/s` : " · ground speed needs GPS"));
    setTag("spd-tag", "airspeed (pitot)", "ok");
  } else if (gps) {
    setText("s-speed", `${gps.gs.toFixed(1)}<small>m/s</small>`);
    setText("s-speed-sub", `${(gps.gs * 3.6).toFixed(0)} km/h ground speed (GPS) · no airspeed sensor`);
    setTag("spd-tag", "ground speed (GPS)", "warn");
  } else {
    setText("s-speed", `—<small>m/s</small>`);
    setText("s-speed-sub", "No airspeed sensor or GPS fitted. Add the MS4525DO pitot to see speed.");
    setTag("spd-tag", "not fitted", "");
  }
  // direction
  const yaw = gps ? gps.track : att ? att.yaw : null;
  setText("s-heading", `${num(yaw) ? yaw.toFixed(0).padStart(3, "0") : "—"}<small>°</small>`);
  setText("s-heading-sub", gps ? `GPS track · heading ${att ? att.yaw.toFixed(0) : "—"}° (relative)` : "relative to power-up, from the gyro (drifts slowly; no compass/GPS)");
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
  ["sep", "Flight"], ["overview", "Overview"], ["attitude", "Attitude"],
  ["sep", "Sensors"], ["imu", "IMU"], ["altitude", "Altitude & baro"], ["range", "Rangefinder"], ["airspeed", "Airspeed"], ["battery", "Battery"], ["gps", "GPS & map"], ["camera", "Camera & vision"],
  ["sep", "Outputs"], ["motor", "Motor & ESC"], ["surfaces", "Control surfaces"], ["rc", "RC & manual input"],
  ["sep", "System"], ["health", "Health & faults"], ["events", "Events"], ["console", "Console"], ["params", "Parameters"], ["link", "Link"], ["settings", "Settings"],
];
let curTab = load("tab", "overview");
function buildTabs() {
  const nav = $("#tabs");
  nav.innerHTML = TABS.map(([id, label]) => id === "sep" ? `<div class="sep">${label}</div>` : `<button data-tab="${id}">${label}<span class="st" id="st-${id}"></span></button>`).join("");
  nav.addEventListener("click", (e) => { const b = e.target.closest("button[data-tab]"); if (b) showTab(b.dataset.tab); });
  showTab(curTab);
}
function showTab(id) {
  curTab = id; store("tab", id);
  $$("#tabs button").forEach((b) => b.classList.toggle("on", b.dataset.tab === id));
  $$(".panel").forEach((p) => p.classList.toggle("on", p.dataset.tab === id));
  if (id === "params" && !Object.keys(S.params).length && (S.link.connected || S.demo)) sendCmd("params");
}
function tabStatus(id, cls) { const el = document.getElementById("st-" + id); if (el) el.className = "st " + (cls || ""); }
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
  tabStatus("motor", out && out.armed ? "warn" : out ? "ok" : ""); tabStatus("surfaces", out ? "ok" : "");

  const panel = $(".panel.on"); if (!panel) return;
  // charts in the visible panel only
  $$(".chart[data-chart]", panel).forEach((el) => drawChart(el, CHARTS[el.dataset.chart]));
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
        ["Loop time", sys ? fmt(sys.loop_ms, 2, "ms") : "—"],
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
        }).join("") + `<tr><td>|a| magnitude</td><td class="num">${fmt(mag, 2)}</td><td colspan="2" class="muted">${num(mag) ? (mag / 9.81).toFixed(2) + " g" : ""}</td></tr>`);
      break;
    }
    case "altitude":
      setText("alt-kv", kv([["Altitude (fused)", fmt(alt && alt.alt, 2, "m")], ["Setpoint", fmt(alt && alt.alt_sp, 1, "m")], ["AGL", fmt(alt && alt.agl, 2, "m")],
        ["Climb rate", fmt(alt && alt.vz, 2, "m/s")], ["Static pressure", fmt(sen && sen.baro_pa, 1, "Pa")], ["Baro temperature", fmt(sen && sen.baro_temp_c, 1, "°C")],
        ["Barometer healthy", sen ? (sen.baro_ok ? "yes" : "NO") : "—"]]));
      break;
    case "range":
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
        ["Flight controller flags", (sys.faults & 32 ? "CRITICAL " : "") + (sys.faults & 16 ? "LOW" : "") || "none"], ["Capacity (setting)", S.settings.battery_mah + " mAh"]] : [["Battery", "no data"]]));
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
      setText("gps-note", gps ? (S.demo ? "Demo mode simulates a GPS so you can see this tab. <b>v1 hardware has no GPS</b>: on the real plane this tab stays empty until one is added." : "GPS data is arriving: position, ground speed and track are shown on every screen.") :
        "No GPS is fitted in v1. Without it the plane knows its attitude and height but not where it is, so <b>ground speed, track and position are unavailable</b> and wind will drift the landing point. This tab fills in automatically when a GPS module is added (GPS message).");
      break;
    }
    case "camera": renderObs(); break;
    case "health": renderHealth(); break;
    case "link": {
      const L = S.link;
      setText("link-kv", kv([["Link", S.demo ? "demo (in browser)" : L.connected ? esc(L.description) : "not connected"], ["Status", esc(L.status || "—")],
        ["Last frame", L.last_rx_age != null ? L.last_rx_age.toFixed(2) + " s ago" : "—"], ["Lines received", L.lines ?? "—"], ["Damaged frames", L.bad_frames ?? "—"],
        ["Frames sent", L.tx ?? "—"], ["Log file", L.log ? "ground/" + esc(L.log) : "—"]]));
      const expect = { SYS: [2, 4], ATT: [10, 25], ALT: [5, 10], OUT: [5, 10], IMU: [5, 25], RC: [2, 5], SEN: [1, 2] };
      setText("rate-table", `<tr><th>Message</th><th>Rate (Hz)</th><th>Expected radio / USB</th><th>Age</th></tr>` +
        Object.keys({ ...expect, ...(L.rates || {}) }).map((k) => `<tr><td class="mono">${k}</td><td class="num">${fmt((L.rates || {})[k] ?? 0, 1)}</td><td class="num">${expect[k] ? expect[k].join(" / ") : "—"}</td><td class="num">${S.age[k] != null ? S.age[k].toFixed(1) + " s" : "—"}</td></tr>`).join(""));
      break;
    }
  }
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
  if (!mapTrack.length) { ctx.fillStyle = cssVar("--muted"); ctx.font = "13px " + cssVar("--sans"); ctx.textAlign = "center"; ctx.fillText("No GPS position yet", w / 2, h / 2); return; }
  let r = 30; for (const [n, e] of mapTrack) r = Math.max(r, Math.abs(n) * 1.15, Math.abs(e) * 1.15);
  const sc = Math.min(w, h) / 2 / r, X = (e) => w / 2 + e * sc, Y = (n) => h / 2 - n * sc;
  ctx.strokeStyle = cssVar("--line"); ctx.lineWidth = 1; ctx.font = "11px " + cssVar("--mono"); ctx.fillStyle = cssVar("--muted");
  const st = niceStep(r / 2);
  for (let v = -Math.floor(r / st) * st; v <= r; v += st) { ctx.beginPath(); ctx.moveTo(X(v), 0); ctx.lineTo(X(v), h); ctx.moveTo(0, Y(v)); ctx.lineTo(w, Y(v)); ctx.stroke(); }
  ctx.fillText(`grid ${st} m · N up`, 6, 14);
  ctx.strokeStyle = COLORS.a; ctx.lineWidth = 2; ctx.beginPath();
  mapTrack.forEach(([n, e], i) => (i ? ctx.lineTo(X(e), Y(n)) : ctx.moveTo(X(e), Y(n)))); ctx.stroke();
  ctx.fillStyle = COLORS.c; ctx.beginPath(); ctx.arc(X(0), Y(0), 5, 0, 7); ctx.fill();
  const [n, e] = mapTrack[mapTrack.length - 1], g = msg("GPS");
  ctx.save(); ctx.translate(X(e), Y(n)); ctx.rotate((g ? g.track : 0) * Math.PI / 180);
  ctx.fillStyle = "#ffd33d"; ctx.beginPath(); ctx.moveTo(0, -10); ctx.lineTo(7, 8); ctx.lineTo(0, 4); ctx.lineTo(-7, 8); ctx.closePath(); ctx.fill(); ctx.restore();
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
  const o = fresh("OBS", 1.5) ? msg("OBS") : null;
  const t = now();
  if (o && !detections.some((d) => d.t_ms === o.t_ms)) detections.push({ ...o, seen: t });
  while (detections.length && detections[0].seen < t - 1.5) detections.shift();
  if (detections.length > 20) detections.splice(0, detections.length - 20);
}
function renderObs() {
  const list = detections.slice(-8).reverse();
  setTag("obs-tag", fresh("OBS", 5) ? "detector active" : "no detector", fresh("OBS", 5) ? "ok" : "");
  setText("obs-table", `<tr><th>Object</th><th>Confidence</th><th>Bearing</th><th>Distance</th></tr>` + (list.length ? list.map((d) => `<tr><td>${esc(d.cls)}</td><td class="num">${(d.conf * 100).toFixed(0)}%</td><td class="num">${d.bearing > 0 ? "right " : "left "}${Math.abs(d.bearing).toFixed(0)}°</td><td class="num">${fmt(d.dist_m, 0, "m")}</td></tr>`).join("") : `<tr><td colspan="4" class="muted">nothing detected</td></tr>`));
  const s = list[0];
  setText("cam-detect-s", s ? `<span class="tag warn">⚠ ${esc(s.cls)} ${s.bearing > 0 ? "right" : "left"} ${Math.abs(s.bearing).toFixed(0)}°, ${s.dist_m.toFixed(0)} m</span>` : "");
}

// ===========================================================================
// Camera view
// ===========================================================================
function renderCamera() {
  const cam = S.camera || {};
  const streaming = cam.status === "streaming";
  for (const box of $$("[data-camview]")) {
    if (S.demo) {
      let cv = box.querySelector("canvas.demo");
      if (!cv) { box.innerHTML = ""; cv = document.createElement("canvas"); cv.className = "demo"; cv.width = 320; cv.height = 240; box.appendChild(cv); }
      drawDemoCamera(cv);
    } else if (S.backend && streaming) {
      if (!box.querySelector("img")) box.innerHTML = `<img src="camera/stream" alt="camera"><canvas class="overlay" width="320" height="240"></canvas>`;
    } else {
      const txt = !S.backend ? "Camera needs the ground-station program." : cam.status && cam.status !== "off" ? esc(cam.status) : "Camera off. Set its address in Settings, then Start camera (Developer → Camera).";
      if (!box.querySelector(".camnone") || box.querySelector(".camnone").innerHTML !== txt) box.innerHTML = `<div class="camnone">${txt}</div>`;
    }
    let rd = box.querySelector(".recdot");
    if (cam.recording && !rd) { rd = document.createElement("div"); rd.className = "recdot"; box.appendChild(rd); }
    if (rd) { if (cam.recording) rd.textContent = `● REC ${cam.recording.seconds.toFixed(0)} s`; else rd.remove(); }
    const ov = box.querySelector("canvas.overlay");
    if (ov) drawDetections(ov.getContext("2d"), ov.width, ov.height);
  }
  const tag = S.demo ? "demo picture" : cam.status === "streaming" ? `${fmt(cam.fps, 0)} fps` : cam.status || "off";
  setTag("cam-tag", tag, streaming ? "ok" : ""); setTag("cam-tag-s", tag, streaming ? "ok" : "");
  const rec = !!cam.recording;
  for (const id of ["btn-rec", "btn-rec2"]) { const b = document.getElementById(id); if (b) { b.textContent = rec ? "⏹ Stop recording" : "⏺ Record"; b.className = rec ? "danger" : ""; } }
  setText("cam-info", S.demo ? "Demo: synthetic picture drawn from the simulated attitude." : `Status: ${esc(cam.status || "off")} · photos this session: ${cam.photos ?? 0}${cam.ffmpeg === false ? " · ffmpeg not found: videos stay as .mjpeg (VLC plays them)" : ""}`);
}
function drawDemoCamera(cv) {
  const ctx = cv.getContext("2d"), w = cv.width, h = cv.height, a = msg("ATT"), al = msg("ALT");
  const roll = a ? a.roll : 0, pitch = a ? a.pitch : 0, alt = al ? al.alt : 0;
  ctx.save(); ctx.translate(w / 2, h / 2); ctx.rotate(-roll * Math.PI / 180); ctx.translate(0, pitch * 5);
  const g = ctx.createLinearGradient(0, -h, 0, 0); g.addColorStop(0, "#5b8fd6"); g.addColorStop(1, "#bcd6f2");
  ctx.fillStyle = g; ctx.fillRect(-w * 2, -h * 2, w * 4, h * 2);
  ctx.fillStyle = "#4f7a3a"; ctx.fillRect(-w * 2, 0, w * 4, h * 2);
  const yaw = a ? a.yaw : 0;
  for (let i = -8; i < 8; i++) { // field stripes move with yaw/altitude
    ctx.fillStyle = i % 2 ? "#5c8a44" : "#4a7536";
    const x = ((i * 60 - yaw * 4) % 960 + 960) % 960 - 480;
    ctx.fillRect(x, 4 + 40 / Math.max(1, alt * 0.2), 30, h * 2);
  }
  ctx.restore();
  drawDetections(ctx, w, h);
  ctx.fillStyle = "rgba(0,0,0,.5)"; ctx.fillRect(0, h - 18, w, 18);
  ctx.fillStyle = "#fff"; ctx.font = "11px monospace"; ctx.fillText(`DEMO CAM  alt ${alt.toFixed(1)} m`, 6, h - 5);
}
function drawDetections(ctx, w, h) {
  if (!ctx.canvas.classList.contains("demo")) ctx.clearRect(0, 0, w, h);
  for (const d of detections) {
    const x = w / 2 + (d.bearing / 31) * (w / 2), y = h / 2 - (d.elev / 24) * (h / 2);
    const s = clamp(2400 / Math.max(d.dist_m, 5), 14, 120);
    ctx.strokeStyle = "#ffd33d"; ctx.lineWidth = 2; ctx.strokeRect(x - s / 2, y - s, s, s * 1.3);
    ctx.fillStyle = "#ffd33d"; ctx.font = "bold 11px monospace";
    ctx.fillText(`${d.cls} ${(d.conf * 100).toFixed(0)}% ${d.dist_m.toFixed(0)}m`, x - s / 2, y - s - 4);
  }
}
function cameraAction(action) {
  if (S.demo) {
    if (action === "photo") { demo.photos++; toast("Demo: photo taken (nothing saved in demo mode)"); }
    if (action === "rec_start") { demo.rec = true; demo.recT = demo.t; toast("Demo: recording (nothing saved)"); }
    if (action === "rec_stop") { demo.rec = false; toast("Demo: recording stopped"); }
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
    if (!S.demo) wsSend({ type: "manual", ...manual.payload() });
  }
  if (!$("#manual").classList.contains("hidden")) renderManualPanel();
}
function renderManualPanel() {
  const sys = msg("SYS"), panel = $("#manual");
  panel.classList.toggle("engaged", manual.engaged);
  const active = sys && sys.gcs_manual;
  setTag("man-tag", manual.engaged ? (active ? "YOU HAVE CONTROL" : "requesting…") : "autopilot", manual.engaged ? (active ? "warn" : "") : "ok");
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
      <p>Demo mode simulates a plane inside this page so you can explore every screen, arm, fly a circuit and take manual control.</p>
      <div class="row"><button class="primary" id="c-demo">Start demo</button><button id="c-close">Close</button></div>`);
    $("#c-demo").onclick = startDemo; $("#c-close").onclick = closeModal;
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
    <h3>Demo</h3>
    <div class="row"><button id="c-demo">${S.demo ? "Stop demo" : "Start demo (simulated in the browser)"}</button></div>
    <div class="row" style="margin-top:14px;justify-content:flex-end">${L.connected ? `<button class="warnbtn" id="c-disc">Disconnect</button>` : ""}<button id="c-close">Close</button></div>`);
  const conn = (spec) => { if (S.demo) stopDemo(); wsSend({ type: "connect", spec }); closeModal(); flashFeedback("Connecting " + spec + " …"); };
  $("#c-serial").onclick = () => { const p = $("#c-port").value; if (p) conn(`serial:${p}@${$("#c-baud").value}`); };
  $("#c-refresh").onclick = openConnection;
  $("#c-udp").onclick = () => conn("udp:14560");
  $("#c-replay").onclick = () => { const l = $("#c-log").value; if (l) conn(`replay:${l.startsWith("/") ? l : "ground/" + l}@${$("#c-speed").value}`); };
  $("#c-demo").onclick = () => { if (S.demo) { stopDemo(); closeModal(); } else startDemo(); };
  $("#c-close").onclick = closeModal;
  if ($("#c-disc")) $("#c-disc").onclick = () => { wsSend({ type: "disconnect" }); closeModal(); };
}

function buildSettings() {
  const f = $("#settings-form"); if (!f) return;
  f.innerHTML = Object.entries(SETTING_INFO).map(([k, [label, hint]]) => {
    const v = S.settings[k];
    const input = typeof DEFAULT_SETTINGS[k] === "boolean" ? `<input type="checkbox" data-set="${k}" ${v ? "checked" : ""}>`
      : typeof DEFAULT_SETTINGS[k] === "number" ? `<input type="number" step="any" data-set="${k}" value="${v}">`
        : `<input type="text" data-set="${k}" value="${esc(v)}" style="width:100%">`;
    return `<div class="field"><label>${label}</label><div>${input} <span class="muted" style="font-size:12px">${hint}</span></div></div>`;
  }).join("") + `<p class="note">Camera: an ESP32-CAM (or XIAO ESP32-S3 Sense) running the standard <b>CameraWebServer</b> example joins your Wi-Fi or makes its own; enter its stream address above. The ground station keeps the only connection to the camera and shares it with every screen and the recorder.</p>`;
}
function saveSettings() {
  const vals = {};
  $$("[data-set]").forEach((el) => { const k = el.dataset.set; vals[k] = el.type === "checkbox" ? el.checked : el.type === "number" ? +el.value : el.value; });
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
  buildTabs(); buildSettings(); renderParams(); setupSticks();
  setMode(load("mode", "simple"));
  if (load("theme", "dark") === "sun") document.body.classList.add("sun");
  S.settings = { ...S.settings, ...load("settings", {}) };
  $("#mode-simple").onclick = () => setMode("simple");
  $("#mode-dev").onclick = () => setMode("dev");
  $("#btn-theme").onclick = () => { document.body.classList.toggle("sun"); store("theme", document.body.classList.contains("sun") ? "sun" : "dark"); };
  $("#btn-mute").onclick = () => { S.muted = !S.muted; $("#btn-mute").textContent = S.muted ? "🔕" : "🔔"; if (S.muted) try { speechSynthesis.cancel(); } catch (e) { /* none */ } };
  $("#btn-connect").onclick = openConnection;
  $("#btn-manual").onclick = () => { $("#manual").classList.toggle("hidden"); renderManualPanel(); };
  $("#btn-man-close").onclick = () => { manualRelease(manual.engaged ? "panel closed" : ""); $("#manual").classList.add("hidden"); };
  $("#btn-man-engage").onclick = () => (manual.engaged ? manualRelease("") : manualEngage());
  $("#man-rate").oninput = (e) => { manual.rate = e.target.value / 100; $("#man-rate-v").textContent = e.target.value + "%"; };
  $("#mission-sel").onchange = (e) => { e.target.dataset.touched = "1"; };
  $("#btn-mission").onclick = () => { sendCmd("mission " + $("#mission-sel").value); delete $("#mission-sel").dataset.touched; };
  $("#btn-calib").onclick = () => sendCmd("calib");
  $("#btn-disarm").onclick = () => sendCmd("disarm");
  // Hold-to-arm
  const arm = $("#btn-arm"), prog = arm.querySelector(".prog");
  let holdT = null, holdRaf = null;
  const cancel = () => { holdT = null; prog.style.width = "0"; cancelAnimationFrame(holdRaf); };
  const tick = () => {
    if (holdT == null) return;
    const f = (performance.now() - holdT) / 1500; prog.style.width = clamp(f, 0, 1) * 100 + "%";
    if (f >= 1) { cancel(); sendCmd("arm yes"); beep(520, 0.25, 2); return; }
    holdRaf = requestAnimationFrame(tick);
  };
  arm.addEventListener("pointerdown", () => { holdT = performance.now(); tick(); });
  ["pointerup", "pointerleave", "pointercancel"].forEach((ev) => arm.addEventListener(ev, cancel));
  // camera
  $("#btn-photo").onclick = $("#btn-photo2").onclick = () => cameraAction("photo");
  $("#btn-rec").onclick = $("#btn-rec2").onclick = () => cameraAction(S.camera && S.camera.recording ? "rec_stop" : "rec_start");
  $("#btn-cam-start").onclick = () => cameraAction("start");
  $("#btn-cam-stop").onclick = () => cameraAction("stop");
  // console
  $("#con-form").onsubmit = (e) => {
    e.preventDefault(); const v = $("#con-in").value.trim(); if (!v) return;
    consoleLine("> " + v, "tx");
    if (S.demo) demo.command(v); else if (!wsSend({ type: "raw", text: v })) consoleLine("not connected", "bad");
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
  $("#alerts").addEventListener("click", (e) => { const b = e.target.closest("[data-ack]"); if (b) { alertState.acked[b.dataset.ack] = true; try { speechSynthesis.cancel(); } catch (x) { /* none */ } } });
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
  window.addEventListener("pointerdown", () => { try { audioCtx = audioCtx || new (window.AudioContext || window.webkitAudioContext)(); audioCtx.resume(); } catch (e) { /* none */ } }, { once: true });
}

function frame() {
  try {
    updateTrack(); updateDetections();
    renderTop(); renderAlerts(); renderCamera();
    if (S.mode === "simple") renderSimple(); else renderDev();
    if (S.mode === "simple") renderObs();
  } catch (e) { console.error(e); }
}

setupUI();
connectBackend();
setInterval(frame, 100);
setInterval(manualTick, 50);
