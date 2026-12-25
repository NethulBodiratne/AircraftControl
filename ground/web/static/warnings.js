/* Cockpit-style warning system for the ground station.
 *
 * Like an airliner's alerting system: red WARNINGS (master warning, repeating
 * chime, voice) and amber CAUTIONS (master caution, single chime), plus
 * advisories. Each alert has a test on the latest telemetry, a spoken
 * callout and a sound. Thresholds come from Settings (stall speed, Vne,
 * bank and g limits ...), filled in by the Weight & Balance calculator once
 * the real aircraft is weighed.
 *
 * Loaded before app.js; uses its globals (S, msg, fresh, battInfo, H ...)
 * only inside functions.
 */
"use strict";

const WARN_DEFAULTS = {
  stall_speed: 7.4,      // m/s, wings level, v1 model at 1.1 kg
  vne: 25,               // m/s never-exceed speed
  bank_limit: 45,        // deg
  g_limit: 3.0,          // load factor (3D-printed structure!)
  max_alt_m: 120,        // legal ceiling in many countries (400 ft)
  sink_limit: 3.0,       // m/s below 50 m
  callouts: true,        // altitude callouts on landing
};

const W = {
  active: new Map(),     // id -> alert
  acked: new Set(),
  lastSpoken: {},
  lastSound: {},
  prev: {},              // previous values for rates / edges
  calloutsDone: new Set(),
  shaker: null, clacker: null,
};

// ---- sounds ------------------------------------------------------------------
function audio() {
  if (!S.gesture) return null;   // browsers only allow sound after a click
  try {
    audioCtx = audioCtx || new (window.AudioContext || window.webkitAudioContext)();
    if (audioCtx.state === "suspended") audioCtx.resume();
    return audioCtx;
  } catch (e) { return null; }
}
function tone(freq, start, dur, type = "sine", gain = 0.08, sweepTo = null) {
  const ac = audio(); if (!ac || S.muted) return;
  const o = ac.createOscillator(), g = ac.createGain();
  o.type = type; o.frequency.setValueAtTime(freq, ac.currentTime + start);
  if (sweepTo) o.frequency.linearRampToValueAtTime(sweepTo, ac.currentTime + start + dur);
  g.gain.setValueAtTime(0, ac.currentTime + start);
  g.gain.linearRampToValueAtTime(gain, ac.currentTime + start + 0.01);
  g.gain.setValueAtTime(gain, ac.currentTime + start + dur - 0.03);
  g.gain.linearRampToValueAtTime(0, ac.currentTime + start + dur);
  o.connect(g); g.connect(ac.destination);
  o.start(ac.currentTime + start); o.stop(ac.currentTime + start + dur + 0.02);
}
const SOUNDS = {
  warning() { [0, 0.18, 0.36].forEach((t) => tone(988, t, 0.15, "triangle", 0.12)); },          // triple chime
  caution() { tone(660, 0, 0.35, "triangle", 0.1); },                                          // single chime
  whoop() { tone(380, 0, 0.35, "sawtooth", 0.06, 1100); tone(380, 0.4, 0.35, "sawtooth", 0.06, 1100); },
  disconnect() { [0, 0.12, 0.24, 0.36].forEach((t, i) => tone(i % 2 ? 1046 : 1318, t, 0.11, "square", 0.05)); }, // cavalry charge
  callout() { tone(1200, 0, 0.06, "sine", 0.05); },
};
function continuous(kind, on) {
  // stick shaker (low rattle) and overspeed clacker: run while the condition lasts
  const slot = kind === "shaker" ? "shaker" : "clacker";
  const ac = on ? audio() : null;
  if (!on || S.muted || !ac) {
    if (W[slot]) { try { W[slot].stop(); } catch (e) { /* stopped */ } W[slot] = null; }
    return;
  }
  if (W[slot]) return;
  const o = ac.createOscillator(), g = ac.createGain(), lfo = ac.createOscillator(), lg = ac.createGain();
  if (kind === "shaker") { o.type = "square"; o.frequency.value = 38; lfo.frequency.value = 14; g.gain.value = 0.04; lg.gain.value = 0.04; }
  else { o.type = "square"; o.frequency.value = 900; lfo.frequency.value = 7; g.gain.value = 0.0; lg.gain.value = 0.05; lfo.type = "square"; }
  lfo.connect(lg); lg.connect(g.gain); o.connect(g); g.connect(ac.destination);
  o.start(); lfo.start();
  W[slot] = { stop() { o.stop(); lfo.stop(); } };
}
// ---- spoken alerts -----------------------------------------------------------
// Browsers only speak after the page has been clicked, may load their voices
// late, and Chrome can silently stall its speech queue; all handled here.
const VOICE = { status: "waiting for a click", voice: null, keep: [], lastStart: 0, pendingSince: 0 };
function pickVoice() {
  try {
    const vs = speechSynthesis.getVoices();
    if (!vs.length) return;
    VOICE.voice = vs.find((v) => /en[-_]US/i.test(v.lang) && /google|microsoft|samantha|aria|jenny/i.test(v.name)) ||
      vs.find((v) => /^en/i.test(v.lang)) || vs[0];
  } catch (e) { /* none */ }
}
function unlockSpeech() {           // call from a click handler
  if (!window.speechSynthesis) { VOICE.status = "not supported by this browser"; return; }
  try {
    pickVoice();
    speechSynthesis.onvoiceschanged = pickVoice;
    const u = new SpeechSynthesisUtterance(" ");
    u.volume = 0;
    speechSynthesis.speak(u);
    VOICE.status = "ready";
  } catch (e) { VOICE.status = "blocked: " + e.message; }
}
function speakNow(text, urgent) {
  if (S.muted || S.settings.speech === false || !window.speechSynthesis || !S.gesture) return;
  try {
    if (urgent && speechSynthesis.speaking) speechSynthesis.cancel();
    if (speechSynthesis.paused) speechSynthesis.resume();
    // Chrome sometimes stops speaking forever: unstick it.
    if (VOICE.pendingSince && now() - VOICE.pendingSince > 6) { speechSynthesis.cancel(); VOICE.pendingSince = 0; }
    const u = new SpeechSynthesisUtterance(text);
    if (VOICE.voice) u.voice = VOICE.voice;
    u.lang = VOICE.voice ? VOICE.voice.lang : "en-US";
    u.rate = 1.1; u.pitch = 0.85; u.volume = 1;
    u.onstart = () => { VOICE.lastStart = now(); VOICE.pendingSince = 0; VOICE.status = "speaking"; };
    u.onend = () => { VOICE.status = "ready"; VOICE.keep = VOICE.keep.filter((x) => x !== u); };
    u.onerror = (e) => { if (e.error !== "interrupted" && e.error !== "canceled") VOICE.status = "error: " + e.error; };
    VOICE.keep.push(u);              // keep a reference (Chrome drops unreferenced ones)
    if (VOICE.keep.length > 8) VOICE.keep.shift();
    if (!VOICE.pendingSince) VOICE.pendingSince = now();
    speechSynthesis.speak(u);
  } catch (e) { VOICE.status = "error: " + e.message; }
}
function say(text, id, every, urgent) {
  const t = now();
  if (W.lastSpoken[id] && t - W.lastSpoken[id] < (every || 1e9)) return;
  W.lastSpoken[id] = t;
  speakNow(text, urgent);
}
function testAlerts() {
  unlockSpeech();
  SOUNDS.warning();
  setTimeout(() => speakNow("Master warning. Stall. Pull up. Bank angle.", true), 600);
  setTimeout(() => { SOUNDS.caution(); speakNow("Master caution. Sink rate. Battery low."); }, 4200);
  setTimeout(() => { if (VOICE.lastStart === 0) toast("No speech came out: this browser or frame has no text-to-speech voice. The chimes, text banners and flight-display messages still work."); }, 7000);
}

// ---- the alert table -----------------------------------------------------------
function ws(k) { const v = S.settings[k]; return v == null ? WARN_DEFAULTS[k] : +v; }
function phaseIn(p, list) { return list.includes(p); }

// The located dongle: what is going on beside "located" (shown next to it).
// check = a second search is checking the lock (reach_st bit 2); far = the
// plane is out of FTM's range, so nothing measures the distance.
function dongleNote(l, n, airborne) {
  if (!l || (l.dl_st | 0) !== 3 || !airborne) return null;
  if ((l.reach_st | 0) & 4) return { k: "check", v: "CHECKING", s: "readings disagreed with the plane's position: checking" };
  if (!n || !(l.reach > 0) || (l.range_src === 1 && l.range_age_ms < 4000)) return null;
  if (Math.hypot(n.pn - l.dl_n, n.pe - l.dl_e) < 0.8 * l.reach) return null;
  return { k: "far", v: "OUT OF RANGE", s: `out of distance range, using ${(n.mode | 0) === 1 ? "the camera" : "speed and heading"}` };
}

function collectAlerts() {
  const a = [];
  const add = (id, level, text, opt = {}) => a.push({ id, level, text, ...opt });
  const L = S.link, sys = msg("SYS"), att = msg("ATT"), alt = msg("ALT"), out = msg("OUT"), imu = msg("IMU");
  const armed = !!(sys && sys.armed), airborne = !!(sys && sys.airborne), phase = sys ? sys.phase : "";
  // ---- link / setup advisories ----
  if (!S.backend && !S.demo) add("nobackend", "info", "Ground-station program not running. Start it with: python3 ground/gcs.py — or open the simulator (Connection…).");
  else if (!L.connected && !S.demo) add("nolink", "info", "No telemetry link. Click Connection… to choose the USB port, Wi-Fi, radio or simulator.");
  else if (L.connected && L.last_rx_age != null && L.last_rx_age > 2)
    add("linklost", armed ? "warning" : "caution", `TELEMETRY LOST ${L.last_rx_age.toFixed(0)} s` + (armed ? " — the plane continues on its own" : ""), { say: "Telemetry lost", every: 15 });
  else if (L.connected && L.last_rx_age > 0.7) add("linkweak", "caution", "Telemetry link weak (data late)", { say: "Link weak", every: 20 });
  if (!sys) return a;
  const f = sys.faults || 0;
  const aspdOk = alt && num(alt.airspeed) && alt.airspeed >= 0;
  const roll = att ? att.roll : 0, pitch = att ? att.pitch : 0;
  const vz = alt ? alt.vz : 0, agl = alt ? alt.agl : 0;
  const Vs = ws("stall_speed") / Math.sqrt(Math.max(0.2, Math.cos(Math.abs(roll) * Math.PI / 180)));

  // Coming down to land the plane is meant to be low, slow and sinking: judge
  // it against that. From the flare on, losing speed is the point.
  const settling = phaseIn(phase, ["FLARE", "ROLLOUT", "LANDED"]);
  const landing = settling || phase === "APPRCH" || phase === "EMLAND";

  // ---- stall / energy ----
  if (airborne && !settling && ((aspdOk && alt.airspeed < Vs * (landing ? 0.97 : 1.05)) || ((f & (1 << 12)) && !(landing && agl < 2))))
    add("stall", "warning", aspdOk ? `STALL — airspeed ${alt.airspeed.toFixed(1)} m/s (stall ≈ ${Vs.toFixed(1)})` : "STALL — elevator at full nose-up and not climbing", { say: "Stall. Stall.", every: 3, pfd: "STALL", sound: "shaker" });
  else if (airborne && !settling && aspdOk && alt.airspeed < Vs * (landing ? 1.04 : 1.25))
    add("aspdlow", "caution", `AIRSPEED LOW ${alt.airspeed.toFixed(1)} m/s`, { say: "Airspeed low", every: 6, pfd: "AIRSPEED LOW" });
  if (airborne && aspdOk && alt.airspeed > ws("vne"))
    add("overspeed", "warning", `OVERSPEED ${alt.airspeed.toFixed(1)} m/s (limit ${ws("vne")})`, { say: "Overspeed", every: 4, pfd: "OVERSPEED", sound: "clacker" });

  // ---- ground proximity (GPWS-like) ----
  const noGpws = phaseIn(phase, ["TOROLL", "FLARE", "ROLLOUT", "LANDED", "DISARM", "ARMING", "TAXI", "CALIB", "BOOT"]);
  const tti = vz < -0.3 ? agl / -vz : 99;
  if (airborne && !noGpws && vz < (landing ? -2.2 : -1.5) && agl < 40 && tti < (landing ? 2.0 : 4.0))
    add("pullup", "warning", `PULL UP — ${agl.toFixed(1)} m above ground, sinking ${(-vz).toFixed(1)} m/s`, { say: "Pull up. Pull up.", every: 2.5, pfd: "PULL UP", sound: "whoop" });
  // Terrain closure: ground below rising faster than we descend (rangefinder valid)
  const tNow = now();
  if (alt && alt.range_valid) {
    const pr = W.prev.agl;
    if (pr && tNow - pr.t > 0.3) {
      const closure = (alt.agl - pr.agl) / (tNow - pr.t) - alt.vz;  // < 0: terrain rising
      W.prev.closure = closure;
      W.prev.agl = { t: tNow, agl: alt.agl };
    } else if (!pr) W.prev.agl = { t: tNow, agl: alt.agl };
  } else { W.prev.agl = null; W.prev.closure = 0; }
  if (airborne && !noGpws && !landing && (W.prev.closure || 0) < -2.0 && agl < 8)
    add("terrain", "warning", "TERRAIN — ground rising ahead", { say: "Terrain. Terrain.", every: 3, pfd: "TERRAIN" });
  if (airborne && !noGpws && !landing && phase !== "CLIMB" && agl < 3)
    add("toolow", "caution", `TOO LOW — ${agl.toFixed(1)} m`, { say: "Too low. Terrain.", every: 5, pfd: "TOO LOW" });
  if (airborne && !noGpws && -vz > ws("sink_limit") && agl < 50)
    add("sinkrate", "caution", `SINK RATE ${(-vz).toFixed(1)} m/s`, { say: "Sink rate", every: 4, pfd: "SINK RATE" });
  if (phase === "CLIMB" && vz < -0.5)
    add("dontsink", "caution", "DON'T SINK — losing height after take-off", { say: "Don't sink", every: 4, pfd: "DON'T SINK" });

  // ---- attitude / structure ----
  if (airborne && Math.abs(roll) > ws("bank_limit") + (phase === "PLAN" ? 8 : 0))   // (a plan turns at 40 deg on purpose)
    add("bank", "warning", `BANK ANGLE ${Math.abs(roll).toFixed(0)}°`, { say: "Bank angle. Bank angle.", every: 3, pfd: "BANK ANGLE" });
  if (imu) {
    const n = Math.hypot(imu.ax, imu.ay, imu.az) / 9.81;
    W.prev.g = 0.7 * (W.prev.g || 1) + 0.3 * n;
    if (airborne && W.prev.g > ws("g_limit"))
      add("glimit", "warning", `G LIMIT ${W.prev.g.toFixed(1)} g (limit ${ws("g_limit")})`, { say: "Over G", every: 3, pfd: "G LIMIT" });
    // vibration as the plane measures it (every reading, not only those sent), over ~1 s
    const vb = H.vib ? H.vib.tail(25) : [];
    if (vb.length > 10) {
      const sd = Math.sqrt(vb.reduce((s, x) => s + x * x, 0) / vb.length);
      if (sd > 4) add("vibration", "caution", `HIGH VIBRATION (${sd.toFixed(1)} m/s² rms) — check prop balance and IMU mounting`, { say: "Vibration", every: 30 });
    }
  }
  if (out && airborne && (Math.abs(out.elev) > 19 || Math.abs(out.ail_l) > 19)) {
    W.prev.satT = W.prev.satT || tNow;
    if (tNow - W.prev.satT > 2) add("ctlimit", "caution", "CONTROL LIMIT — a control surface has been at full travel for 2 s", { say: "Control limit", every: 15 });
  } else W.prev.satT = 0;

  // ---- altitude ----
  if (alt && alt.alt > ws("max_alt_m")) add("ceiling", "warning", `ALTITUDE LIMIT ${alt.alt.toFixed(0)} m (max ${ws("max_alt_m")})`, { say: "Altitude", every: 8, pfd: "ALTITUDE" });
  if (alt && phaseIn(phase, ["CRUISE", "ORBIT", "TUNE", "SEARCH"]) && Math.abs(alt.alt - alt.alt_sp) > 8)
    add("altdev", "caution", `ALTITUDE deviation ${(alt.alt - alt.alt_sp).toFixed(0)} m from target`, { say: "Altitude", every: 10 });

  // ---- power ----
  const b = battInfo();
  if (b && b.level === "crit") add("battcrit", "warning", `BATTERY CRITICAL ${b.v.toFixed(2)} V (${b.cell.toFixed(2)} V/cell) — LAND NOW`, { say: "Battery critical. Land now.", every: 10, pfd: "BATTERY" });
  else if (b && b.level === "warn") add("battlow", "caution", `BATTERY LOW ${b.v.toFixed(2)} V (${b.cell.toFixed(2)} V/cell) — plan to land`, { say: "Battery low", every: 30 });
  const esc = fresh("ESC", 3) ? msg("ESC") : null;
  if (out && airborne && out.throttle > 0.6) {
    const dead = esc ? esc.rpm < 500 : (vz < -1.0 && pitch > 3);
    W.prev.motT = dead ? (W.prev.motT || tNow) : 0;
    if (dead && tNow - W.prev.motT > (esc ? 0.5 : 3)) add("motor", "warning", esc ? "MOTOR FAILURE — no RPM at high throttle" : "CHECK MOTOR — high throttle but sinking", { say: "Motor failure", every: 8, pfd: "MOTOR" });
  } else W.prev.motT = 0;
  // ---- vision computer (Pi) ----
  const pi = fresh("PI", 5) ? msg("PI") : null;
  if (pi && pi.alive) {
    const th = typeof pi.throttled === "string" ? parseInt(pi.throttled, 16) : pi.throttled || 0;
    if (th & 1) add("piuv", "caution", "Pi UNDER-VOLTAGE — check the Pi's 5 V supply (buck B) and wiring", { say: "Pi under voltage", every: 30 });
    else if (th & 0x10) add("piuv_was", "info", "Pi had an under-voltage since power-on — check its supply");
    if (th & 0xC) add("pithrot", "caution", `Pi THROTTLED (${pi.temp_c} °C) — VIO may lag`, { say: "Pi throttled", every: 30 });
    if ((pi.mode || 0) & 0x10) add("pihot", "caution", `Pi hot (${pi.temp_c} °C): VIO stepped down to light, 15 fps`, { say: "Pi hot", every: 60 });
  }
  if (pi && !pi.alive && pi.vio_req && sys.armed) add("pidead", "caution", "Pi NOT ANSWERING — no camera navigation", { say: "Pi not answering", every: 30 });
  // ---- ground station (dongle) before take-off ----
  const lk = fresh("LNK", 4) ? msg("LNK") : null;
  if (lk && !airborne) {
    const far = lk.range > 0 && lk.range_age_ms < 10000 && lk.range > 100;
    // (For 6 s: the link's first seconds after power-up or a simulator reset look just like this.)
    W.prev.farT = lk.tier >= 2 || far ? W.prev.farT || tNow : 0;
    if (W.prev.farT && tNow - W.prev.farT > 6)
      add("gsfar", "caution", `Far from the ground station${lk.range > 0 ? ` (${lk.range >= 1000 ? (lk.range / 1000).toFixed(1) + " km" : lk.range.toFixed(0) + " m"}${lk.range_src === 2 || lk.range_src === 3 ? " by signal" : ""})` : ""}` +
        ` — ${lk.tier >= 2 ? "weak link, FTM paused: " : ""}carry the plane back before take-off, or it starts without the dongle's ring`, { say: "Far from the ground station", every: 60 });
  }
  // Hand-flown near the edge of FTM ranging (the plane does not intervene;
  // autonomous flight turns back by itself at 80 %).
  if (lk && airborne && phase === "MANUAL" && lk.reach > 0) {
    const out = ((lk.reach_st | 0) & 2) !== 0, rr = lk.reach_range || 0;
    if (out || rr > lk.reach)
      add("reachout", "warning", `OUT OF FTM RANGING REACH${rr > 0 ? ` (${rr.toFixed(0)} m, reach ${lk.reach.toFixed(0)} m)` : ""} — fly back toward the ground station`,
        { say: "Out of ranging reach", every: 20 });
    else if (rr > 0.8 * lk.reach)
      add("reachnear", "caution", `Near the edge of FTM ranging: ${rr.toFixed(0)} m of ${lk.reach.toFixed(0)} m`, { say: "Near ranging edge", every: 45 });
  }
  const note = lk && airborne ? dongleNote(lk, fresh("NAV", 3) ? msg("NAV") : null, true) : null;
  if (note) add(note.k === "check" ? "dlcheck" : "dlfar", "info", `Ground station located — ${note.s}`, { every: 120 });
  // ---- navigation ----
  const nav = fresh("NAV", 3) ? msg("NAV") : null;
  if (nav && airborne) {
    if (nav.mode === 3) add("navlost", "caution", `POSITION LOST (±${nav.pos_sd.toFixed(0)} m) — homing stops; land by eye or let it orbit`, { say: "Position lost", every: 30 });
    else if (nav.mode === 2) add("navdr", "info", `No camera navigation — dead reckoning (±${nav.pos_sd.toFixed(0)} m)`, { say: "Dead reckoning", every: 120 });
  }
  if (num(sys.cpu_pct) && sys.cpu_pct > 80) add("cpu", "caution", `Flight computer busy: ${sys.cpu_pct.toFixed(0)} % of the control period`, { say: "Computer busy", every: 30 });

  // ---- flight-controller faults and phases ----
  const map = { 0: ["warning", "IMU FAILURE", "I M U failure"], 1: ["caution", "Barometer failed", "Barometer failed"], 2: ["caution", "Rangefinder failed", "Rangefinder failed"],
    3: ["caution", "Airspeed sensor failed", "Airspeed sensor failed"], 6: ["warning", "PILOT CONTROL LOST — failsafe landing", "Control lost"],
    7: ["warning", "ATTITUDE UPSET — recovering", "Upset"], 8: ["warning", "TAKE-OFF ABORTED", "Take off aborted"],
    9: ["caution", "Maximum flight time — landing", "Flight time. Landing."], 10: ["warning", "PARAMETER SET INVALID", "Configuration"], 11: ["caution", "Not level enough to calibrate/arm", "Not level"],
    13: ["caution", "Main IMU failed — flying on the BACKUP IMU", "Backup I M U"], 14: ["caution", "Static barometer failed — altitude from the pitot barometer", "Backup barometer"],
    15: ["info", "No usable compass — heading on the gyro only", null], 16: ["warning", "MOTOR FAILURE — gliding down", "Motor failure"],
    17: ["caution", "Redundant sensors disagree — check before flying", "Sensors disagree"] };
  for (const [bit, [lvl, text, voice]] of Object.entries(map)) if (f & (1 << bit)) add("f" + bit, lvl, text, voice ? { say: voice, every: 10 } : {});
  if (phase === "EMLAND") {
    const out = msg("OUT"), gliding = out && out.throttle < 0.02;
    add("emland", "warning", gliding ? "GLIDING DOWN - motor off, " + glideText(true) : "EMERGENCY LANDING in progress",
      { say: gliding ? "Gliding down" : "Emergency landing", every: 15 });
  }
  if (phase === "GLIDEFS") add("glide", "warning", "IMU FAILED — motor off, gliding down", { say: "Gliding", every: 15 });
  if (phase === "WAITRDY" || phase === "ARMING") {
    const rd = fresh("RDY", 3) ? msg("RDY") : null;
    if (rd && rd.stage === 2) add("tocount", "info", "Take-off countdown: keep clear of the propeller");
    else if (rd && rd.stage === 1) add("towait", "info", "Waiting until everything is ready (motor off)");
  }
  if (phase === "LNKWAIT") add("lnkwait", "warning", "LINK LOST while hand-flown — climbing and heading home; take control again, or it circles and lands",
    { say: "Link lost. Heading home.", every: 15 });
  // Radio link tiers (dongle link): weak and slim are cautions while flying.
  const lnk = msg("LNK");
  if (lnk && airborne && lnk.tier === 2) add("lnkslim", "caution", "RADIO LINK SLIM — essentials only" + (lnk.lr ? " (long-range mode)" : ""), { say: "Weak link", every: 30 });
  else if (lnk && airborne && lnk.tier === 1) add("lnkweak", "info", "Radio link weak", {});
  // Retractable gear: a landing phase without the down-lock confirmed
  const tko = msg("TKO");
  if (airborne && tko && tko.gear >= 2 && tko.gear !== 4 && (phase === "APPRCH" || phase === "FLARE"))
    add("gearup", "warning", "GEAR NOT DOWN on the approach", { say: "Gear", every: 8, pfd: "GEAR" });
  if (sys.calibrated === 0 && armed) add("nocal", "warning", "ARMED BUT NOT CALIBRATED", { say: "Not calibrated", every: 10 });

  // ---- no-fly areas ----
  const nfz = fresh("NFZ", 4) ? msg("NFZ") : null;
  if (airborne && nfz && nfz.st === 2) {
    if (nfz.act === 3) add("nofly", "warning", `INSIDE NO-FLY AREA ${nfz.which}`, { say: "No fly area", every: 6, pfd: "NO-FLY AREA" });
    else if (nfz.act === 2) add("noflyturn", "info", `Turning away from no-fly area ${nfz.which}`);
    else if (nfz.act === 1 && sys.gcs_manual && nfz.which && nfz.near < 25) add("noflynear", "caution", `NO-FLY AREA ${nfz.which}, ${nfz.near.toFixed(0)} m`, { say: "No fly area ahead", every: 8, pfd: "NO-FLY AREA" });
    else if (nfz.act === 4) add("noflyblind", /CLIMB|SEARCH|TOROLL/.test(phase) ? "info" : "caution", "No-fly areas not watched: the plane does not know where it is relative to the dongle", { say: "No fly areas not watched", every: 30 });
  }

  // ---- GPS / obstacles ----
  if (W.prev.hadGps && !fresh("GPS", 3)) add("gpslost", "caution", "GPS LOST", { say: "G P S lost", every: 20 });
  if (fresh("GPS", 3)) W.prev.hadGps = true;
  // Obstacle on the flight path: the planner says how long and what to do
  // At once when it is close, else after 0.6 s: a single picture is no reason
  // to worry. Beyond 8 s (100 m) the camera cannot tell how far it is.
  const plan = (S.plans || [])[0], ahead = airborne && plan && plan.onCourse && plan.tHit < 8;
  W.prev.obstSince = ahead ? W.prev.obstSince || now() : 0;
  if (ahead && (plan.tHit < 4 || now() - W.prev.obstSince > 0.6)) {
    const lvl = !plan.best || plan.urgency === "now" || plan.tHit < 5 ? "warning" : "caution";
    const act = plan.best ? { climb: "Climb", left: "Turn left", right: "Turn right" }[plan.best.kind] : "Avoid";
    add("obstacle", lvl, `OBSTACLE AHEAD — ${plan.det.cls} ${plan.det.dist_m.toFixed(0)} m: ${planText(plan)}`,
      { say: `Obstacle. ${act}.`, every: 4, pfd: plan.best ? `OBSTACLE — ${act.toUpperCase()}` : "OBSTACLE" });
  }

  // ---- advisories ----
  if (armed && !aspdOk) add("nostall", "info", "No airspeed sensor: stall warning comes only from elevator saturation (low-energy detection). A pitot gives a much earlier warning.");
  if (typeof planOnPlane === "function") {
    const fp = planOnPlane(), p6 = sys.mission_select === 6 && !armed;
    if (p6 && !(fp && (fp.st === 2 || fp.st === 4))) add("noplan", "info", "Mission 6 is selected but there is no flight plan on the plane.");
    else if (p6 && planGet().pts.length && fp.crc !== FlightPlan.checksum(planGet())) add("otherplan", "info", "The plan on the plane is not the one on the Flight plan page.");
  }
  if (phase === "TUNE") add("tune", "info", "In-flight calibration running — see Developer → Calibration for progress.");
  if (sys.gcs_manual) add("gcsman", "info", "You are flying the aircraft from this screen.");
  if (manual.engaged && !sys.gcs_manual && !S.demo) add("rcprio", "info", "Manual control requested, not active yet (a real RC receiver has priority, or the link is slow).");
  if (S.camera && S.camera.recording) add("rec", "info", `● Recording video ${S.camera.recording.seconds.toFixed(0)} s`);
  if (S.simCrash) add("simcrash", "warning", "SIMULATOR: " + S.simCrash + " — press Reset plane (🧪 Simulator)", { pfd: "CRASH", say: "Crash", every: 30 });
  if (S.gesture && S.settings.speech !== false && VOICE.status.startsWith("error")) add("voice", "info", "Spoken alerts unavailable here (" + VOICE.status + "). Chimes and text still work.");
  if (!S.gesture && a.some((x) => x.level !== "info")) add("clickforsound", "info", "Click anywhere on the page to enable alert sounds and voice.");
  return a;
}

// ---- edge-triggered callouts (landing altitudes, autopilot disconnect) ------
function callouts() {
  const sys = msg("SYS"), alt = msg("ALT");
  if (!sys || !alt) return;
  const phase = sys.phase;
  if (W.prev.phase && W.prev.phase !== "MANUAL" && phase === "MANUAL") { SOUNDS.disconnect(); say("Autopilot disconnect", "apdisc", 2); }
  if (W.prev.phase === "CLIMB" && phase !== "CLIMB") W.calloutsDone.clear();
  W.prev.phase = phase;
  if (!S.settings.callouts && S.settings.callouts !== undefined) return;
  if (phase === "APPRCH" || phase === "FLARE") {
    for (const h of [10, 5, 3, 2, 1]) {
      if (alt.agl <= h && W.prev.lastAgl > h && !W.calloutsDone.has(h)) {
        W.calloutsDone.add(h); SOUNDS.callout();
        say(["one", "two", "three", "", "five", "", "", "", "", "ten"][h - 1], "co" + h, 0.5);
      }
    }
  }
  W.prev.lastAgl = alt.agl;
}

// ---- render ------------------------------------------------------------------
function renderWarnings() {
  const list = collectAlerts();
  callouts();
  const t = now(), ids = new Set(list.map((x) => x.id));
  for (const id of Array.from(W.acked)) if (!ids.has(id)) W.acked.delete(id);
  const order = { warning: 0, caution: 1, info: 2 };
  list.sort((x, y) => order[x.level] - order[y.level]);
  // sounds
  let shaker = false, clacker = false;
  for (const x of list) {
    if (x.sound === "shaker") shaker = true;
    if (x.sound === "clacker") clacker = true;
    if (x.level === "info" || x.quiet) continue;
    const isNew = !W.active.has(x.id);
    if (isNew) {
      if (x.level === "warning") SOUNDS.warning(); else SOUNDS.caution();
      if (x.sound === "whoop") SOUNDS.whoop();
    }
    if (!W.acked.has(x.id)) {
      if (x.level === "warning" && (!W.lastSound[x.id] || t - W.lastSound[x.id] > 3)) {
        if (!isNew) (x.sound === "whoop" ? SOUNDS.whoop : SOUNDS.warning)();
        W.lastSound[x.id] = t;
      }
      if (x.say) say(x.say, x.id, x.every, x.level === "warning");
    }
  }
  continuous("shaker", shaker);
  continuous("clacker", clacker);
  W.active = new Map(list.map((x) => [x.id, x]));
  // banner
  const box = $("#alerts");
  const shown = list.slice(0, 6);
  const html = shown.map((x) => `<div class="alert ${x.level === "warning" ? "crit" : x.level === "caution" ? "warn" : "info"} ${x.level === "warning" && !W.acked.has(x.id) ? "flash" : ""}">
    <span class="icon">${x.level === "warning" ? "⛔" : x.level === "caution" ? "⚠" : "ℹ"}</span><span class="msg">${esc(x.text)}</span></div>`).join("") +
    (list.length > shown.length ? `<div class="muted" style="font-size:12px">+${list.length - shown.length} more — see Developer → Health</div>` : "");
  if (box.innerHTML !== html) box.innerHTML = html;
  // master warning / caution annunciators
  const unW = list.some((x) => x.level === "warning" && !W.acked.has(x.id));
  const unC = list.some((x) => x.level === "caution" && !W.acked.has(x.id));
  const mw = $("#master-warning"), mc = $("#master-caution");
  if (mw) { mw.classList.toggle("lit", unW); mw.classList.toggle("on", list.some((x) => x.level === "warning")); }
  if (mc) { mc.classList.toggle("lit", unC); mc.classList.toggle("on", list.some((x) => x.level === "caution")); }
}
function ackAll(level) {
  for (const [id, x] of W.active) if (!level || x.level === level) W.acked.add(id);
  try { speechSynthesis.cancel(); } catch (e) { /* none */ }
}
// The most important message for the flight display
function pfdWarning() {
  for (const lvl of ["warning", "caution"]) for (const x of W.active.values()) if (x.level === lvl && x.pfd) return x;
  return null;
}
