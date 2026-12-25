/* In-browser simulator: the REAL flight software (WebAssembly build of
 * firmware/AircraftControl/src/core + link) flying the stand-in aircraft
 * (fdm.js). The ground-station screen talks to it only through the telemetry
 * protocol, exactly as it would to the real plane.
 *
 *   sensors (noise, bias, vibration, limits)  ->  flight core  ->  servos/ESC
 *        ^                                                           |
 *        +----------------------- fdm.js physics <-------------------+
 */
"use strict";
(function () {
  const D2R = Math.PI / 180, G = 9.80665;
  const FDM_HZ = 400, FC_EVERY = 2;              // physics 400 Hz, flight core 200 Hz
  // name, MsgId, interval s (USB profile), interval s (power saving) - as tlm::Scheduler
  const TLM = [["SYS", 0, 0.25, 1.0], ["ATT", 1, 0.04, 0.25], ["ALT", 2, 0.1, 0.5], ["OUT", 3, 0.1, 1.0],
    ["IMU", 4, 0.04, 2.0], ["RC", 5, 0.2, 2.0], ["SEN", 6, 0.5, 4.0], ["CAL", 7, 0.5, 4.0], ["SPD", 8, 1.0, 4.0], ["RED", 9, 0.5, 4.0], ["TKO", 10, 0.5, 4.0],
    ["NAV", 11, 0.1, 2.0], ["PI", 12, 0.5, 4.0], ["LNK", 13, 0.5, 2.0], ["DLC", 14, 1.0, 4.0], ["RNG", 15, 0.25, 2.0], ["DFT", 16, 1.0, 4.0], ["RDY", 17, 0.25, 2.0], ["FPL", 21, 0.5, 1.0], ["NFZ", 22, 0.5, 2.0], ["ECO", 23, 0.5, 4.0], ["RWY", 18, 0.5, 2.0], ["GLD", 19, 0.5, 4.0], ["GLP", 20, 0.5, 9.0]];
  // Sensor periods (s), normal / power saving - as app.cpp kRatesNormal / kRatesSave
  const RATES = { normal: { baro: 0.02, range: 0.01, aspd: 0.02, imu2: 0.01 }, save: { baro: 0.1, range: 0.1, aspd: 0.1, imu2: 0.1 },
    // on the ground with nothing to do: just above the health timeouts
    idle: { baro: 0.2, range: 0.2, aspd: 0.2, imu2: 0.08 } };
  // Earth's field at the simulated field, gauss, NED (about 0.5 G, dip 66 deg)
  const EARTH_FIELD = [0.2, 0.0, 0.45];
  // Magnetometer errors: hard iron (G), soft iron (scale), current
  // interference (G per A). The boom compass sits far from the power wires;
  // the backup compass (inside the backup IMU at the CG) does not.
  const MAGS = {
    1: { h: [0.03, -0.02, 0.01], s: [1.0, 1.03, 0.97], c: [3e-4, 2e-4, -2e-4], noise: 0.002 },
    2: { h: [0.08, 0.05, -0.04], s: [0.98, 1.0, 1.04], c: [2.0e-3, -1.5e-3, 1.5e-3], noise: 0.003 },
  };
  const ORIGIN = [45.0, -75.0];                  // simulated field position for the GPS
  // Obstacles, ground and surfaces: field.js
  const CAM = { hfov: 90, aspect: 16 / 9, range: 150 };  // wide-angle camera, 640x360

  // ---- Simulated Pi Zero running VIO (port of sim/vio_sim.py) -------------
  // It answers the flight computer through the same entry points the
  // firmware uses for the Pi's UART: VIO results at 20 Hz with 60 ms of lag,
  // in its own frame (unknown rotation and a scale error from north/metres,
  // slow heading and scale drift, velocity noise), health once a second.
  // It needs half a second of motion above 2 m/s to start. Failures: vio
  // (tracking lost while set, then a restart with a new frame and origin),
  // pi (the Pi stops answering).
  const VIO_RUN = 2, ST_OFF = 0, ST_INIT = 1, ST_OK = 2, ST_LOST = 4;
  // Estimates for the Pi Zero 2 W, s: comparing a picture, tracking in one,
  // exposure to compressed video. Option piSlow makes the Pi that much slower.
  const PI_LOOK = 0.08, PI_TRACK = 0.03, PI_VIDEO = 0.045;
  class SimPi {
    constructor() {
      const g = () => FDM.gauss();
      this.a0 = (Math.random() * 2 - 1) * Math.PI;    // VIO frame vs north
      this.s0 = 1 + g() * 0.05;                        // scale error
      this.yawDrift = g() * 1.0 * D2R / 60;            // rad/s
      this.seq = 0; this.status = ST_OFF; this.runSince = null; this.movingSince = null;
      this.origin = [0, 0, 0]; this.hWalk = 0; this.sWalk = 0; this.queue = [];
      this.fixQ = []; this.fixes = []; this.watchFor = null;
      this.nextFrame = 0; this.nextHealth = 0; this.frames = 0; this.features = 0; this.wasLost = false;
    }
    // The runway recognition (pi/vio/src/runway_watch.cpp, the Pi's own code)
    // on pictures rendered from where the plane is. It knows the pose only as
    // the odometry gives it: drifting, with its scale error and small attitude
    // errors. The answer is 0.2 s old when the flight computer has it.
    _vision(t, X, ac, sim) {
      const Y = sim.vision; if (!Y || !sim.opts.piVision) return;
      if (this.watchFor !== this.runSince) {
        this.watchFor = this.runSince; const hz = sim.opts.visionHz;
        this.t0 = { n: ac.pos[0], e: ac.pos[1], yaw: null, z: -ac.pos[2] }; this.tilt = [FDM.gauss() * 0.005, FDM.gauss() * 0.005]; this.hOff = 0;
        Y.X.rw_start(0.65, hz[0], hz[1], hz[2]); this.fixes = [];
      }
      if (this.status !== ST_OK) return;
      // The runway frame lies along the flight computer's runway heading: as
      // it has it when the roll is under way.
      if (this.t0.yaw === null) this.t0.yaw = ac.euler()[2] + X.fc_pi_heading(1) - X.fc_pi_heading(0);
      if ((Y.X.rw_ready() || Y.X.rw_plain()) && t >= (this.nextRwy || 0)) { this.nextRwy = t + 1; X.fc_push_runway(Y.X.rm_slope(), Y.X.rm_centre(), Y.X.rw_width(), Y.X.rw_length()); }
      const T = this.t0, [r, p, y] = ac.euler(), sc = this.s0 + this.sWalk, turn = this.yawDrift * (t - this.runSince), c = Math.cos(T.yaw + turn), s = Math.sin(T.yaw + turn), dn = ac.pos[0] - T.n, de = ac.pos[1] - T.e;
      const up = -ac.pos[2] - T.z; this.hOff += FDM.gauss() * 0.01 - 0.002 * this.hOff;
      const P = [sc * (dn * c + de * s), sc * (-dn * s + de * c), Math.max(0.2, up + 0.25 + (up > (sim.opts.rangeType === "tfluna" ? 7.5 : 1.3) ? this.hOff : this.hOff * 0.1)), r + this.tilt[0], p + this.tilt[1], Math.atan2(Math.sin(y - T.yaw - turn), Math.cos(y - T.yaw - turn))];
      // One picture at a time, as on the Pi: while one is worked on, the ones
      // that come are left out. How long one takes there is an estimate.
      if (t < (this.lookEnd || 0) || !Y.X.rw_wants(t, ...P)) return;
      const work = PI_LOOK * (sim.opts.piSlow || 1); this.lookEnd = t + work;
      const a = ac.pos[2] + T.z - 0.15;                     // the camera 0.25 m above the ground when standing
      const im = CamSim.render({ pos: [ac.pos[0], ac.pos[1], a], q: ac.q }, sim.obstacles(), Y.W, Y.H, { hfov: CAM.hfov, dPitch: 0, dYaw: 0, dRoll: 0 }, sim.field.strip, 0.8 + 0.4 * Math.random(), 4, sim.field, Y.top(p), Y.bottom, Y.X.rm_img());
      if (im.data) Y.img().set(Uint8Array.from(im.data));
      this.looks = (this.looks || 0) + 1;
      const t0 = performance.now(), got = Y.X.rw_frame(t, ...P), ms = performance.now() - t0, b = [0, 1, 2, 3, 4, 5, 6].map((i) => Y.X.rw_belief(i));
      // for the Camera & vision tab: what went in and what came of it
      this.view = { t, ms, ok: !!got, learning: !this.fixes.length && dn > -5 && !got, fit: Y.X.rm_dbg(4), odo: { x: P[0], y: P[1], h: P[2], roll: P[3], pitch: P[4], yaw: P[5] },
        now: { x: P[0] + b[0], y: P[1] + b[1], h: P[2] * (1 + b[2]) + b[3], roll: P[3] + b[4], pitch: P[4] + b[5], yaw: P[5] + b[6] }, sx: Y.X.rw_belief_sd(0), sy: Y.X.rw_belief_sd(1) };
      const due = Y.X.rw_due(); if (!this.work || work / due >= this.work[0] / this.work[1]) this.work = [work, due];
      if (got) { this.nextRwy = Math.min(this.nextRwy, t + 0.2); const o = Y.out(); this.fixes.push([t, o[0], o[1], o[2], o[3], sc * (dn * Math.cos(T.yaw) + de * Math.sin(T.yaw)), sc * (-dn * Math.sin(T.yaw) + de * Math.cos(T.yaw))]); this.fixQ.push([t + 0.12 + work, [Math.floor(t * 1e6) >>> 0, o[0], o[1], o[2], o[3], this.seq]]); }
    }
    step(t, X, ac, fail, sim) {
      while (this.fixQ.length && this.fixQ[0][0] <= t) X.fc_push_fix(...this.fixQ.shift()[1]);
      if (sim && this.runSince != null && !fail.pi) this._vision(t, X, ac, sim);
      if (fail.pi) { this.queue = []; this.status = ST_OFF; this.runSince = null; return; }
      const req = X.fc_pi_state(0), quality = X.fc_pi_state(1), busy = req === VIO_RUN;
      if (t >= this.nextHealth) {
        this.nextHealth = t + 1;
        const w = this.work || [0, 0], slow = (sim && sim.opts.piSlow) || 1, over = busy ? Math.max(0, Math.round(20 - 1 / (PI_TRACK * slow))) : 0;
        X.fc_pi_work(over, Math.round(1000 * w[0]), Math.round(1000 * w[1]), busy ? Math.round(1000 * PI_VIDEO) : 0); this.work = null;
        X.fc_push_pi_health(busy ? Math.min(100, (quality ? 45 : 30) * slow) : 3, busy ? 58 : 45, busy ? 700 : 600, busy ? Math.round(55 * slow) : 0, quality | (busy && sim && sim.vision && sim.opts.piVision && sim.vision.X.rw_ready() ? 8 : 0));
      }
      if (!busy) { this.status = ST_OFF; this.runSince = null; this.queue = []; return; }
      const [n, e] = ac.pos, h = -ac.pos[2], [vn, ve, vd] = ac.vel, psi = ac.euler()[2];
      if (this.runSince == null) {             // VIO starts: new session, origin here
        this.runSince = t; this.nextRwy = 0; this.seq = (this.seq + 1) & 255; this.origin = [n, e, h];
        this.status = ST_INIT; this.movingSince = null; this.hWalk = this.sWalk = 0;
      }
      if (this.status === ST_INIT) {
        if (Math.hypot(vn, ve) > 2) { this.movingSince = this.movingSince ?? t; if (t - this.movingSince > 0.5) this.status = ST_OK; }
        else this.movingSince = null;
      }
      if (fail.vio && this.status !== ST_INIT) { this.status = ST_LOST; this.wasLost = true; }
      if (!fail.vio && this.wasLost) {         // re-initialised quickly: new frame and origin
        this.wasLost = false; this.seq = (this.seq + 1) & 255; this.origin = [n, e, h]; this.status = ST_OK; this.hWalk = 0;
      }
      if (t >= this.nextFrame) {
        const slow = (sim && sim.opts.piSlow) || 1, dt = Math.max(1 / 20, PI_TRACK * slow), g = () => FDM.gauss();   // too slow for every picture: some are left out
        this.nextFrame = t + dt; this.frames++;
        this.hWalk += g() * 0.05 * Math.sqrt(dt); this.sWalk += g() * 0.002 * Math.sqrt(dt);
        const a = this.a0 + this.yawDrift * (t - this.runSince), sc = this.s0 + this.sWalk, c = Math.cos(a), sn = Math.sin(a);
        const dn = n - this.origin[0], de = e - this.origin[1];
        const st = this.status, feats = st === ST_OK ? Math.round(90 + 30 * g()) : st === ST_LOST ? 0 : 8;
        this.features = Math.max(0, feats);
        this.queue.push([t + 0.06 * slow, [Math.floor(t * 1e6) >>> 0, sc * (c * dn + sn * de), sc * (-sn * dn + c * de), -sc * (h - this.origin[2]) + this.hWalk,
          sc * (c * vn + sn * ve) + g() * 0.1, sc * (-sn * vn + c * ve) + g() * 0.1, sc * vd + g() * 0.1,
          ((psi - a + Math.PI) % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI) - Math.PI, 1.0, 0.15, this.features, st, this.seq]]);
      }
      while (this.queue.length && this.queue[0][0] <= t) X.fc_push_vio(...this.queue.shift()[1]);
    }
  }

  // The Pi's recognition, a WebAssembly module of its own; W x H greyscale
  let rwyModule = null;
  async function newVision() {
    if (!window.RWY_WASM_B64 || !window.CamSim) return null;
    if (!rwyModule) rwyModule = await WebAssembly.compile(b64ToBytes(window.RWY_WASM_B64));
    const env = { cosf: Math.cos, sinf: Math.sin, expf: Math.exp, powf: Math.pow, atan2f: Math.atan2, asinf: Math.asin, tanf: Math.tan, acosf: Math.acos, logf: Math.log, fminf: Math.min, fmaxf: Math.max };
    const X = (await WebAssembly.instantiate(rwyModule, { env })).exports; X.__wasm_call_ctors();
    const W = 376, H = 212, f = (W / 2) / Math.tan(CAM.hfov / 2 * D2R), dir = new Float32Array(X.memory.buffer, X.rm_dir(), W * H * 3);
    for (let v = 0; v < H; v++) for (let u = 0; u < W; u++) { const y = (u + 0.5 - W / 2) / f, z = (v + 0.5 - H / 2) / f, n = Math.hypot(1, y, z); dir.set([1 / n, y / n, z / n], 3 * (v * W + u)); }
    X.rm_camera(W, H, 0.45);                                // 26 deg below the nose the fuselage is in the way
    CamSim.use(X);
    return { X, W, H, bottom: Math.min(H, Math.ceil(H / 2 + f * Math.tan(0.45) * Math.hypot(1, W / 2 / f)) + 3), img: () => new Uint8Array(X.memory.buffer, X.rm_img(), W * H), out: () => new Float32Array(X.memory.buffer, X.rm_out(), 8),
      top: (pitch) => Math.max(0, Math.floor(H / 2 + f * Math.tan(pitch) - 0.35 * f)) };   // rows of plain sky need not be drawn
  }
  let wasmModule = null;
  function b64ToBytes(b64) {
    const bin = atob(b64), out = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
    return out;
  }
  async function loadModule() {
    if (!wasmModule) wasmModule = await WebAssembly.compile(b64ToBytes(window.FC_WASM_B64));
    return wasmModule;
  }
  async function newCore() {
    const env = { powf: Math.pow, atan2f: Math.atan2, cosf: Math.cos, sinf: Math.sin, asinf: Math.asin, tanf: Math.tan, acosf: Math.acos, logf: Math.log, expf: Math.exp,
      fminf: (a, b) => (a !== a ? b : b !== b ? a : Math.min(a, b)), fmaxf: (a, b) => (a !== a ? b : b !== b ? a : Math.max(a, b)) };
    const inst = await WebAssembly.instantiate(await loadModule(), { env });
    const X = inst.exports;
    X.__wasm_call_ctors();
    return X;
  }
  async function newFlightComputer() {
    const X = await newCore();
    X.fc_init();
    const enc = new TextEncoder(), dec = new TextDecoder();
    return {
      X, vision: await newVision(),
      read(n) { return dec.decode(new Uint8Array(X.memory.buffer, X.fc_io(), n)); },
      cstr(ptr) { const m = new Uint8Array(X.memory.buffer); let e = ptr; while (m[e]) e++; return dec.decode(m.subarray(ptr, e)); },
      write(s) {
        const b = enc.encode(s.slice(0, 250) + "\0");
        new Uint8Array(X.memory.buffer, X.fc_io(), b.length).set(b);
      },
    };
  }

  // The stand-in airframe re-geared like the real plane: a tail dragger. The
// mains move ahead of the CG (about 18 degrees, as in the gear workbench),
// the nose wheel goes and a steerable tail wheel takes its place, giving a
// 10 degree tail-down attitude (above the 8 degree flare pitch).
function tailWheelModel(A) {
  const cgx = A.cg[0], h = 0.12, mainX = cgx - h * Math.tan(17 * Math.PI / 180), tailX = 0.78;
  const tailZ = -h + (tailX - mainX) * Math.tan(10 * Math.PI / 180);
  const contacts = A.contacts.filter((c) => c.name !== "NOSE").map((c) => {
    if (/MAIN/.test(c.name)) return { ...c, pos: [mainX, c.pos[1], -h] };
    if (c.name === "TAIL") return { ...c, pos: [tailX + 0.02, 0, tailZ + 0.03] };   // the tail cone above the wheel
    return c;
  });
  // Negative steer: a tail wheel turns the opposite way to a nose wheel
  // for the same rudder (it swings the tail, not the nose).
  contacts.push({ name: "TAIL_WHEEL", type: "BOGEY", pos: [tailX, 0, tailZ], k: 150, c: 6, mu: 0.5, roll: 0.06, steer: -25 });
  return { ...A, contacts };
}
let tailModelCache = null;
// The v1 aircraft (v1plane) already has its tail wheel; only the old
// nose-wheel stand-in gets re-geared.
const TAIL_MODEL = () => tailModelCache || (tailModelCache =
  window.AIRCRAFT.contacts.some((c) => c.name === "TAIL_WHEEL") ? window.AIRCRAFT : tailWheelModel(window.AIRCRAFT));

class BrowserSim {
    constructor(fc, onLine, onSimEvent) {
      this.fc = fc;
      this.onLine = onLine;          // telemetry/console line -> ground station
      this.onSimEvent = onSimEvent;  // crash etc.
      this.opts = {
        timeScale: 1, wind: 0, windDir: 270, turbulence: 0, batteryMah: 1000, cells: 3,
        fitAirspeed: true, fitCurrent: true, fitRange: true, rangeType: "vl53l1x", fitImu2: true, fitMags: true, fitPitotBaro: true, fitGps: false, fitEsc: false, detector: true, carryBack: true,
        // The field (field.js): "random" with fieldSeed, a preloaded one,
        // "none" or "path" (the simple field + a tree on the climb-out).
        // fieldNew: a new random one never, or after every flight.
        obstacles: "field", fieldSeed: 1, fieldNew: "session",
        runwaySize: "20x3", strip: null, piVision: true, piSlow: 1, visionHz: [2, 4, 8],   // the runway, m: its first edge is under the tail wheel; the Pi's recognition of it, pictures a second (> 60 m, > 20 m, closer)
        runwaySurface: "asphalt", grass: "short", wet: false,
        // Navigation hardware: the Pi running VIO, and the ESP32 dongle on the
        // laptop (link tiers, long-range mode, FTM and signal-strength ranges).
        fitPi: true, fitDongle: true, rssiP0: -30, ftmRange: 150,
        // Where the dongle really is (m north, east of the take-off point:
        // the flight software is not told, it finds it every flight), ground
        // reflections (m at low elevation), outlier FTM sessions (%), the
        // channel width setting and how FTM does at 40 MHz (noise x).
        dongleN: -35, dongleE: 30, multipath: 1, ftmOutliers: 2, radioBw: 1, ftm40Gain: 0.6,
        vibration: 0.15, linkDelayMs: 40, lossPct: 0, tailWheel: true,
        massScale: 1, cgShift: 0, ailEffect: 1, elevEffect: 1, rollAsym: 0,
        fail: { imu: false, baro: false, range: false, airspeed: false, gps: false, motor: false, link: false,
          imu2: false, baro2: false, mag1: false, mag2: false, imuFreeze: false, magNoise: false, gearStuck: false, gearJam: false, noGearFb: false,
          vio: false, pi: false, dongle: false },
      };
      this.queueOut = []; this.queueIn = [];
      this._aircraftParams();
      this.resetAircraft();
    }
    // The simulated airframe's data, as a pilot would enter it (the same
    // values sim/sil.py uses: AIRCRAFT in sil.py, exported with the model),
    // so the flight computer computes the right take-off speeds for it.
    _aircraftParams() {
      const A = window.AIRCRAFT, X = this.fc.X;
      const clMax = Math.max(...A.aero.CL_alpha_table.map((r) => r[1]));
      const set = (name, v) => { this.pidx = {}; this._param(name); if (this.pidx[name] >= 0) X.fc_param_set_at(this.pidx[name], v); };
      const P = (A.sim && A.sim.params) || {};
      for (const k of Object.keys(P)) set(k, P[k]);
      set("mass_kg", A.mass * (this.opts.massScale || 1));
      set("wing_area_m2", A.S);
      set("cl_max", clMax);
      if (P.static_thrust_n === undefined) set("static_thrust_n", 9.0);
      if (P.prop_speed_mps === undefined) set("prop_speed_mps", 28.0);
      set("tail_dragger", this.opts.tailWheel ? 1 : 0);
      // retractable mains, like the real plane (the stand-in keeps fixed gear)
      set("gear_type", this.opts.tailWheel ? 2 : 1);
      if (P.runway_length_m === undefined) set("runway_length_m", 0);   // not known: the camera sees it
      if (P.esc_3d === undefined) set("esc_3d", 1);         // the motor controller of hardware.md: reverse thrust
      // Gear servo feedback as calibrated on the bench (ADC counts up / down).
      set("gear_fb_up", 900);
      set("gear_fb_down", 3100);
      // Compasses as calibrated on the bench (magcal, magmot): the errors in
      // MAGS, found to a few milligauss. Uncalibrated the heading is up to
      // 9 deg off after a few flights.
      set("mag_field", Math.hypot(...EARTH_FIELD));
      for (const k of [1, 2]) ["x", "y", "z"].forEach((a, i) => {
        const M = MAGS[k]; set(`mag${k}_o${a}`, M.h[i] + (i - 1) * 0.002); set(`mag${k}_s${a}`, 1 / M.s[i]); set(`mag${k}_c${a}`, M.c[i]);
      });
      // Navigation: VIO when the Pi is fitted, the dongle's signal model
      // (calibrated on the bench on the real plane: docs/radio-link.md).
      set("vio_enable", this.opts.fitPi ? 1 : 0);
      set("rssi_p0_dbm", this.opts.rssiP0);
      this.pidx = {};
    }
    static async create(onLine, onSimEvent) {
      return new BrowserSim(await newFlightComputer(), onLine, onSimEvent);
    }
    // Parameters as numbers, by index.
    // One parameter by name (index looked up once; the C string is read from memory).
    _param(name) {
      const X = this.fc.X;
      this.pidx = this.pidx || {};
      if (this.pidx[name] == null) {
        const n = X.fc_param_count();
        for (let i = 0; i < n; i++) if (this.fc.cstr(X.fc_param_name_at(i)) === name) { this.pidx[name] = i; break; }
        if (this.pidx[name] == null) this.pidx[name] = -1;
      }
      return this.pidx[name] >= 0 ? X.fc_param_get_at(this.pidx[name]) : 0;
    }
    _params() {
      const X = this.fc.X, n = X.fc_param_count(), out = [];
      for (let i = 0; i < n; i++) out.push(X.fc_param_get_at(i));
      return out;
    }
    _restore(values) {
      if (!values) return;
      const X = this.fc.X;
      values.forEach((v, i) => X.fc_param_set_at(i, v));
    }
    // Like switching the real plane off and on: unsaved parameters are lost,
    // saved ones come back.
    async powerCycle() {
      this.fc = await newFlightComputer();
      this._aircraftParams();
      this._restore(this.saved);
      this.queueIn = []; this.queueOut = [];
      this.resetAircraft();
    }
    // Carry the plane back to the runway and restart the flight computer,
    // keeping the parameters exactly as they are now (saved or not).
    async resetPlane() {
      const keep = this._params();
      this.fc = await newFlightComputer();
      this._restore(keep);
      this.queueIn = []; this.queueOut = [];
      this.resetAircraft();
    }
    // As you would before every take-off: stand the plane with its tail on the
    // runway's edge again. Its battery stays as used, its computer stays on.
    _carryBack() {
      const a = this.ac; if (a.crashed || Math.hypot(a.pos[0], a.pos[1]) < 0.5) return;
      const b = new FDM.Aircraft(a.m, a.opts); a.pos = b.pos; a.vel = b.vel; a.q = b.q; a.w = b.w || a.w;
      this.track = []; if (this.onCarry) this.onCarry();
    }
    resetAircraft() {
      const o = this.opts;
      this._field();
      this.ac = new FDM.Aircraft(o.tailWheel ? TAIL_MODEL() : window.AIRCRAFT, {
        massScale: o.massScale, cgShift: o.cgShift, ailEffect: o.ailEffect, elevEffect: o.elevEffect,
        rollAsym: o.rollAsym, wind: o.wind, windDir: o.windDir, turbulence: o.turbulence,
        batteryMah: o.batteryMah, cells: o.cells, motorFail: o.fail.motor, heading: 0,
        ground: this.field, surface: (n, e) => this.field.surface(n, e, this.opts),
      });
      if (this.t == null) this.t = 0;
      this.origin = [0, 0];
      this.k = 0;
      const gs = () => FDM.gauss();
      this.bias = { g: [gs() * 0.01, gs() * 0.01, gs() * 0.01], a: [gs() * 0.08, gs() * 0.08, gs() * 0.08] };
      this.wasFlying = false; this.gearPos = null; this.baroDrift = 0; this.baro2Drift = 0; this.tumbleUntil = 0; this.next = {};
      this.bias2 = { g: [gs() * 0.01, gs() * 0.01, gs() * 0.01], a: [gs() * 0.1, gs() * 0.1, gs() * 0.1] };
      this.baro2Offset = 35 + gs() * 10;   // the two barometers never read the same this.crashSent = false;
      this.last = { baro: -1, range: -1, aspd: -1, batt: -1, gps: -1, esc: -1, obs: -1, imu2: -1, mag: -1, baro2: -1 };
      this.sens = { gyro: [0, 0, 0], accel: [0, 0, -G] };
      this.track = []; this.park = null;
      const wait = this.drWait; this.stopDeadReckoning(); this.drWait = wait;   // a reset plane compares again on its next flight
      this.pi = new SimPi();
      this.heard = true; this.lr = false; this.ftmLog = []; this.wasSess = false; this.sessSeen = 0; this.okSeen = 0;
      this.navTrack = [];
      this.fc.X.fc_radio_enable(this.opts.fitDongle ? 1 : 0, this.opts.ftmRange, Math.floor(Math.random() * 1e6));
      this._radioConfig();
    }
    // Builds the field when its settings changed; true if it did
    // The runway: from just under the tail wheel (0.65 m behind the main wheels)
    _strip() { const o = this.opts; if (this.field) this.field.strip = o.strip || { n0: -0.65, n1: +String(o.runwaySize).split("x")[0] - 0.65, half: +String(o.runwaySize).split("x")[1] / 2, look: { concrete: "concrete", short: "mown", long: "mown" }[o.runwaySurface] || "asphalt" }; }
    _field() {
      const o = this.opts, key = [o.obstacles, o.obstacles === "random" ? o.fieldSeed : 0, o.dongleN, o.dongleE].join();
      if (this.fieldKey === key) return false;
      this.fieldKey = key; this.field = Fields.build(o.obstacles, o.fieldSeed, [o.dongleN, o.dongleE]); this._strip();
      if (this.ac) { this.ac.opts.ground = this.field; if (this.ac.parked && !this.ac.crashed) this.ac.pos[2] = -this.ac.restH - this.field.height(this.ac.pos[0], this.ac.pos[1]); }
      return true;
    }
    setOptions(p) {
      Object.assign(this.opts, p);
      if (p.obstacles !== undefined || p.fieldSeed !== undefined || p.dongleN !== undefined || p.dongleE !== undefined) this._field();
      if (p.runwaySize !== undefined || p.strip !== undefined || p.runwaySurface !== undefined) this._strip();
      if (p.runwaySurface !== undefined || p.wet !== undefined) {   // the pilot enters it for the take-off distance
        this._param("runway_mu"); if (this.pidx.runway_mu >= 0) this.fc.X.fc_param_set_at(this.pidx.runway_mu, this.field.surface(0, 0, this.opts).roll);
      }
      if (p.fail) this.opts.fail = Object.assign({}, this.opts.fail, p.fail);
      const o = this.opts, a = this.ac.opts;
      Object.assign(a, { massScale: o.massScale, cgShift: o.cgShift, ailEffect: o.ailEffect, elevEffect: o.elevEffect,
        rollAsym: o.rollAsym, wind: o.wind, windDir: o.windDir, turbulence: o.turbulence, batteryMah: o.batteryMah,
        cells: o.cells, motorFail: o.fail.motor });
      // Swapping the landing gear needs a new airframe (on the runway) and
      // the matching flight-computer setting.
      if (p.fitPi !== undefined || p.rssiP0 !== undefined) {
        this.pidx = {}; const X = this.fc.X;
        const setp = (k, v) => { this._param(k); if (this.pidx[k] >= 0) X.fc_param_set_at(this.pidx[k], v); };
        setp("vio_enable", o.fitPi ? 1 : 0); setp("rssi_p0_dbm", o.rssiP0);
      }
      if (p.fitDongle !== undefined || p.ftmRange !== undefined)
        this.fc.X.fc_radio_enable(o.fitDongle ? 1 : 0, o.ftmRange, Math.floor(Math.random() * 1e6));
      if (p.multipath !== undefined || p.ftmOutliers !== undefined || p.radioBw !== undefined || p.ftm40Gain !== undefined) this._radioConfig();
      if (p.tailWheel !== undefined && this.ac.m !== (o.tailWheel ? TAIL_MODEL() : window.AIRCRAFT)) {
        this._aircraftParams();
        if (this.ac.parked) this.resetAircraft();
      }
    }

    // ---- ground station -> aircraft --------------------------------------
    rx(line) {
      if (/^(\$CMD,)?save\b/.test(line.trim())) this.saved = this._params();
      // Compass calibration needs someone to turn the plane around: the
      // simulator does that (for the magnetometers only) for 25 s.
      if (/^(\$CMD,)?(#\d+\s+)?magcal\s+start\b/.test(line.trim())) this.tumbleUntil = this.t + 25;
      if (/^(\$CMD,)?(#\d+\s+)?magcal\s+stop\b/.test(line.trim())) this.tumbleUntil = 0;
      // Compass motor test: someone holds the plane still while the prop spins.
      if (/^(\$CMD,)?(#\d+\s+)?magmot\s+start\b/.test(line.trim())) this.holdUntil = this.t + 16;
      if (this.opts.fail.link || Math.random() * 100 < this.opts.lossPct) return;
      this.queueIn.push([this.t + this.opts.linkDelayMs / 1000, line]);
    }
    _deliverIn() {
      while (this.queueIn.length && this.queueIn[0][0] <= this.t) {
        const [, line] = this.queueIn.shift();
        // Through the dongle: lost while the plane does not hear it. (The
        // simulator keeps the telemetry coming so you can watch what the
        // plane does; the real link goes quiet both ways.)
        if (this.opts.fitDongle && !this.heard) continue;
        if (/^arm (yes|override)/.test(line) && this.opts.carryBack && this.ac.parked) this._carryBack();
        this.fc.write(line.replace(/[\r\n]+$/, ""));
        this.fc.X.fc_rx(Math.floor(this.t * 1000));
      }
    }
    _send(line) {
      if (this.opts.fail.link || Math.random() * 100 < this.opts.lossPct) return;
      this.queueOut.push([this.t + this.opts.linkDelayMs / 1000, line]);
    }
    _deliverOut() {
      while (this.queueOut.length && this.queueOut[0][0] <= this.t) this.onLine(this.queueOut.shift()[1]);
    }

    // ---- main loop -------------------------------------------------------
    advance(wallDt) {
      const simDt = Math.min(0.25, wallDt) * this.opts.timeScale;
      const steps = Math.round(simDt * FDM_HZ);
      for (let i = 0; i < steps; i++) this._tick(1 / FDM_HZ);
    }
    // Disarmed on its wheels, the plane stands still. The tyre model alone
    // lets wind turn it slowly on the spot; the flight controller would take
    // that for gyro bias and lose its heading in the air.
    _holdParked() {
      const ac = this.ac;
      if (!ac.parked || !ac.onGround || Math.hypot(ac.vel[0], ac.vel[1]) > 0.3 || ac.crashed) { this.park = null; return; }
      const [roll, pitch, yaw] = ac.euler();
      this.park = this.park || { n: ac.pos[0], e: ac.pos[1], yaw };
      ac.pos[0] = this.park.n; ac.pos[1] = this.park.e; ac.vel[0] = ac.vel[1] = 0; ac.w[2] = 0;
      ac.q = FDM.qFromEuler(roll, pitch, this.park.yaw);
    }
    _tick(dt) {
      const held = this.t < (this.holdUntil || 0) && this.ac.parked;
      const keep = held ? { pos: this.ac.pos.slice(), q: this.ac.q.slice() } : null;
      this.ac.step(dt);
      this._holdParked();
      if (!this.ac.onGround && -this.ac.pos[2] > 1) this.wasFlying = true;
      if (this.wasFlying && (this.ac.onGround || this.ac.bellyContact) && (this.gearPos ?? 1) < 0.99 && !this.ac.crashed)
        this.ac.crashed = "belly landing: the gear was not down";
      if (keep) { this.ac.pos = keep.pos; this.ac.q = keep.q; this.ac.vel = [0, 0, 0]; this.ac.w = [0, 0, 0]; }
      this.t += dt;
      this.k++;
      // collision with an obstacle
      if (!this.ac.crashed) {
        const ac = this.ac, hgt = -ac.pos[2];
        for (const o of this.obstacles()) {
          if (Math.abs(ac.pos[0] - o.n) < o.r + 0.4 && Math.hypot(ac.pos[0] - o.n, ac.pos[1] - o.e) < o.r + 0.4 && hgt < (o.z || 0) + o.h) {
            ac.crashed = `flew into a ${o.cls} (${Math.round(o.h)} m tall)`;
            break;
          }
        }
      }
      if (this.ac.crashed && !this.crashSent) {
        this.crashSent = true;
        this.onSimEvent({ type: "crash", text: this.ac.crashed });
      }
      if (this.k % FC_EVERY === 0) this._fcStep(dt * FC_EVERY);
      this._deliverOut();
    }
    _fcStep(dt) {
      const X = this.fc.X, ac = this.ac, o = this.opts, f = o.fail, t = this.t, n = FDM.gauss;
      this._deliverIn();
      // IMU: truth + bias + noise; vibration grows with throttle
      const vib = o.vibration * ac.act.thr;
      const g = ac.w.map((v, i) => v + this.bias.g[i] + n() * (0.003 + 0.02 * vib));
      const acc = ac.specificForce.map((v, i) => v + this.bias.a[i] + n() * (0.04 + 1.5 * vib));
      this.sens = { gyro: g, accel: acc, dt };
      if (f.imuFreeze) {  // a frozen bus: the same numbers again and again
        this.frozen = this.frozen || { g: g.slice(), a: acc.slice() };
        X.fc_set_imu(...this.frozen.g, ...this.frozen.a, 1);
      } else {
        this.frozen = null;
        X.fc_set_imu(g[0], g[1], g[2], acc[0], acc[1], acc[2], f.imu ? 0 : 1);
      }
      // Power saving follows the flight controller's parameter
      if (t - (this.last.ps || -9) > 0.5) {
        this.last.ps = t;
        this.idle = X.fc_out(6) > 0.5;
        this.powerSave = this._param("power_save") > 0.5 || this.idle;
        this.gearType = this._param("gear_type");
      }
      const R = this.idle ? RATES.idle : this.powerSave ? RATES.save : RATES.normal;
      // Retractable gear: travels in 1.5 s. Its servo's potentiometer is read
      // back (ADC counts, a little noise). gearStuck: stuck up for good;
      // gearJam: jams 40 % of the way up when retracting.
      if (this.gearType > 1.5) {
        // gearStuck: the first retraction in flight goes up and stays up.
        if (f.gearStuck && this.wasFlying && X.fc_out(5) <= 0.5) this.gearStuckUp = true;
        if (!f.gearStuck) this.gearStuckUp = false;
        const want = X.fc_out(5) > 0.5 && !this.gearStuckUp ? 1 : 0;
        this.gearPos = this.gearPos == null ? 1 : this.gearPos;
        const floor = f.gearJam ? 0.6 : 0;
        this.gearPos = Math.max(want < this.gearPos ? floor : 0, Math.min(1, this.gearPos + Math.sign(want - this.gearPos) * dt / 1.5));
        X.fc_set_gear_fb(f.noGearFb ? 0xFFFF : Math.round(900 + 2200 * this.gearPos + n() * 6));
      } else {
        this.gearPos = 1;
        X.fc_set_gear_fb(0xFFFF);
      }
      ac.gearPos = this.gearPos;  // folded legs: no wheels, no gear drag
      // Barometer 50 Hz (10 Hz power saving)
      const alt = -ac.pos[2], hMsl = 70 + alt;
      let baroNew = 0;
      if (t - this.last.baro >= R.baro) {
        this.last.baro = t; baroNew = 1;
        this.baroDrift += n() * 0.02;
        this.baroP = 101325 * Math.pow(1 - 2.25577e-5 * hMsl, 5.25588) + n() * 1.2 + this.baroDrift - 0.01 * ac.aero.qbar;
      }
      X.fc_set_baro(this.baroP || 101325, 15 - 0.0065 * hMsl, f.baro ? 0 : 1, f.baro ? 0 : baroNew);
      // Rangefinder, tilt < 40 deg. TF-Luna lidar: 100 Hz, 0.2..8 m.
      // VL53L1X time of flight (short mode, sunlight): 25 Hz, 0.04..1.3 m.
      if (o.fitRange) {
        const tof = o.rangeType === "vl53l1x";
        const [roll, pitch] = ac.euler();
        const cosT = Math.cos(roll) * Math.cos(pitch);
        // Sensor in the ventral hatch (the model's range_sensor, structural
        // x aft / z up): its height above flat ground, the beam along body down.
        const rs = (ac.m.sim && ac.m.sim.range_sensor) || [ac.m.cg[0] - 0.10, 0, ac.m.cg[2] - 0.02];
        const bx = -(rs[0] - ac.m.cg[0]), by = rs[1], bz = -(rs[2] - ac.m.cg[2]);
        const down = -Math.sin(pitch) * bx + Math.sin(roll) * Math.cos(pitch) * by + cosT * bz;
        const hs = -ac.pos[2] - ac.groundZ() - down;
        const slant = hs / Math.max(cosT, 0.05);
        const ok = slant >= (tof ? 0.04 : 0.2) && slant <= (tof ? 1.3 : 8) && cosT > Math.cos(40 * D2R);
        let isNew = 0;
        if (t - this.last.range >= Math.max(R.range, tof ? 0.04 : 0)) { this.last.range = t; isNew = 1; this.rangeM = slant + n() * 0.02; this.rangeOk = ok; }
        X.fc_set_range(this.rangeM || 0, f.range ? 0 : 1, f.range ? 0 : isNew, this.rangeOk ? 1 : 0);
      } else X.fc_set_range(0, 0, 0, 0);
      // Pitot 50 Hz
      if (o.fitAirspeed) {
        let isNew = 0;
        if (t - this.last.aspd >= R.aspd) { this.last.aspd = t; isNew = 1; this.dp = ac.aero.qbar + n() * 1.0; }
        X.fc_set_airspeed(this.dp || 0, f.airspeed ? 0 : 1, f.airspeed ? 0 : isNew);
      } else X.fc_set_airspeed(0, 0, 0);
      this._redundant(t, R, alt, hMsl);
      X.fc_set_battery(ac.battV + n() * 0.01, 1);
      if (o.fitCurrent) X.fc_set_current(ac.current + n() * 0.05, 1); else X.fc_set_current(0, 0);
      // Flight core
      const wasParked = ac.parked;
      ac.parked = !X.fc_step(Math.floor(t * 1e6));  // disarmed: held on the ground
      // Each flight's navigation starts at the point where it was armed: keep
      // the truth in the same frame (and start a fresh true track).
      if (wasParked && !ac.parked) { this.origin = [ac.pos[0], ac.pos[1]]; this.track = []; this.navTrack = []; this.ftmLog = []; }
      if (o.fitPi) this.pi.step(t, X, ac, f, this);
      this._radio(t);
      ac.cmd.ail_l = X.fc_out(0) * D2R; ac.cmd.ail_r = X.fc_out(1) * D2R;
      ac.cmd.elev = X.fc_out(2) * D2R; ac.cmd.rud = X.fc_out(3) * D2R; ac.cmd.thr = X.fc_out(4);
      let len;
      const T = Math.floor(t * 1000);
      while ((len = X.fc_tx())) { X.fc_tlm_note(T, len, 0); this._send(this.fc.read(len)); }
      // Telemetry (same encoder as the board). NAV goes out as often as the
      // radio's airtime budget allows (2-10 Hz; 10 Hz without the dongle,
      // as on the USB cable), like the plane.
      for (const [name, id, iv, ivSave] of TLM) {
        if (t >= (this.next[name] || 0)) {
          const navIv = name === "NAV" && !this.powerSave ? X.fc_nav_interval_ms(T, o.fitDongle ? 0 : 1) / 1000 : 0;
          this.next[name] = t + (navIv || (this.powerSave ? ivSave : iv));
          const l = X.fc_tlm(id, NaN);
          if (l) { X.fc_tlm_note(T, l, name === "NAV" ? 1 : 0); this._send(this.fc.read(l)); }
        }
      }
      this._extras(t);
      this._deadReckoning(dt);
      if (this.k % 40 === 0) {
        const og = this.origin || [0, 0];
        this.track.push([ac.pos[0] - og[0], ac.pos[1] - og[1]]);
        if (this.track.length > 4000) this.track.shift();
        // the navigation's estimate beside it (modes VIO, dead reckoning, rough)
        if (X.fc_nav_at(0) >= 1) { this.navTrack.push([X.fc_nav_at(1), X.fc_nav_at(2)]); if (this.navTrack.length > 4000) this.navTrack.shift(); }
        else if (this.navTrack.length && !ac.parked) this.navTrack.push(null);
      }
    }
    _radioConfig() {
      const o = this.opts, X = this.fc.X;
      X.fc_radio_config(o.multipath, o.ftmOutliers, o.ftm40Gain, 0.5, 150, 900);
      this._param("radio_bw");
      if (this.pidx.radio_bw >= 0) X.fc_param_set_at(this.pidx.radio_bw, +o.radioBw);
    }
    // Radio to the dongle (opts.dongleN/E from the take-off point, 1 m up):
    // path loss with exponent 2.2 from the signal at 1 m; the flight core's
    // radio model does the rest (sim/common/radio_sim.h, as the PC simulator).
    _radio(t) {
      const o = this.opts, X = this.fc.X, ac = this.ac;
      if (!o.fitDongle) { this.heard = true; this.lr = false; return; }
      const slant = Math.hypot(ac.pos[0] - o.dongleN, ac.pos[1] - o.dongleE, -ac.pos[2] - this.antennaZ());
      const rssi = o.fail.dongle ? -200 : o.rssiP0 - 22 * Math.log10(Math.max(slant, 1));
      const r = X.fc_radio_step(Math.floor(t * 1000), slant, rssi, ac.euler()[0]);
      this.heard = (r & 1) === 1; this.lr = (r & 2) === 2;
      // FTM sessions for the ground station's timeline (truth side).
      // A finished session bumps the session count (the next one can start
      // in the same step, so "running" alone does not show the gap).
      const sess = X.fc_radio_at(2) > 0.5, count = X.fc_radio_at(0), okCount = X.fc_radio_at(1);
      const last = this.ftmLog[this.ftmLog.length - 1];
      if (count !== this.sessSeen) {
        if (last && last.ok === null) { last.t1 = t; last.ok = okCount > (this.okSeen || 0); }
        this.sessSeen = count; this.okSeen = okCount;
      }
      const cur = this.ftmLog[this.ftmLog.length - 1];
      if (sess && (!cur || cur.ok !== null))
        this.ftmLog.push({ t0: t, t1: t + (X.fc_radio_at(4) - X.fc_radio_at(3)) / 1000, ok: null, bw: X.fc_radio_at(12), acq: X.fc_nav_at(10) === 2 });
      this.wasSess = sess;
      while (this.ftmLog.length > 200) this.ftmLog.shift();
    }
    // What only the simulator knows about navigation and the radio (truth).
    navTruth() {
      const X = this.fc.X, ac = this.ac;
      const o = this.opts, og = this.origin || [0, 0];
      // Positions from this flight's take-off point (where it was armed), as
      // the navigation measures them; fromRunway: from the runway start.
      return { pos: [ac.pos[0] - og[0], ac.pos[1] - og[1]], est: [X.fc_nav_at(1), X.fc_nav_at(2)], mode: X.fc_nav_at(0), sd: X.fc_nav_at(3),
        dongle: [o.dongleN - og[0], o.dongleE - og[1]], fromRunway: Math.hypot(ac.pos[0], ac.pos[1]),
        dl: { st: X.fc_nav_at(10), n: X.fc_nav_at(11), e: X.fc_nav_at(12), sd: X.fc_nav_at(13), r0: X.fc_nav_at(14) },
        bw: X.fc_radio_at(5), apBw: X.fc_radio_at(10), bwSwitches: X.fc_radio_at(7), bwFallbacks: X.fc_radio_at(8), tainted: X.fc_radio_at(9),
        slant: Math.hypot(ac.pos[0] - o.dongleN, ac.pos[1] - o.dongleE, -ac.pos[2] - this.antennaZ()), heard: this.heard, lr: this.lr, track: this.track, navTrack: this.navTrack,
        ftm: this.ftmLog, sessions: X.fc_radio_at(0), sessionsOk: X.fc_radio_at(1), t: this.t, pi: this.pi };
    }
    // Backup IMU (100 Hz), two magnetometers (50 Hz), pitot barometer (50 Hz)
    _redundant(t, R, alt, hMsl) {
      const X = this.fc.X, ac = this.ac, o = this.opts, f = o.fail, n = FDM.gauss;
      if (o.fitImu2) {
        let isNew = 0;
        if (t - this.last.imu2 >= R.imu2) {
          this.last.imu2 = t; isNew = 1;
          const vib = o.vibration * ac.act.thr;
          this.g2 = ac.w.map((v, i) => v + this.bias2.g[i] + n() * (0.004 + 0.025 * vib));
          this.a2 = ac.specificForce.map((v, i) => v + this.bias2.a[i] + n() * (0.05 + 1.5 * vib));
        }
        const g2 = this.g2 || [0, 0, 0], a2 = this.a2 || [0, 0, -G];
        X.fc_set_imu2(g2[0], g2[1], g2[2], a2[0], a2[1], a2[2], f.imu2 ? 0 : 1, f.imu2 ? 0 : isNew);
      } else X.fc_set_imu2(0, 0, 0, 0, 0, -G, 0, 0);
      if (o.fitMags) {
        let isNew = 0;
        if (t - this.last.mag >= R.baro) { this.last.mag = t; isNew = 1; }
        // Orientation the magnetometers see: the aircraft's, or a person
        // turning it through every direction during compass calibration.
        let q = ac.q;
        if (t < this.tumbleUntil) {
          const u = 25 - (this.tumbleUntil - t);
          q = FDM.qFromEuler(Math.sin(u * 0.9) * 2.6, Math.sin(u * 0.37) * 1.4, u * 1.3);
        }
        const b = FDM.qRotT(q, EARTH_FIELD), amps = ac.current;
        for (const k of [1, 2]) {
          const M = MAGS[k];
          if (isNew) {
            this["mag" + k] = b.map((v, i) => v * M.s[i] + M.h[i] + M.c[i] * amps + n() * M.noise +
              (f.magNoise && k === 1 ? 0.25 * Math.sin(t * 3 + i) : 0));
          }
          const m = this["mag" + k] || [0, 0, 0], bad = k === 1 ? f.mag1 : f.mag2;
          X.fc_set_mag(k, m[0], m[1], m[2], bad ? 0 : 1, bad ? 0 : isNew);
        }
      } else { X.fc_set_mag(1, 0, 0, 0, 0, 0); X.fc_set_mag(2, 0, 0, 0, 0, 0); }
      if (o.fitPitotBaro) {
        let isNew = 0;
        if (t - this.last.baro2 >= R.baro) {
          this.last.baro2 = t; isNew = 1;
          this.baro2Drift += n() * 0.02;
          this.baro2P = 101325 * Math.pow(1 - 2.25577e-5 * hMsl, 5.25588) + 0.98 * Math.max(0, ac.aero.qbar) +
            this.baro2Offset + this.baro2Drift + n() * 1.3;
        }
        X.fc_set_baro2(this.baro2P || 101325, f.baro2 ? 0 : 1, f.baro2 ? 0 : isNew);
      } else X.fc_set_baro2(0, 0, 0);
    }
    // Hardware that v1 does not have yet (switch on in the simulator panel)
    _extras(t) {
      const ac = this.ac, o = this.opts, P = window.Protocol, T = Math.floor(t * 1000);
      if (o.fitGps && !o.fail.gps && t - this.last.gps >= 0.2) {
        this.last.gps = t;
        const lat = ORIGIN[0] + ac.pos[0] / 111320, lon = ORIGIN[1] + ac.pos[1] / (111320 * Math.cos(ORIGIN[0] * D2R));
        const gs = Math.hypot(ac.vel[0], ac.vel[1]), trk = (Math.atan2(ac.vel[1], ac.vel[0]) / D2R + 360) % 360;
        this._send(P.frame("GPS", T, 3, 12, lat.toFixed(7), lon.toFixed(7), (70 - ac.pos[2]).toFixed(1), gs.toFixed(2), trk.toFixed(1)));
      }
      if (o.fitEsc && t - this.last.esc >= 0.2) {
        this.last.esc = t;
        this._send(P.frame("ESC", T, Math.round(ac.aero.rpm), ac.current.toFixed(1), (25 + ac.current * 1.5).toFixed(0), ac.battV.toFixed(2)));
      }
      // Without the page's neural network (ownObs false: it has it): what a vision model would
      // report (angles are exact; distance has the error a single camera has).
      if (o.detector && o.ownObs !== false && t - this.last.obs >= 0.2) {
        this.last.obs = t;
        const [, pitch, yaw] = ac.euler(), hgt = -ac.pos[2];
        const vfov = 2 * Math.atan(Math.tan(CAM.hfov / 2 * D2R) / CAM.aspect) / D2R;
        for (const ob of this.obstacles()) {
          const dn = ob.n - ac.pos[0], de = ob.e - ac.pos[1], d = Math.hypot(dn, de);
          if (d < 3 || d > CAM.range || (ob.z || 0) + ob.h < hgt - 4) continue;   // far below: no obstacle
          const brg = ((Math.atan2(de, dn) - yaw) / D2R + 540) % 360 - 180;
          const z = ob.z || 0, elev = Math.atan2(z + ob.h / 2 - hgt, d) / D2R, top = Math.atan2(z + ob.h - hgt, d) / D2R;
          const width = 2 * Math.atan(ob.r / d) / D2R;
          // in the picture? (relative to where the camera points)
          if (Math.abs(brg) - width / 2 > CAM.hfov / 2 || Math.abs(elev - pitch / D2R) > vfov / 2 + 10) continue;
          if (width * 640 / CAM.hfov < 6) continue;           // too small to detect
          const dEst = d * (1 + FDM.gauss() * 0.08);
          this._send(P.frame("OBS", T, ob.cls, Math.min(0.97, 1.05 - d / 200).toFixed(2), brg.toFixed(1), elev.toFixed(1),
            dEst.toFixed(1), top.toFixed(1), width.toFixed(1)));
        }
      }
    }

    // ---- dead reckoning experiment (deadreckon.js) ----------------------------
    // Beside its own estimators run three copies of the plane's navigation
    // filter (always on the plane's realistic sensors).
    // The plane's navigation runs only in flight (armed), so pressed on the
    // ground this waits for lift-off: every line then starts together. After
    // the landing the lines stay as they were.
    startDeadReckoning(perfect) {
      this.stopDeadReckoning();
      this.drWait = { perfect };
      if (this._drAirborne()) this._drBegin();
    }
    _drAirborne() { return !this.ac.parked && !this.ac.onGround && !this.ac.crashed && -this.ac.pos[2] > 1; }
    // "off", "waiting" (for take-off), "running" or "ended" (landed)
    drState() { return this.dr ? (this.drEnded ? "ended" : "running") : this.drWait ? "waiting" : "off"; }
    _drBegin() {
      const X = this.fc.X, sim = this, perfect = this.drWait.perfect;
      this.drEnded = false;
      X.fc_shadow_start(1);
      this.dr = new DeadReckoning(this.ac, perfect, {
        get origin() { return sim.origin || [0, 0]; },
        get dongle() { return [sim.opts.dongleN, sim.opts.dongleE]; },
        get p0() { return sim.opts.rssiP0; },
        shadow(k) { const og = sim.origin || [0, 0]; return X.fc_shadow_at(k, 0) >= 1 ? [og[0] + X.fc_shadow_at(k, 1), og[1] + X.fc_shadow_at(k, 2), X.fc_shadow_at(k, 3)] : null; },
      });
    }
    stopDeadReckoning() { this.dr = null; this.drWait = null; this.drEnded = false; this.fc.X.fc_shadow_start(0); }
    _deadReckoning(dt) {
      if (!this.dr) { if (this.drWait && this._drAirborne()) this._drBegin(); return; }
      if (this.drEnded) return;
      if (this.ac.parked || this.ac.crashed) { this.drEnded = true; this.fc.X.fc_shadow_start(0); return; }
      const a = this.ac.aero, dp = Math.max(0, a.qbar + FDM.gauss());   // the copy's own pitot, ~1 Pa noise
      this.fc.X.fc_shadow_pitot(Math.sqrt(2 * dp / (a.rho || 1.225)));
      this.dr.step(this.ac, this.sens, dt);
    }

    truth() {
      const ac = this.ac, [roll, pitch, yaw] = ac.euler();
      return { t: this.t, pos: ac.pos, vel: ac.vel, roll: roll / D2R, pitch: pitch / D2R, yaw: (yaw / D2R + 360) % 360,
        V: ac.aero.V, alpha: ac.aero.alpha / D2R, agl: ac.agl(), thrust: ac.aero.thrust, rpm: ac.aero.rpm, current: ac.current,
        battV: ac.battV, soc: ac.soc(), crashed: ac.crashed, onGround: ac.onGround, load: Math.hypot(...ac.specificForce) / G };
    }
    obstacles() {
      if (!this.solid || this.solid.of !== this.field) {
        this.solid = this.field.solids().slice(); this.solid.of = this.field;
        // the dongle's little tower stands there and can be hit
        if (this.opts.fitDongle && this.opts.obstacles !== "none" && this.field.kind(this.opts.dongleN, this.opts.dongleE) !== "runway") this.solid.push(this.tower());
      }
      return this.solid;
    }
    // The dongle: a 2 m radio tower with its antenna on top
    tower() { const o = this.opts; return { n: o.dongleN, e: o.dongleE, z: this.field.height(o.dongleN, o.dongleE), h: Fields.TOWER_H, r: 0.4, cls: "tower" }; }
    antennaZ() { return this.field.height(this.opts.dongleN, this.opts.dongleE) + (this.opts.obstacles === "none" ? 1 : Fields.TOWER_H); }
    // Another random field (fieldNew "flight", or the page's button)
    newField(seed = 1 + Math.floor(Math.random() * 9999)) {
      this.setOptions({ obstacles: "random", fieldSeed: seed }); return this.field;
    }
    get vision() { return this.fc.vision; }
    camera() { return CAM; }
  }

  BrowserSim.core = newCore;   // the flight code by itself (the flight plan page asks it for the path)
  window.BrowserSim = BrowserSim;
})();
