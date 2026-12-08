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
  const TLM = [["SYS", 0, 0.25], ["ATT", 1, 0.04], ["ALT", 2, 0.1], ["OUT", 3, 0.1], ["IMU", 4, 0.04],
    ["RC", 5, 0.2], ["SEN", 6, 0.5], ["CAL", 7, 0.5]];   // name, MsgId, interval (USB profile)
  const ORIGIN = [45.0, -75.0];                  // simulated field position for the GPS
  // Obstacles around the field: [north m, east m, height m, class]
  const OBSTACLES = [[140, 30, 14, "tree"], [120, -60, 18, "tree"], [-90, 110, 12, "building"],
    [60, 160, 16, "tree"], [-150, -40, 20, "tree"], [200, 90, 9, "building"]];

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
  async function newFlightComputer() {
    const env = { powf: Math.pow, atan2f: Math.atan2, cosf: Math.cos, sinf: Math.sin, asinf: Math.asin, tanf: Math.tan, acosf: Math.acos };
    const inst = await WebAssembly.instantiate(await loadModule(), { env });
    const X = inst.exports;
    X.__wasm_call_ctors();
    X.fc_init();
    const enc = new TextEncoder(), dec = new TextDecoder();
    return {
      X,
      read(n) { return dec.decode(new Uint8Array(X.memory.buffer, X.fc_io(), n)); },
      write(s) {
        const b = enc.encode(s.slice(0, 250) + "\0");
        new Uint8Array(X.memory.buffer, X.fc_io(), b.length).set(b);
      },
    };
  }

  class BrowserSim {
    constructor(fc, onLine, onSimEvent) {
      this.fc = fc;
      this.onLine = onLine;          // telemetry/console line -> ground station
      this.onSimEvent = onSimEvent;  // crash etc.
      this.opts = {
        timeScale: 1, wind: 0, windDir: 270, turbulence: 0, batteryMah: 1000, cells: 3,
        fitAirspeed: true, fitRange: true, fitGps: false, fitEsc: false, detector: true,
        vibration: 0.15, linkDelayMs: 40,
        massScale: 1, cgShift: 0, ailEffect: 1, elevEffect: 1, rollAsym: 0,
        fail: { imu: false, baro: false, range: false, airspeed: false, gps: false, motor: false, link: false },
      };
      this.queueOut = []; this.queueIn = [];
      this.resetAircraft();
    }
    static async create(onLine, onSimEvent) {
      return new BrowserSim(await newFlightComputer(), onLine, onSimEvent);
    }
    async powerCycle() {
      this.fc = await newFlightComputer();
      this.resetAircraft();
    }
    resetAircraft() {
      const o = this.opts;
      this.ac = new FDM.Aircraft(window.AIRCRAFT, {
        massScale: o.massScale, cgShift: o.cgShift, ailEffect: o.ailEffect, elevEffect: o.elevEffect,
        rollAsym: o.rollAsym, wind: o.wind, windDir: o.windDir, turbulence: o.turbulence,
        batteryMah: o.batteryMah, cells: o.cells, motorFail: o.fail.motor, heading: 0,
      });
      if (this.t == null) this.t = 0;
      this.k = 0;
      const gs = () => FDM.gauss();
      this.bias = { g: [gs() * 0.01, gs() * 0.01, gs() * 0.01], a: [gs() * 0.08, gs() * 0.08, gs() * 0.08] };
      this.baroDrift = 0; this.next = {}; this.crashSent = false;
      this.last = { baro: -1, range: -1, aspd: -1, batt: -1, gps: -1, esc: -1, obs: -1 };
      this.sens = { gyro: [0, 0, 0], accel: [0, 0, -G] };
      this.track = []; this.dr = null;
    }
    setOptions(p) {
      Object.assign(this.opts, p);
      if (p.fail) this.opts.fail = Object.assign({}, this.opts.fail, p.fail);
      const o = this.opts, a = this.ac.opts;
      Object.assign(a, { massScale: o.massScale, cgShift: o.cgShift, ailEffect: o.ailEffect, elevEffect: o.elevEffect,
        rollAsym: o.rollAsym, wind: o.wind, windDir: o.windDir, turbulence: o.turbulence, batteryMah: o.batteryMah,
        cells: o.cells, motorFail: o.fail.motor });
    }

    // ---- ground station -> aircraft --------------------------------------
    rx(line) {
      if (this.opts.fail.link) return;
      this.queueIn.push([this.t + this.opts.linkDelayMs / 1000, line]);
    }
    _deliverIn() {
      while (this.queueIn.length && this.queueIn[0][0] <= this.t) {
        const [, line] = this.queueIn.shift();
        this.fc.write(line.replace(/[\r\n]+$/, ""));
        this.fc.X.fc_rx(Math.floor(this.t * 1000));
      }
    }
    _send(line) {
      if (this.opts.fail.link) return;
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
    _tick(dt) {
      this.ac.step(dt);
      this.t += dt;
      this.k++;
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
      X.fc_set_imu(g[0], g[1], g[2], acc[0], acc[1], acc[2], f.imu ? 0 : 1);
      // Barometer 50 Hz
      const alt = -ac.pos[2], hMsl = 70 + alt;
      let baroNew = 0;
      if (t - this.last.baro >= 0.02) {
        this.last.baro = t; baroNew = 1;
        this.baroDrift += n() * 0.02;
        this.baroP = 101325 * Math.pow(1 - 2.25577e-5 * hMsl, 5.25588) + n() * 1.2 + this.baroDrift - 0.01 * ac.aero.qbar;
      }
      X.fc_set_baro(this.baroP || 101325, 15 - 0.0065 * hMsl, f.baro ? 0 : 1, f.baro ? 0 : baroNew);
      // Rangefinder 100 Hz, 0.2..8 m, tilt < 40 deg
      if (o.fitRange) {
        const [roll, pitch] = ac.euler();
        const cosT = Math.cos(roll) * Math.cos(pitch), hs = -ac.pos[2] - 0.015;
        const slant = hs / Math.max(cosT, 0.05);
        const ok = slant >= 0.2 && slant <= 8 && cosT > Math.cos(40 * D2R);
        let isNew = 0;
        if (t - this.last.range >= 0.01) { this.last.range = t; isNew = 1; this.rangeM = slant + n() * 0.02; this.rangeOk = ok; }
        X.fc_set_range(this.rangeM || 0, f.range ? 0 : 1, f.range ? 0 : isNew, this.rangeOk ? 1 : 0);
      } else X.fc_set_range(0, 0, 0, 0);
      // Pitot 50 Hz
      if (o.fitAirspeed) {
        let isNew = 0;
        if (t - this.last.aspd >= 0.02) { this.last.aspd = t; isNew = 1; this.dp = ac.aero.qbar + n() * 1.0; }
        X.fc_set_airspeed(this.dp || 0, f.airspeed ? 0 : 1, f.airspeed ? 0 : isNew);
      } else X.fc_set_airspeed(0, 0, 0);
      X.fc_set_battery(ac.battV + n() * 0.01, 1);
      // Flight core
      X.fc_step(Math.floor(t * 1e6));
      ac.cmd.ail_l = X.fc_out(0) * D2R; ac.cmd.ail_r = X.fc_out(1) * D2R;
      ac.cmd.elev = X.fc_out(2) * D2R; ac.cmd.rud = X.fc_out(3) * D2R; ac.cmd.thr = X.fc_out(4);
      let len;
      while ((len = X.fc_tx())) this._send(this.fc.read(len));
      // Telemetry (same encoder as the board)
      for (const [name, id, iv] of TLM) {
        if (t >= (this.next[name] || 0)) {
          this.next[name] = t + iv;
          const l = X.fc_tlm(id, NaN);
          if (l) this._send(this.fc.read(l));
        }
      }
      this._extras(t);
      this._deadReckoning(dt);
      if (this.k % 40 === 0) {
        this.track.push([ac.pos[0], ac.pos[1]]);
        if (this.track.length > 4000) this.track.shift();
      }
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
      if (o.detector && t - this.last.obs >= 0.2) {
        this.last.obs = t;
        const [, pitch, yaw] = ac.euler();
        for (const [on, oe, h, cls] of OBSTACLES) {
          const dn = on - ac.pos[0], de = oe - ac.pos[1], d = Math.hypot(dn, de);
          const brg = ((Math.atan2(de, dn) - yaw) / D2R + 540) % 360 - 180;
          const elev = Math.atan2(h * 0.6 + ac.pos[2], d) / D2R - pitch / D2R;
          if (Math.abs(brg) < 31 && Math.abs(elev) < 24 && d < 120)
            this._send(P.frame("OBS", T, cls, Math.min(0.97, 1.1 - d / 140).toFixed(2), brg.toFixed(1), elev.toFixed(1), d.toFixed(1)));
        }
      }
    }

    // ---- IMU dead reckoning experiment ------------------------------------
    startDeadReckoning(perfect) {
      const ac = this.ac;
      this.dr = { perfect, t0: this.t, q: ac.q.slice(), v: ac.vel.slice(), p: ac.pos.slice(), hist: [] };
    }
    _deadReckoning(dt) {
      const d = this.dr; if (!d) return;
      const ac = this.ac;
      const w = d.perfect ? ac.w : this.sens.gyro, f = d.perfect ? ac.specificForce : this.sens.accel;
      // attitude: integrate the body rates
      const [w0, x0, y0, z0] = d.q, h = 0.5 * dt, [p, q, r] = w;
      const qn = [w0 - h * (x0 * p + y0 * q + z0 * r), x0 + h * (w0 * p + y0 * r - z0 * q),
        y0 + h * (w0 * q - x0 * r + z0 * p), z0 + h * (w0 * r + x0 * q - y0 * p)];
      const nq = Math.hypot(...qn); d.q = qn.map((v) => v / nq);
      // specific force -> NED, add gravity back, integrate twice
      const aN = FDM.qRot(d.q, f); aN[2] += G;
      for (let i = 0; i < 3; i++) { d.v[i] += aN[i] * dt; d.p[i] += d.v[i] * dt; }
      if (this.k % 20 === 0) {
        const pe = Math.hypot(d.p[0] - ac.pos[0], d.p[1] - ac.pos[1], d.p[2] - ac.pos[2]);
        const ve = Math.hypot(d.v[0] - ac.vel[0], d.v[1] - ac.vel[1], d.v[2] - ac.vel[2]);
        const att = FDM.qEuler(d.q), tru = ac.euler();
        d.hist.push({ t: this.t - d.t0, pe, ve, he: Math.abs(((att[2] - tru[2]) / D2R + 540) % 360 - 180),
          tiltErr: Math.hypot(att[0] - tru[0], att[1] - tru[1]) / D2R, pdr: [d.p[0], d.p[1]], ptrue: [ac.pos[0], ac.pos[1]] });
        if (d.hist.length > 2000) d.hist.shift();
      }
    }

    truth() {
      const ac = this.ac, [roll, pitch, yaw] = ac.euler();
      return { t: this.t, pos: ac.pos, vel: ac.vel, roll: roll / D2R, pitch: pitch / D2R, yaw: (yaw / D2R + 360) % 360,
        V: ac.aero.V, alpha: ac.aero.alpha / D2R, agl: ac.agl(), thrust: ac.aero.thrust, rpm: ac.aero.rpm, current: ac.current,
        battV: ac.battV, soc: ac.soc(), crashed: ac.crashed, onGround: ac.onGround, load: Math.hypot(...ac.specificForce) / G };
    }
    obstacles() { return OBSTACLES; }
  }

  window.BrowserSim = BrowserSim;
})();
