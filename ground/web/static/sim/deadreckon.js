/* Position without GPS: four estimators run side by side on the simulated
 * sensors and are compared with the simulator's true position.
 *
 *  imu       strapdown inertial: integrate gyro -> attitude, rotate the
 *            accelerometer into north-east-down, add gravity, integrate twice.
 *  imu_mag   the same, but the attitude is corrected all the time by the
 *            accelerometer (tilt) and a magnetometer (heading), like a 9-DOF
 *            AHRS. Bounded attitude error, but accelerometer bias still
 *            integrates twice.
 *  air_mag   air-data dead reckoning: pitot airspeed along the magnetometer
 *            heading (how aircraft navigated before GPS). Error grows with
 *            the unknown wind, linearly instead of quadratically.
 *  air_wifi  air_mag + Wi-Fi signal strength (RSSI) to the ground station
 *            (every telemetry packet) and to nearby networks (a scan every
 *            few seconds), fused in a particle filter that also estimates the
 *            wind. Signal strength is a poor ruler (±5 dB ~ ±40 % distance),
 *            but it stops the drift.
 */
"use strict";
(function () {
  const G = 9.80665, D2R = Math.PI / 180;
  const B_EARTH = [0.20, 0.0, 0.45];                 // gauss, NED (inclination ~66 deg)
  const HARD_IRON = [0.012, -0.008, 0.006];          // left after calibration
  // Wi-Fi access points: the ground station's laptop/phone at the take-off
  // point, and home/farm networks around the field. True and *assumed*
  // (surveyed, with error) positions and propagation.
  const APS = [
    { name: "ground station", n: 0, e: -5, p0: -38, nexp: 2.0, every: 1.0, assumed: { n: 0, e: -5, p0: -38, nexp: 2.1 } },
    { name: "house A", n: -180, e: -260, p0: -32, nexp: 2.6, every: 5, assumed: { n: -170, e: -250, p0: -34, nexp: 2.5 } },
    { name: "house B", n: 320, e: -150, p0: -32, nexp: 2.7, every: 5, assumed: { n: 335, e: -140, p0: -34, nexp: 2.5 } },
    { name: "farm", n: 60, e: 380, p0: -30, nexp: 2.5, every: 5, assumed: { n: 50, e: 370, p0: -32, nexp: 2.5 } },
  ];
  const SENS = -92;                                  // receiver sensitivity, dBm
  const gauss = () => FDM.gauss();
  const qmul = (a, b) => [a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
  function integrateQ(q, w, dt) {
    const h = 0.5 * dt, [w0, x0, y0, z0] = q, [p, qq, r] = w;
    const n = [w0 - h * (x0 * p + y0 * qq + z0 * r), x0 + h * (w0 * p + y0 * r - z0 * qq),
      y0 + h * (w0 * qq - x0 * r + z0 * p), z0 + h * (w0 * r + x0 * qq - y0 * p)];
    const m = Math.hypot(...n); return n.map((v) => v / m);
  }

  class DeadReckoning {
    constructor(ac, perfect) {
      this.perfect = perfect;
      this.t = 0;
      const p = ac.pos.slice(), v = ac.vel.slice(), q = ac.q.slice();
      this.imu = { q: q.slice(), v: v.slice(), p: p.slice() };
      this.ahrs = { q: q.slice(), v: v.slice(), p: p.slice(), bias: [0, 0, 0] };
      this.air = { p: p.slice() };
      // particle filter: north, east, wind north, wind east
      this.N = 400;
      this.parts = Array.from({ length: this.N }, () => ({ n: p[0] + gauss() * 2, e: p[1] + gauss() * 2, wn: gauss() * 3, we: gauss() * 3, w: 1 / 400 }));
      this.pf = { n: p[0], e: p[1], wn: 0, we: 0 };
      this.shadow = APS.map(() => 0);                // slowly varying shadowing per AP (dB)
      this.lastScan = APS.map(() => -99);
      this.hist = [];
      this.rssi = APS.map(() => null);
    }

    // one control step: sensors as the flight controller sees them
    step(ac, sens, dt) {
      this.t += dt;
      const P = this.perfect;
      const gyro = P ? ac.w : sens.gyro, acc = P ? ac.specificForce : sens.accel;
      // magnetometer (body): earth field + hard iron + motor-current interference + noise
      const bBody = FDM.qRotT(ac.q, B_EARTH);
      const mag = P ? bBody : bBody.map((b, i) => b + HARD_IRON[i] + 0.0025 * ac.current * [0.5, 0.2, 0.8][i] + gauss() * 0.004);
      // airspeed from the pitot (forward component), baro height
      const vAirB = FDM.qRotT(ac.q, ac.vel.map((v, i) => v - ac.windNED()[i]));
      const airspeed = Math.max(0, vAirB[0] + (P ? 0 : gauss() * 0.3));

      // ---- 1. IMU only ----
      const a = this.imu;
      a.q = integrateQ(a.q, gyro, dt);
      const aN = FDM.qRot(a.q, acc); aN[2] += G;
      for (let i = 0; i < 3; i++) { a.v[i] += aN[i] * dt; a.p[i] += a.v[i] * dt; }

      // ---- 2. IMU + accelerometer tilt + magnetometer heading (Mahony) ----
      const h = this.ahrs;
      {
        const gEst = FDM.qRotT(h.q, [0, 0, -1]);               // expected accel direction (body)
        const an = Math.hypot(...acc); const am = acc.map((x) => x / an);
        const eA = [am[1] * gEst[2] - am[2] * gEst[1], am[2] * gEst[0] - am[0] * gEst[2], am[0] * gEst[1] - am[1] * gEst[0]];
        // heading error from the horizontal magnetic field
        const mN = FDM.qRot(h.q, mag), mh = Math.hypot(mN[0], mN[1]);
        const bRef = FDM.qRotT(h.q, [mh, 0, mN[2]]);
        const mm = Math.hypot(...mag), mb = mag.map((x) => x / mm), bn = Math.hypot(...bRef), br = bRef.map((x) => x / bn);
        const eM = [mb[1] * br[2] - mb[2] * br[1], mb[2] * br[0] - mb[0] * br[2], mb[0] * br[1] - mb[1] * br[0]];
        const accOk = Math.abs(an - G) < 2.5 ? 1 : 0.1;        // trust gravity less while manoeuvring
        const kA = 0.6 * accOk, kM = 0.8, kI = 0.02;
        const e = eA.map((x, i) => kA * x + kM * eM[i]);
        h.bias = h.bias.map((b, i) => b + kI * e[i] * dt);
        h.q = integrateQ(h.q, gyro.map((w, i) => w + e[i] + h.bias[i]), dt);
        const hN = FDM.qRot(h.q, acc); hN[2] += G;
        for (let i = 0; i < 3; i++) { h.v[i] += hN[i] * dt; h.p[i] += h.v[i] * dt; }
        h.v[2] = ac.vel[2] + (P ? 0 : gauss() * 0.2);           // vertical from the baro (as the flight controller does)
      }
      // heading from the AHRS (magnetometer-corrected)
      const qh = this.ahrs.q, yaw = Math.atan2(2 * (qh[0] * qh[3] + qh[1] * qh[2]), 1 - 2 * (qh[2] * qh[2] + qh[3] * qh[3]));

      // ---- 3. air data: airspeed along the heading, wind unknown (taken as 0) ----
      this.air.p[0] += airspeed * Math.cos(yaw) * dt;
      this.air.p[1] += airspeed * Math.sin(yaw) * dt;

      // ---- 4. particle filter: air data + Wi-Fi signal strength ----
      const sig = 0.6;                                          // m/s velocity noise
      for (const p of this.parts) {
        p.wn += gauss() * 0.02 * Math.sqrt(dt); p.we += gauss() * 0.02 * Math.sqrt(dt);
        p.n += (airspeed * Math.cos(yaw) + p.wn + gauss() * sig) * dt;
        p.e += (airspeed * Math.sin(yaw) + p.we + gauss() * sig) * dt;
      }
      APS.forEach((ap, k) => {
        this.shadow[k] += (-this.shadow[k] / 3) * dt + 4 * Math.sqrt(2 * dt / 3) * gauss();   // shadowing, ~4 dB
        if (this.t - this.lastScan[k] < ap.every) return;
        this.lastScan[k] = this.t;
        const d = Math.max(1, Math.hypot(ac.pos[0] - ap.n, ac.pos[1] - ap.e, ac.pos[2] + 1.5));
        const rssi = ap.p0 - 10 * ap.nexp * Math.log10(d) + (P ? 0 : this.shadow[k] + gauss() * 2);
        this.rssi[k] = rssi >= SENS ? rssi : null;
        if (rssi < SENS) return;
        const A = ap.assumed;
        let wsum = 0;
        for (const p of this.parts) {
          const dp = Math.max(1, Math.hypot(p.n - A.n, p.e - A.e, ac.pos[2] + 1.5));
          const pred = A.p0 - 10 * A.nexp * Math.log10(dp), z = (rssi - pred) / 6.5;
          p.w *= Math.exp(-0.5 * z * z) + 1e-12;
          wsum += p.w;
        }
        for (const p of this.parts) p.w /= wsum;
        const ess = 1 / this.parts.reduce((s, p) => s + p.w * p.w, 0);
        if (ess < this.N / 2) this.resample();
      });
      let n = 0, e = 0, wn = 0, we = 0, ws = 0;
      for (const p of this.parts) { n += p.n * p.w; e += p.e * p.w; wn += p.wn * p.w; we += p.we * p.w; ws += p.w; }
      this.pf = { n: n / ws, e: e / ws, wn: wn / ws, we: we / ws };

      // ---- history for the screen ----
      if (Math.round(this.t * 200) % 20 === 0) {
        const tp = ac.pos, err = (q) => Math.hypot(q[0] - tp[0], q[1] - tp[1]);
        this.hist.push({ t: this.t, truth: [tp[0], tp[1]],
          imu: { p: [a.p[0], a.p[1]], err: err(a.p) }, imu_mag: { p: [h.p[0], h.p[1]], err: err(h.p) },
          air_mag: { p: [this.air.p[0], this.air.p[1]], err: err(this.air.p) },
          air_wifi: { p: [this.pf.n, this.pf.e], err: err([this.pf.n, this.pf.e]) },
          headingErr: Math.abs(((yaw - ac.euler()[2]) / D2R + 540) % 360 - 180),
          windEst: Math.hypot(this.pf.wn, this.pf.we) });
        if (this.hist.length > 3000) this.hist.shift();
      }
    }
    resample() {
      const N = this.N, out = [], step = 1 / N;
      let u = Math.random() * step, c = this.parts[0].w, i = 0;
      for (let m = 0; m < N; m++) {
        while (u > c && i < N - 1) { i++; c += this.parts[i].w; }
        const p = this.parts[i];
        out.push({ n: p.n + gauss() * 1.5, e: p.e + gauss() * 1.5, wn: p.wn + gauss() * 0.15, we: p.we + gauss() * 0.15, w: 1 / N });
        u += step;
      }
      this.parts = out;
    }
  }
  window.DeadReckoning = DeadReckoning;
  window.DR_APS = APS;
})();
