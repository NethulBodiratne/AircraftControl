/* Flight dynamics of the stand-in aircraft for the browser simulator.
 *
 * Six degrees of freedom, with the same coefficient build-up as the JSBSim
 * model it is exported from (sim/jsbsim/aircraft/trainer3d via
 * sim/wasm/export_aircraft.py -> aircraft.js): aerodynamics with stall,
 * propeller tables + brushless motor + LiPo battery, spring/damper landing
 * gear, servo lag, steady wind and turbulence.
 *
 * Axes: body FRD (x nose, y right wing, z down), earth NED (z down).
 */
"use strict";
(function () {
  const G = 9.80665, D2R = Math.PI / 180;
  const LIPO = [[0, 3.27], [5, 3.61], [10, 3.69], [15, 3.71], [20, 3.73], [25, 3.75], [30, 3.77], [35, 3.79], [40, 3.8],
    [45, 3.82], [50, 3.84], [55, 3.85], [60, 3.87], [65, 3.91], [70, 3.95], [75, 3.98], [80, 4.02], [85, 4.08],
    [90, 4.11], [95, 4.15], [100, 4.2]];

  function interp(tab, x) {
    if (x <= tab[0][0]) return tab[0][1];
    for (let i = 1; i < tab.length; i++) {
      if (x <= tab[i][0]) {
        const [x0, y0] = tab[i - 1], [x1, y1] = tab[i];
        return y0 + (y1 - y0) * (x - x0) / (x1 - x0);
      }
    }
    return tab[tab.length - 1][1];
  }
  // --- small vector / quaternion helpers -----------------------------------
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const scale = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  function qRot(q, v) {  // body -> NED
    const [w, x, y, z] = q;
    return [
      (1 - 2 * (y * y + z * z)) * v[0] + 2 * (x * y - w * z) * v[1] + 2 * (x * z + w * y) * v[2],
      2 * (x * y + w * z) * v[0] + (1 - 2 * (x * x + z * z)) * v[1] + 2 * (y * z - w * x) * v[2],
      2 * (x * z - w * y) * v[0] + 2 * (y * z + w * x) * v[1] + (1 - 2 * (x * x + y * y)) * v[2]];
  }
  function qRotT(q, v) { return qRot([q[0], -q[1], -q[2], -q[3]], v); }  // NED -> body
  function qFromEuler(roll, pitch, yaw) {
    const cr = Math.cos(roll / 2), sr = Math.sin(roll / 2), cp = Math.cos(pitch / 2), sp = Math.sin(pitch / 2);
    const cy = Math.cos(yaw / 2), sy = Math.sin(yaw / 2);
    return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy];
  }
  function qEuler(q) {
    const [w, x, y, z] = q;
    return [Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
      Math.asin(Math.max(-1, Math.min(1, 2 * (w * y - z * x)))),
      Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))];
  }
  function gauss() { let u = 0, v = 0; while (!u) u = Math.random(); while (!v) v = Math.random(); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); }

  class Aircraft {
    constructor(model, opts = {}) {
      this.m = model;
      this.opts = Object.assign({
        massScale: 1, cgShift: 0, ailEffect: 1, elevEffect: 1, rollAsym: 0, motorFail: false,
        wind: 0, windDir: 0, turbulence: 0, batteryMah: 1000, cells: 3, heading: 0,
        ground: null,          // the field (field.js): height(n, e), slope(n, e); null = flat
        surface: null,         // (n, e) -> {roll, side, tail}; null = the model's own wheels (short grass)
      }, opts);
      this.reset();
    }
    // Parked on its wheels: the attitude the gear gives (a tail dragger sits
    // nose up on its tail wheel) and the CG height above the ground.
    restPose() {
      const m = this.m, cg = m.cg;
      const wheels = m.contacts.filter((c) => c.type === "BOGEY");
      const mains = wheels.filter((c) => Math.abs(c.pos[1]) > 1e-3);
      const third = wheels.find((c) => Math.abs(c.pos[1]) <= 1e-3);
      let pitch = 0;
      if (mains.length && third) {
        const xm = mains[0].pos[0], zm = mains[0].pos[2];
        pitch = Math.atan((third.pos[2] - zm) / (third.pos[0] - xm));
      }
      // lowest wheel below the CG, at that attitude
      let h = 0;
      for (const c of wheels) {
        const bx = -(c.pos[0] - cg[0]), bz = -(c.pos[2] - cg[2]);
        h = Math.max(h, -Math.sin(pitch) * bx + Math.cos(pitch) * bz);
      }
      return { pitch, h };
    }
    reset() {
      const o = this.opts;
      const hdg = o.heading * D2R;
      const rest = this.restPose();
      this.restH = rest.h;                  // CG height parked on the wheels
      this.pos = [0, 0, -rest.h];
      this.vel = [0, 0, 0];
      this.q = qFromEuler(0, rest.pitch, hdg);
      this.gearPos = 1;                     // retractable mains: 1 down, 0 up
      this.bellyContact = false;
      this.w = [0, 0, 0];
      this.omegaProp = 0;
      this.act = { ail_l: 0, ail_r: 0, elev: 0, rud: 0, thr: 0 };
      this.cmd = { ail_l: 0, ail_r: 0, elev: 0, rud: 0, thr: 0 };
      this.alphaPrev = 0; this.alphaDot = 0;
      this.usedAs = 0; this.battV = o.cells * 4.18; this.current = 0;
      this.gust = [0, 0, 0];
      this.specificForce = [0, 0, -G];
      this.crashed = null; this.onGround = true; this.maxSinkAtTouch = 0; this.parked = this.held = true;
      this.t = 0;
      this.aero = { V: 0, alpha: 0, beta: 0, qbar: 0, CL: 0, thrust: 0, rpm: 0 };
    }
    groundZ(n = this.pos[0], e = this.pos[1]) { return this.opts.ground ? this.opts.ground.height(n, e) : 0; }
    mass() { return this.m.mass * this.opts.massScale; }
    inertia() { return this.m.I.map((v) => v * this.opts.massScale); }
    windNED() {
      const o = this.opts, wd = o.windDir * D2R;   // direction the wind blows FROM
      return [-o.wind * Math.cos(wd) + this.gust[0], -o.wind * Math.sin(wd) + this.gust[1], this.gust[2]];
    }
    soc() { return Math.max(0, 1 - this.usedAs / (this.opts.batteryMah * 3.6)); }

    step(dt) {
      if (this.crashed) { this.restAfterCrash(dt); return; }
      const m = this.m, a = m.aero, o = this.opts;
      this.t += dt;
      // ---- actuators: first-order lag + rate limit + travel limit ----
      const A = m.actuators;
      const actStep = (k, spec) => {
        const target = Math.max(-spec.max, Math.min(spec.max, this.cmd[k]));
        let d = (target - this.act[k]) * Math.min(1, spec.lag * dt);
        const lim = spec.rate * dt;
        d = Math.max(-lim, Math.min(lim, d));
        this.act[k] += d;
      };
      actStep("ail_l", A["left-aileron-actuator"]); actStep("ail_r", A["right-aileron-actuator"]);
      actStep("elev", A["elevator-actuator"]); actStep("rud", A["rudder-actuator"]);
      // -1..0 = reverse (a bidirectional ESC on the ground)
      this.act.thr += (Math.max(-1, Math.min(1, this.cmd.thr)) - this.act.thr) * Math.min(1, A["throttle-actuator"].lag * dt);

      // ---- turbulence: Gauss-Markov gusts ----
      if (o.turbulence > 0) {
        // gusts are weaker close to the ground (surface boundary layer)
        const near = Math.max(0.25, Math.min(1, (-this.pos[2] - this.groundZ() + 0.5) / 15));
        const sigma = 0.5 * o.turbulence * Math.max(1, Math.sqrt(Math.max(o.wind, 2))) * near, tau = 1.5;
        for (let i = 0; i < 3; i++) {
          const s = i === 2 ? sigma * 0.5 : sigma;
          this.gust[i] += (-this.gust[i] / tau) * dt + s * Math.sqrt(2 * dt / tau) * gauss();
        }
      } else this.gust = [0, 0, 0];

      // ---- air data ----
      const alt = -this.pos[2];
      const rho = 1.225 * Math.pow(Math.max(0.5, 1 - 2.25577e-5 * alt), 4.2559);
      const vAir = qRotT(this.q, add(this.vel, scale(this.windNED(), -1)));
      const V = Math.hypot(vAir[0], vAir[1], vAir[2]);
      let F = [0, 0, 0], M = [0, 0, 0];
      const [p, q, r] = this.w;
      const de = this.act.elev, dr = this.act.rud, da = 0.5 * (this.act.ail_r - this.act.ail_l);
      const ds = 0.5 * (this.act.ail_r + this.act.ail_l);   // both up < 0: spoilers
      let alpha = 0, beta = 0, qbar = 0, CL = 0;
      if (V > 0.3) {
        alpha = Math.atan2(vAir[2], vAir[0]);
        beta = Math.asin(Math.max(-1, Math.min(1, vAir[1] / V)));
        const adRaw = (alpha - this.alphaPrev) / dt;
        this.alphaDot += (Math.max(-20, Math.min(20, adRaw)) - this.alphaDot) * Math.min(1, dt * 30);
        qbar = 0.5 * rho * V * V;
        const b2v = m.b / (2 * V), c2v = m.c / (2 * V);
        // Inside the tables: the model's own coefficients. Beyond them (deep
        // stall, or the wind blowing from behind a parked plane): flat-plate
        // values, so nothing explodes when the air comes from an odd angle.
        const aLo = a.CL_alpha_table[0][0], aHi = a.CL_alpha_table[a.CL_alpha_table.length - 1][0];
        const inside = alpha >= aLo && alpha <= aHi;
        const s2 = Math.sin(2 * alpha), sa2 = Math.sin(alpha) ** 2;
        CL = (inside ? interp(a.CL_alpha_table, alpha) : 0.9 * s2) + a.CL_de * de + a.CL_q * c2v * q + (a.CL_dsym || 0) * ds;
        const CD = (inside ? interp(a.CD_alpha_table, alpha) + a.CD_k * CL * CL : 1.2 * sa2 + 0.05) + a.CD_beta * Math.abs(beta) +
          a.CD_surf * (Math.abs(de) + Math.abs(dr) + Math.abs(da) + Math.abs(ds)) + (a.CD_gear || 0) * this.gearPos;
        const CY = a.CY_beta * beta + a.CY_dr * dr;
        const Cl = a.Cl_beta * beta + a.Cl_p * b2v * p + a.Cl_r * b2v * r + a.Cl_da * da * o.ailEffect + a.Cl_dr * dr + o.rollAsym;
        const aM = Math.max(-0.5, Math.min(0.5, alpha));  // linear pitch stiffness only near normal flight
        const Cm = a.Cm_0 + a.Cm_alpha * aM + a.Cm_q * c2v * q + a.Cm_adot * c2v * this.alphaDot + a.Cm_de * de * o.elevEffect;
        const Cn = a.Cn_beta * beta + a.Cn_r * b2v * r + a.Cn_p * b2v * p + a.Cn_dr * dr + a.Cn_da * da;
        const S = m.S, ca = Math.cos(alpha), sa = Math.sin(alpha);
        const Fa = [qbar * S * (-CD * ca + CL * sa), qbar * S * CY, qbar * S * (-CD * sa - CL * ca)];
        F = add(F, Fa);
        M = add(M, [qbar * S * m.b * Cl, qbar * S * m.c * Cm, qbar * S * m.b * Cn]);
        // Forces act at the aerodynamic reference point (AERORP), not the
        // CG; a CG moved aft by cgShift (m) moves it further ahead.
        const ar = m.aerorp || m.cg;
        M = add(M, cross([-(ar[0] - m.cg[0]) + (o.cgShift || 0), ar[1] - m.cg[1], -(ar[2] - m.cg[2])], Fa));
      }
      this.alphaPrev = alpha;

      // ---- propulsion: brushless motor + propeller tables + battery ----
      const P = m.prop, mot = m.motor, kvRad = mot.kv * 2 * Math.PI / 60;
      // The propeller may turn backwards (reverse thrust): a fixed-pitch
      // blade then pushes about half as hard as forwards.
      const om = this.omegaProp, aom = Math.abs(om), n = aom / (2 * Math.PI);
      const J = n > 1 && om > 0 ? Math.max(0, vAir[0]) / (n * P.D) : 0;
      const Ct = interp(P.Ct, J), Cp = interp(P.Cp, J);
      const thrust = (om >= 0 ? 1 : -0.5) * Ct * rho * n * n * Math.pow(P.D, 4);
      const Qprop = aom > 1 ? Math.sign(om) * Cp * rho * n * n * n * Math.pow(P.D, 5) / aom : 0;
      const thr = o.motorFail ? 0 : this.act.thr, dir = thr < 0 ? -1 : 1, mag = Math.abs(thr);
      let I = 0, Qm = 0;
      if (mag > 0.01) {
        I = Math.max(0, Math.min(60, (mag * this.battV - dir * om / kvRad) / mot.R));
        Qm = dir * Math.max(0, I - mot.i0) / kvRad;
      }
      this.omegaProp = om + (Qm - Qprop) / (P.I + 4e-5) * dt;
      if (mag <= 0.01 && Math.abs(this.omegaProp) < 1) this.omegaProp = 0;
      F = add(F, [thrust, 0, 0]);
      M = add(M, [-Qprop, 0, 0]);   // reaction torque of a right-hand propeller
      this.current = mag * I + 0.35;  // ESC input current + avionics
      this.usedAs += this.current * dt;
      const ocv = interp(LIPO, this.soc() * 100);
      this.battV += (o.cells * ocv - this.current * 0.05 - this.battV) * Math.min(1, dt * 5);

      // ---- landing gear and structure contacts ----
      const cg = m.cg;
      let anyWheel = false;
      this.bellyContact = false;
      for (const c of m.contacts) {
        if (c.retractable && this.gearPos < 0.5) continue;  // folded away
        const rb = [-(c.pos[0] - cg[0]), c.pos[1] - cg[1], -(c.pos[2] - cg[2])];
        const pn = add(this.pos, qRot(this.q, rb));
        // Ground under this point: its height, and which way it leans
        const gz = this.opts.ground ? this.opts.ground.height(pn[0], pn[1]) : 0, depth = pn[2] + gz;
        if (depth <= 0) continue;
        const sl = this.opts.ground ? this.opts.ground.slope(pn[0], pn[1]) : null;
        const vc = add(this.vel, qRot(this.q, cross(this.w, rb)));
        if (sl) vc[2] += vc[0] * sl.n + vc[1] * sl.e;        // speed into the slope
        const Fn = Math.max(0, c.k * depth + c.c * vc[2]);
        const sf = this.opts.surface && c.type === "BOGEY" ? this.opts.surface(pn[0], pn[1]) : null;
        // Held still by hand once disarmed, but nobody grabs it while it still rolls
        // (once stopped it stays held, gusts included)
        const held = this.held = this.parked && (this.held || Math.hypot(this.vel[0], this.vel[1]) < 0.5);
        let Fh = [0, 0];
        if (c.type === "BOGEY") {
          anyWheel = true;
          if (vc[2] > this.maxSinkAtTouch) this.maxSinkAtTouch = vc[2];
          const steer = c.steer ? Math.max(-1, Math.min(1, -2.29 * dr)) * c.steer * D2R : 0;
          const fwd = qRot(this.q, [Math.cos(steer), Math.sin(steer), 0]);
          let fh = [fwd[0], fwd[1]]; const L = Math.hypot(fh[0], fh[1]) || 1; fh = [fh[0] / L, fh[1] / L];
          const sh = [-fh[1], fh[0]];
          const vf = vc[0] * fh[0] + vc[1] * fh[1], vs = vc[0] * sh[0] + vc[1] * sh[1];
          // Disarmed = someone is holding the plane (or it is chocked).
          const mu = held ? 0.8 : sf ? sf.roll : c.roll;
          const ff = -mu * Fn * Math.tanh(vf / (held ? 0.02 : 0.2)), fs = -(sf && !held ? (Math.abs(c.pos[1]) > 1e-3 ? sf.side : sf.tail) : c.mu || 0.6) * Fn * Math.tanh(vs / 0.05);   // sideways grip of this wheel
          Fh = [ff * fh[0] + fs * sh[0], ff * fh[1] + fs * sh[1]];
        } else {
          if (c.name === "BELLY") this.bellyContact = true;
          const vh = Math.hypot(vc[0], vc[1]);
          if (vh > 1e-3) Fh = [-c.mu * Fn * Math.tanh(vh / 0.1) * vc[0] / vh, -c.mu * Fn * Math.tanh(vh / 0.1) * vc[1] / vh];
          // A gentle scrape (tail strike at rotation, wingtip touch while
          // taxiing) is not a crash; hitting the ground at speed is.
          const impact = Math.hypot(vc[0], vc[1], vc[2]);
          if (!this.crashed && impact > 3.0) this.crashed = `${c.name.toLowerCase().replace("_", " ")} hit the ground at ${impact.toFixed(1)} m/s`;
        }
        if (sl) { Fh[0] -= Fn * sl.n; Fh[1] -= Fn * sl.e; }   // a slope pushes downhill
        const Fb = qRotT(this.q, [Fh[0], Fh[1], -Fn]);
        F = add(F, Fb);
        M = add(M, cross(rb, Fb));
      }
      if (anyWheel && !this.onGround && this.maxSinkAtTouch > 2.5 && !this.crashed)
        this.crashed = `hard landing (${this.maxSinkAtTouch.toFixed(1)} m/s)`;
      if (!anyWheel) this.maxSinkAtTouch = 0;
      this.onGround = anyWheel;

      // ---- equations of motion ----
      const mass = this.mass(), Iv = this.inertia();
      this.specificForce = scale(F, 1 / mass);
      const accN = add(qRot(this.q, this.specificForce), [0, 0, G]);
      this.vel = add(this.vel, scale(accN, dt));
      this.pos = add(this.pos, scale(this.vel, dt));
      const [Ix, Iy, Iz] = Iv;
      this.w = [p + (M[0] + (Iy - Iz) * q * r) / Ix * dt,
        q + (M[1] + (Iz - Ix) * p * r) / Iy * dt,
        r + (M[2] + (Ix - Iy) * p * q) / Iz * dt];
      const [w0, x0, y0, z0] = this.q, [wp, wq, wr] = this.w, h = 0.5 * dt;
      const qn = [w0 - h * (x0 * wp + y0 * wq + z0 * wr), x0 + h * (w0 * wp + y0 * wr - z0 * wq),
        y0 + h * (w0 * wq - x0 * wr + z0 * wp), z0 + h * (w0 * wr + x0 * wq - y0 * wp)];
      const qnorm = Math.hypot(...qn);
      this.q = qn.map((v) => v / qnorm);
      this.aero = { V, alpha, beta, qbar, CL, thrust, rpm: this.omegaProp * 60 / (2 * Math.PI), rho };
    }

    // After a crash the wreck lies still: no motion, motor stopped. The air
    // data still sees the wind (a pitot facing the wind reads it).
    restAfterCrash(dt) {
      this.t += dt;
      this.vel = [0, 0, 0]; this.w = [0, 0, 0]; this.omegaProp = 0;
      this.act.thr = 0; this.current = 0.35;
      { const z = -0.05 - this.groundZ(); if (this.pos[2] < z) this.pos[2] = z; }
      const vAir = qRotT(this.q, scale(this.windNED(), -1));
      const V = Math.hypot(...vAir);
      this.specificForce = qRotT(this.q, [0, 0, -G]);
      this.aero = { ...this.aero, V, alpha: 0, beta: 0, qbar: 0.5 * 1.225 * Math.max(0, vAir[0]) ** 2 * Math.sign(vAir[0]), thrust: 0, rpm: 0 };
    }

    euler() { return qEuler(this.q); }
    agl() { return -this.pos[2] - this.groundZ() - this.restH; }
  }

  window.FDM = { Aircraft, qRot, qRotT, qEuler, qFromEuler, gauss, interp, LIPO, G };
})();
