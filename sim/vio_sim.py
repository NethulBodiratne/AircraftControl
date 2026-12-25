"""Simulated Pi Zero running visual-inertial odometry, for sim/sil.py.

It stands in for pi/vio (the real program) on the other end of the Pi link:
it reads the state the flight software would send over the UART
(FlightCore.pi_state()) and answers with VIO results and health, through the
same entry points the firmware uses (FlightController::pushVio etc.).

The errors follow docs/... (VIO plan): an unknown angle between VIO's frame
and north, a scale error, slow heading and scale drift, velocity noise,
60 ms of lag, a start-up that needs half a second of the take-off roll
(above 2 m/s), and optional outages.
It does not model the camera; it models what a working VIO delivers.

Failures (sil.py --fail NAME@T):
  vio@T     tracking lost at T for --vio-outage seconds, then VIO restarts
            (new frame, new origin)
  imu@T     (with a backup IMU) a gap of 0.3 s, then VIO goes on with the backup
  pi@T      the Pi stops answering (power, crash)
"""
import math

FT = 0.3048
VIO_OFF, VIO_STANDBY, VIO_RUN = 0, 1, 2
ST_OFF, ST_INIT, ST_OK, ST_DEGRADED, ST_LOST = 0, 1, 2, 3, 4


class SimPi:
    def __init__(self, rng, args):
        self.rng = rng
        self.rate = 20.0
        self.lag = 0.06
        self.outage = args.vio_outage
        f = [float(x) for x in str(args.vio_fix).split(",")] if args.vio_fix else None
        self.fixes = (f * 3)[:3] if f else None
        self.fix_err, self.fix_miss, self.fix_lag = args.fix_err, args.fix_miss, args.fix_lag
        self.fix_bias = (rng.gauss(0.0, 0.25 * args.fix_err), rng.gauss(0.0, 0.25 * args.fix_err)) if f else (0, 0)
        self.far = args.runway or 20.0
        self.a0 = rng.uniform(-math.pi, math.pi)          # V frame to NED
        self.s0 = 1.0 + rng.gauss(0.0, args.vio_scale_err)  # VIO scale error
        self.yaw_drift = math.radians(rng.gauss(0.0, args.vio_yaw_drift)) / 60.0  # rad/s
        self.vel_noise = 0.1
        self.features = args.vio_features
        self.seq = 0
        self.status = ST_OFF
        self.run_since = None
        self.moving_since = None
        self.origin = (0.0, 0.0, 0.0)
        self.h_walk = 0.0
        self.s_walk = 0.0
        self.queue = []          # (deliver_t, message)
        self.next_frame = 0.0
        self.next_health = 0.0
        self.lost_until = -1.0
        self.vio_fail_done = False
        self.imu_fail_done = False
        self.last_fix = -1e9
        self.frames = 0
        self.runway_psi = 0.0
        self.boot = args.pi_boot   # s from the arm request to the program running (None = already up)
        self.on_at = None
        self.ready = False

    def _truth(self, fdm, true_ne, ac):
        n, e = true_ne
        h = fdm["position/h-agl-ft"] * FT - ac["cg_rest_m"]
        vn = fdm["velocities/v-north-fps"] * FT
        ve = fdm["velocities/v-east-fps"] * FT
        vd = fdm["velocities/v-down-fps"] * FT
        psi = math.radians(fdm["attitude/psi-deg"])
        return n, e, h, vn, ve, vd, psi

    def step(self, t, fdm, core, failures, true_ne, ac, runway_heading_deg, t_us):
        """Call once per control step, after core.step(). Delivers what is due."""
        if failures.get("pi", 1e9) <= t:
            self.queue = []
            return
        req, quality, _ = core.pi_state()
        if self.boot is not None:
            if self.on_at is None and req == VIO_RUN:
                self.on_at = t
            if self.on_at is None or t < self.on_at + self.boot:
                return
        # Ready (HEALTH_MODE_READY) 1.5 s after VIO_RUN: camera started,
        # clocks synchronised, exposure settled. Told at once.
        ready = req == VIO_RUN and self.run_since is not None and t - self.run_since >= 1.5
        # Health once a second.
        if t >= self.next_health or ready != self.ready:
            self.ready = ready
            self.next_health = t + 1.0
            busy = req == VIO_RUN
            core.push_pi_health(cpu=(45 if quality else 30) if busy else 3, temp=58 if busy else 45,
                                freq=700 if busy else 600, lag=55 if busy else 0, mode=quality | (0x20 if ready else 0) |
                                (0x08 if self.fixes and self.moving_since and t - self.moving_since > 25 else 0))
        n, e, h, vn, ve, vd, psi = self._truth(fdm, true_ne, ac)
        if req != VIO_RUN:
            self.status = ST_OFF
            self.run_since = None
            self.queue = []
            return
        if self.run_since is None:   # VIO starts: new session, origin here
            self.run_since = t
            self.seq = (self.seq + 1) & 0xFF
            self.origin = (n, e, h)
            self.runway_psi = psi      # the firmware sends its runway heading in STATE
            self.status = ST_INIT
            self.moving_since = None
            self.h_walk = self.s_walk = 0.0
        # Initialisation needs motion: the take-off roll (or flight).
        gs = math.hypot(vn, ve)
        if self.status == ST_INIT:
            if gs > 2.0:
                self.moving_since = self.moving_since or t
                if t - self.moving_since > 0.5:
                    self.status = ST_OK
            else:
                self.moving_since = None
        # Outage (failure vio@T): lost, then a restart with a new frame.
        if not self.vio_fail_done and failures.get("vio", 1e9) <= t:
            self.vio_fail_done = True
            self.lost_until = t + self.outage
            self.status = ST_LOST
        # The main IMU fails (imu@T): the Pi starts VIO again on the backup's
        # samples, at the speed it flies (pi/vio/src/session.h): a gap of about
        # 0.3 s, a new frame and a scale of its own.
        if not self.imu_fail_done and failures.get("imu", 1e9) <= t and failures.get("imu2", 1e9) > t:
            self.imu_fail_done = True
            if self.status in (ST_OK, ST_DEGRADED):
                self.lost_until = t + 0.3
                self.status = ST_LOST
                self.s0 *= 1.0 + self.rng.gauss(0.0, 0.05)
        if self.status == ST_LOST and t >= self.lost_until:
            self.seq = (self.seq + 1) & 0xFF
            self.origin = (n, e, h)
            self.status = ST_OK        # re-initialised quickly: the plane is moving
            self.h_walk = 0.0
        # A camera frame every 1/rate s; its result arrives lag s later.
        if t >= self.next_frame:
            self.next_frame = t + 1.0 / self.rate
            self.frames += 1
            dt = 1.0 / self.rate
            self.h_walk += self.rng.gauss(0.0, 0.05 * math.sqrt(dt))
            self.s_walk += self.rng.gauss(0.0, 0.002 * math.sqrt(dt))
            a = self.a0 + self.yaw_drift * (t - (self.run_since or t))
            s = self.s0 + self.s_walk
            c, sn = math.cos(a), math.sin(a)
            dn, de = n - self.origin[0], e - self.origin[1]
            pos = (s * (c * dn + sn * de), s * (-sn * dn + c * de),
                   -s * (h - self.origin[2]) + self.h_walk)
            vel = (s * (c * vn + sn * ve) + self.rng.gauss(0, self.vel_noise),
                   s * (-sn * vn + c * ve) + self.rng.gauss(0, self.vel_noise),
                   s * vd + self.rng.gauss(0, self.vel_noise))
            yaw = (psi - a + math.pi) % (2 * math.pi) - math.pi
            st = self.status
            feats = self.features if st in (ST_OK, ST_DEGRADED) else (0 if st == ST_LOST else 8)
            msg = ("vio", t_us, pos, vel, yaw, 1.0, 0.15, feats, st, self.seq)
            self.queue.append((t + self.lag, msg))
            # The Pi recognising the runway (pi/vio/src/runway_map.*), as a
            # model: position fixes on final, as many a second as asked for
            # far out (> 60 m), on final (> 20 m) and at the end, with the
            # errors and misses given. Not before the plane has been round.
            if self.fixes and st == ST_OK and h > 0.15:
                rh = self.runway_psi
                cr, sr = math.cos(rh), math.sin(rh)
                al, side = cr * n + sr * e, -sr * n + cr * e
                hd = (psi - rh + math.pi) % (2 * math.pi) - math.pi
                back = math.cos(hd) < 0          # landing the other way
                out = max(al - self.far if back else -al, 0.0)
                if out < 150 and abs(side) < 60 and abs(math.sin(hd)) < 0.55 and t - self.moving_since > 25:
                    hz = self.fixes[0] if out > 60 else self.fixes[1] if out > 20 else self.fixes[2]
                    if hz > 0 and t - self.last_fix >= 1.0 / hz - 0.02:
                        self.last_fix = t
                        sg = self.fix_err * (0.3 + out * out / 4500.0)
                        if self.rng.random() > self.fix_miss:
                            fpos = (s * (al + self.rng.gauss(0, sg) + self.fix_bias[0]),
                                    s * (side + self.rng.gauss(0, 0.7 * sg) + self.fix_bias[1]), 0.0)
                            self.queue.append((t + self.fix_lag, ("fix", t_us, fpos, max(0.4, 1.2 * sg), max(0.3, 0.84 * sg), self.seq)))
        due = [m for m in self.queue if m[0] <= t]
        self.queue = [m for m in self.queue if m[0] > t]
        for _, m in due:
            if m[0] == "vio":
                core.push_vio(*m[1:])
            else:
                core.push_fix(*m[1:])
