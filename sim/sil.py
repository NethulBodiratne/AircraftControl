#!/usr/bin/env python3
"""Software-in-the-loop (SIL) simulator for AircraftControl.

The REAL flight software (firmware/AircraftControl/src/core, compiled as a
shared library) flies a JSBSim model of the aircraft. Sensors are simulated
with noise, bias, vibration and limited range; actuators with servo speed and
lag. Nothing physical is at risk.

Examples
--------
  python3 sim/sil.py --mission circuit --plot
  python3 sim/sil.py --mission orbit --wind 4 --wind-dir 30 --turbulence 2
  python3 sim/sil.py --mission circuit --fail imu@35        # IMU dies in flight
  python3 sim/sil.py --mission orbit --battery-mah 250      # battery runs out
  python3 sim/sil.py --mission circuit --no-rangefinder --airspeed
  python3 sim/sil.py --mission circuit --set roll_kp=1.5 --set pitch_kd=0.2
  python3 sim/sil.py --mission circuit --flightgear --realtime   # 3D view
  python3 sim/sil.py --gcs     # fly it from the ground station (ground/gcs.py --link udp)

Outputs go to sim/out/<name>.csv (+ .png with --plot, + .events.txt).
"""
import argparse
import csv
import math
import os
import random
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import jsbsim  # noqa: E402  (pip install jsbsim)

from fcsil import (MISSIONS, PHASE, PHASES, FlightCore, SensorFrame,  # noqa
                   fault_names)

FT = 0.3048
G = 9.80665
PSF_TO_PA = 47.880259
LBS_PER_N = 1.0 / 4.448222

# What the simulator needs to know about each JSBSim airframe, and the
# flight parameters a pilot would enter for it (the parameter defaults
# describe the real plane; the simulated one must match what it flies).
#   cg_rest_m:    CG height above the ground parked on its wheels
#   range_sensor: rangefinder position (structural frame: x aft from the
#                 nose, z up, metres), looking along body -z
#   empty_kg:     mass without the BALLAST point mass (None = no ballast)
AIRCRAFT = {
    "v1plane": {
        "cg_rest_m": 0.129,
        "cg_x": 0.318,
        "range_sensor": (0.131, 0.0, -0.036),
        "prop_tip": (0.015, 0.0, -0.116),   # lowest point of the turning prop
        "empty_kg": 1.0,
        "default_mass": 1.1,
        "static_thrust_full_n": 8.4,
        "motor": (1400.0, 0.065),   # jsbsim/engine/bldc_2212_1400kv.xml: rpm per volt, ohm
        "params": {
            "tail_dragger": 1, "wing_area_m2": 0.29, "cl_max": 1.1,
            # 8x6 on the 1400 Kv motor: ~6.2 N static at the 0.85 climb throttle
            "static_thrust_n": 6.2, "prop_speed_mps": 28.0,
            # In flight (12-22 m/s) the JSBSim 8x6 fits 9.2 N falling to 0 at 50 m/s.
            "air_thrust_n": 9.2, "air_prop_speed_mps": 50.0,
            "range_dx_m": 0.144, "range_mount_m": 0.105, "main_half_track_m": 0.0955,
            "runway_length_m": 0.0, "runway_mu": 0.05,   # the shortest allowed: take-off distance + 25 %
            "esc_3d": 1,   # bidirectional ESC (docs/hardware.md)
        },
    },
    "trainer3d": {
        "cg_rest_m": 0.115,
        "cg_x": 0.25,
        "range_sensor": (0.15, 0.0, -0.02),
        "prop_tip": None,
        "empty_kg": None,
        "default_mass": 0.85,
        "static_thrust_full_n": 9.0,
        "motor": (1000.0, 0.09),
        "params": {
            "tail_dragger": 0, "wing_area_m2": 0.18, "cl_max": 1.12,
            "static_thrust_n": 9.0, "prop_speed_mps": 28.0,
            "range_dx_m": 0.14, "range_mount_m": 0.10, "main_half_track_m": 0.13,
            "runway_length_m": 30.0,
        },
    },
}


def contact_list(name):
    """(name, type) of every ground contact, in JSBSim's unit order."""
    import xml.etree.ElementTree as ET
    path = os.path.join(HERE, "jsbsim", "aircraft", name, name + ".xml")
    gr = ET.parse(path).getroot().find("ground_reactions")
    return [(c.get("name"), c.get("type")) for c in gr]


MOTOR_VOLTS = 10.8   # loaded pack, as in jsbsim/engine
AVIONICS_W = 4.5


class Battery:
    """Very simple 3S LiPo: open-circuit voltage vs. charge + IR drop."""

    def __init__(self, capacity_mah=1000.0, cells=3, internal_ohm=0.06, motor=(1400.0, 0.065)):
        self.capacity_as = capacity_mah * 3.6
        self.used_as = 0.0
        self.cells = cells
        self.r = internal_ohm
        self.motor = motor
        self.volts, self.current = 4.2 * cells, 0.0

    def update(self, throttle, dt, rpm=None):
        # What the motor takes at the speed it turns (the same brushless model
        # as JSBSim's engine and the browser simulator), plus the electronics.
        # Without the speed (reverse thrust, motor stopped): a throttle curve.
        volts, (kv, ohm) = self.volts, self.motor
        if rpm is not None and throttle > 0.01:
            amps = min(max((throttle * MOTOR_VOLTS - rpm / kv) / ohm, 0.0), 60.0)
            current = AVIONICS_W / volts + throttle * amps * MOTOR_VOLTS / volts
        else:
            current = AVIONICS_W / volts + 18.0 * abs(throttle) ** 1.6   # A
        self.current = current
        self.used_as += current * dt
        soc = max(0.0, 1.0 - self.used_as / self.capacity_as)
        # cell OCV curve (rough): 4.2 V full, 3.7 V mid, 3.3 V empty
        if soc > 0.2:
            cell = 3.7 + (soc - 0.5) * 1.0
        else:
            cell = 3.3 + soc * 2.0
        self.volts = max(cell * self.cells - current * self.r, 1.0)
        return self.volts


class Sensors:
    """Converts JSBSim truth into what the real sensors would report."""

    def __init__(self, rng, args):
        self.rng = rng
        self.args = args
        self.ac = AIRCRAFT[args.aircraft]
        n = rng.gauss
        # Fixed per-run biases (as a real chip would have after power-up).
        self.gyro_bias = [n(0, 0.01) for _ in range(3)]       # rad/s
        self.accel_bias = [n(0, 0.08) for _ in range(3)]      # m/s^2
        # backup IMU (ICM-20948 on I2C): its own biases, a little noisier
        self.gyro2_bias = [n(0, 0.015) for _ in range(3)]
        self.accel2_bias = [n(0, 0.12) for _ in range(3)]
        self.last_imu2 = -1.0
        self.baro_drift = 0.0
        self.last_baro = -1.0
        self.last_range = -1.0
        self.last_aspd = -1.0
        self.pressure = 101325.0
        self.temp_c = 15.0
        self.range_m = 0.0
        self.range_ok = 0
        self.dp = 0.0
        # Pitot barometer (a second BMP280 on the pitot tube): its own
        # offset from the static one (zeroed on the ground) plus a slow
        # temperature drift between the two sensors.
        self.last_baro2 = -1.0
        self.baro2 = 101325.0
        self.pitot_offset = n(0, 15.0)
        self.pitot_drift_rate = n(0, 0.01)   # Pa/s (about 0.6 Pa a minute)
        self.range_frozen = None
        self.last_mag = -1.0

    def fill(self, fdm, t, frame, throttle, failures):
        a, n = self.args, self.rng.gauss
        vib = a.vibration * throttle  # motor/prop vibration grows with power

        # --- IMU (every control step) ---
        p = fdm["velocities/p-rad_sec"]
        q = fdm["velocities/q-rad_sec"]
        r = fdm["velocities/r-rad_sec"]
        gyro = [p, q, r]
        acc = [fdm["accelerations/a-pilot-x-ft_sec2"] * FT,
               fdm["accelerations/a-pilot-y-ft_sec2"] * FT,
               fdm["accelerations/a-pilot-z-ft_sec2"] * FT]
        if fdm["forces/hold-down"] > 0.5:
            # Held still on the ground (parked): JSBSim reports no
            # acceleration then, but a resting accelerometer reads 1 g.
            ph, th = fdm["attitude/phi-rad"], fdm["attitude/theta-rad"]
            g = 9.80665
            acc = [g * math.sin(th), -g * math.sin(ph) * math.cos(th), -g * math.cos(ph) * math.cos(th)]
            gyro = [0.0, 0.0, 0.0]
        for i in range(3):
            frame.gyro[i] = gyro[i] + self.gyro_bias[i] + n(0, 0.003 + 0.02 * vib)
            frame.accel[i] = acc[i] + self.accel_bias[i] + n(0, 0.04 + 1.5 * vib)
        imu_dead = failures.get("imu", 1e9) <= t
        frame.imu_ok = 0 if imu_dead else 1
        frame.imu_new = 0 if imu_dead else 1
        # Backup IMU, 100 Hz (both IMUs: --fail imu@T --fail imu2@T)
        frame.imu2_new = 0
        if not a.no_backup_imu:
            imu2_dead = failures.get("imu2", 1e9) <= t
            if t - self.last_imu2 >= 0.01:
                self.last_imu2 = t
                for i in range(3):
                    frame.gyro2[i] = gyro[i] + self.gyro2_bias[i] + n(0, 0.005 + 0.03 * vib)
                    frame.accel2[i] = acc[i] + self.accel2_bias[i] + n(0, 0.06 + 2.0 * vib)
                frame.imu2_new = 0 if imu2_dead else 1
            frame.imu2_ok = 0 if imu2_dead else 1
        else:
            frame.imu2_ok = 0

        # --- Barometer, 50 Hz ---
        baro_dead = failures.get("baro", 1e9) <= t
        frame.baro_new = 0
        if t - self.last_baro >= 0.02:
            self.last_baro = t
            self.baro_drift += n(0, 0.02)  # slow random walk (Pa)
            # Prop wash / dynamic pressure error on the static port:
            qbar = fdm["aero/qbar-psf"] * PSF_TO_PA
            self.pressure = (fdm["atmosphere/P-psf"] * PSF_TO_PA
                             + n(0, 1.2) + self.baro_drift - 0.01 * qbar)
            self.temp_c = (fdm["atmosphere/T-R"] - 491.67) * 5.0 / 9.0
            frame.baro_new = 0 if baro_dead else 1
        frame.baro_pressure_pa = self.pressure
        frame.baro_temp_c = self.temp_c
        frame.baro_ok = 0 if baro_dead else 1

        # --- Downward rangefinder (TF-Luna like), 100 Hz, 0.2..8 m ---
        frame.range_new = 0
        if not a.no_rangefinder:
            range_dead = failures.get("range", 1e9) <= t
            if t - self.last_range >= 0.01:
                self.last_range = t
                phi = math.radians(fdm["attitude/phi-deg"])
                theta = math.radians(fdm["attitude/theta-deg"])
                cos_tilt = math.cos(phi) * math.cos(theta)
                # Sensor in the ventral hatch (AIRCRAFT[...]["range_sensor"]):
                # it rises and falls with pitch and roll like the real one.
                # Body vector CG -> sensor (x fwd, y right, z down), then its
                # height above flat ground; the beam runs along body +z.
                sx, sy, sz = self.ac["range_sensor"]
                bx, by, bz = -(sx - self.ac["cg_x"]), sy, -sz
                down = (-math.sin(theta) * bx
                        + math.sin(phi) * math.cos(theta) * by
                        + cos_tilt * bz)
                h_sensor = fdm["position/h-agl-ft"] * FT - down
                slant = h_sensor / max(cos_tilt, 0.05)
                # VL53L1X in sunlight (short mode): 4 cm to about 1.3 m, the
                # default; --rangefinder tfluna: 0.2 to 8 m.
                lo, hi = (0.2, 8.0) if a.rangefinder == "tfluna" else (0.04, 1.3)
                ok = lo <= slant <= hi and cos_tilt > math.cos(math.radians(40))
                frozen = failures.get("rangefreeze", 1e9) <= t
                if not frozen:
                    self.range_m = slant + n(0, 0.02 if a.rangefinder == "tfluna" else 0.01)
                    self.range_ok = 1 if ok else 0
                # A frozen sensor (stopped ranging but still answering on I2C):
                # the driver's data-ready check reports no new data, and
                # after ~3 periods the device as not OK.
                if frozen:
                    if self.range_frozen is None:
                        self.range_frozen = t
                    frame.range_new = 0
                else:
                    frame.range_new = 0 if range_dead else 1
            frame.range_m = self.range_m
            frame.range_in_limits = self.range_ok
            stale = self.range_frozen is not None and t - self.range_frozen > 0.1
            frame.range_ok = 0 if (range_dead or stale) else 1
            # A failure the driver cannot see (dirty window, a bush under the
            # plane, a corrupted reading): a plausible, "fresh" fixed height.
            if failures.get("rangestuck", 1e9) <= t:
                frame.range_m = 0.10
                frame.range_in_limits = 1
                frame.range_ok = 1
                frame.range_new = 1
        else:
            frame.range_ok = 0

        # --- Pitot airspeed (optional), 50 Hz ---
        frame.airspeed_new = 0
        if a.airspeed:
            if t - self.last_aspd >= 0.02:
                self.last_aspd = t
                self.dp = fdm["aero/qbar-psf"] * PSF_TO_PA + n(0, 1.0)
                frame.airspeed_new = 1
            frame.diff_pressure_pa = self.dp
            frame.airspeed_ok = 0 if failures.get("airspeed", 1e9) <= t else 1
        else:
            frame.airspeed_ok = 0

        # --- Boom compass (QMC5883L/P), 50 Hz: Earth's field (0.2 G north,
        # 0.45 G down) in body axes, calibrated (offsets 0, scale 1) ---
        frame.mag1_new = 0
        if not a.no_mag:
            if t - self.last_mag >= 0.02:
                self.last_mag = t
                ph = math.radians(fdm["attitude/phi-deg"])
                th = math.radians(fdm["attitude/theta-deg"])
                ps = math.radians(fdm["attitude/psi-deg"])
                mn = (0.20, 0.0, 0.45)
                # NED -> body (3-2-1)
                x1 = math.cos(ps) * mn[0] + math.sin(ps) * mn[1]
                y1 = -math.sin(ps) * mn[0] + math.cos(ps) * mn[1]
                z1 = mn[2]
                x2 = math.cos(th) * x1 - math.sin(th) * z1
                z2 = math.sin(th) * x1 + math.cos(th) * z1
                y3 = math.cos(ph) * y1 + math.sin(ph) * z2
                z3 = -math.sin(ph) * y1 + math.cos(ph) * z2
                frame.mag1[0] = x2 + n(0, 0.003)
                frame.mag1[1] = y3 + n(0, 0.003)
                frame.mag1[2] = z3 + n(0, 0.003)
                frame.mag1_new = 1
            frame.mag1_ok = 0 if failures.get("mag", 1e9) <= t else 1
        else:
            frame.mag1_ok = 0

        # --- Pitot barometer (two-barometer airspeed, as_src = 1), 50 Hz ---
        frame.baro2_new = 0
        if a.pitot_baro:
            if t - self.last_baro2 >= 0.02:
                self.last_baro2 = t
                qbar = fdm["aero/qbar-psf"] * PSF_TO_PA
                self.baro2 = (fdm["atmosphere/P-psf"] * PSF_TO_PA + qbar
                              + self.pitot_offset + self.pitot_drift_rate * t
                              + n(0, 1.2) + self.baro_drift)
                frame.baro2_new = 1
            frame.baro2_pa = self.baro2
            frame.baro2_ok = 0 if failures.get("pitot", 1e9) <= t else 1
        else:
            frame.baro2_ok = 0


class RandomPilot:
    """A pilot moving the sticks at random (stabilized flying): banks up to
    +-30 deg either way, climbs and dives, throttle changes, each held for
    1-4 s. Keeps clear of the ground: pulls up and levels below 6 m."""

    def __init__(self, rng):
        self.rng = rng
        self.until = 0.0
        self.roll = self.pitch = self.yaw = 0.0
        self.thr = 0.6

    def fill(self, t, frame, st):
        if t >= self.until:
            self.until = t + self.rng.uniform(1.0, 4.0)
            self.roll = self.rng.choice([0.0, 0.0, -0.7, 0.7, -0.4, 0.4])
            self.pitch = self.rng.choice([0.0, 0.0, 0.4, -0.3])
            self.yaw = self.rng.choice([0.0, 0.0, 0.0, -0.3, 0.3])
            self.thr = self.rng.uniform(0.45, 0.85)
        roll, pitch, thr = self.roll, self.pitch, self.thr
        if st.altitude_m < 6.0:
            roll, pitch, thr = 0.0, 0.5, 0.85
        elif st.altitude_m > 25.0:
            pitch = min(pitch, -0.2)
        frame.rc_us[0] = int(1500 + 500 * roll)
        frame.rc_us[1] = int(1500 + 500 * pitch)
        frame.rc_us[2] = int(1000 + 1000 * thr)
        frame.rc_us[3] = int(1500 + 500 * self.yaw)


def eco_summary(rows, mass, ac):
    """Circling and searching: energy per metre through the air, and how close
    to the stall speed of the bank flown the tuned speed (eco_speed.h) came."""
    rows = [r for r in rows if r["phase"] in ("SEARCH", "ORBIT", "TUNE")]
    on = [r for r in rows if r.get("eco_on")]
    way = sum(r["tas"] for r in rows)
    vs = math.sqrt(2 * mass * 9.80665 / (1.225 * ac["params"]["wing_area_m2"] * ac["params"]["cl_max"]))
    return {"circling_j_per_m": sum(r["power_w"] for r in rows) / way if way > 0 else None,
            "eco_share": len(on) / len(rows) if rows else 0.0,
            "eco_least_stall_ratio": min((r["tas"] / vs * math.sqrt(math.cos(math.radians(r["roll_true"])))
                                          for r in on), default=None)}


def parse_failures(items):
    out = {}
    for item in items or []:
        name, _, at = item.partition("@")
        out[name.strip()] = float(at or 0)
    return out


# What the wheels roll on: rolling resistance, sideways grip of a main wheel
# (static, sliding) and of the tail wheel (sliding; a third more static). Same figures as the browser
# simulator (ground/web/static/sim/field.js); estimates for our 20 mm wheels
# (docs/simulation.md), to be measured on the real plane.
SURFACES = {"asphalt": (0.03, 0.85, 0.7, 0.8), "concrete": (0.025, 0.9, 0.75, 0.85),
            "short": (0.10, 0.8, 0.6, 1.2), "long": (0.20, 0.7, 0.5, 1.2)}
STRIP_N, STRIP_HALF = (-60.0, 130.0), 8.0   # the runway, m along and beside the take-off heading


def surface_at(args, ne):
    """The surface under the plane: the runway, or the grass off it."""
    h = math.radians(args.runway_heading)
    along, side = ne[0] * math.cos(h) + ne[1] * math.sin(h), ne[1] * math.cos(h) - ne[0] * math.sin(h)
    name = args.surface if STRIP_N[0] < along < STRIP_N[1] and abs(side) < STRIP_HALF else args.grass
    roll, stat, slide, tail = SURFACES[name]
    if args.wet:
        hard = name in ("asphalt", "concrete")
        roll, stat, slide, tail = roll * (1.15 if hard else 1.3), stat * 0.65, slide * 0.65, tail * (0.65 if hard else 0.75)
    return roll, stat, slide, tail


def set_surface(fdm, s):
    for i in range(3):
        fdm[f"gear/unit[{i}]/rolling_friction_coeff"] = s[0]
        fdm[f"gear/unit[{i}]/static_friction_coeff"] = s[1] if i < 2 else s[3] * 4 / 3
        fdm[f"gear/unit[{i}]/dynamic_friction_coeff"] = s[2] if i < 2 else s[3]


def setup_fdm(args):
    root = os.path.join(HERE, "jsbsim")
    fdm = jsbsim.FGFDMExec(root, None)
    fdm.set_debug_level(0)
    if not fdm.load_model(args.aircraft):
        raise RuntimeError(f"could not load aircraft {args.aircraft}")
    fdm.set_dt(1.0 / args.fdm_rate)
    ac = AIRCRAFT[args.aircraft]
    if ac["empty_kg"] is not None:
        ballast = max(0.0, args.mass - ac["empty_kg"])
        fdm["inertia/pointmass-weight-lbs"] = ballast / 0.45359237
        if args.cg_shift and ballast > 0.02:
            # move the ballast so the whole plane's CG moves by cg_shift (m)
            dx = args.cg_shift * args.mass / ballast
            fdm["inertia/pointmass-location-X-inches"] = (ac["cg_x"] + dx) / 0.0254
    fdm["ic/lat-geod-deg"] = 45.0
    fdm["ic/long-gc-deg"] = -75.0
    fdm["ic/terrain-elevation-ft"] = 0.0
    fdm["ic/h-agl-ft"] = (AIRCRAFT[args.aircraft]["cg_rest_m"] + 0.015) / FT
    if AIRCRAFT[args.aircraft]["params"].get("tail_dragger"):
        fdm["ic/theta-deg"] = 10.0  # sitting on the tail wheel
    fdm["ic/psi-true-deg"] = args.runway_heading
    fdm["ic/u-fps"] = 0.0
    fdm.run_ic()
    fdm["propulsion/set-running"] = -1
    fdm["gear/gear-cmd-norm"] = 1.0
    # (wind must be set after run_ic, which resets the atmosphere)
    # Wind: direction it blows FROM (meteorological).
    # (the plane is put down calm and settles on its wheels for 1 s; then
    # the wind starts: see the control loop)
    fdm["atmosphere/wind-north-fps"] = 0.0
    fdm["atmosphere/wind-east-fps"] = 0.0
    if args.turbulence > 0:
        fdm["atmosphere/turb-type"] = 3  # MIL-F-8785C / MIL-HDBK-1797
        fdm["atmosphere/turbulence/milspec/windspeed_at_20ft_AGL-fps"] = \
            max(args.wind, 2.0) / FT
        fdm["atmosphere/turbulence/milspec/severity"] = int(args.turbulence)
    fdm["fcs/sil/aileron-effect"] = args.ail_effect
    fdm["fcs/sil/elevator-effect"] = args.elev_effect
    fdm["fcs/sil/roll-asymmetry"] = args.roll_asym
    if args.flightgear:
        fdm.set_output_directive(os.path.join(root, "data_output",
                                              "flightgear.xml"))
    return fdm


def run(args):
    rng = random.Random(args.seed)
    fdm = setup_fdm(args)
    core = FlightCore()
    # The data a pilot would enter for this airframe (AIRCRAFT above), and
    # the weighed mass. --runway overrides the strip length.
    ac = AIRCRAFT[args.aircraft]
    for k, v in ac["params"].items():
        core.set_param(k, v)
    core.set_param("mass_kg", args.mass)
    if args.runway:
        core.set_param("runway_length_m", args.runway)
    if args.pitot_baro:
        core.set_param("as_src", 1)
    if not args.no_mag:  # the boom compass, calibrated (magcal) on the ground
        core.set_param("mag_field", 0.4924)
    if args.gear_type is not None:
        core.set_param("gear_type", args.gear_type)
        if args.gear_type >= 2:  # bench-calibrated feedback (gear cal)
            core.set_param("gear_fb_up", 900)
            core.set_param("gear_fb_down", 3100)
    # Scenario times (--manual, --fail, ...) count from --arm-at with the 1.5 s
    # warning they were written for; a run with the ground station, or with
    # --pi-boot, has the plane's real 5 s countdown.
    if not args.gcs and args.pi_boot is None:
        core.set_param("arm_countdown_s", 1.5)
    for item in args.set or []:
        k, _, v = item.partition("=")
        core.set_param(k.strip(), float(v))

    if getattr(args, "eco_learned", None):
        core.eco_load(*(float(x) for x in args.eco_learned.split(",")))

    bridge = None
    if args.gcs:
        from gcs_bridge import GcsBridge
        gport, sport = (int(x) for x in args.gcs_ports.split(","))
        bridge = GcsBridge(core, args.gcs, gport, sport)
        bridge.mission = MISSIONS[args.mission]
        print(f"simulator streaming to the ground station at {args.gcs}:{gport} "
              "(python3 ground/gcs.py --link udp). Ctrl+C to stop.")
    crash_reported = False

    sensors = Sensors(rng, args)
    pi = None
    if args.vio:
        from vio_sim import SimPi
        pi = SimPi(random.Random(args.seed + 7), args)
    elif not args.radio and not any(s.strip().startswith("vio_enable") for s in (args.set or [])):
        core.set_param("vio_enable", 0)   # no Pi in this run (the navigation stays on with --radio)
    dongle_ne = tuple(float(x) for x in args.dongle.split(","))
    if isinstance(getattr(args, "wrong_lock", None), str):
        wt, wv = args.wrong_lock.split(":")
        wv = [float(x) for x in wv.split(",")]
        args.wrong_lock = (float(wt), wv[0], wv[1], wv[2] if len(wv) > 2 else 5.0)
    if args.radio:
        # Ground dongle at --dongle N,E from the take-off point, antenna 1 m up.
        # The flight software is not told where: it finds it every flight.
        core.radio_enable(args.ftm_range, args.seed)
        blip = [int(x) for x in args.bw_blip.split(",")]
        core.radio_config(args.multipath, args.ftm_outliers, args.ftm40_gain, args.bias40, blip[0], blip[-1])
        # The flight software is told the same signal model (calibrated on
        # the bench in reality: docs/radio-link.md).
        core.set_param("rssi_p0_dbm", args.rssi_p0)
    pilot = RandomPilot(random.Random(args.seed + 11)) if args.pilot == "random" else None
    radio_heard, radio_lr = False, False
    radio_rows = {"lr_s": 0.0, "lost_s": 0.0, "min_home_after_loss": None, "max_dist": 0.0,
                  "lock_t": None, "liftoff_t": None, "baseline_set": False}
    battery = Battery(args.battery_mah, motor=ac["motor"])
    failures = parse_failures(args.fail)
    frame = SensorFrame()
    frame.gear_fb = 0xFFFF  # no gear position feedback (fixed gear)
    contacts = contact_list(args.aircraft)
    rev_n = 0.0             # reverse-thrust push, N (bidirectional ESC)
    motor_off_t = None      # time the flight software said "motor off"
    motor_off_max_thr = 0.0 # highest throttle commanded after that, airborne
    belly = False
    for i in range(6):
        frame.rc_us[i] = 1500
    frame.rc_us[2] = 1000  # throttle stick low
    frame.rc_us[4] = 1000  # mode switch = AUTO
    frame.mission_select = MISSIONS[args.mission]
    if args.plan:
        core.plan(args.plan.split(","), args.plan_laps)
    if args.nofly:
        core.no_fly(args.nofly.split(","))
    returned = False

    steps_per_ctrl = max(1, int(round(args.fdm_rate / args.rate)))
    dt_fdm = 1.0 / args.fdm_rate
    t = 0.0
    wind_on = False
    range_paused, range_resume_t, range_on_s = False, -1.0, 0.0
    shifted = False
    k = 0
    log_every = max(1, int(round(args.rate / args.log_rate)))
    rows, events = [], []
    throttle = 0.0
    crashed = None
    touchdown_sink = None
    touch_ne = None
    last_wow = -1e9
    max_alt = 0.0
    prev_wow = True
    disarmed_after_mission = False
    saw_mission_done = False
    # True position north/east of the start, integrated from the NED
    # velocity (JSBSim's distance-from-start properties are unsigned).
    true_ne = [0.0, 0.0]
    on_surface = None
    wall0 = time.time()
    out = core.out
    st = core.status

    truth = open(args.truth, "w") if args.truth else None
    if truth:
        truth.write("t,n,e,d,roll,pitch,yaw,vn,ve,vd,armed,airborne,throttle,imu_ok,gx,gy,gz,ax,ay,az,"
                    "imu2_new,g2x,g2y,g2z,a2x,a2y,a2z\n")

    while t < args.duration:
        # ---- flight software at the control rate ----
        if k % steps_per_ctrl == 0:
            sensors.fill(fdm, t, frame, throttle, failures)
            if truth:
                truth.write(",".join(f"{v:.7g}" for v in (
                    t, true_ne[0], true_ne[1], -fdm["position/h-agl-ft"] * FT, fdm["attitude/phi-rad"],
                    fdm["attitude/theta-rad"], fdm["attitude/psi-rad"], fdm["velocities/v-north-fps"] * FT,
                    fdm["velocities/v-east-fps"] * FT, fdm["velocities/v-down-fps"] * FT, int(out.armed),
                    int(st.airborne), throttle, frame.imu_ok, *frame.gyro, *frame.accel, frame.imu2_new,
                    *frame.gyro2, *frame.accel2)) + "\n")
            motor_dead = failures.get("motor", 1e9) <= t
            frame.battery_v = battery.update(0.0 if motor_dead else throttle,
                                             dt_fdm * steps_per_ctrl,
                                             fdm["propulsion/engine/propeller-rpm"] if throttle > 0 else None)
            frame.current_ok = 1   # INA226
            frame.battery_a = battery.current
            # Retractable gear: the servo's own potentiometer (gear cal'd at
            # 900 up / 3100 down). gearstuck@T: frozen where it is.
            if args.gear_type is not None and args.gear_type >= 2:
                frame.gear_fb = int(900 + 2200 * fdm["gear/gear-pos-norm"])
            frame.battery_ok = 1
            frame.arm_request = 1 if t >= args.arm_at else 0
            if bridge:
                bridge.poll(t)
                bridge.apply(frame, t, args.rc)
            # Optional scripted RC pilot (only the mode switch), or with
            # --pilot random a pilot moving the sticks at random. With --radio
            # the ground station's frames arrive only while the link holds.
            if args.rc:
                frame.rc_ok = 0 if failures.get("rc", 1e9) <= t else 1
                if args.radio and not radio_heard:
                    frame.rc_ok = 0
                manual = any(a <= t < b for a, b in args.manual_windows)
                frame.rc_us[4] = 2000 if manual else 1000
                frame.rc_us[2] = 1600 if manual else 1000
                for ch in (0, 1, 3):
                    frame.rc_us[ch] = 1500
                if manual and pilot:
                    pilot.fill(t, frame, st)
            if args.return_at is not None and t >= args.return_at and not returned:
                returned = True
                why = core.request_return()
                events.append((t, "RET", "return " + (why or "accepted")))
            if args.pi_boot is not None:
                core.set_ready_inputs(pi=0 if args.no_ready_flag else 1, range_=0 if args.no_rangefinder else 1)
                if args.override_at is not None and t >= args.override_at and PHASES[st.phase] == "WAITRDY":
                    core.arm_override()
            # The VL53L1X is stopped high up, as app.cpp does; it needs a
            # sample period (25 ms) to deliver again.
            if args.rangefinder == "vl53l1x" and not args.no_rangefinder:
                was = range_paused
                range_paused = core.range_paused(range_paused)
                if was and not range_paused:
                    range_resume_t = t
                frame.range_paused = 1 if range_paused else 0
                if range_paused or t < range_resume_t + 0.025:
                    frame.range_new = 0
                if not range_paused:
                    range_on_s += 1.0 / args.rate if st.phase not in (1, 2, 20) else 0.0
            was_armed = bool(out.armed)
            out, st = core.step(frame, int(t * 1e6) + 1000)
            if args.radio:
                h_true = fdm["position/h-agl-ft"] * FT - ac["cg_rest_m"]
                slant = math.sqrt((true_ne[0] - dongle_ne[0]) ** 2 + (true_ne[1] - dongle_ne[1]) ** 2
                                  + (h_true - 1.0) ** 2)
                if args.assume_dongle_home and out.armed and not radio_rows["baseline_set"]:
                    core.nav_dongle_known(0.0, 0.0, 0.5)  # the old assumption
                    radio_rows["baseline_set"] = True
                if args.wrong_lock and out.armed and not radio_rows.get("wrong_set") and t >= args.wrong_lock[0]:
                    # A wrong lock (test of the re-checks): the true dongle moved by (dN, dE).
                    core.nav_dongle_known(dongle_ne[0] + args.wrong_lock[1], dongle_ne[1] + args.wrong_lock[2],
                                          args.wrong_lock[3])
                    radio_rows["wrong_set"] = True
                if not out.armed:
                    radio_rows["baseline_set"] = False
                radio_rows["slant"] = slant
                rssi_mean = args.rssi_p0 - 10.0 * 2.2 * math.log10(max(slant, 1.0))
                radio_heard, radio_lr = core.radio_step(int(t * 1000) + 1, slant, rssi_mean,
                                                        math.radians(fdm["attitude/phi-deg"]))
                dt_c0 = dt_fdm * steps_per_ctrl
                if radio_lr:
                    radio_rows["lr_s"] += dt_c0
                if not radio_heard and st.airborne:
                    radio_rows["lost_s"] += dt_c0
                d_home = math.hypot(*true_ne)
                radio_rows["max_dist"] = max(radio_rows["max_dist"], d_home)
                if PHASES[st.phase] == "LNKWAIT":
                    m = radio_rows["min_home_after_loss"]
                    radio_rows["min_home_after_loss"] = d_home if m is None else min(m, d_home)
            if pi:
                pi.step(t, fdm, core, failures, true_ne, ac, args.runway_heading, int(t * 1e6) + 1000)
            for ev in core.events():
                events.append(ev)
                if bridge:
                    bridge.event(ev[0], ev[1], ev[2])
                if "mission complete" in ev[2]:
                    saw_mission_done = True
                if motor_off_t is None and ("motor off" in ev[2] or "gliding down" in ev[2]
                                            or "MOTOR FAILURE" in ev[2]):
                    motor_off_t = ev[0]
                if args.verbose:
                    print(f"[{ev[0]:7.2f}] {'IWE'[ev[1]]} {ev[2]}")
            ail_l, ail_r = out.aileron_left_deg, out.aileron_right_deg
            if any(a <= t < b for a, b in args.glitch_windows):
                # Simulated servo/radio glitch: full right-roll aileron.
                ail_l, ail_r = 20.0, -20.0
            fdm["fcs/sil/aileron-left-deg"] = ail_l
            fdm["fcs/sil/aileron-right-deg"] = ail_r
            fdm["fcs/sil/elevator-deg"] = out.elevator_deg
            fdm["fcs/sil/rudder-deg"] = out.rudder_deg
            dt_c = dt_fdm * steps_per_ctrl
            motor_dead = failures.get("motor", 1e9) <= t
            fdm["fcs/throttle-cmd-norm"] = 0.0 if motor_dead else max(0.0, out.throttle)
            # The wind swings to a new direction mid-flight (--wind-shift T:DEG).
            if args.wind > 0 and args.wind_shift and not shifted and t >= args.wind_shift[0]:
                shifted = True
                wd = math.radians(args.wind_shift[1])
                fdm["atmosphere/wind-north-fps"] = -args.wind * math.cos(wd) / FT
                fdm["atmosphere/wind-east-fps"] = -args.wind * math.sin(wd) / FT
            if args.wind > 0 and not wind_on and t >= 1.0:
                wind_on = True
                wd = math.radians(args.wind_dir)
                fdm["atmosphere/wind-north-fps"] = -args.wind * math.cos(wd) / FT
                fdm["atmosphere/wind-east-fps"] = -args.wind * math.sin(wd) / FT
            # Grass holds a plane that is nearly still with the motor off
            # (JSBSim's rolling friction alone lets a parked plane creep
            # downwind): the main-wheel "brakes" stand in for that, only
            # below walking pace. The flight code knows nothing of them.
            hold = 1.0 if (fdm["velocities/vg-fps"] * FT < 0.5 and out.throttle < 0.05
                           and fdm["gear/unit[0]/WOW"] > 0.5 and not out.armed and t >= 1.0) else 0.0
            fdm["fcs/left-brake-cmd-norm"] = hold
            fdm["fcs/right-brake-cmd-norm"] = hold
            # Parked (disarmed, nearly still, motor off): it stays where it
            # was put, as a real plane sitting in grass does.
            fdm["forces/hold-down"] = hold
            if AIRCRAFT[args.aircraft]["params"].get("tail_dragger"):
                sf = surface_at(args, true_ne)
                if sf != on_surface:
                    on_surface = sf
                    set_surface(fdm, sf)
            # Reverse thrust: the propeller stops and turns backwards
            # (~0.3 s), then pushes about half as hard as forwards.
            want = 0.0
            if out.throttle < 0 and not motor_dead:
                want = 0.5 * AIRCRAFT[args.aircraft]["static_thrust_full_n"] * out.throttle ** 2
            rev_n += (want - rev_n) * min(1.0, dt_c / 0.3)
            fdm["external_reactions/reverse/magnitude"] = rev_n * LBS_PER_N
            throttle = out.throttle
            if args.gear_type is not None and args.gear_type >= 2:
                if failures.get("gearstuck", 1e9) > t:
                    fdm["gear/gear-cmd-norm"] = 1.0 if out.gear_down else 0.0
                else:  # jammed where it is
                    fdm["gear/gear-cmd-norm"] = fdm["gear/gear-pos-norm"]
            if motor_off_t is not None and st.airborne:
                motor_off_max_thr = max(motor_off_max_thr, out.throttle)
            if bridge:
                bridge.after_step(t, frame, out, was_armed)
                if crashed and not crash_reported:
                    bridge.event(t, 2, "SIM " + crashed)
                    crash_reported = True
            if saw_mission_done and not out.armed:
                disarmed_after_mission = True

            if (k // steps_per_ctrl) % log_every == 0:
                n_m, e_m = true_ne
                rows.append({
                    "t": round(t, 3),
                    "phase": PHASES[st.phase] if st.phase < len(PHASES) else "?",
                    "armed": out.armed,
                    "alt_true": fdm["position/h-agl-ft"] * FT - ac["cg_rest_m"],
                    "alt_est": st.altitude_m, "alt_sp": st.altitude_sp_m,
                    "agl_est": st.agl_m,
                    "vz_true": -fdm["velocities/v-down-fps"] * FT,
                    "vz_est": st.climb_rate_mps,
                    "roll_true": fdm["attitude/phi-deg"],
                    "roll_est": st.roll_deg, "roll_sp": st.roll_sp_deg,
                    "pitch_true": fdm["attitude/theta-deg"],
                    "pitch_est": st.pitch_deg, "pitch_sp": st.pitch_sp_deg,
                    "yaw_true": fdm["attitude/psi-deg"], "yaw_est": st.yaw_deg,
                    "airspeed_true": fdm["velocities/vc-kts"] * 0.514444,
                    "airspeed_est": st.airspeed_mps,
                    "north_m": n_m, "east_m": e_m,
                    "throttle": out.throttle, "elev_deg": out.elevator_deg,
                    "thrust_n": fdm["propulsion/engine/thrust-lbs"] * 4.44822,
                    "tas": fdm["velocities/vtrue-fps"] * FT, "power_w": battery.current * battery.volts,
                    "ail_l_deg": out.aileron_left_deg,
                    "rud_deg": out.rudder_deg,
                    "battery_v": frame.battery_v,
                    "faults": "|".join(fault_names(st.faults)),
                })
                rows[-1].update(core.eco())
                if args.radio:
                    ri = core.radio_info()
                    rows[-1].update({k: ri[k] for k in ("dl_state", "dl_n", "dl_e", "dl_sd", "dl_r0", "dl_cands",
                                                         "dl_clusters", "dl_lead", "dl_rechecks", "bw", "bw_reason",
                                                         "reach", "reach_range", "reach_st")})
                    rows[-1]["slant_true"] = radio_rows.get("slant", 0.0)
                    if hasattr(core, "nav_fit"):
                        rows[-1].update(core.nav_fit())
                    if st.airborne and radio_rows["liftoff_t"] is None:
                        radio_rows["liftoff_t"] = t
                    if ri["dl_state"] == 3 and radio_rows["lock_t"] is None and st.airborne:
                        radio_rows["lock_t"] = t
                if pi or args.radio:
                    nv = core.nav()
                    rows[-1].update({"nav_mode": int(nv["mode"]), "nav_n": nv["pn"], "nav_e": nv["pe"],
                                     "nav_sd": nv["pos_sd"], "nav_s": nv["s"], "nav_cd": core.nav_cd(), "nav_va": nv["va"], "nav_wn": nv["wn"], "nav_we": nv["we"],
                                     "nav_h": nv["height"] if nv["height_ok"] else float("nan"),
                                     "nav_features": int(nv["features"])})
                    rows[-1]["airborne"] = int(st.airborne)

        # ---- physics ----
        fdm.run()
        true_ne[0] += fdm["velocities/v-north-fps"] * FT * dt_fdm
        true_ne[1] += fdm["velocities/v-east-fps"] * FT * dt_fdm
        t += dt_fdm
        k += 1

        alt = fdm["position/h-agl-ft"] * FT
        max_alt = max(max_alt, alt)
        wow = any(fdm[f"gear/unit[{i}]/compression-ft"] > 0
                  for i, (_, ty) in enumerate(contacts) if ty == "BOGEY")
        if wow and not prev_wow:
            sink = -fdm["velocities/v-down-fps"] * FT
            if touchdown_sink is None or t - last_wow > 3.0:   # the first contact, not a skip after it
                touchdown_sink, touch_ne = sink, tuple(true_ne)
            if sink < -args.max_sink and crashed is None:
                crashed = f"hard landing {sink:.2f} m/s at t={t:.1f}"
        if wow:
            last_wow = t
        prev_wow = wow
        if crashed is None and out.armed and ac["prop_tip"] is not None \
                and (abs(fdm["propulsion/engine/propeller-rpm"]) > 300 or rev_n > 0.2):
            # Turning propeller: its lowest tip must stay above the ground.
            th = math.radians(fdm["attitude/theta-deg"])
            ph = math.radians(fdm["attitude/phi-deg"])
            px, _, pz = ac["prop_tip"]
            bx, bz = -(px - ac["cg_x"]), -pz
            down = -math.sin(th) * bx + math.cos(ph) * math.cos(th) * bz
            if fdm["position/h-agl-ft"] * FT - down < 0.0:
                crashed = f"propeller strike at t={t:.1f}"
        if crashed is None and out.armed:
            for i, (name, ty) in enumerate(contacts):
                if ty != "STRUCTURE" or fdm[f"contact/unit[{i}]/compression-ft"] <= 0:
                    continue
                if name in ("BELLY", "SPINNER", "TAIL") and fdm["gear/gear-pos-norm"] < 0.5:
                    # Gear up: the plane slides on its belly, nose and tail
                    # (expected); judged by the sink rate, not as a crash.
                    if not belly:
                        belly = True
                        sink = -fdm["velocities/v-down-fps"] * FT
                        touchdown_sink, touch_ne = sink, tuple(true_ne)
                    continue
                # A gentle touch at walking pace (a wingtip at the end of a
                # belly slide or while taxiing) is not a crash; hitting the
                # ground at speed is (same rule as the browser simulator).
                if fdm["velocities/vg-fps"] * FT < 3.0 and fdm["velocities/v-down-fps"] * FT < 1.0:
                    continue
                crashed = f"structure ({name}) hit the ground at t={t:.1f}"
                break
        if args.realtime:
            lag = t - (time.time() - wall0)
            if lag > 0:
                time.sleep(lag)
        if disarmed_after_mission and t > args.arm_at + 5 and args.stop_when_done:
            # give the log a second of tail
            if not hasattr(run, "_tail"):
                run._tail = t
            if t - run._tail > 1.0:
                break

    if hasattr(run, "_tail"):
        del run._tail
    core_radio_info = core.radio_info() if args.radio else None
    if bridge:
        bridge.close()
    if args.verbose:
        from fcsil import TelemetryCodec
        print(TelemetryCodec(core).frame("CAL", frame, out).decode().strip())
    core.close()
    end_n = rows[-1]["north_m"] if rows else 0.0
    end_e = rows[-1]["east_m"] if rows else 0.0
    air = [r for r in rows if r["phase"] in ("CLIMB", "CRUISE", "ORBIT", "TUNE", "SEARCH", "PLAN",
                                             "APPRCH", "EMLAND", "RECOVER", "LNKWAIT")]
    def worst(key_a, key_b, wrap=False):
        m = 0.0
        for r in air:
            d = r[key_a] - r[key_b]
            if wrap:
                d = (d + 180.0) % 360.0 - 180.0
            m = max(m, abs(d))
        return m
    result = {
        "mission": args.mission,
        "completed": disarmed_after_mission,
        "crashed": crashed,
        "max_alt_m": max_alt - ac["cg_rest_m"],
        "belly_landing": belly,
        "motor_off_max_throttle": motor_off_max_thr if motor_off_t is not None else None,
        "mass_kg": args.mass,
        "touchdown_sink_mps": touchdown_sink,
        "landing_distance_from_start_m": math.hypot(end_n, end_e),
        "sim_time_s": t,
        "max_roll_est_err_deg": worst("roll_true", "roll_est"),
        "max_pitch_est_err_deg": worst("pitch_true", "pitch_est"),
        "max_alt_est_err_m": worst("alt_true", "alt_est"),
        "faults_at_end": rows[-1]["faults"] if rows else "",
        **eco_summary(rows, args.mass, ac),
    }
    # Where it landed in the runway's frame: m along the take-off heading from
    # the take-off point, and m to the right of the centre line.
    def on_runway(ne):
        h = math.radians(args.runway_heading)
        return (ne[0] * math.cos(h) + ne[1] * math.sin(h), -ne[0] * math.sin(h) + ne[1] * math.cos(h))
    result["touch_along_m"], result["touch_off_m"] = on_runway(touch_ne) if touch_ne else (None, None)
    result["stop_along_m"], result["stop_off_m"] = on_runway((end_n, end_e))
    # Which side of the runway line the orbit was flown on (m right, mean).
    orb = [on_runway((r["north_m"], r["east_m"]))[1] for r in rows if r["phase"] == "ORBIT"]
    result["orbit_right_m"] = sum(orb) / len(orb) if orb else None
    result["range_on_s"] = round(range_on_s, 1)
    result["phases_seen"] = sorted({r["phase"] for r in rows})
    if args.radio:
        ri = core_radio_info
        result.update({"radio": ri,
                       "lr_s": radio_rows["lr_s"], "link_lost_s": radio_rows["lost_s"],
                       "max_dist_m": radio_rows["max_dist"],
                       "min_home_in_linkwait_m": radio_rows["min_home_after_loss"],
                       "dl_lock_s": (radio_rows["lock_t"] - radio_rows["liftoff_t"])
                       if radio_rows["lock_t"] is not None and radio_rows["liftoff_t"] is not None else None,
                       "dl_fit_locked": any(r.get("fit_locked", 0) > 0.5 for r in rows),
                       "dl_fit_reopens": int(max((r.get("fit_reopens", 0) for r in rows), default=0)),
                       "dl_state_end": int(ri["dl_state"]), "dl_rechecks": int(ri["dl_rechecks"]),
                       "bw_switches": int(ri["bw_switches"]), "bw_fallbacks": int(ri["bw_fallbacks"]),
                       "ftm_tainted": int(ri["sessions_tainted"]), "dongle_true": list(dongle_ne)})
        # Autonomous flight beyond the simulator's true FTM reach (staying
        # within reach: search, orbit, tuning), the landing circuit's
        # downwind leg (flown in full, beyond reach if need be) apart, and
        # time spent searching.
        def beyond(phases):
            rs = [r for r in rows if r["phase"] in phases and "slant_true" in r]
            return sum(1 for r in rs if r["slant_true"] > args.ftm_range) / len(rs) if rs else 0.0
        result["out_of_reach_frac"] = beyond(("SEARCH", "ORBIT", "TUNE"))
        result["circuit_out_of_reach_frac"] = beyond(("CRUISE",))
        srch = [float(r["t"]) for r in rows if r["phase"] == "SEARCH"]
        result["search_s"] = (srch[-1] - srch[0]) if srch else 0.0
    if pi or args.radio:
        # Navigation is in the flight software's own heading frame (compass
        # or gyro). Compare it with the truth turned by the mean heading
        # error, which is what flying back to the start depends on.
        air_nav = [r for r in rows if r.get("airborne") and r.get("nav_mode") in (1, 2)]
        if air_nav:
            sx = sum(math.sin(math.radians(r["yaw_est"] - r["yaw_true"])) for r in air_nav)
            cx = sum(math.cos(math.radians(r["yaw_est"] - r["yaw_true"])) for r in air_nav)
            beta = math.atan2(sx, cx)
            cb, sb = math.cos(beta), math.sin(beta)
            def nav_err(r):
                tn = cb * r["north_m"] - sb * r["east_m"]
                te = sb * r["north_m"] + cb * r["east_m"]
                return math.hypot(r["nav_n"] - tn, r["nav_e"] - te)
            errs = [nav_err(r) for r in air_nav]
            # Relative to the distance from the take-off point (radio ranges
            # are relative): at least 100 m.
            rel = [e / max(math.hypot(r["north_m"], r["east_m"]), 100.0) for e, r in zip(errs, air_nav)]
            # Distance from home only: what ranges to one ground antenna can
            # fix (they say nothing about the bearing).
            # Reported as the error beyond 25% of the distance: close to home
            # (passing near overhead) the bearing error turns into distance
            # error until FTM sorts it out.
            radial = [abs(math.hypot(r["nav_n"], r["nav_e"]) - math.hypot(r["north_m"], r["east_m"]))
                      - 0.25 * math.hypot(r["north_m"], r["east_m"]) for r in air_nav]
            last = air_nav[-1]
            # Where the plane is relative to the ground station: the
            # estimate minus the dongle's estimate, against the truth (what
            # ranges correct once the dongle is located).
            if args.radio:
                dn, de = dongle_ne
                tdn, tde = cb * dn - sb * de, sb * dn + cb * de
                locked = [r for r in air_nav if r.get("dl_state") == 3]
                def rel_err(r):
                    tn = cb * r["north_m"] - sb * r["east_m"]
                    te = sb * r["north_m"] + cb * r["east_m"]
                    return math.hypot((r["nav_n"] - r["dl_n"]) - (tn - tdn), (r["nav_e"] - r["dl_e"]) - (te - tde))
                rel_d = [rel_err(r) for r in locked]
                if args.nofly:
                    # Truth, turned into the plane's compass frame, against
                    # the areas: from the dongle's lock to the final approach.
                    areas = [[float(x) for x in a.split("/")] for a in args.nofly.split(",")]
                    near = 1e9
                    for r in locked:
                        if r["phase"] not in ("CLIMB", "SEARCH", "PLAN", "ORBIT", "CRUISE", "TUNE"):
                            continue
                        n = cb * r["north_m"] - sb * r["east_m"] - tdn
                        e = sb * r["north_m"] + cb * r["east_m"] - tde
                        for n1, e1, n2, e2, rad, top in areas:
                            if top > 0 and r["alt_true"] > top:
                                continue
                            l2 = (n2 - n1) ** 2 + (e2 - e1) ** 2
                            u = max(0.0, min(1.0, ((n - n1) * (n2 - n1) + (e - e1) * (e2 - e1)) / l2)) if l2 else 0.0
                            near = min(near, math.hypot(n - n1 - u * (n2 - n1), e - e1 - u * (e2 - e1)) - rad)
                    result["nofly_near_m"] = near
                lastl = locked[-1] if locked else None
                result.update({
                    # the position relative to the dongle at the moment it was located
                    "rel_err_at_lock_m": rel_d[0] if rel_d else None,
                    "dl_err_m": math.hypot(lastl["dl_n"] - tdn, lastl["dl_e"] - tde) if lastl else None,
                    "rel_err_max_m": max(rel_d) if rel_d else None,
                    "rel_err_end_m": rel_d[-1] if rel_d else None,
                    "rel_err_after_lock_med_m": sorted(rel_d)[len(rel_d) // 2] if rel_d else None,
                })
            result.update({
                "nav_max_err_m": max(errs), "nav_end_err_m": errs[-1], "nav_max_rel": max(rel),
                "nav_radial_excess_m": max(0.0, max(radial)),
                "nav_heading_offset_deg": math.degrees(beta),
                "nav_end_mode": last["nav_mode"], "nav_end_sd_m": last["nav_sd"],
                "vio_frames": pi.frames if pi else 0,
            })
        else:
            result.update({"nav_max_err_m": None, "nav_end_err_m": None, "vio_frames": pi.frames if pi else 0})
    return result, rows, events


def plot(rows, path, title):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed - skipping plot (pip install matplotlib)")
        return
    t = [r["t"] for r in rows]
    fig, ax = plt.subplots(3, 2, figsize=(13, 10))
    fig.suptitle(title)
    a = ax[0, 0]
    a.plot(t, [r["alt_true"] for r in rows], label="true")
    a.plot(t, [r["alt_est"] for r in rows], "--", label="estimate")
    a.plot(t, [r["alt_sp"] for r in rows], ":", label="setpoint")
    a.set_ylabel("altitude m")
    a.legend(loc="upper right")
    a = ax[0, 1]
    a.plot([r["east_m"] for r in rows], [r["north_m"] for r in rows])
    a.plot([0], [0], "go", label="start")
    a.plot([rows[-1]["east_m"]], [rows[-1]["north_m"]], "rx", label="end")
    a.set_xlabel("east m")
    a.set_ylabel("north m")
    a.axis("equal")
    a.legend()
    a.set_title("ground track")
    a = ax[1, 0]
    a.plot(t, [r["roll_true"] for r in rows], label="roll true")
    a.plot(t, [r["roll_est"] for r in rows], "--", label="roll est")
    a.plot(t, [r["roll_sp"] for r in rows], ":", label="roll sp")
    a.set_ylabel("deg")
    a.legend(loc="upper right")
    a = ax[1, 1]
    a.plot(t, [r["pitch_true"] for r in rows], label="pitch true")
    a.plot(t, [r["pitch_est"] for r in rows], "--", label="pitch est")
    a.plot(t, [r["pitch_sp"] for r in rows], ":", label="pitch sp")
    a.set_ylabel("deg")
    a.legend(loc="upper right")
    a = ax[2, 0]
    a.plot(t, [r["airspeed_true"] for r in rows], label="airspeed m/s")
    a.plot(t, [r["vz_true"] for r in rows], label="climb m/s")
    a.plot(t, [r["throttle"] * 10 for r in rows], label="throttle x10")
    a.set_xlabel("time s")
    a.legend(loc="upper right")
    a = ax[2, 1]
    a.plot(t, [r["elev_deg"] for r in rows], label="elevator deg")
    a.plot(t, [r["ail_l_deg"] for r in rows], label="left aileron deg")
    a.plot(t, [r["rud_deg"] for r in rows], label="rudder deg")
    a.set_xlabel("time s")
    a.legend(loc="upper right")
    # phase bands on the altitude plot
    last, t0 = None, 0.0
    for r in rows + [{"phase": None, "t": t[-1]}]:
        if r["phase"] != last:
            if last is not None:
                ax[0, 0].axvspan(t0, r["t"], alpha=0.06,
                                 color="C%d" % (PHASE.get(last, 0) % 10))
                ax[0, 0].text(t0, ax[0, 0].get_ylim()[1] * 0.92, last,
                              fontsize=6, rotation=90)
            last, t0 = r["phase"], r["t"]
    for a in ax.flat:
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def build_parser():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mission", choices=list(MISSIONS), default="circuit")
    ap.add_argument("--plan", default="", metavar="POINTS",
                    help="flight plan for --mission plan: DIST/RADIAL/ALT/SPEED/RADIUS/AMOUNT(t|s) from the dongle, "
                         "points separated by commas (needs --radio)")
    ap.add_argument("--nofly", default="", metavar="AREAS",
                    help="no-fly areas: N1/E1/N2/E2/R/TOP, m from the dongle, comma between areas")
    ap.add_argument("--return-at", type=float, default=None, metavar="T", help="'return' (end the mission, land) at T")
    ap.add_argument("--plan-laps", type=int, default=1)
    ap.add_argument("--aircraft", default="v1plane", choices=list(AIRCRAFT),
                    help="v1plane: the real aircraft (default); trainer3d: the old 1 m stand-in")
    ap.add_argument("--mass", type=float, default=None,
                    help="take-off mass in kg (v1plane: 1.0-1.25, default 1.1)")
    ap.add_argument("--cg-shift", type=float, default=0.0,
                    help="move the CG aft by this many metres (needs ballast: --mass above 1.0)")
    ap.add_argument("--runway", type=float, default=None,
                    help="usable runway length in m (default: the aircraft's entry in sil.py)")
    ap.add_argument("--gear-type", type=int, default=None, choices=[1, 2],
                    help="1 fixed, 2 retractable (default: the firmware's parameter)")
    ap.add_argument("--rangefinder", choices=["vl53l1x", "tfluna"], default="vl53l1x",
                    help="vl53l1x: 0.04-1.3 m in sun (default); tfluna: 0.2-8 m")
    ap.add_argument("--no-backup-imu", action="store_true",
                    help="leave out the backup IMU (ICM-20948)")
    ap.add_argument("--no-mag", action="store_true",
                    help="leave out the boom compass (heading from the gyro only)")
    ap.add_argument("--no-pitot", dest="pitot_baro", action="store_false",
                    help="leave out the pitot barometer (two-barometer airspeed, on by default)")
    ap.add_argument("--vio", action="store_true",
                    help="simulate the Pi Zero running VIO (sim/vio_sim.py)")
    ap.add_argument("--vio-outage", type=float, default=15.0,
                    help="seconds VIO stays lost after --fail vio@T")
    ap.add_argument("--vio-fix", nargs="?", const="2", default=None, metavar="HZ[,HZ,HZ]",
                    help="the simulated Pi recognises the runway on final: tries a second beyond 60 m, 20 m and closer")
    ap.add_argument("--fix-err", type=float, default=1.0, help="with --vio-fix: 1 = 0.3 m close in, 1.1 m at 60 m")
    ap.add_argument("--fix-miss", type=float, default=0.3, help="with --vio-fix: share of tries that find nothing")
    ap.add_argument("--fix-lag", type=float, default=0.2, help="with --vio-fix: picture to fix, s")
    ap.add_argument("--vio-scale-err", type=float, default=0.03, help="1-sigma VIO scale error")
    ap.add_argument("--vio-yaw-drift", type=float, default=1.0, help="1-sigma VIO heading drift, deg/min")
    ap.add_argument("--vio-features", type=int, default=80, help="features tracked by the simulated VIO")
    ap.add_argument("--pi-boot", type=float, default=None, metavar="S",
                    help="with --vio: the Pi has no power until the arm request and needs S seconds to boot; "
                         "the take-off waits for it (core/readiness.h)")
    ap.add_argument("--no-ready-flag", action="store_true",
                    help="with --pi-boot: take off without waiting, as before the wait existed (comparison)")
    ap.add_argument("--override-at", type=float, default=None, metavar="T", help="'arm override' at T while waiting")
    ap.add_argument("--duration", type=float, default=150.0)
    ap.add_argument("--arm-at", type=float, default=4.0,
                    help="time the arm switch is turned on (s)")
    ap.add_argument("--rate", type=float, default=200.0, help="control loop Hz")
    ap.add_argument("--fdm-rate", type=float, default=400.0, help="physics Hz")
    ap.add_argument("--log-rate", type=float, default=50.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--surface", choices=list(SURFACES), default="asphalt", help="the runway")
    ap.add_argument("--grass", choices=list(SURFACES), default="short", help="the ground off the runway")
    ap.add_argument("--wet", action="store_true", help="wet ground: less grip, a little more drag")
    ap.add_argument("--runway-heading", type=float, default=0.0)
    ap.add_argument("--wind-shift", default=None, metavar="T:DEG",
                    help="at T seconds the wind swings to blow from DEG (same strength)")
    ap.add_argument("--tailwind-takeoff", action="store_true",
                    help="keep --runway-heading even with the wind from behind (otherwise the plane is turned round, as a pilot would)")
    ap.add_argument("--wind", type=float, default=0.0, help="m/s")
    ap.add_argument("--wind-dir", type=float, default=0.0,
                    help="deg, direction the wind blows FROM")
    ap.add_argument("--turbulence", type=float, default=0.0,
                    help="MIL-spec severity 0..4")
    ap.add_argument("--vibration", type=float, default=0.15,
                    help="IMU vibration noise scale at full throttle")
    ap.add_argument("--battery-mah", type=float, default=1000.0)
    ap.add_argument("--airspeed", action="store_true",
                    help="fit a pitot airspeed sensor")
    ap.add_argument("--no-rangefinder", action="store_true")
    ap.add_argument("--rc", action="store_true",
                    help="simulate an RC receiver (needed for --manual)")
    ap.add_argument("--radio", action="store_true",
                    help="simulate the radio link to a ground dongle at the take-off point: "
                         "link quality, long-range mode, FTM ranges and RSSI to the navigation; "
                         "manual frames get through only while the link holds")
    ap.add_argument("--rssi-p0", type=float, default=-40.0,
                    help="dongle signal at 1 m, dBm (with exponent 2.2: -40 loses the normal link "
                         "around 110-150 m)")
    ap.add_argument("--ftm-range", type=float, default=150.0, help="FTM sessions fail beyond this, m")
    ap.add_argument("--dongle", default="0,0", metavar="N,E",
                    help="where the ground dongle really is, m north,east of the take-off point "
                         "(the flight software is not told: it finds it every flight)")
    ap.add_argument("--assume-dongle-home", action="store_true",
                    help="baseline for comparison: tell the navigation the dongle is at the take-off "
                         "point (the old assumption)")
    ap.add_argument("--wrong-lock", default=None, metavar="T:DN,DE[,SD]",
                    help="at T s force the located dongle (dN, dE) m off the truth, sd SD (default 5): tests the re-checks")
    ap.add_argument("--multipath", type=float, default=0.0,
                    help="ground reflections: extra FTM range at low elevation, m (e.g. 2)")
    ap.add_argument("--ftm-outliers", type=float, default=0.0,
                    help="%% of FTM sessions 5-15 m too long (a reflection taken for the direct path)")
    ap.add_argument("--ftm40-gain", type=float, default=0.6,
                    help="FTM noise at 40 MHz relative to 20 MHz (above 1: 40 MHz is worse)")
    ap.add_argument("--bias40", type=float, default=0.5, help="uncalibrated FTM offset at 40 MHz, m")
    ap.add_argument("--bw-blip", default="150,900", metavar="MIN,MAX",
                    help="link blip while the dongle changes channel width, ms")
    ap.add_argument("--pilot", choices=["neutral", "random"], default="neutral",
                    help="sticks during --manual windows: neutral (straight and level, stabilized) "
                         "or random stick pulses, climbs and dives")
    ap.add_argument("--manual", action="append", default=[],
                    metavar="START-END",
                    help="pilot override window, e.g. --manual 20-25")
    ap.add_argument("--glitch", action="append", default=[],
                    metavar="START-END",
                    help="force full right aileron (upset test), e.g. 30-31.2")
    ap.add_argument("--fail", action="append", metavar="SENSOR@T",
                    help="imu|baro|range|rangefreeze|rangestuck|airspeed|pitot|rc|"
                         "motor|gearstuck @ seconds")
    ap.add_argument("--eco-learned", default=None, metavar="A0,SLOPE,P0,P1,P2",
                    help="what earlier flights taught the plane about its best speed "
                         "(nose angle at zero lift deg, rad per lift coefficient, power curve)")
    ap.add_argument("--set", action="append", metavar="PARAM=VALUE",
                    help="override a flight parameter")
    ap.add_argument("--max-sink", type=float, default=2.0,
                    help="touchdown sink rate counted as a crash (m/s)")
    ap.add_argument("--keep-running", dest="stop_when_done",
                    action="store_false",
                    help="do not stop when the mission completes")
    ap.add_argument("--realtime", action="store_true")
    ap.add_argument("--flightgear", action="store_true",
                    help="stream to FlightGear (UDP 5550), use with --realtime")
    ap.add_argument("--plot", action="store_true")
    ap.add_argument("--name", default=None, help="output file base name")
    ap.add_argument("--truth", default=None, metavar="FILE",
                    help="write the true motion and both IMUs at the control rate (pi/vio/tools/synth.cpp draws "
                         "the camera's pictures from it)")
    ap.add_argument("--ail-effect", type=float, default=1.0,
                    help="scale aileron effectiveness (a plane that differs from the model)")
    ap.add_argument("--elev-effect", type=float, default=1.0,
                    help="scale elevator effectiveness")
    ap.add_argument("--roll-asym", type=float, default=0.0,
                    help="built-in rolling-moment coefficient (warped wing), e.g. 0.004")
    ap.add_argument("--gcs", nargs="?", const="127.0.0.1", default=None,
                    metavar="HOST",
                    help="stream to the ground station (UDP) and take arm/"
                         "mission/manual commands from it; implies --realtime "
                         "and --keep-running")
    ap.add_argument("--gcs-ports", default="14560,14561", metavar="GCS,SIM",
                    help="UDP ports: ground station listens on GCS, simulator on SIM")
    ap.add_argument("-v", "--verbose", action="store_true")
    return ap


def finish_args(args):
    """Defaults that depend on other options (also used by regression.py)."""
    if args.mass is None:
        args.mass = AIRCRAFT[args.aircraft]["default_mass"]
    if args.airspeed:
        args.pitot_baro = False  # a differential sensor instead
    if isinstance(args.wind_shift, str):
        a, b = args.wind_shift.split(":")
        args.wind_shift = (float(a), float(b))
    # A pilot puts a tail-dragger down facing into or across the wind, never
    # with the wind from behind (it lifts the tail and tips it onto its
    # nose): turn it round on the same line when the wind would be behind.
    if args.wind > 0 and not args.tailwind_takeoff:
        rel = (args.wind_dir - args.runway_heading + 540.0) % 360.0 - 180.0
        if abs(rel) > 90.0:
            args.runway_heading = (args.runway_heading + 180.0) % 360.0
    return args


def main(argv=None):
    args = finish_args(build_parser().parse_args(argv))
    if args.gcs:
        args.realtime = True
        args.stop_when_done = False
        if args.duration == 150.0:
            args.duration = 3600.0
    args.manual_windows = []
    for w in args.manual:
        a, _, b = w.partition("-")
        args.manual_windows.append((float(a), float(b)))
    if args.manual_windows:
        args.rc = True
    args.glitch_windows = []
    for w in args.glitch:
        a, _, b = w.partition("-")
        args.glitch_windows.append((float(a), float(b)))

    try:
        result, rows, events = run(args)
    except KeyboardInterrupt:
        print("stopped")
        return 0

    outdir = os.path.join(HERE, "out")
    os.makedirs(outdir, exist_ok=True)
    name = args.name or args.mission
    with open(os.path.join(outdir, name + ".csv"), "w", newline="") as f:
        if rows:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
    with open(os.path.join(outdir, name + ".events.txt"), "w") as f:
        for t, lvl, text in events:
            f.write(f"{t:8.2f} {'IWE'[lvl]} {text}\n")
    if args.plot and rows:
        plot(rows, os.path.join(outdir, name + ".png"),
             f"{args.mission} - wind {args.wind} m/s, seed {args.seed}")

    ok = result["completed"] and not result["crashed"]
    print(("PASS" if ok else "FAIL") + f"  {name}: " +
          ", ".join(f"{k}={v:.2f}" if isinstance(v, float) else f"{k}={v}"
                    for k, v in result.items()))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
