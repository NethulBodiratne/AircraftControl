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


class Battery:
    """Very simple 3S LiPo: open-circuit voltage vs. charge + IR drop."""

    def __init__(self, capacity_mah=1000.0, cells=3, internal_ohm=0.06):
        self.capacity_as = capacity_mah * 3.6
        self.used_as = 0.0
        self.cells = cells
        self.r = internal_ohm

    def update(self, throttle, dt):
        current = 0.4 + 18.0 * max(throttle, 0.0) ** 1.6   # A
        self.used_as += current * dt
        soc = max(0.0, 1.0 - self.used_as / self.capacity_as)
        # cell OCV curve (rough): 4.2 V full, 3.7 V mid, 3.3 V empty
        if soc > 0.2:
            cell = 3.7 + (soc - 0.5) * 1.0
        else:
            cell = 3.3 + soc * 2.0
        return max(cell * self.cells - current * self.r, 0.0)


class Sensors:
    """Converts JSBSim truth into what the real sensors would report."""

    def __init__(self, rng, args):
        self.rng = rng
        self.args = args
        n = rng.gauss
        # Fixed per-run biases (as a real chip would have after power-up).
        self.gyro_bias = [n(0, 0.01) for _ in range(3)]       # rad/s
        self.accel_bias = [n(0, 0.08) for _ in range(3)]      # m/s^2
        self.baro_drift = 0.0
        self.last_baro = -1.0
        self.last_range = -1.0
        self.last_aspd = -1.0
        self.pressure = 101325.0
        self.temp_c = 15.0
        self.range_m = 0.0
        self.range_ok = 0
        self.dp = 0.0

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
        for i in range(3):
            frame.gyro[i] = gyro[i] + self.gyro_bias[i] + n(0, 0.003 + 0.02 * vib)
            frame.accel[i] = acc[i] + self.accel_bias[i] + n(0, 0.04 + 1.5 * vib)
        imu_dead = failures.get("imu", 1e9) <= t
        frame.imu_ok = 0 if imu_dead else 1
        frame.imu_new = 0 if imu_dead else 1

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
                # Sensor in the ventral hatch, 0.14 m ahead of the main
                # wheels and 0.10 m above them (range_dx_m, range_mount_m):
                # it rises and falls with pitch and roll like the real one.
                dn = (-math.sin(theta), math.sin(phi) * math.cos(theta), cos_tilt)
                drop = -dn[0] * 0.14 + abs(dn[1]) * 0.095 + dn[2] * 0.10
                h_sensor = fdm["position/h-agl-ft"] * FT - 0.115 + drop
                slant = h_sensor / max(cos_tilt, 0.05)
                ok = 0.2 <= slant <= 8.0 and cos_tilt > math.cos(math.radians(40))
                self.range_m = slant + n(0, 0.02)
                self.range_ok = 1 if ok else 0
                frame.range_new = 0 if range_dead else 1
            frame.range_m = self.range_m
            frame.range_in_limits = self.range_ok
            frame.range_ok = 0 if range_dead else 1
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


def parse_failures(items):
    out = {}
    for item in items or []:
        name, _, at = item.partition("@")
        out[name.strip()] = float(at or 0)
    return out


def setup_fdm(args):
    root = os.path.join(HERE, "jsbsim")
    fdm = jsbsim.FGFDMExec(root, None)
    fdm.set_debug_level(0)
    if not fdm.load_model(args.aircraft):
        raise RuntimeError(f"could not load aircraft {args.aircraft}")
    fdm.set_dt(1.0 / args.fdm_rate)
    fdm["ic/lat-geod-deg"] = 45.0
    fdm["ic/long-gc-deg"] = -75.0
    fdm["ic/terrain-elevation-ft"] = 0.0
    fdm["ic/h-agl-ft"] = 0.13 / FT
    fdm["ic/psi-true-deg"] = args.runway_heading
    fdm["ic/u-fps"] = 0.0
    fdm.run_ic()
    fdm["propulsion/set-running"] = -1
    # (wind must be set after run_ic, which resets the atmosphere)
    # Wind: direction it blows FROM (meteorological).
    if args.wind > 0:
        wd = math.radians(args.wind_dir)
        fdm["atmosphere/wind-north-fps"] = -args.wind * math.cos(wd) / FT
        fdm["atmosphere/wind-east-fps"] = -args.wind * math.sin(wd) / FT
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
    # The JSBSim stand-in airframe (trainer3d): nose wheel, its own data for
    # the take-off speeds (the parameter defaults describe the real plane).
    for k, v in (("tail_dragger", 0), ("mass_kg", 0.85), ("wing_area_m2", 0.18),
                 ("cl_max", 1.12), ("static_thrust_n", 9.0), ("prop_speed_mps", 28.0),
                 ("runway_length_m", 30.0)):
        core.set_param(k, v)
    for item in args.set or []:
        k, _, v = item.partition("=")
        core.set_param(k.strip(), float(v))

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
    battery = Battery(args.battery_mah)
    failures = parse_failures(args.fail)
    frame = SensorFrame()
    frame.gear_fb = 0xFFFF  # no gear position feedback
    for i in range(6):
        frame.rc_us[i] = 1500
    frame.rc_us[2] = 1000  # throttle stick low
    frame.rc_us[4] = 1000  # mode switch = AUTO
    frame.mission_select = MISSIONS[args.mission]

    steps_per_ctrl = max(1, int(round(args.fdm_rate / args.rate)))
    dt_fdm = 1.0 / args.fdm_rate
    t = 0.0
    k = 0
    log_every = max(1, int(round(args.rate / args.log_rate)))
    rows, events = [], []
    throttle = 0.0
    crashed = None
    touchdown_sink = None
    max_alt = 0.0
    prev_wow = True
    disarmed_after_mission = False
    saw_mission_done = False
    start_ne = (fdm["position/distance-from-start-lat-mt"],
                fdm["position/distance-from-start-lon-mt"])
    wall0 = time.time()
    out = core.out
    st = core.status

    while t < args.duration:
        # ---- flight software at the control rate ----
        if k % steps_per_ctrl == 0:
            sensors.fill(fdm, t, frame, throttle, failures)
            frame.battery_v = battery.update(throttle, dt_fdm * steps_per_ctrl)
            frame.battery_ok = 1
            frame.arm_request = 1 if t >= args.arm_at else 0
            if bridge:
                bridge.poll(t)
                bridge.apply(frame, t, args.rc)
            # Optional scripted RC pilot (only the mode switch).
            if args.rc:
                frame.rc_ok = 0 if failures.get("rc", 1e9) <= t else 1
                manual = any(a <= t < b for a, b in args.manual_windows)
                frame.rc_us[4] = 2000 if manual else 1000
                frame.rc_us[2] = 1600 if manual else 1000
            was_armed = bool(out.armed)
            out, st = core.step(frame, int(t * 1e6) + 1000)
            for ev in core.events():
                events.append(ev)
                if bridge:
                    bridge.event(ev[0], ev[1], ev[2])
                if "mission complete" in ev[2]:
                    saw_mission_done = True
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
            fdm["fcs/throttle-cmd-norm"] = out.throttle
            throttle = out.throttle
            if bridge:
                bridge.after_step(t, frame, out, was_armed)
                if crashed and not crash_reported:
                    bridge.event(t, 2, "SIM " + crashed)
                    crash_reported = True
            if saw_mission_done and not out.armed:
                disarmed_after_mission = True

            if (k // steps_per_ctrl) % log_every == 0:
                n_m = fdm["position/distance-from-start-lat-mt"] - start_ne[0]
                e_m = fdm["position/distance-from-start-lon-mt"] - start_ne[1]
                rows.append({
                    "t": round(t, 3),
                    "phase": PHASES[st.phase] if st.phase < len(PHASES) else "?",
                    "armed": out.armed,
                    "alt_true": fdm["position/h-agl-ft"] * FT - 0.115,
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
                    "ail_l_deg": out.aileron_left_deg,
                    "rud_deg": out.rudder_deg,
                    "battery_v": frame.battery_v,
                    "faults": "|".join(fault_names(st.faults)),
                })

        # ---- physics ----
        fdm.run()
        t += dt_fdm
        k += 1

        alt = fdm["position/h-agl-ft"] * FT
        max_alt = max(max_alt, alt)
        wow = any(fdm[f"gear/unit[{i}]/WOW"] > 0 for i in range(3))
        if wow and not prev_wow:
            sink = -fdm["velocities/v-down-fps"] * FT
            if touchdown_sink is None or t > 5:
                touchdown_sink = sink
            if sink < -args.max_sink and crashed is None:
                crashed = f"hard landing {sink:.2f} m/s at t={t:.1f}"
        prev_wow = wow
        if crashed is None and out.armed:
            for i in range(3, 7):
                if fdm[f"contact/unit[{i}]/compression-ft"] > 0:
                    name = ["LEFT_WINGTIP", "RIGHT_WINGTIP", "NOSE",
                            "TAIL"][i - 3]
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
    if bridge:
        bridge.close()
    if args.verbose:
        from fcsil import TelemetryCodec
        print(TelemetryCodec(core).frame("CAL", frame, out).decode().strip())
    core.close()
    end_n = rows[-1]["north_m"] if rows else 0.0
    end_e = rows[-1]["east_m"] if rows else 0.0
    air = [r for r in rows if r["phase"] in ("CLIMB", "CRUISE", "ORBIT", "TUNE",
                                             "APPRCH", "EMLAND", "RECOVER")]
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
        "max_alt_m": max_alt - 0.115,
        "touchdown_sink_mps": touchdown_sink,
        "landing_distance_from_start_m": math.hypot(end_n, end_e),
        "sim_time_s": t,
        "max_roll_est_err_deg": worst("roll_true", "roll_est"),
        "max_pitch_est_err_deg": worst("pitch_true", "pitch_est"),
        "max_alt_est_err_m": worst("alt_true", "alt_est"),
        "faults_at_end": rows[-1]["faults"] if rows else "",
    }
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
    ap.add_argument("--aircraft", default="trainer3d")
    ap.add_argument("--duration", type=float, default=150.0)
    ap.add_argument("--arm-at", type=float, default=4.0,
                    help="time the arm switch is turned on (s)")
    ap.add_argument("--rate", type=float, default=200.0, help="control loop Hz")
    ap.add_argument("--fdm-rate", type=float, default=400.0, help="physics Hz")
    ap.add_argument("--log-rate", type=float, default=50.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--runway-heading", type=float, default=0.0)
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
    ap.add_argument("--manual", action="append", default=[],
                    metavar="START-END",
                    help="pilot override window, e.g. --manual 20-25")
    ap.add_argument("--glitch", action="append", default=[],
                    metavar="START-END",
                    help="force full right aileron (upset test), e.g. 30-31.2")
    ap.add_argument("--fail", action="append", metavar="SENSOR@T",
                    help="imu|baro|range|airspeed|rc @ seconds")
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


def main(argv=None):
    args = build_parser().parse_args(argv)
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
