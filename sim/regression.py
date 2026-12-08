#!/usr/bin/env python3
"""Flight-software regression suite: flies every scenario in the simulator.

Run this after ANY change to the flight code or parameters, and before every
real flight:

    python3 sim/regression.py            # all scenarios + 20 random ones
    python3 sim/regression.py --quick    # fixed scenarios only
    python3 sim/regression.py --monte-carlo 100 --jobs 8

Exit code 0 only if every scenario meets its pass criteria.
"""
import argparse
import multiprocessing as mp
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import sil  # noqa: E402

# name, sil.py arguments, extra criteria
#   need_complete: mission must finish with the aircraft disarmed on the ground
#   max_sink:      worst acceptable touchdown sink rate (m/s)
SCENARIOS = [
    ("taxi", "--mission taxi", {}),
    ("circuit_calm", "--mission circuit", {}),
    ("orbit_calm", "--mission orbit", {}),
    ("circuit_wind4_turb2", "--mission circuit --wind 4 --turbulence 2", {}),
    ("orbit_wind3_dir45_turb1",
     "--mission orbit --wind 3 --wind-dir 45 --turbulence 1", {}),
    ("crosswind_3mps", "--mission circuit --wind 3 --wind-dir 60", {}),
    ("no_rangefinder", "--mission circuit --no-rangefinder", {}),
    ("with_airspeed_sensor", "--mission circuit --airspeed", {}),
    ("heavy_vibration", "--mission orbit --vibration 0.6", {}),
    ("battery_runs_low", "--mission orbit --battery-mah 150", {}),
    ("baro_fails_in_flight", "--mission orbit --fail baro@30", {}),
    ("rangefinder_fails", "--mission circuit --fail range@20", {}),
    ("upset_recovery", "--mission orbit --set target_alt_m=20 "
                       "--glitch 30-30.6", {}),
    ("pilot_override_handoff", "--mission orbit --manual 30-40", {}),
    ("rc_lost_in_manual", "--mission orbit --manual 30-40 --fail rc@35", {}),
    # Without an IMU nothing can be controlled: we only require that the
    # motor is cut and the trimmed glide lands survivably.
    # In-flight calibration: the stand-in plane, and a plane that differs
    # from the model (weak controls, warped wing). Both must learn and land.
    ("tune_all", "--mission tune --set cal_mask=15 --duration 230", {}),
    ("tune_different_plane", "--mission tune --set cal_mask=15 --duration 230 "
     "--ail-effect 0.5 --elev-effect 0.6 --roll-asym 0.004 --wind 2 "
     "--turbulence 1", {}),
    # The same different plane flying a normal circuit with no calibration.
    ("different_plane_untuned", "--mission circuit --ail-effect 0.5 "
     "--elev-effect 0.6 --roll-asym 0.004", {}),
    ("imu_fails_in_flight", "--mission orbit --fail imu@40 --duration 90",
     {"need_complete": False, "max_sink": 3.0}),
]


def _run_one(job):
    name, argline, crit, seed = job
    args = sil.build_parser().parse_args(argline.split() + [
        "--seed", str(seed), "--name", name])
    args.manual_windows = [tuple(map(float, w.split("-"))) for w in args.manual]
    args.glitch_windows = [tuple(map(float, w.split("-"))) for w in args.glitch]
    if args.manual_windows:
        args.rc = True
    result, _, events = sil.run(args)
    need_complete = crit.get("need_complete", True)
    max_sink = crit.get("max_sink", args.max_sink)
    problems = []
    if need_complete and not result["completed"]:
        problems.append("mission did not complete")
    if result["crashed"] and not (
            "hard landing" in result["crashed"] and not need_complete):
        problems.append(result["crashed"])
    sink = result["touchdown_sink_mps"]
    if sink is not None and -sink > max_sink:
        problems.append(f"touchdown sink {-sink:.2f} m/s > {max_sink}")
    if result["max_roll_est_err_deg"] > 15.0:
        problems.append(f"roll estimate error {result['max_roll_est_err_deg']:.1f} deg")
    return name, problems, result


def random_scenarios(n, seed):
    rng = random.Random(seed)
    out = []
    for i in range(n):
        mission = rng.choice(["circuit", "orbit"])
        wind = round(rng.uniform(0, 4), 1)
        wdir = round(rng.uniform(-60, 60))  # mostly into the runway
        turb = rng.choice([0, 0, 1, 2])
        extra = rng.choice(["", "", "--airspeed", "--no-rangefinder"])
        out.append((f"mc{i:03d}_{mission}",
                    f"--mission {mission} --wind {wind} --wind-dir {wdir} "
                    f"--turbulence {turb} {extra}".strip(), {}))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--monte-carlo", type=int, default=20)
    ap.add_argument("--jobs", type=int, default=max(1, mp.cpu_count() - 1))
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()

    scen = list(SCENARIOS)
    if not a.quick:
        scen += random_scenarios(a.monte_carlo, a.seed)
    jobs = [(n, s, c, a.seed + i) for i, (n, s, c) in enumerate(scen)]
    with mp.Pool(a.jobs) as pool:
        results = pool.map(_run_one, jobs)

    fails = 0
    for name, problems, r in results:
        sink = r["touchdown_sink_mps"]
        info = (f"alt {r['max_alt_m']:5.1f} m  sink {(-sink if sink else 0):4.2f} m/s"
                f"  dist {r['landing_distance_from_start_m']:6.1f} m"
                f"  roll-est-err {r['max_roll_est_err_deg']:4.1f} deg")
        if problems:
            fails += 1
            print(f"FAIL {name:28s} {info}  <- {'; '.join(problems)}")
        else:
            print(f"pass {name:28s} {info}")
    print(f"\n{len(results) - fails}/{len(results)} scenarios passed")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
