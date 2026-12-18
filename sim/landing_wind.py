#!/usr/bin/env python3
"""Landings in wind from every direction: no wingtip or propeller strike.

Flies the orbit mission (take-off, orbit, landing wherever it is) in wind
of 0, 2 and 4 m/s from 12 directions, several seeds each, and counts
strikes and roll-out ground loops. Exit code 0 only if none strikes.

  python3 sim/landing_wind.py [--seeds 3] [--speeds 0,2,4] [--extra "--set name=value"]
"""
import argparse
import multiprocessing as mp
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sil  # noqa: E402

BASE = "--mission orbit --duration 200 --arm-at 10"


def one(job):
    speed, wdir, seed, extra = job
    line = f"{BASE} --wind {speed} --wind-dir {wdir} --runway-heading 0 --seed {seed} {extra}"
    args = sil.finish_args(sil.build_parser().parse_args(line.split() + ["--name", f"lw_{speed}_{wdir}_{seed}"]))
    args.manual_windows, args.glitch_windows = [], []
    res, _, _ = sil.run(args)
    return speed, wdir, seed, res.get("crashed"), res.get("completed"), res.get("touchdown_sink_mps")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--speeds", default="0,2,4")
    ap.add_argument("--jobs", type=int, default=max(1, os.cpu_count() or 2))
    ap.add_argument("--extra", default="")
    ap.add_argument("--reverse", action="store_true",
                    help="the wind swings round 180 deg after take-off (35 s, before the landing direction is chosen), so landing on the take-off heading would be downwind")
    a = ap.parse_args()
    jobs = []
    for sp in [float(x) for x in a.speeds.split(",")]:
        for wd in (range(0, 360, 30) if sp > 0 else [0]):
            for s in range(1, a.seeds + 1):
                ex = a.extra
                if a.reverse and sp > 0:
                    ex += f" --wind-shift 35:{(wd + 180) % 360}"
                jobs.append((sp, wd, s, ex))
    with mp.Pool(a.jobs) as pool:
        out = pool.map(one, jobs, chunksize=1)
    bad = [o for o in out if o[3]]
    for sp, wd, s, crash, done, sink in out:
        if crash:
            print(f"STRIKE wind {sp:.0f} m/s from {wd:3d} seed {s}: {crash}")
    print(f"\n{len(out) - len(bad)}/{len(out)} landings without a strike")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
