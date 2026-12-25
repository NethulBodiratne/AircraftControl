"""Gives a calibration the accelerometer zeros of a simulated flight.

    python3 flight_calib.py truth.csv calib.json out.json calib-backup.json out-backup.json

The drawn calibration recording and the simulated flight use different random
zeros; on a real plane it is the same chip. The flight's zeros are worked out
from its true motion and put into the calibration with an error of 0.03 m/s^2,
about what a real accelerometer moves with temperature after its calibration.
Needs nothing but Python.
"""
import csv
import json
import math
import random
import sys

G = 9.80665
ARM = (0.228, 0.0, -0.035)   # the simulator's accelerometer, from the centre of gravity (synth.cpp)


def rot(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return ((cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy),
            (cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy), (-sp, sr * cp, cr * cp))


def mul(m, v):
    return [sum(a * b for a, b in zip(row, v)) for row in m]


def main():
    truth, c0, o0, c1, o1 = sys.argv[1:]
    with open(truth) as f:
        rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]
    R = [rot(r["roll"], r["pitch"], r["yaw"]) for r in rows]
    P = [[r[k] + a for k, a in zip("ned", mul(m, ARM))] for r, m in zip(rows, R)]
    n = 100     # half a second: the change of speed against what was measured
    errs = {"a": [], "a2": []}
    V = lambda i: [(b - a) / (rows[i + 1]["t"] - rows[i - 1]["t"]) for a, b in zip(P[i - 1], P[i + 1])]
    for i in range(2000, len(rows) - n - 2, n):
        dt = rows[i + n]["t"] - rows[i]["t"]
        acc = [(b - a) / dt for a, b in zip(V(i), V(i + n))]
        T = list(zip(*R[i + n // 2]))
        for key in errs:
            s = [0.0, 0.0, 0.0]
            for k in range(i, i + n):
                f = mul(R[k], [rows[k][key + ax] for ax in "xyz"])
                s = [a + b / n for a, b in zip(s, f)]
            d = [s[0] - acc[0], s[1] - acc[1], s[2] + G - acc[2]]
            errs[key].append(mul(T, d))
    rng = random.Random(4)
    for key, src, dst in (("a", c0, o0), ("a2", c1, o1)):
        zero = [sorted(e[i] for e in errs[key])[len(errs[key]) // 2] + rng.gauss(0, 0.03) for i in range(3)]
        with open(src) as f:
            j = json.load(f)
        v = j["value0"]
        if key == "a2":
            # zeros are in the backup's own axes: the turn between the two from both calibrations
            with open(c0) as f:
                m = json.load(f)["value0"]
            zero = mul(turn(v["T_imu_cam"][0], m["T_imu_cam"][0]), zero)
        v["calib_accel_bias"] = zero + [0.0] * 6
        with open(dst, "w") as f:
            json.dump(j, f)


def quat(t):
    x, y, z, w = t["qx"], t["qy"], t["qz"], t["qw"]
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
            (2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
            (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)))


def turn(b, a):
    """backup <- main, from where each has the camera."""
    B, At = quat(b), list(zip(*quat(a)))
    return [[sum(B[i][k] * At[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


if __name__ == "__main__":
    main()
