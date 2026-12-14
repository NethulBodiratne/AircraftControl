#!/usr/bin/env python3
"""The ground station hands the browser every telemetry frame, not just the
latest one: 25 Hz attitude frames must all reach the graphs (no simulator
needed)."""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "ground"))
import gcs  # noqa: E402
import protocol  # noqa: E402


def main():
    fails = []
    g = gcs.GroundStation()
    # 0.2 s of attitude at 25 Hz and one SYS frame between two browser updates.
    for i in range(5):
        g.on_line(protocol.frame("ATT", 1000 + 40 * i, 1.0 * i, 0, 0, 0, 0, 0, 0, 0))
    snap = g.snapshot()
    att = snap["recent"].get("ATT", [])
    if [f["t_ms"] for f in att] != [1000, 1040, 1080, 1120, 1160]:
        fails.append("recent ATT frames: %r" % [f.get("t_ms") for f in att])
    if snap["msgs"]["ATT"]["t_ms"] != 1160:
        fails.append("latest ATT is not the newest frame")
    for f in fails:
        print("  FAIL", f)
    print("gcs server:", "OK" if not fails else "FAILED")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
