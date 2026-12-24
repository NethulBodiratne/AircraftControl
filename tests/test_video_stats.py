#!/usr/bin/env python3
"""The live video's delay as the ground station measures it (ground/gcs.py)."""
import os
import sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "ground"))
import gcs  # noqa: E402

clock = [1000.0]
gcs.time = type("T", (), {"monotonic": staticmethod(lambda: clock[0])})


def play(delays, start_ms=5000):
    """20 pictures a second, each arriving delays[i] ms after it was taken."""
    v = gcs.VideoStats()
    base, out = clock[0], []
    for i, d in enumerate(delays):
        clock[0] = base + (i * 50 + d) / 1000.0
        v.frame(1000, start_ms + i * 50)
        out.append((v.late_ms, v.gap_ms))
    clock[0] += 1
    return out


steady = play([30] * 100)[-1]
assert steady[0] < 1 and 49 < steady[1] < 51, steady
slow = play([30] * 60 + [30 + 2 * k for k in range(60)])[-1]      # a queue builds up
assert 70 < slow[0] < 125, slow
gap = play([30] * 50 + [330] + [30] * 60)
assert max(g[0] for g in gap) > 290, "one late picture shows"
assert gap[-1][0] < 1, "and is over a second later"
print("video stats: OK")
