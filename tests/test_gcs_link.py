#!/usr/bin/env python3
"""End-to-end check of the ground-station link against the simulator.

Starts sim/sil.py --gcs, acts as the ground station over UDP and checks that
  * telemetry frames arrive and decode,
  * mission + arm commands are acknowledged and the plane takes off,
  * ground-station manual control takes over (phase MANUAL, gcs_manual=1),
  * when the stick frames stop, control returns to the autopilot (ORBIT).
Runs in real time (~35 s). Needs the host build (cmake) and jsbsim.
"""
import os
import socket
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "ground"))
import protocol  # noqa: E402

GCS_PORT, SIM_PORT = 14570, 14571  # not the defaults, so a running GCS is unaffected


def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", GCS_PORT))
    sock.settimeout(0.05)
    sim = subprocess.Popen([sys.executable, os.path.join(ROOT, "sim", "sil.py"),
                            "--gcs", "127.0.0.1", "--gcs-ports", f"{GCS_PORT},{SIM_PORT}",
                            "--duration", "60", "--mission", "none"],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    latest, acks, phases, bad = {}, [], [], 0
    dest = ("127.0.0.1", SIM_PORT)
    hb = 0

    def send(text):
        sock.sendto(text.encode(), dest)

    def pump(seconds, manual=None):
        nonlocal hb, bad
        end = time.time() + seconds
        next_hb = 0.0
        while time.time() < end:
            if time.time() >= next_hb:
                hb += 1
                send(protocol.heartbeat(hb))
                next_hb = time.time() + 0.2
            if manual:
                send(protocol.manual(*manual))
            try:
                data, _ = sock.recvfrom(4096)
            except socket.timeout:
                continue
            for line in data.decode(errors="replace").splitlines():
                try:
                    t, d = protocol.parse_line(line)
                except protocol.ProtocolError:
                    bad += 1
                    continue
                if t == "ACK":
                    acks.append(d["cmd"])
                elif t == "SYS":
                    if not phases or phases[-1] != d["phase"]:
                        phases.append(d["phase"])
                if t != "console":
                    latest[t] = d

    fails = []
    try:
        pump(4.0)
        if "SYS" not in latest or "ATT" not in latest:
            fails.append("no telemetry from the simulator")
        send(protocol.command("mission 3"))
        pump(0.5)
        send(protocol.command("arm yes"))
        pump(16.0)
        if "mission 3" not in acks or "arm yes" not in acks:
            fails.append(f"commands not acknowledged: {acks}")
        if "CLIMB" not in phases:
            fails.append(f"did not take off: {phases}")
        pump(3.0, manual=(True, 0.0, 0.0, 0.0, 0.6))
        sys_ = latest.get("SYS", {})
        if sys_.get("phase") != "MANUAL" or sys_.get("gcs_manual") != 1:
            fails.append(f"manual takeover failed: {sys_}")
        pump(2.0)  # stop sending sticks -> back to the autopilot
        if latest.get("SYS", {}).get("phase") not in ("ORBIT", "RECOVER"):
            fails.append(f"no hand-back to autopilot: {latest.get('SYS')}")
        if bad:
            fails.append(f"{bad} damaged frames")
    finally:
        sim.terminate()
        sim.wait(timeout=10)
    print("phases:", " -> ".join(phases))
    for f in fails:
        print("  FAIL", f)
    print("gcs link:", "OK" if not fails else "FAILED")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
