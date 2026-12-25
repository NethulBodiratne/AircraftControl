#!/usr/bin/env python3
"""Checks that the Python ground station and the C++ firmware agree on the
telemetry protocol. Needs the host build: cmake -S . -B build && cmake --build build
Run: python3 tests/test_protocol.py
"""
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "ground"))
import protocol  # noqa: E402


def find_sample():
    for name in ("telemetry_sample", "telemetry_sample.exe",
                 os.path.join("Release", "telemetry_sample.exe")):
        p = os.path.join(ROOT, "build", name)
        if os.path.exists(p):
            return p
    raise SystemExit("build/telemetry_sample not found - build first")


def main():
    gcs_frames = [
        protocol.heartbeat(42),
        protocol.manual(True, 0.5, -1.0, 0.25, 0.75),
        protocol.manual(False, 0, 0, 0, 0),
        protocol.command("mission 3"),
        protocol.command("set roll_kp 1.25"),
        "$MAN,1,0,0,0,500*00\r\n",          # wrong checksum
    ]
    res = subprocess.run([find_sample()], input="".join(gcs_frames),
                         capture_output=True, text=True, check=True)
    lines = res.stdout.splitlines()
    end = lines.index("END")
    telemetry, parsed = lines[:end], lines[end + 1:]

    fails = 0

    def check(cond, what):
        nonlocal fails
        if not cond:
            fails += 1
            print("  FAIL", what)

    got = {}
    for line in telemetry:
        mtype, data = protocol.parse_line(line)
        got[mtype] = data
    check(set(got) == {"ATT", "IMU", "ALT", "SEN", "OUT", "SYS", "RC", "EVT",
                       "ACK", "CAL", "SPD", "RED", "TKO", "NAV", "PI", "LNK", "DLC", "RNG", "DFT", "RDY", "RWY", "GLD", "FPL", "NFZ", "ECO"}, f"message set {sorted(got)}")
    rd = got["RDY"]
    check(rd["stage"] == 1 and rd["unmet"] == 9 and rd["left_s"] == 41.5 and rd["pi_pwr"] == 1 and rd["pi_hold_s"] == 540,
          f"RDY {rd}")
    fp = got["FPL"]
    check(fp["st"] == 3 and fp["n"] == 4 and fp["crc"] == 51234 and fp["cur"] == 2 and fp["te"] == 77 and fp["left"] == 1.5 and fp["why"] == 0, f"FPL {fp}")
    nz = got["NFZ"]
    check(nz["st"] == 2 and nz["n"] == 3 and nz["crc"] == 24220 and nz["act"] == 2 and nz["which"] == 1 and nz["near"] == -4, f"NFZ {nz}")
    rw = got["RWY"]
    check(rw["src"] == 2 and rw["ok"] == 1 and rw["wait"] == 0 and rw["stage"] == 4 and rw["n"] == -41.6 and rw["hdg"] == -28.6 and
          rw["off"] == 1.4 and rw["togo"] == 88, f"RWY {rw}")
    ec = got["ECO"]
    check(ec["st"] == 1 and ec["known"] == 3 and ec["a0"] == -3.4 and ec["slope"] == 11.3 and ec["p1"] == 16.4, f"ECO {ec}")
    gd = got["GLD"]
    check(gd["src"] == 0 and gd["active"] == 0 and gd["ld"] == 9 and gd["v"] == 11, f"GLD {gd}")
    df = got["DFT"]
    check(df["ok"] == 1 and df["n"] == -33.4 and df["e"] == 28.1 and df["major"] == 6.2 and df["mirror"] == 42 and
          df["used"] == 12 and df["check"] == 2, f"DFT {df}")
    lk = got["LNK"]
    check(lk["tier"] == 1 and lk["rssi"] == -78 and lk["reason"] == 12 and lk["range"] == 84.5 and lk["bw"] == 40 and
          lk["bw_reason"] == 2 and lk["dl_st"] == 2 and lk["dl_n"] == -35 and lk["dl_e"] == 30 and
          lk["dl_sd"] == 6 and lk["dl_r0"] == 46 and lk["dl_cands"] == 9 and lk["dl_clusters"] == 2 and
          lk["dl_lead"] == 64 and lk["dl_rechecks"] == 1 and lk["reach"] == 132 and lk["reach_range"] == 108 and
          lk["reach_st"] == 1, f"LNK {lk}")
    dl = [float(x) for x in got["DLC"]["raw"]]
    check(dl[1] == 2 and dl[2:5] == [-35, 30, 64] and dl[5:8] == [12, -44, 33], f"DLC {dl}")
    rg = [float(x) for x in got["RNG"]["raw"]]
    check(rg[1] == 2 and rg[2:9] == [65535, 10, -120, 231, 148.3, 147, 150] and rg[9:16] == [65534, 22, -118, 228, 180, 110, 290],
          f"RNG {rg}")
    nv = got["NAV"]
    check(nv["mode"] == 1 and nv["pn"] == -123.4 and nv["pe"] == 56.7 and nv["wn"] == 2.5 and
          nv["vio_hdg_off"] == 28.6 and nv["vio_scale"] == 1.023 and nv["pos_sd"] == 7.8 and
          nv["vio_h"] == 8.4 and nv["features"] == 64 and nv["vio_age_ms"] == 40 and nv["rejects"] == 3, f"NAV {nv}")
    pi = got["PI"]
    check(pi["alive"] == 1 and pi["vio_req"] == 2 and pi["cpu_pct"] == 47 and pi["temp_c"] == 61 and
          pi["freq_mhz"] == 700 and pi["lag_ms"] == 52 and pi["blade_pct"] == 9 and pi["throttled"] == 5 and
          pi["look_ms"] == 90 and pi["look_due_ms"] == 125 and pi["video_ms"] == 41, f"PI {pi}")
    r = got["RED"]
    check(r["imu_act"] == 2 and r["imu1_ok"] == 0 and r["imu2_ok"] == 1 and
          r["gyro_diff"] == 3.4 and r["mag1_n"] == 1.02 and r["mag_hdg"] == -123.4 and
          r["magcal_pct"] == 75 and r["magmot_pct"] == 0 and r["as_src"] == 1, f"RED {r}")
    k = got["TKO"]
    check(k["vr"] == 7.2 and k["v1"] == 2.9 and k["d_req"] == 7.6 and k["runway"] == 10.0 and
          k["gear"] == 4 and k["td_vz"] == -0.12 and k["fbw_stab"] == 1 and k["a_ratio"] == 0.93, f"TKO {k}")
    check(got["SPD"]["cruise_speed"] == 12.5 and got["SPD"]["objective"] == 1, "SPD")
    c = got["CAL"]
    check(c["mask"] == 15 and c["done"] == 3 and c["p_roll"] == 66 and
          c["trim_roll"] == -0.042 and c["thr_cruise"] == 0.53, f"CAL {c}")
    check(got["SYS"]["cpu_pct"] == 37, "SYS cpu")
    a = got["ATT"]
    check(a["t_ms"] == 123456 and a["roll"] == -12.3 and a["yaw"] == 271.0, "ATT")
    check(abs(a["r_dps"] - 17.2) < 0.06, "ATT gyro deg/s")
    check(got["IMU"]["az"] == -9.81 and got["IMU"]["imu_ok"] == 1, "IMU")
    check(got["ALT"]["alt"] == 25.37 and got["ALT"]["range_valid"] == 1, "ALT")
    check(got["SEN"]["baro_pa"] == 101024.5, "SEN")
    o = got["OUT"]
    check(o["armed"] == 1 and o["throttle"] == 0.62 and o["us_esc"] == 1620, "OUT")
    s = got["SYS"]
    check(s["phase"] == "CRUISE" and s["faults"] == 0x11 and
          s["batt_v"] == 11.48 and s["batt_warn_v"] == 10.5, "SYS")
    check([f["name"] for f in protocol.fault_list(s["faults"])] ==
          ["IMU", "BATT_LOW"], "fault names")
    check(s["phase"] in protocol.PHASES, "phase has a description")
    check(got["RC"]["ch3"] == 1100, "RC")
    check(got["EVT"]["text"] == "BATTERY LOW 10.4", "EVT")
    check(got["ACK"]["cmd"] == "mission 3" and got["ACK"]["ok"] == 1, "ACK")

    check(parsed[0] == "HB 42", f"HB parsed as {parsed[0]}")
    check(parsed[1] == "MAN 1 0.500 -1.000 0.250 0.750", f"MAN {parsed[1]}")
    check(parsed[2] == "MAN 0 0.000 0.000 0.000 0.000", f"MAN off {parsed[2]}")
    check(parsed[3] == "CMD mission 3", f"CMD {parsed[3]}")
    check(parsed[4] == "CMD set roll_kp 1.25", f"CMD {parsed[4]}")
    check(parsed[5] == "INVALID", "bad checksum rejected")

    # Damaged telemetry is rejected by the Python decoder too.
    bad = telemetry[0][:-4] + "*00"
    try:
        protocol.parse_line(bad)
        check(False, "damaged frame accepted")
    except protocol.ProtocolError:
        pass
    check(protocol.parse_line("hello")[0] == "console", "console text")

    print("protocol: %s" % ("OK" if not fails else f"{fails} failures"))
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
