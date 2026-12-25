"""AircraftControl telemetry protocol (Python side).

Mirrors firmware/AircraftControl/src/link/telemetry.cpp. The wire format is
documented in docs/telemetry-protocol.md; tests/test_protocol.py checks this
file against the C++ encoder byte for byte.

    $TYPE,field1,field2,...*HH\\r\\n      HH = XOR of the chars between $ and *

Lines that do not start with '$' are plain console text from the flight
controller (replies to typed commands, boot messages).
"""

# Field names per message type, in wire order. "faults" is hex, "phase" and
# "text"/"cmd" are strings, everything else is a number.
AIRCRAFT_MESSAGES = {
    "ATT": ["t_ms", "roll", "pitch", "yaw", "roll_sp", "pitch_sp",
            "p_dps", "q_dps", "r_dps"],
    "IMU": ["t_ms", "ax", "ay", "az", "gx", "gy", "gz", "imu_ok", "vib"],
    "ALT": ["t_ms", "alt", "alt_sp", "agl", "vz", "airspeed", "range_m",
            "range_valid"],
    "SEN": ["t_ms", "baro_pa", "baro_temp_c", "baro_ok", "range_ok",
            "diff_pa", "airspeed_ok", "battery_ok", "imu_ok"],
    "OUT": ["t_ms", "armed", "throttle", "ail_l", "ail_r", "elev", "rud",
            "us_ail_l", "us_ail_r", "us_elev", "us_rud", "us_esc"],
    "SYS": ["t_ms", "phase", "mission", "mission_select", "armed", "airborne",
            "calibrated", "faults", "batt_v", "batt_warn_v", "batt_crit_v",
            "loop_ms", "rc_ok", "gcs_manual", "cpu_pct", "batt_a", "psave"],
    "RC": ["t_ms", "rc_ok", "ch1", "ch2", "ch3", "ch4", "ch5", "ch6"],
    "CAL": ["t_ms", "mask", "done", "p_trim", "p_thr", "p_roll", "p_pitch",
            "test", "trim_roll", "trim_pitch", "thr_cruise", "roll_eff",
            "pitch_eff", "roll_ratio", "pitch_ratio", "p_speed", "speed_best"],
    "SPD": ["t_ms", "n", "power_measured", "objective", "cruise_speed",
            "v1", "p1", "v2", "p2", "v3", "p3", "v4", "p4", "v5", "p5"],
    "TKO": ["t_ms", "vs", "v1", "vr", "v2", "accel0", "d_req", "runway", "rwy_ok", 
            "v_roll", "dist", "gear", "gear_pos", "td_vz", "fbw", "fbw_stab", "a_ratio"],
    "RED": ["t_ms", "imu_act", "imu1_ok", "imu2_ok", "imu_dis", "gyro_diff", "baro_src", "baro1_ok", "baro2_ok", "as_src",
            "mag_act", "mag1_ok", "mag2_ok", "mag1_n", "mag2_n", "mag_hdg", "hdg_diff", "mag_dis", "magcal", "magcal_pct", "magmot", "magmot_pct"],
    "NAV": ["t_ms", "mode", "pn", "pe", "vn", "ve", "wn", "we", "va", "vio_hdg_off", "vio_scale",
            "pos_sd", "vio_h", "features", "vio_st", "vio_age_ms", "rejects"],
    "PI": ["t_ms", "alive", "vio_req", "cpu_pct", "temp_c", "freq_mhz", "lag_ms", "dropped",
           "blade_pct", "recording", "throttled", "mode", "look_ms", "look_due_ms", "video_ms"],
    "LNK": ["t_ms", "tier", "rssi", "loss", "lr", "ftm_run", "frames", "period_ms", "reason", "valid_pct",
            "scatter", "range", "range_src", "range_age_ms", "bw", "bw_reason", "bw_sw", "dl_st", "dl_n", "dl_e",
            "dl_sd", "dl_r0", "dl_cands", "dl_clusters", "dl_lead", "dl_rechecks", "reach", "reach_range", "reach_st"],
    "DFT": ["t_ms", "ok", "n", "e", "major", "minor", "ang", "mirror", "bias", "used", "locked", "check"],
    "RDY": ["t_ms", "stage", "unmet", "skipped", "left_s", "pi_pwr", "pi_hold_s"],
    "FPL": ["t_ms", "st", "n", "laps", "crc", "cur", "lap", "stage", "togo", "tn", "te", "alt", "left", "why"],
    "NFZ": ["t_ms", "st", "n", "crc", "act", "which", "near"],
    "ECO": ["t_ms", "st", "v", "sd", "target", "floor", "best", "known", "a0", "slope", "p0", "p1", "p2"],
    "RWY": ["t_ms", "src", "known", "ok", "wait", "stage", "n", "e", "hdg", "off", "togo"],
    "GLD": ["t_ms", "src", "active", "have", "need", "ld", "len", "n", "e", "hdg", "v"],
    "EVT": ["t_ms", "level", "text"],
    "ACK": ["cmd", "ok", "text"],
    # DLC (candidate dongle positions: t_ms, n, then n x north, east, weight
    # %) has a variable length and is passed on raw. So is RNG (t_ms, n,
    # then n x seq, kind*10+status, north, east, range, low, high) and
    # GLP (glide path: t_ms, n, then n x north, east).
    # Reserved for hardware that is not fitted yet. The ground station shows
    # these automatically as soon as they arrive.
    "GPS": ["t_ms", "fix", "sats", "lat", "lon", "alt_msl", "gs", "track"],
    "ESC": ["t_ms", "rpm", "current_a", "temp_c", "esc_v"],
    "OBS": ["t_ms", "cls", "conf", "bearing", "elev", "dist_m", "top", "width"],
    "CAM": ["t_ms", "recording", "photos", "free_mb"],
}
STRING_FIELDS = {"phase", "text", "cmd", "cls"}
HEX_FIELDS = {"faults", "throttled"}

PHASES = {
    "BOOT": "Starting up",
    "CALIB": "Calibrating - keep the plane still and level",
    "DISARM": "Disarmed (safe)",
    "ARMING": "Arming - keep clear of the propeller",
    "TAXI": "Taxiing",
    "TOROLL": "Take-off roll",
    "CLIMB": "Climbing",
    "CRUISE": "Cruising",
    "ORBIT": "Circling (orbit)",
    "APPRCH": "Approach - descending to land",
    "FLARE": "Flare - about to touch down",
    "ROLLOUT": "Roll-out after landing",
    "RECOVER": "Recovering from an upset",
    "EMLAND": "EMERGENCY landing (descending orbit)",
    "GLIDEFS": "IMU FAILED - motor off, gliding",
    "MANUAL": "Manual control (pilot)",
    "LANDED": "Landed",
    "TUNE": "Calibrating in flight (racetrack)",
    "LNKWAIT": "LINK LOST while hand-flown: climbing, heading home, waiting",
    "WAITRDY": "Waiting until everything is ready, then the take-off countdown (motor off)",
    "PLAN": "Flying the flight plan",
    "SEARCH": "Searching for the ground station (FTM ranging), then the mission",
}

# RDY message: what the take-off still waits for (core/readiness.h).
READY_BITS = ["Pi (camera navigation)", "rangefinder", "landing gear down", "ground link", "flight log (warning only)"]

# LNK message: link tier, FTM reason and range source names (docs/radio-link.md).
LINK_TIERS = ["good", "weak", "slim", "lost"]
FTM_REASONS = ["off", "no link", "command pending", "backing off", "fixed", "need: high", "need: low",
               "overhead", "weak link", "power save", "poor quality", "on the ground", "finding the dongle",
               "channel width changing"]
# Channel width reasons (radio::BwReason) and dongle states (DongleState).
BW_REASONS = ["20 MHz only", "waiting for a strong link", "strong, clean link", "signal weak", "packets lost",
              "link tier / long range", "FTM worse at 40 MHz", "dongle did not answer", "backing off", "hand-flown"]
DONGLE_STATES = ["unknown", "measuring ring", "finding bearing", "located"]
RANGE_SOURCES = ["none", "FTM", "RSSI", "RSSI bound"]

MISSIONS = {0: "None (bench)", 1: "Calibrate", 2: "Taxi", 3: "Circuit",
            4: "Orbit", 5: "Calibrate in flight"}

FAULT_BITS = [
    ("IMU", "IMU (gyro/accelerometer) failed or not responding"),
    ("BARO", "Barometer failed"),
    ("RANGE", "Rangefinder failed"),
    ("AIRSPEED", "Airspeed sensor failed"),
    ("BATT_LOW", "Battery low"),
    ("BATT_CRIT", "Battery critical - land now"),
    ("RC_LOST", "RC / ground-station control lost while flying manually"),
    ("UPSET", "Attitude upset (very large bank or pitch)"),
    ("TAKEOFF_ABORT", "Take-off aborted"),
    ("FLIGHT_TIME", "Maximum flight time reached"),
    ("CONFIG", "Parameter set is invalid"),
    ("NOT_LEVEL", "Not level enough to calibrate or arm"),
    ("LOW_ENERGY", "Low energy - elevator at full nose-up, stall risk"),
    ("IMU_BACKUP", "Main IMU failed - flying on the backup IMU"),
    ("BARO_BACKUP", "Static barometer failed - altitude from the pitot barometer"),
    ("MAG", "No usable compass - heading from the gyro only"),
    ("MOTOR", "Motor/ESC failure - throttle up but no current"),
    ("DISAGREE", "Redundant sensors disagree"),
]


def fault_list(bits):
    return [{"name": n, "text": t} for i, (n, t) in enumerate(FAULT_BITS)
            if bits & (1 << i)]


def checksum(body):
    c = 0
    for ch in body.encode("ascii", "replace"):
        c ^= ch
    return c


def frame(msg_type, *fields):
    """Builds '$TYPE,f1,...*HH\\r\\n'. Fields are str or already formatted."""
    clean = []
    for f in fields:
        s = str(f)
        for bad in ",*$":
            s = s.replace(bad, ";")
        clean.append(s.replace("\r", " ").replace("\n", " "))
    body = ",".join([msg_type] + clean)
    return f"${body}*{checksum(body):02X}\r\n"


class ProtocolError(ValueError):
    pass


def parse_line(line):
    """Decodes one line.

    Returns ("console", text) for plain console text, or (TYPE, dict) for a
    valid frame. Raises ProtocolError for a damaged frame.
    """
    line = line.strip("\r\n")
    if not line.startswith("$"):
        return "console", line
    star = line.rfind("*")
    if star < 2 or len(line) < star + 3:
        raise ProtocolError("missing checksum")
    body = line[1:star]
    try:
        want = int(line[star + 1:star + 3], 16)
    except ValueError as exc:
        raise ProtocolError("bad checksum digits") from exc
    if checksum(body) != want:
        raise ProtocolError("checksum mismatch")
    parts = body.split(",")
    mtype = parts[0]
    names = AIRCRAFT_MESSAGES.get(mtype)
    if names is None:
        return mtype, {"raw": parts[1:]}  # unknown but intact: keep it
    if len(parts) - 1 != len(names):
        raise ProtocolError(f"{mtype}: {len(parts) - 1} fields, "
                            f"expected {len(names)}")
    out = {}
    for name, raw in zip(names, parts[1:]):
        if name in STRING_FIELDS:
            out[name] = raw
        elif name in HEX_FIELDS:
            out[name] = int(raw, 16)
        else:
            try:
                v = float(raw)
            except ValueError as exc:
                raise ProtocolError(f"{mtype}.{name}: not a number") from exc
            out[name] = int(v) if v.is_integer() and "." not in raw else v
    return mtype, out


# ---- Ground station -> aircraft -------------------------------------------
def heartbeat(seq):
    return frame("HB", int(seq) & 0xFFFFFFFF)


def manual(enable, roll, pitch, yaw, throttle):
    """roll/pitch/yaw in -1..1 (roll right, nose up, nose right), throttle 0..1."""
    def c(v, lo, hi):
        return max(lo, min(hi, float(v)))
    return frame("MAN", 1 if enable else 0,
                 int(round(c(roll, -1, 1) * 1000)),
                 int(round(c(pitch, -1, 1) * 1000)),
                 int(round(c(yaw, -1, 1) * 1000)),
                 int(round(c(throttle, 0, 1) * 1000)))


def command(text):
    text = text.strip()
    if not text or "," in text or len(text) >= 64:
        raise ValueError("command must be 1..63 characters without commas")
    return frame("CMD", text)
