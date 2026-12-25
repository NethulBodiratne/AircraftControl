"""ctypes binding to the flight core (sim/native/lib/libfcsil.so).

The structs below MUST match firmware/AircraftControl/src/core/fc_types.h.
fc_struct_sizes() is checked at load time so a mismatch fails loudly.
"""
import ctypes
import math
import os
import sys

FC_RC_CHANNELS = 6

PHASES = ["BOOT", "CALIB", "DISARM", "ARMING", "TAXI", "TOROLL", "CLIMB",
          "CRUISE", "ORBIT", "APPRCH", "FLARE", "ROLLOUT", "RECOVER", "EMLAND",
          "GLIDEFS", "MANUAL", "LANDED", "TUNE", "LNKWAIT", "SEARCH", "WAITRDY", "PLAN"]
PHASE = {name: i for i, name in enumerate(PHASES)}

MISSIONS = {"none": 0, "calibrate": 1, "taxi": 2, "circuit": 3, "orbit": 4,
            "tune": 5, "plan": 6}

FAULT_BITS = ["IMU", "BARO", "RANGE", "AIRSPEED", "BATT_LOW", "BATT_CRIT",
              "RC_LOST", "UPSET", "TAKEOFF_ABORT", "FLIGHT_TIME", "CONFIG",
              "NOT_LEVEL", "LOW_ENERGY"]


def fault_names(bits):
    return [n for i, n in enumerate(FAULT_BITS) if bits & (1 << i)]


class SensorFrame(ctypes.Structure):
    _fields_ = [
        ("gyro", ctypes.c_float * 3),
        ("accel", ctypes.c_float * 3),
        ("imu_ok", ctypes.c_uint8),
        ("imu_new", ctypes.c_uint8),
        ("baro_pressure_pa", ctypes.c_float),
        ("baro_temp_c", ctypes.c_float),
        ("baro_ok", ctypes.c_uint8),
        ("baro_new", ctypes.c_uint8),
        ("range_m", ctypes.c_float),
        ("range_ok", ctypes.c_uint8),
        ("range_new", ctypes.c_uint8),
        ("range_in_limits", ctypes.c_uint8),
        ("range_paused", ctypes.c_uint8),
        ("diff_pressure_pa", ctypes.c_float),
        ("airspeed_ok", ctypes.c_uint8),
        ("airspeed_new", ctypes.c_uint8),
        ("battery_v", ctypes.c_float),
        ("battery_ok", ctypes.c_uint8),
        ("current_ok", ctypes.c_uint8),
        ("battery_a", ctypes.c_float),
        ("rc_us", ctypes.c_uint16 * FC_RC_CHANNELS),
        ("rc_ok", ctypes.c_uint8),
        ("mission_select", ctypes.c_uint8),
        ("arm_request", ctypes.c_uint8),
        ("_pad", ctypes.c_uint8 * 2),
        ("gyro2", ctypes.c_float * 3),
        ("accel2", ctypes.c_float * 3),
        ("imu2_ok", ctypes.c_uint8),
        ("imu2_new", ctypes.c_uint8),
        ("mag1_ok", ctypes.c_uint8),
        ("mag1_new", ctypes.c_uint8),
        ("mag1", ctypes.c_float * 3),
        ("mag2", ctypes.c_float * 3),
        ("mag2_ok", ctypes.c_uint8),
        ("mag2_new", ctypes.c_uint8),
        ("baro2_ok", ctypes.c_uint8),
        ("baro2_new", ctypes.c_uint8),
        ("baro2_pa", ctypes.c_float),
        ("gear_fb", ctypes.c_uint16),
        ("_pad2", ctypes.c_uint8 * 2),
    ]


class Outputs(ctypes.Structure):
    _fields_ = [
        ("aileron_left_deg", ctypes.c_float),
        ("aileron_right_deg", ctypes.c_float),
        ("elevator_deg", ctypes.c_float),
        ("rudder_deg", ctypes.c_float),
        ("throttle", ctypes.c_float),
        ("servo_us", ctypes.c_uint16 * 5),
        ("armed", ctypes.c_uint8),
        ("error_led", ctypes.c_uint8),
        ("status_led", ctypes.c_uint8),
        ("gear_down", ctypes.c_uint8),
        ("_pad", ctypes.c_uint8 * 2),
    ]


class Status(ctypes.Structure):
    _fields_ = [
        ("time_ms", ctypes.c_uint32),
        ("faults", ctypes.c_uint32),
        ("phase", ctypes.c_uint8),
        ("mission", ctypes.c_uint8),
        ("airborne", ctypes.c_uint8),
        ("calibrated", ctypes.c_uint8),
        ("roll_deg", ctypes.c_float),
        ("pitch_deg", ctypes.c_float),
        ("yaw_deg", ctypes.c_float),
        ("roll_sp_deg", ctypes.c_float),
        ("pitch_sp_deg", ctypes.c_float),
        ("altitude_m", ctypes.c_float),
        ("altitude_sp_m", ctypes.c_float),
        ("agl_m", ctypes.c_float),
        ("climb_rate_mps", ctypes.c_float),
        ("airspeed_mps", ctypes.c_float),
        ("battery_v", ctypes.c_float),
        ("throttle", ctypes.c_float),
        ("loop_dt_ms", ctypes.c_float),
    ]


def _lib_path():
    here = os.path.dirname(os.path.abspath(__file__))
    libdir = os.path.join(here, "native", "lib")
    names = {"win32": "fcsil.dll", "darwin": "libfcsil.dylib"}
    return os.path.join(libdir, names.get(sys.platform, "libfcsil.so"))


def plan_checksum(points, laps):
    """CRC-16/CCITT over the plan's numbers in tenths (core/flight_plan.cpp)."""
    vals = [len(points), laps]
    for p in points:
        f = p.split("/")
        t = lambda x: math.floor(float(x) * 10 + 0.5)  # noqa: E731
        vals += [t(f[0]), t(f[1]), t(f[2]), int(f[3]), t(f[4]), t(f[5][:-1]), 1 if f[5][-1] == "s" else 0]
    return crc16(vals)


def no_fly_checksum(areas):
    """The same over the no-fly areas (core/no_fly.cpp)."""
    return crc16([len(areas)] + [math.floor(float(x) * 10 + 0.5) for a in areas for x in a.split("/")])


def crc16(vals):
    crc = 0xFFFF
    for v in vals:
        for b in ((v >> 8) & 0xFF, v & 0xFF):
            crc ^= b << 8
            for _ in range(8):
                crc = ((crc << 1) ^ 0x1021 if crc & 0x8000 else crc << 1) & 0xFFFF
    return crc


class FlightCore:
    """One instance of the firmware's FlightController."""

    def __init__(self, lib_path=None):
        path = lib_path or _lib_path()
        if not os.path.exists(path):
            raise FileNotFoundError(
                f"{path} not found - build it first:\n"
                "  cmake -S . -B build && cmake --build build")
        lib = ctypes.CDLL(path)
        lib.fc_create.restype = ctypes.c_void_p
        lib.fc_destroy.argtypes = [ctypes.c_void_p]
        lib.fc_struct_sizes.argtypes = [ctypes.POINTER(ctypes.c_int)] * 3
        lib.fc_set_param.argtypes = [ctypes.c_void_p, ctypes.c_char_p,
                                     ctypes.c_float]
        lib.fc_get_param.argtypes = [ctypes.c_void_p, ctypes.c_char_p,
                                     ctypes.POINTER(ctypes.c_float)]
        lib.fc_param_name.restype = ctypes.c_char_p
        lib.fc_param_description.restype = ctypes.c_char_p
        lib.fc_step.argtypes = [ctypes.c_void_p, ctypes.POINTER(SensorFrame),
                                ctypes.c_uint32, ctypes.POINTER(Outputs),
                                ctypes.POINTER(Status)]
        lib.fc_poll_event.argtypes = [ctypes.c_void_p, ctypes.c_char_p,
                                      ctypes.c_int]
        lib.fc_request_calibration.argtypes = [ctypes.c_void_p]
        lib.fc_request_disarm.argtypes = [ctypes.c_void_p, ctypes.c_int]
        lib.fc_request_avoid.argtypes = [ctypes.c_void_p, ctypes.c_int]
        lib.fc_runway.argtypes = [ctypes.c_void_p] + [ctypes.c_char_p] * 4
        lib.fc_plan.argtypes = [ctypes.c_void_p] + [ctypes.c_char_p] * 3
        lib.fc_plan.restype = ctypes.c_char_p
        lib.fc_nofly.argtypes = [ctypes.c_void_p] + [ctypes.c_char_p] * 2
        lib.fc_nofly.restype = ctypes.c_char_p
        lib.fc_return.argtypes = [ctypes.c_void_p]
        lib.fc_return.restype = ctypes.c_char_p
        lib.fc_set_ready_inputs.argtypes = [ctypes.c_void_p] + [ctypes.c_int] * 4
        lib.fc_range_paused.argtypes = [ctypes.c_void_p, ctypes.c_int]
        lib.fc_arm_override.argtypes = [ctypes.c_void_p]
        lib.fc_request_glide.argtypes = [ctypes.c_void_p]
        lib.fc_tlm_frame.argtypes = [ctypes.c_void_p, ctypes.c_int,
                                     ctypes.POINTER(SensorFrame),
                                     ctypes.POINTER(Outputs), ctypes.c_int,
                                     ctypes.c_char_p, ctypes.c_int]
        lib.fc_tlm_event.argtypes = [ctypes.c_uint32, ctypes.c_int,
                                     ctypes.c_char_p, ctypes.c_char_p,
                                     ctypes.c_int]
        lib.fc_tlm_ack.argtypes = [ctypes.c_char_p, ctypes.c_int,
                                   ctypes.c_char_p, ctypes.c_char_p,
                                   ctypes.c_int]
        lib.fc_gcs_parse.argtypes = [ctypes.c_char_p,
                                     ctypes.POINTER(ctypes.c_float),
                                     ctypes.POINTER(ctypes.c_uint16),
                                     ctypes.c_char_p, ctypes.c_int]
        f3 = ctypes.POINTER(ctypes.c_float)
        lib.fc_push_vio.argtypes = [ctypes.c_void_p, ctypes.c_uint32, f3, f3, ctypes.c_float,
                                    ctypes.c_float, ctypes.c_float, ctypes.c_int, ctypes.c_int,
                                    ctypes.c_int]
        lib.fc_push_fix.argtypes = [ctypes.c_void_p, ctypes.c_uint32, f3, ctypes.c_float, ctypes.c_float, ctypes.c_int]
        lib.fc_push_pi_health.argtypes = [ctypes.c_void_p] + [ctypes.c_int] * 5
        lib.fc_pi_state.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_int),
                                    ctypes.POINTER(ctypes.c_int)]
        lib.fc_nav.argtypes = [ctypes.c_void_p, f3]
        lib.fc_radio_enable.argtypes = [ctypes.c_void_p, ctypes.c_float, ctypes.c_int]
        lib.fc_radio_step.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_float, ctypes.c_float,
                                      ctypes.c_float, ctypes.c_int, ctypes.POINTER(ctypes.c_int)]
        lib.fc_radio_step.restype = ctypes.c_int
        lib.fc_radio_info.argtypes = [ctypes.c_void_p, f3]
        lib.fc_nav_dongle_known.argtypes = [ctypes.c_void_p, ctypes.c_float, ctypes.c_float, ctypes.c_float]
        lib.fc_nav_fit.argtypes = [ctypes.c_void_p, f3]
        lib.fc_radio_config.argtypes = [ctypes.c_void_p, ctypes.c_float, ctypes.c_float, ctypes.c_float,
                                         ctypes.c_float, ctypes.c_int, ctypes.c_int]
        lib.fc_eco.argtypes = [ctypes.c_void_p, f3]
        lib.fc_eco_load.argtypes = [ctypes.c_void_p, f3]
        self._lib = lib

        sizes = [ctypes.c_int() for _ in range(3)]
        lib.fc_struct_sizes(*[ctypes.byref(s) for s in sizes])
        expect = [ctypes.sizeof(SensorFrame), ctypes.sizeof(Outputs),
                  ctypes.sizeof(Status)]
        got = [s.value for s in sizes]
        if got != expect:
            raise RuntimeError(f"struct layout mismatch C={got} py={expect}; "
                               "update sim/fcsil.py to match fc_types.h")
        self._h = ctypes.c_void_p(lib.fc_create())
        self.out = Outputs()
        self.status = Status()
        self._buf = ctypes.create_string_buffer(128)

    def close(self):
        if self._h:
            self._lib.fc_destroy(self._h)
            self._h = None

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass

    def set_param(self, name, value):
        rc = self._lib.fc_set_param(self._h, name.encode(), float(value))
        if rc == -1:
            raise KeyError(f"unknown parameter or out of range: {name}={value}")
        if rc == -2:
            raise ValueError(f"parameter set is inconsistent after {name}")

    def get_param(self, name):
        v = ctypes.c_float()
        if self._lib.fc_get_param(self._h, name.encode(), ctypes.byref(v)):
            raise KeyError(name)
        return v.value

    def param_names(self):
        return [self._lib.fc_param_name(i).decode()
                for i in range(self._lib.fc_param_count())]

    def param_description(self, name):
        names = self.param_names()
        return (self._lib.fc_param_description(names.index(name)) or b"").decode()

    def step(self, frame, now_us):
        self._lib.fc_step(self._h, ctypes.byref(frame),
                          ctypes.c_uint32(int(now_us) & 0xFFFFFFFF),
                          ctypes.byref(self.out), ctypes.byref(self.status))
        return self.out, self.status

    def request_disarm(self, force=False):
        self._lib.fc_request_disarm(self._h, 1 if force else 0)

    def runway(self, *args):
        """The "runway" command: runway("here") or runway(dn, de, hdg_deg[, "ok"])."""
        a = [str(x).encode() for x in args[:4]] + [None] * (4 - len(args[:4]))
        return bool(self._lib.fc_runway(self._h, *a))

    def plan(self, points, laps=1):
        """Loads a flight plan; points as the "plan" command takes them:
        "DIST/RADIAL/ALT/SPEED/RADIUS/AMOUNT(t|s)"."""
        def cmd(*a):
            a = [str(x).encode() for x in a] + [None] * (3 - len(a))
            bad = self._lib.fc_plan(self._h, *a)
            if bad:
                raise ValueError("plan refused: " + bad.decode())
        cmd("new", len(points), laps)
        for i, p in enumerate(points):
            cmd(i + 1, p)
        cmd("ok", plan_checksum(points, laps))

    def no_fly(self, areas):
        """Loads the no-fly areas, each "N1/E1/N2/E2/R/TOP" (m from the dongle)."""
        for a in [("new", len(areas))] + list(enumerate(areas, 1)) + [("ok", no_fly_checksum(areas))]:
            bad = self._lib.fc_nofly(self._h, str(a[0]).encode(), str(a[1]).encode())
            if bad:
                raise ValueError("nofly refused: " + bad.decode())

    def plan_command(self, cmd, args):
        """The "plan" and "nofly" commands as typed. None = done, else what is wrong."""
        k = 3 if cmd == "plan" else 2
        a = [str(x).encode() for x in args[:k]] + [None] * (k - len(args[:k]))
        bad = (self._lib.fc_plan if cmd == "plan" else self._lib.fc_nofly)(self._h, *a)
        return bad.decode() if bad else None

    def request_return(self):
        """None = on its way, else why not."""
        bad = self._lib.fc_return(self._h)
        return bad.decode() if bad else None

    def request_avoid(self, kind):
        return bool(self._lib.fc_request_avoid(self._h, kind))

    def request_glide(self):
        return bool(self._lib.fc_request_glide(self._h))

    def set_ready_inputs(self, pi=0, range_=0, link=0, log=0):
        """What the take-off waits for (core/readiness.h); 0 = not fitted."""
        self._lib.fc_set_ready_inputs(self._h, int(pi), int(range_), int(link), int(log))

    def range_paused(self, paused):
        return bool(self._lib.fc_range_paused(self._h, 1 if paused else 0))

    def arm_override(self):
        return bool(self._lib.fc_arm_override(self._h))

    def request_calibration(self):
        self._lib.fc_request_calibration(self._h)

    # ---- simulated Pi Zero (sim/vio_sim.py) ----
    def push_vio(self, t_us, pos, vel, yaw, pos_sd, vel_sd, features, status, reset_seq):
        p = (ctypes.c_float * 3)(*pos)
        v = (ctypes.c_float * 3)(*vel)
        self._lib.fc_push_vio(self._h, ctypes.c_uint32(int(t_us) & 0xFFFFFFFF), p, v, yaw,
                              pos_sd, vel_sd, int(features), int(status), int(reset_seq))

    def push_fix(self, t_us, pos, sd, sd_y, reset_seq):
        p = (ctypes.c_float * 3)(*pos)
        self._lib.fc_push_fix(self._h, ctypes.c_uint32(int(t_us) & 0xFFFFFFFF), p, sd, sd_y, int(reset_seq))

    def push_pi_health(self, cpu=30, temp=55, freq=700, lag=50, mode=0):
        self._lib.fc_push_pi_health(self._h, cpu, temp, freq, lag, mode)

    def pi_state(self):
        """(vio_req, quality, reset_seq) as the firmware would send them to the Pi."""
        q, r = ctypes.c_int(), ctypes.c_int()
        req = self._lib.fc_pi_state(self._h, ctypes.byref(q), ctypes.byref(r))
        return req, q.value, r.value

    NAV_FIELDS = ("mode", "pn", "pe", "vn", "ve", "wn", "we", "va", "a", "s", "pos_sd",
                  "height", "height_ok", "features", "vio_st", "rejects")

    def nav(self):
        buf = (ctypes.c_float * 16)()
        self._lib.fc_nav(self._h, buf)
        return dict(zip(self.NAV_FIELDS, list(buf)))

    ECO_FIELDS = ("eco_on", "eco_ok", "eco_low", "eco_v", "eco_sd", "eco_vlift", "eco_target", "eco_floor", "eco_best",
                  "eco_a0", "eco_slope", "eco_p0", "eco_p1", "eco_p2")

    def eco(self):
        """The self-tuned speed (core/eco_speed.h)."""
        buf = (ctypes.c_float * 14)()
        self._lib.fc_eco(self._h, buf)
        return dict(zip(self.ECO_FIELDS, list(buf)))

    def eco_load(self, a0_deg, slope, p0, p1, p2):
        """What an earlier flight learned."""
        self._lib.fc_eco_load(self._h, (ctypes.c_float * 5)(a0_deg, slope, p0, p1, p2))

    # ---- simulated radio link to the ground dongle (sil.py --radio) ----
    def radio_enable(self, ftm_max_range_m=150.0, seed=1):
        self._lib.fc_radio_enable(self._h, float(ftm_max_range_m), int(seed))

    def radio_step(self, now_ms, slant_m, rssi_mean_dbm, roll_rad, cmd_pending=False):
        """Returns (heard within 0.5 s, long-range mode)."""
        lr = ctypes.c_int(0)
        heard = self._lib.fc_radio_step(self._h, ctypes.c_uint32(int(now_ms) & 0xFFFFFFFF), float(slant_m),
                                        float(rssi_mean_dbm), float(roll_rad), 1 if cmd_pending else 0,
                                        ctypes.byref(lr))
        return bool(heard), bool(lr.value)

    RADIO_FIELDS = ("tier", "rssi", "loss", "lr", "ftm_frames", "ftm_period_ms", "ftm_reason", "sessions",
                    "sessions_ok", "range", "range_src", "range_age_ms", "range_rejects", "cd_air",
                    "bw", "bw_reason", "bw_switches", "bw_fallbacks", "sessions_tainted",
                    "dl_state", "dl_n", "dl_e", "dl_sd", "dl_r0", "dl_cands", "dl_clusters", "dl_lead",
                    "dl_rechecks", "reach", "reach_range", "reach_st")

    def radio_config(self, mp_amp=0.0, outlier_pct=0.0, ftm40_gain=0.6, bias40=0.5, sw_min_ms=150, sw_max_ms=900):
        """Radio error model: ground reflections, outlier sessions, 40 MHz FTM quality, width-change blip."""
        self._lib.fc_radio_config(self._h, float(mp_amp), float(outlier_pct), float(ftm40_gain), float(bias40),
                                  int(sw_min_ms), int(sw_max_ms))

    FIT_FIELDS = ("fit_ok", "fit_n", "fit_e", "fit_sd", "fit_mirror", "fit_bias", "fit_pathw", "fit_used", "fit_locked",
                  "fit_check", "fit_reopens")

    def nav_fit(self):
        """The FTM ring fit (ring_fit.h)."""
        buf = (ctypes.c_float * 11)()
        self._lib.fc_nav_fit(self._h, buf)
        return dict(zip(self.FIT_FIELDS, list(buf)))

    def nav_dongle_known(self, n, e, sd=0.5):
        """Baseline only: the dongle given (the old 'it is at the take-off point' assumption)."""
        self._lib.fc_nav_dongle_known(self._h, float(n), float(e), float(sd))

    def nav_cd(self):
        """Drag coefficient the navigation has learned."""
        return self.radio_info()["cd_air"]

    def radio_info(self):
        buf = (ctypes.c_float * 31)()
        self._lib.fc_radio_info(self._h, buf)
        return dict(zip(self.RADIO_FIELDS, list(buf)))

    def events(self):
        """Yield (time_s, level, text) for events since the last call."""
        while self._lib.fc_poll_event(self._h, self._buf, len(self._buf)):
            t, lvl, text = self._buf.value.decode().split("|", 2)
            yield float(t), int(lvl), text


# --- Ground-station link (same C++ encoder/parser as the firmware) ----------
TLM_MSGS = ["SYS", "ATT", "ALT", "OUT", "IMU", "RC", "SEN", "CAL", "SPD", "RED", "TKO", "NAV",
            "PI", "LNK", "DLC", "RNG", "DFT", "RDY", "RWY", "GLD", "GLP", "FPL", "NFZ", "ECO"]
GCS_KINDS = {1: "HB", 2: "MAN", 3: "CMD"}


class TelemetryCodec:
    """Encodes telemetry and parses ground-station frames with link/telemetry.cpp."""

    def __init__(self, core):
        self._core = core
        self._lib = core._lib
        self._buf = ctypes.create_string_buffer(160)
        self._vals = (ctypes.c_float * 5)()
        self._rc = (ctypes.c_uint16 * FC_RC_CHANNELS)()
        self._cmd = ctypes.create_string_buffer(64)

    def frame(self, msg, frame, out, gcs_manual=False):
        n = self._lib.fc_tlm_frame(self._core._h, TLM_MSGS.index(msg),
                                   ctypes.byref(frame), ctypes.byref(out),
                                   1 if gcs_manual else 0, self._buf,
                                   len(self._buf))
        return self._buf.raw[:n]

    def event(self, t_s, level, text):
        n = self._lib.fc_tlm_event(int(t_s * 1000) & 0xFFFFFFFF, level,
                                   text.encode(), self._buf, len(self._buf))
        return self._buf.raw[:n]

    def ack(self, cmd, ok, text):
        n = self._lib.fc_tlm_ack(cmd.encode()[:60], 1 if ok else 0,
                                 text.encode()[:60], self._buf, len(self._buf))
        return self._buf.raw[:n]

    def parse(self, line):
        """Returns (kind, data) or (None, None). MAN data: dict with rc list."""
        if isinstance(line, str):
            line = line.encode()
        kind = self._lib.fc_gcs_parse(line.strip(), self._vals, self._rc,
                                      self._cmd, len(self._cmd))
        name = GCS_KINDS.get(kind)
        if name == "MAN":
            return name, {"enable": self._vals[0] > 0.5,
                          "roll": self._vals[1], "pitch": self._vals[2],
                          "yaw": self._vals[3], "throttle": self._vals[4],
                          "rc": list(self._rc)}
        if name == "HB":
            return name, {"seq": int(self._vals[0])}
        if name == "CMD":
            return name, {"text": self._cmd.value.decode(errors="replace")}
        return None, None
