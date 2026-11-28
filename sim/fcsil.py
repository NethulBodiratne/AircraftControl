"""ctypes binding to the flight core (sim/native/lib/libfcsil.so).

The structs below MUST match firmware/AircraftControl/src/core/fc_types.h.
fc_struct_sizes() is checked at load time so a mismatch fails loudly.
"""
import ctypes
import os
import sys

FC_RC_CHANNELS = 6

PHASES = ["BOOT", "CALIB", "DISARM", "ARMING", "TAXI", "TOROLL", "CLIMB",
          "CRUISE", "ORBIT", "APPRCH", "FLARE", "ROLLOUT", "RECOVER", "EMLAND",
          "GLIDEFS", "MANUAL", "LANDED"]
PHASE = {name: i for i, name in enumerate(PHASES)}

MISSIONS = {"none": 0, "calibrate": 1, "taxi": 2, "circuit": 3, "orbit": 4}

FAULT_BITS = ["IMU", "BARO", "RANGE", "AIRSPEED", "BATT_LOW", "BATT_CRIT",
              "RC_LOST", "UPSET", "TAKEOFF_ABORT", "FLIGHT_TIME", "CONFIG",
              "NOT_LEVEL"]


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
        ("diff_pressure_pa", ctypes.c_float),
        ("airspeed_ok", ctypes.c_uint8),
        ("airspeed_new", ctypes.c_uint8),
        ("battery_v", ctypes.c_float),
        ("battery_ok", ctypes.c_uint8),
        ("rc_us", ctypes.c_uint16 * FC_RC_CHANNELS),
        ("rc_ok", ctypes.c_uint8),
        ("mission_select", ctypes.c_uint8),
        ("arm_request", ctypes.c_uint8),
        ("_pad", ctypes.c_uint8 * 2),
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
        ("_pad", ctypes.c_uint8 * 3),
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
        lib.fc_step.argtypes = [ctypes.c_void_p, ctypes.POINTER(SensorFrame),
                                ctypes.c_uint32, ctypes.POINTER(Outputs),
                                ctypes.POINTER(Status)]
        lib.fc_poll_event.argtypes = [ctypes.c_void_p, ctypes.c_char_p,
                                      ctypes.c_int]
        lib.fc_request_calibration.argtypes = [ctypes.c_void_p]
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

    def step(self, frame, now_us):
        self._lib.fc_step(self._h, ctypes.byref(frame),
                          ctypes.c_uint32(int(now_us) & 0xFFFFFFFF),
                          ctypes.byref(self.out), ctypes.byref(self.status))
        return self.out, self.status

    def events(self):
        """Yield (time_s, level, text) for events since the last call."""
        while self._lib.fc_poll_event(self._h, self._buf, len(self._buf)):
            t, lvl, text = self._buf.value.decode().split("|", 2)
            yield float(t), int(lvl), text
