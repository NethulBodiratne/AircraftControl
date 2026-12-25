"""Records every input the flight core gets during a simulated flight, for
tests/profile/profile_replay.cpp (which replays it with no simulator in the
loop, so it can be timed or run under a profiler).

    python3 tests/profile/record_flight.py [out.bin] [-- sil.py options]
    default: build/flight.bin, a VIO circuit (--vio --duration 120)

Record format (little endian), one record after another:
    u32 now_us, u32 n, n bytes   FcSensorFrame, then fc_step
    0xFFFFFFFF, 0, 44 bytes      push_vio: u32 t_us, f32 pos[3], vel[3], yaw, pos_sd, vel_sd, u16 features, u8 status, u8 seq
    0xFFFFFFFE, 0, 5 x i32       push_pi_health: cpu, temp, freq, lag, mode
    0xFFFFFFFD, n, name, f32     set_param
"""
import ctypes
import os
import runpy
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "sim"))
import fcsil  # noqa: E402

args = sys.argv[1:]
out_path = os.path.join(ROOT, "build", "flight.bin")
if args and args[0] != "--":
    out_path = args.pop(0)
sil_args = args[1:] if args and args[0] == "--" else ["--vio", "--duration", "120"]
os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
out = open(out_path, "wb")

core_cls = next(c for c in vars(fcsil).values() if isinstance(c, type) and hasattr(c, "push_vio"))
_step = core_cls.step


def step(self, frame, now_us):
    out.write(struct.pack("<II", int(now_us) & 0xFFFFFFFF, ctypes.sizeof(frame)))
    out.write(ctypes.string_at(ctypes.addressof(frame), ctypes.sizeof(frame)))
    return _step(self, frame, now_us)


core_cls.step = step
HEALTH = ["cpu", "temp", "freq", "lag", "mode"]


def recorder(name, fn):
    def wrap(self, *a, **k):
        if name == "push_vio":
            t_us, pos, vel, yaw, psd, vsd, feat, st, seq = a
            out.write(struct.pack("<II", 0xFFFFFFFF, 0))
            out.write(struct.pack("<I3f3f3fHBB", int(t_us) & 0xFFFFFFFF, *pos, *vel, yaw, psd, vsd,
                                  int(feat), int(st), int(seq)))
        elif name == "set_param":
            nm = a[0].encode()
            out.write(struct.pack("<II", 0xFFFFFFFD, len(nm)) + nm + struct.pack("<f", float(a[1])))
        elif name == "push_pi_health":
            v = dict(cpu=30, temp=55, freq=700, lag=50, mode=0)
            v.update(k)
            for i, key in enumerate(HEALTH[:len(a)]):
                v[key] = a[i]
            out.write(struct.pack("<II", 0xFFFFFFFE, 0) + struct.pack("<5i", *[int(v[x]) for x in HEALTH]))
        return fn(self, *a, **k)
    return wrap


for name in ("push_vio", "push_pi_health", "set_param"):
    setattr(core_cls, name, recorder(name, getattr(core_cls, name)))

sys.argv = ["sil.py"] + sil_args
try:
    runpy.run_path(os.path.join(ROOT, "sim", "sil.py"), run_name="__main__")
except SystemExit:
    pass
out.close()
print("recorded", out_path, os.path.getsize(out_path), "bytes")
