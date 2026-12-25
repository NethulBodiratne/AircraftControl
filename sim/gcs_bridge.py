"""Connects the simulator to the ground station over UDP.

The simulated aircraft behaves like the real one on the link: it streams the
same telemetry frames (encoded by the firmware's own link/telemetry.cpp
through the C API) and accepts the same ground-station frames (heartbeat,
manual sticks, console commands).

    python3 sim/sil.py --gcs                 # then: python3 ground/gcs.py --link udp

Ports: the ground station listens on UDP 14560, the simulator on 14561.
"""
import re
import socket
import time

from fcsil import MISSIONS, PHASES, TelemetryCodec

# Same intervals as the firmware's USB profile (link/telemetry.cpp), seconds.
INTERVALS = {"SYS": 0.25, "ATT": 0.04, "ALT": 0.1, "OUT": 0.1, "IMU": 0.04,
             "RC": 0.2, "SEN": 0.5, "CAL": 0.5, "NAV": 0.2, "LNK": 0.5, "RDY": 0.25}
LINK_TIMEOUT_S = 1.0     # matches kGcsLinkTimeoutMs
MAN_TIMEOUT_S = 0.5      # matches kGcsManTimeoutMs


class GcsBridge:
    def __init__(self, core, host="127.0.0.1", gcs_port=14560, listen_port=14561):
        self.core = core
        self.codec = TelemetryCodec(core)
        self.dest = (host, gcs_port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", listen_port))
        self.sock.setblocking(False)
        self.next_send = {k: 0.0 for k in INTERVALS}
        self.arm_request = False
        self.waiting = False
        self.mission = MISSIONS["none"]
        self.last_rx = None
        self.last_man = None
        self.man = None
        self.seen_ids = []
        self.manual_seen = False
        self.manual_active = False
        self.peer = None
        self._buf = b""

    # ---- uplink -----------------------------------------------------------
    def _send(self, data):
        if not data:
            return
        try:
            self.sock.sendto(data, self.peer or self.dest)
        except OSError:
            pass

    def console(self, text):
        self._send((text + "\r\n").encode())

    def poll(self, t):
        while True:
            try:
                data, addr = self.sock.recvfrom(2048)
            except (BlockingIOError, InterruptedError):
                break
            except OSError:
                break
            self.peer = (addr[0], self.dest[1])
            for raw in data.split(b"\n"):
                raw = raw.strip()
                if raw:
                    self._line(raw, t)

    def _line(self, raw, t):
        if not raw.startswith(b"$"):
            self.command(raw.decode(errors="replace").strip())
            return
        kind, data = self.codec.parse(raw)
        if kind is None:
            return
        self.last_rx = t
        if kind == "MAN":
            self.man = data
            self.last_man = t
            if data["enable"]:
                self.manual_seen = True
        elif kind == "CMD":
            # "#17 arm yes": id for retries; a repeated id is only re-acknowledged
            text, cid = data["text"], None
            m = re.match(r"#(\d+)\s+(.*)", text)
            if m:
                cid, text = int(m.group(1)), m.group(2)
            if cid is None or cid not in self.seen_ids:
                if cid is not None:
                    self.seen_ids = (self.seen_ids + [cid])[-16:]
                self.command(text)
                self._send(self.codec.ack(data["text"], True, "done"))
            else:
                self._send(self.codec.ack(data["text"], True, "repeat"))

    def command(self, text):
        """The subset of the firmware console that makes sense in the sim."""
        parts = text.split()
        if not parts:
            return
        cmd, args = parts[0], parts[1:]
        core = self.core
        armed = bool(core.out.armed)
        if cmd == "arm":
            if args[:1] == ["yes"]:
                self.arm_request = True
                self.console("arm requested - PROPELLER WILL SPIN after the countdown")
            elif args[:1] == ["override"]:
                self.console("arm override: countdown starts" if core.arm_override()
                             else "arm override refused: not waiting")
            else:
                self.console("type 'arm yes' to confirm")
        elif cmd == "disarm":
            self.arm_request = False
            core.request_disarm(False)
        elif cmd == "mission" and args:
            try:
                m = int(args[0])
            except ValueError:
                m = -1
            if armed or not 0 <= m < len(MISSIONS):
                self.console("refused")
            else:
                self.mission = m
                self.console(f"mission {m}")
        elif cmd == "calib":
            core.request_calibration()
        elif cmd == "status":
            st = core.status
            self.console(f"board SIMULATOR  phase {PHASES[st.phase]}  armed "
                         f"{core.out.armed}  mission {self.mission}  "
                         f"calibrated {st.calibrated}")
        elif cmd == "params":
            for name in core.param_names():
                self.console(f"{name} = {core.get_param(name):.4f}   # "
                             f"{core.param_description(name)}")
        elif cmd == "get" and args:
            try:
                self.console(f"{args[0]} = {core.get_param(args[0]):.4f}")
            except KeyError:
                self.console("unknown parameter")
        elif cmd == "set" and len(args) >= 2:
            if armed:
                self.console("refused while armed")
            else:
                try:
                    core.set_param(args[0], float(args[1]))
                    self.console("ok (simulator only)")
                except (KeyError, ValueError) as exc:
                    self.console(f"rejected: {exc}")
        elif cmd == "glide":
            self.console("gliding down" if core.request_glide() else "glide refused (not flying)")
        elif cmd == "return":
            bad = core.request_return()
            self.console("return refused: " + bad if bad else "returning to land")
        elif cmd in ("plan", "nofly"):
            bad = core.plan_command(cmd, args)
            self.console(f"{cmd} refused: {bad}" if bad else f"{cmd} ok")
        elif cmd == "runway":
            self.console("runway ok" if core.runway(*args) else "use: runway here | runway DN DE HDG [ok]")
        elif cmd == "avoid" and args:
            k = {"climb": 1, "left": 2, "right": 3}.get(args[0], 0)
            self.console("avoid ok" if core.request_avoid(k) else "avoid refused")
        elif cmd in ("prepare", "pi"):
            self.console("ok, the simulated Pi is always on")
        elif cmd == "aszero":
            self.console("airspeed zeroed")
        elif cmd in ("tlm", "help", "?", "save", "sensors", "servotest", "wifi"):
            self.console(f"{cmd}: not needed in the simulator")
        else:
            self.console("unknown command - type help")

    # ---- per control step -------------------------------------------------
    def apply(self, frame, t, rc_scripted):
        """Fills the frame's arm/mission/RC fields like app.cpp does."""
        frame.mission_select = self.mission
        frame.arm_request = 1 if self.arm_request else 0
        self.manual_active = False
        if rc_scripted or not self.manual_seen:
            if not rc_scripted:
                frame.rc_ok = 0
            return
        link_alive = self.last_rx is not None and t - self.last_rx < LINK_TIMEOUT_S
        if link_alive and self.man:
            man_fresh = self.last_man is not None and t - self.last_man < MAN_TIMEOUT_S
            rc = list(self.man["rc"])
            if not man_fresh:
                rc[4] = 1000  # mode switch back to AUTO
            for i in range(6):
                frame.rc_us[i] = rc[i]
            frame.rc_ok = 1
            self.manual_active = rc[4] >= 1700
        else:
            frame.rc_ok = 0

    def after_step(self, t, frame, out, was_armed):
        # The console arm request is cleared once a flight ends (as in app.cpp).
        if was_armed and not out.armed:
            self.arm_request = False
        # Nor does a refused or cancelled attempt stay pending.
        phase = PHASES[self.core.status.phase]
        if self.waiting and phase == "DISARM" and not out.armed:
            self.arm_request = False
        self.waiting = phase == "WAITRDY"
        for name, interval in INTERVALS.items():
            if t >= self.next_send[name]:
                self.next_send[name] = t + interval
                self._send(self.codec.frame(name, frame, out, self.manual_active))

    def event(self, t, level, text):
        self._send(self.codec.event(t, level, text))

    def close(self):
        self.sock.close()


def wait_realtime(t, wall0):
    lag = t - (time.time() - wall0)
    if lag > 0:
        time.sleep(lag)
