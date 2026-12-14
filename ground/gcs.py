#!/usr/bin/env python3
"""AircraftControl ground station.

Talks to the flight controller (USB serial, a telemetry radio, or Wi-Fi/UDP)
and to the simulator, and serves the ground-control screen to your browser.

    pip install -r ground/requirements.txt
    python3 ground/gcs.py                       # then pick a link in the browser
    python3 ground/gcs.py --link serial:/dev/ttyUSB0@57600
    python3 ground/gcs.py --link serial:COM5    # Windows, USB cable (115200)
    python3 ground/gcs.py --link udp            # simulator: sim/sil.py --gcs
    python3 ground/gcs.py --link replay:ground/logs/flight_20261208_101500.tlm
    python3 ground/gcs.py --export-csv ground/logs/flight_....tlm

Open http://localhost:8080 (it opens automatically). The screen also has a
built-in demo mode that needs no aircraft at all.

Everything received is logged to ground/logs/*.tlm (replayable); photos and
videos go to ground/media/.
"""
import argparse
import asyncio
import csv
import json
import math
import os
import re
import shutil
import sys
import threading
import time
import webbrowser

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import protocol  # noqa: E402

try:
    from aiohttp import ClientSession, ClientTimeout, WSMsgType, web
except ImportError:  # pragma: no cover
    sys.exit("aiohttp is missing: pip install -r ground/requirements.txt")

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # pragma: no cover - serial links are then unavailable
    serial = None

WEB_DIR = os.path.join(HERE, "web")
LOG_DIR = os.path.join(HERE, "logs")
MEDIA_DIR = os.path.join(HERE, "media")
SETTINGS_PATH = os.path.join(HERE, "settings.json")

DEFAULT_SETTINGS = {
    "battery_cells": 3,
    "battery_mah": 1000,
    "warn_cell_v": 3.50,       # low-battery warning per cell (under load)
    "crit_cell_v": 3.30,       # critical: land now
    "motor_kv": 1000,          # for the estimated RPM/thrust (no RPM sensor yet)
    "prop_diameter_in": 9.0,
    "prop_pitch_in": 4.5,
    "camera_stream_url": "",   # e.g. http://192.168.4.1:81/stream (ESP32-CAM)
    "camera_snapshot_url": "", # e.g. http://192.168.4.1/capture
    "speech": True,
    # cockpit-style warnings (ground/web/static/warnings.js)
    "stall_speed": 8.2,        # m/s wings level - from the weight & balance calculator
    "vne": 25.0,
    "bank_limit": 45.0,
    "g_limit": 3.0,
    "max_alt_m": 120.0,
    "sink_limit": 3.0,
    "callouts": True,
}

UDP_LISTEN_PORT = 14560    # ground station listens here
UDP_AIRCRAFT_PORT = 14561  # simulator / Wi-Fi aircraft listens here
CMD_RETRY_S = 0.8          # re-send a command if no ACK within this time
CMD_TRIES = 4              # then give up and warn


def now_stamp():
    return time.strftime("%Y%m%d_%H%M%S")


# ===========================================================================
# Links
# ===========================================================================
class Link:
    kind = "none"

    def __init__(self, on_line, on_status):
        self.on_line = on_line          # called in the event loop with a str
        self.on_status = on_status      # called with a short status string
        self.description = ""

    async def start(self):
        pass

    async def stop(self):
        pass

    def send(self, text):
        pass


class SerialLink(Link):
    kind = "serial"

    def __init__(self, port, baud, on_line, on_status):
        super().__init__(on_line, on_status)
        self.port, self.baud = port, baud
        self.description = f"{port} @ {baud}"
        self._ser = None
        self._stop = threading.Event()
        self._thread = None
        self._loop = None
        self._lock = threading.Lock()

    async def start(self):
        if serial is None:
            raise RuntimeError("pyserial is not installed")
        self._loop = asyncio.get_running_loop()
        self._ser = serial.Serial(self.port, self.baud, timeout=0.1)
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def _reader(self):
        buf = b""
        while not self._stop.is_set():
            try:
                chunk = self._ser.read(512)
            except Exception as exc:  # unplugged
                self._loop.call_soon_threadsafe(self.on_status,
                                                f"serial error: {exc}")
                break
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("ascii", "replace")
                self._loop.call_soon_threadsafe(self.on_line, line)
            if len(buf) > 4096:
                buf = b""

    def send(self, text):
        if self._ser is None:
            return
        with self._lock:
            try:
                self._ser.write(text.encode("ascii", "replace"))
            except Exception as exc:
                self.on_status(f"serial write failed: {exc}")

    async def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        if self._ser:
            self._ser.close()
            self._ser = None


class _UdpProtocol(asyncio.DatagramProtocol):
    def __init__(self, link):
        self.link = link

    def datagram_received(self, data, addr):
        self.link.peer = addr
        for raw in data.split(b"\n"):
            if raw.strip():
                self.link.on_line(raw.decode("ascii", "replace"))


class UdpLink(Link):
    """Simulator (sim/sil.py --gcs) or an aircraft on Wi-Fi."""
    kind = "udp"

    def __init__(self, listen_port, target, on_line, on_status):
        super().__init__(on_line, on_status)
        self.listen_port = listen_port
        self.target = target  # (host, port) or None = reply to last sender
        self.peer = None
        self.transport = None
        self.description = f"UDP :{listen_port}"

    async def start(self):
        loop = asyncio.get_running_loop()
        self.transport, _ = await loop.create_datagram_endpoint(
            lambda: _UdpProtocol(self), local_addr=("0.0.0.0", self.listen_port))

    def send(self, text):
        if not self.transport:
            return
        dest = self.target
        if dest is None and self.peer is not None:
            dest = (self.peer[0], UDP_AIRCRAFT_PORT)
        if dest is None:
            dest = ("127.0.0.1", UDP_AIRCRAFT_PORT)
        self.transport.sendto(text.encode("ascii", "replace"), dest)

    async def stop(self):
        if self.transport:
            self.transport.close()
            self.transport = None


class ReplayLink(Link):
    """Plays back a ground/logs/*.tlm file at its original speed."""
    kind = "replay"

    def __init__(self, path, speed, on_line, on_status):
        super().__init__(on_line, on_status)
        self.path, self.speed = path, speed
        self.description = f"replay {os.path.basename(path)} x{speed:g}"
        self._task = None

    async def start(self):
        if not os.path.exists(self.path):
            raise FileNotFoundError(self.path)
        self._task = asyncio.create_task(self._run())

    async def _run(self):
        t0 = time.monotonic()
        with open(self.path, encoding="ascii", errors="replace") as f:
            for row in f:
                if row.startswith("#"):
                    continue
                stamp, _, line = row.partition(" ")
                if line.startswith("> "):  # our own uplink frames
                    continue
                try:
                    t = float(stamp) / self.speed
                except ValueError:
                    continue
                delay = t - (time.monotonic() - t0)
                if delay > 0:
                    await asyncio.sleep(delay)
                self.on_line(line.rstrip("\r\n"))
        self.on_status("replay finished")

    async def stop(self):
        if self._task:
            self._task.cancel()


# ===========================================================================
# Telemetry log (replayable) and CSV export
# ===========================================================================
class TelemetryLog:
    def __init__(self):
        self.f = None
        self.path = None
        self.t0 = 0.0
        self.lines = 0

    def open(self, description):
        self.close()
        os.makedirs(LOG_DIR, exist_ok=True)
        self.path = os.path.join(LOG_DIR, f"flight_{now_stamp()}.tlm")
        self.f = open(self.path, "w", encoding="ascii", errors="replace")
        self.f.write(f"# AircraftControl telemetry log, link {description}, "
                     f"started {time.ctime()}\n# format: seconds line "
                     "('> ' = sent by the ground station)\n")
        self.t0 = time.monotonic()
        self.lines = 0

    def write(self, line, uplink=False):
        if not self.f:
            return
        t = time.monotonic() - self.t0
        self.f.write(f"{t:.3f} {'> ' if uplink else ''}{line.rstrip()}\n")
        self.lines += 1
        if self.lines % 200 == 0:
            self.f.flush()

    def close(self):
        if self.f:
            self.f.close()
            self.f = None


def export_csv(path):
    """Writes one CSV per message type next to the .tlm file."""
    base = os.path.splitext(path)[0]
    writers, files = {}, []
    bad = 0
    with open(path, encoding="ascii", errors="replace") as f:
        for row in f:
            if row.startswith("#"):
                continue
            stamp, _, line = row.partition(" ")
            if line.startswith("> ") or not line.startswith("$"):
                continue
            try:
                mtype, data = protocol.parse_line(line)
            except protocol.ProtocolError:
                bad += 1
                continue
            if "raw" in data:
                continue
            if mtype not in writers:
                fh = open(f"{base}_{mtype}.csv", "w", newline="")
                files.append(fh)
                w = csv.DictWriter(fh, fieldnames=["log_s"] + list(data))
                w.writeheader()
                writers[mtype] = w
            writers[mtype].writerow({"log_s": stamp, **data})
    for fh in files:
        fh.close()
    print(f"wrote {len(files)} CSV files ({', '.join(sorted(writers))}), "
          f"{bad} damaged lines skipped")


# ===========================================================================
# Camera: one connection to the camera, shared by every browser and the
# recorder (the stock ESP32-CAM web server only allows one stream client).
# ===========================================================================
class Camera:
    def __init__(self, gcs):
        self.gcs = gcs
        self.frame = None
        self.frame_id = 0
        self.fps = 0.0
        self.status = "off"
        self.recording = None   # dict(path, file, frames, t0)
        self.photos = 0
        self._task = None
        self._cond = asyncio.Condition()
        self._fps_t = time.monotonic()
        self._fps_n = 0

    def info(self):
        rec = None
        if self.recording:
            rec = {"file": os.path.basename(self.recording["path"]),
                   "seconds": time.monotonic() - self.recording["t0"],
                   "frames": self.recording["frames"]}
        return {"status": self.status, "fps": round(self.fps, 1),
                "frame_id": self.frame_id, "recording": rec,
                "photos": self.photos,
                "ffmpeg": shutil.which("ffmpeg") is not None}

    async def start(self):
        await self.stop()
        url = self.gcs.settings.get("camera_stream_url", "")
        if not url:
            self.status = "no stream URL set (Settings)"
            return
        self.status = "connecting"
        self._task = asyncio.create_task(self._run(url))

    async def stop(self):
        if self._task:
            self._task.cancel()
            try:
                await self._task
            except (asyncio.CancelledError, Exception):
                pass
            self._task = None
        self.status = "off"

    async def _run(self, url):
        while True:
            try:
                self.status = "connecting"
                timeout = ClientTimeout(total=None, sock_connect=5, sock_read=5)
                async with ClientSession(timeout=timeout) as session:
                    async with session.get(url) as resp:
                        self.status = "streaming"
                        buf = b""
                        async for chunk in resp.content.iter_chunked(8192):
                            buf += chunk
                            # MJPEG: pull out complete JPEGs (FFD8 ... FFD9).
                            while True:
                                a = buf.find(b"\xff\xd8")
                                b = buf.find(b"\xff\xd9", a + 2) if a >= 0 else -1
                                if a < 0 or b < 0:
                                    break
                                await self._new_frame(buf[a:b + 2])
                                buf = buf[b + 2:]
                            if len(buf) > 2_000_000:
                                buf = b""
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                self.status = f"camera error: {exc.__class__.__name__}"
            await asyncio.sleep(2.0)

    async def _new_frame(self, jpeg):
        self.frame = jpeg
        self.frame_id += 1
        self._fps_n += 1
        now = time.monotonic()
        if now - self._fps_t >= 1.0:
            self.fps = self._fps_n / (now - self._fps_t)
            self._fps_n, self._fps_t = 0, now
        if self.recording:
            self.recording["file"].write(jpeg)
            self.recording["frames"] += 1
        async with self._cond:
            self._cond.notify_all()

    async def wait_frame(self, last_id):
        async with self._cond:
            await asyncio.wait_for(
                self._cond.wait_for(lambda: self.frame_id != last_id), 5.0)
        return self.frame, self.frame_id

    async def photo(self):
        os.makedirs(MEDIA_DIR, exist_ok=True)
        path = os.path.join(MEDIA_DIR, f"photo_{now_stamp()}_{self.photos}.jpg")
        data = None
        snap = self.gcs.settings.get("camera_snapshot_url", "")
        if snap:  # full-resolution still from the camera, if it offers one
            try:
                async with ClientSession(timeout=ClientTimeout(total=5)) as s:
                    async with s.get(snap) as r:
                        if r.status == 200:
                            data = await r.read()
            except Exception:
                data = None
        if data is None:
            data = self.frame
        if not data:
            return None, "no camera image available"
        with open(path, "wb") as f:
            f.write(data)
        self.photos += 1
        return path, None

    def start_recording(self):
        if self.recording:
            return None, "already recording"
        if self.status != "streaming":
            return None, "camera is not streaming"
        os.makedirs(MEDIA_DIR, exist_ok=True)
        path = os.path.join(MEDIA_DIR, f"video_{now_stamp()}.mjpeg")
        self.recording = {"path": path, "file": open(path, "wb"), "frames": 0,
                          "t0": time.monotonic()}
        return path, None

    async def stop_recording(self):
        rec, self.recording = self.recording, None
        if not rec:
            return None, "not recording"
        rec["file"].close()
        secs = max(time.monotonic() - rec["t0"], 0.1)
        fps = max(1.0, min(60.0, rec["frames"] / secs))
        ffmpeg = shutil.which("ffmpeg")
        if not ffmpeg or rec["frames"] == 0:
            return rec["path"], None  # VLC plays .mjpeg directly
        mp4 = rec["path"][:-6] + ".mp4"
        proc = await asyncio.create_subprocess_exec(
            ffmpeg, "-y", "-loglevel", "error", "-f", "mjpeg",
            "-framerate", f"{fps:.2f}", "-i", rec["path"], "-c:v", "libx264",
            "-preset", "veryfast", "-pix_fmt", "yuv420p", mp4)
        await proc.wait()
        if proc.returncode == 0:
            os.remove(rec["path"])
            return mp4, None
        return rec["path"], None


# ===========================================================================
# Ground station core
# ===========================================================================
class GroundStation:
    def __init__(self):
        self.settings = dict(DEFAULT_SETTINGS)
        self.load_settings()
        self.link = None
        self.link_status = "not connected"
        self.clients = set()
        self.latest = {}          # TYPE -> data
        # TYPE -> every frame since the last browser update. The browser's
        # graphs take all of them: sending only the latest value 20 times a
        # second dropped samples of the faster messages (ATT at 25 Hz).
        self.recent = {}
        self.rx_time = {}         # TYPE -> monotonic time
        self.rx_count = {}        # TYPE -> total
        self.rates = {}           # TYPE -> Hz (measured)
        self._rate_count = {}
        self._rate_t = time.monotonic()
        self.bad_frames = 0
        self.total_lines = 0
        self.last_rx = 0.0
        self.log = TelemetryLog()
        self.camera = Camera(self)
        self.hb_seq = 0
        self.manual = None        # latest manual input from a browser
        self.manual_t = 0.0
        self.tx_count = 0
        # commands waiting for their ACK: id -> {"text", "sent", "tries"}
        self.cmd_id = 0
        self.pending = {}

    # ---- settings -------------------------------------------------------
    def load_settings(self):
        try:
            with open(SETTINGS_PATH) as f:
                self.settings.update(json.load(f))
        except (OSError, ValueError):
            pass

    def save_settings(self):
        with open(SETTINGS_PATH, "w") as f:
            json.dump(self.settings, f, indent=2)

    # ---- link management ------------------------------------------------
    async def connect(self, spec):
        """spec: 'serial:PORT[@BAUD]', 'udp[:PORT]', 'replay:FILE[@SPEED]'."""
        await self.disconnect()
        kind, _, rest = spec.partition(":")
        if kind == "serial":
            port, _, baud = rest.partition("@")
            link = SerialLink(port, int(baud or 115200), self.on_line,
                              self.set_status)
        elif kind == "udp":
            link = UdpLink(int(rest or UDP_LISTEN_PORT), None, self.on_line,
                           self.set_status)
        elif kind == "replay":
            path, _, speed = rest.partition("@")
            link = ReplayLink(path, float(speed or 1.0), self.on_line,
                              self.set_status)
        else:
            raise ValueError(f"unknown link '{spec}'")
        await link.start()
        self.link = link
        self.latest.clear()
        self.recent = {}
        self.rx_time.clear()
        self.rx_count.clear()
        self.bad_frames = 0
        self.total_lines = 0
        self.log.open(link.description)
        self.set_status(f"connected: {link.description}")
        if kind == "serial":
            # Ask for the USB rate profile when on a USB cable (harmless on a radio).
            self.send_command("tlm usb" if link.baud >= 115200 else "tlm radio")

    async def disconnect(self):
        if self.link:
            await self.link.stop()
            self.link = None
        self.log.close()
        self.set_status("not connected")

    def set_status(self, text):
        self.link_status = text
        self.broadcast({"type": "status", "text": text})

    # ---- receive --------------------------------------------------------
    def on_line(self, line):
        self.total_lines += 1
        self.last_rx = time.monotonic()
        self.log.write(line)
        try:
            mtype, data = protocol.parse_line(line)
        except protocol.ProtocolError as exc:
            self.bad_frames += 1
            self.broadcast({"type": "bad", "text": str(exc)})
            return
        if mtype == "console":
            if line.strip():
                self.broadcast({"type": "console", "text": line.rstrip()})
            return
        self.latest[mtype] = data
        if mtype not in ("EVT", "ACK"):
            r = self.recent.setdefault(mtype, [])
            if len(r) < 64:  # no browser for a while: keep only the first second or so
                r.append(data)
        self.rx_time[mtype] = self.last_rx
        self.rx_count[mtype] = self.rx_count.get(mtype, 0) + 1
        self._rate_count[mtype] = self._rate_count.get(mtype, 0) + 1
        if mtype == "ACK":
            m = re.match(r"#(\d+)\s+(.*)", data.get("cmd", ""))
            if m:
                cid = int(m.group(1))
                if cid not in self.pending:
                    return  # a second ACK for a command already confirmed
                del self.pending[cid]
                data = dict(data, cmd=m.group(2))
        if mtype in ("EVT", "ACK"):
            self.broadcast({"type": mtype.lower(), "data": data})

    # ---- send -----------------------------------------------------------
    def send_raw(self, text):
        if not self.link:
            return False
        self.link.send(text)
        self.tx_count += 1
        if not text.startswith("$HB") and not text.startswith("$MAN"):
            self.log.write(text, uplink=True)
        return True

    def send_command(self, text):
        """Sends a command with an id; it is re-sent until the aircraft
        acknowledges it (the aircraft executes each id only once)."""
        self.cmd_id = self.cmd_id % 9999 + 1
        tagged = "#%d %s" % (self.cmd_id, text.strip())
        try:
            line = protocol.command(tagged)
        except ValueError:
            return False
        self.pending[self.cmd_id] = {"text": text, "line": line,
                                     "sent": time.monotonic(), "tries": 1}
        return self.send_raw(line)

    async def retry_task(self):
        while True:
            await asyncio.sleep(0.1)
            t = time.monotonic()
            for cid, p in list(self.pending.items()):
                if t - p["sent"] < CMD_RETRY_S:
                    continue
                if p["tries"] >= CMD_TRIES or not self.link:
                    del self.pending[cid]
                    self.broadcast({"type": "evt", "data": {
                        "t_ms": 0, "level": 2,
                        "text": "command not acknowledged: " + p["text"]}})
                    continue
                p["tries"] += 1
                p["sent"] = t
                self.send_raw(p["line"])

    # ---- periodic tasks -------------------------------------------------
    async def heartbeat_task(self):
        while True:
            await asyncio.sleep(0.5)
            if self.link:
                self.hb_seq += 1
                self.send_raw(protocol.heartbeat(self.hb_seq))

    async def manual_task(self):
        # Sticks are forwarded only while a browser keeps sending them, so a
        # frozen or closed browser tab hands control back to the autopilot.
        while True:
            await asyncio.sleep(0.05)
            m = self.manual
            if m and self.link and time.monotonic() - self.manual_t < 0.3:
                self.send_raw(protocol.manual(m["enable"], m["roll"],
                                              m["pitch"], m["yaw"],
                                              m["throttle"]))

    async def broadcast_task(self):
        while True:
            await asyncio.sleep(0.05)
            now = time.monotonic()
            if now - self._rate_t >= 2.0:
                dt = now - self._rate_t
                self.rates = {k: v / dt for k, v in self._rate_count.items()}
                self._rate_count = {}
                self._rate_t = now
            if not self.clients:
                self.recent = {}
                continue
            self.broadcast(self.snapshot(now))
            self.recent = {}

    def snapshot(self, now=None):
        now = now or time.monotonic()
        return {
            "type": "state",
            "msgs": self.latest,
            "recent": self.recent,
            "age": {k: round(now - t, 2) for k, t in self.rx_time.items()},
            "link": {
                "connected": self.link is not None,
                "kind": self.link.kind if self.link else None,
                "description": self.link.description if self.link else "",
                "status": self.link_status,
                "last_rx_age": round(now - self.last_rx, 2) if self.last_rx else None,
                "rates": {k: round(v, 1) for k, v in self.rates.items()},
                "bad_frames": self.bad_frames,
                "lines": self.total_lines,
                "tx": self.tx_count,
                "log": os.path.relpath(self.log.path, HERE) if self.log.f else None,
            },
            "camera": self.camera.info(),
        }

    @staticmethod
    def _clean(obj):
        """JSON has no NaN/Infinity: send null for 'not available'."""
        if isinstance(obj, float) and not math.isfinite(obj):
            return None
        if isinstance(obj, dict):
            return {k: GroundStation._clean(v) for k, v in obj.items()}
        if isinstance(obj, (list, tuple)):
            return [GroundStation._clean(v) for v in obj]
        return obj

    def broadcast(self, msg):
        if not self.clients:
            return
        data = json.dumps(self._clean(msg), separators=(",", ":"))
        for ws in list(self.clients):
            if ws.closed:
                self.clients.discard(ws)
                continue
            asyncio.ensure_future(self._safe_send(ws, data))

    @staticmethod
    async def _safe_send(ws, data):
        try:
            await ws.send_str(data)
        except Exception:
            pass

    # ---- browser messages ----------------------------------------------
    async def handle_client_msg(self, ws, msg):
        t = msg.get("type")
        reply = None
        if t == "cmd":
            ok = self.send_command(msg.get("text", ""))
            reply = {"type": "sent", "text": msg.get("text"), "ok": ok}
        elif t == "raw":  # typed console line, sent as-is (newline added)
            text = msg.get("text", "").rstrip("\r\n")
            ok = self.send_raw(text + "\n")
            reply = {"type": "sent", "text": text, "ok": ok}
        elif t == "manual":
            self.manual = {
                "enable": bool(msg.get("enable")),
                "roll": float(msg.get("roll", 0)),
                "pitch": float(msg.get("pitch", 0)),
                "yaw": float(msg.get("yaw", 0)),
                "throttle": float(msg.get("throttle", 0)),
            }
            self.manual_t = time.monotonic()
        elif t == "connect":
            try:
                await self.connect(msg["spec"])
            except Exception as exc:
                self.set_status(f"connect failed: {exc}")
        elif t == "disconnect":
            await self.disconnect()
        elif t == "settings":
            for k, v in msg.get("values", {}).items():
                if k in DEFAULT_SETTINGS:
                    self.settings[k] = type(DEFAULT_SETTINGS[k])(v)
            self.save_settings()
            reply = {"type": "settings", "values": self.settings}
        elif t == "camera":
            reply = await self.camera_action(msg.get("action"))
        if reply:
            await ws.send_str(json.dumps(reply))

    async def camera_action(self, action):
        cam = self.camera
        if action == "start":
            await cam.start()
            return {"type": "camera", "ok": True, "text": cam.status}
        if action == "stop":
            if cam.recording:
                await cam.stop_recording()
            await cam.stop()
            return {"type": "camera", "ok": True, "text": "camera off"}
        if action == "photo":
            path, err = await cam.photo()
            return {"type": "camera", "ok": err is None,
                    "text": err or f"saved {os.path.relpath(path, HERE)}"}
        if action == "rec_start":
            path, err = cam.start_recording()
            return {"type": "camera", "ok": err is None,
                    "text": err or f"recording {os.path.relpath(path, HERE)}"}
        if action == "rec_stop":
            path, err = await cam.stop_recording()
            return {"type": "camera", "ok": err is None,
                    "text": err or f"saved {os.path.relpath(path, HERE)}"}
        return {"type": "camera", "ok": False, "text": "unknown action"}


# ===========================================================================
# HTTP
# ===========================================================================
def static_version():
    """A short tag that changes whenever any file of the web page changes."""
    latest = 0.0
    for root, _dirs, files in os.walk(os.path.join(WEB_DIR, "static")):
        for name in files:
            latest = max(latest, os.path.getmtime(os.path.join(root, name)))
    return "%x" % int(latest)


def make_app(gcs):
    app = web.Application()

    async def index(_req):
        # Tell the page a backend is here (opened elsewhere it runs the
        # in-browser simulator instead).
        with open(os.path.join(WEB_DIR, "index.html"), encoding="utf-8") as f:
            html = f.read()
        html = html.replace("<script src=\"static/sim/fc_wasm.js\">",
                            "<script>window.GCS_BACKEND = true;</script>\n"
                            "<script src=\"static/sim/fc_wasm.js\">", 1)
        # Cache-busting: the browser re-fetches a script or style whenever
        # the files change (after a git pull), instead of showing the old one.
        html = re.sub(r'(src|href)="(static/[^"?]+)"',
                      lambda m: '%s="%s?v=%s"' % (m.group(1), m.group(2), static_version()), html)
        return web.Response(text=html, content_type="text/html",
                            headers={"Cache-Control": "no-cache"})

    async def ws_handler(req):
        ws = web.WebSocketResponse(heartbeat=10)
        await ws.prepare(req)
        gcs.clients.add(ws)
        await ws.send_str(json.dumps({"type": "hello", "settings": gcs.settings,
                                      "backend": True}))
        await ws.send_str(json.dumps(gcs._clean(gcs.snapshot())))
        try:
            async for msg in ws:
                if msg.type == WSMsgType.TEXT:
                    try:
                        await gcs.handle_client_msg(ws, json.loads(msg.data))
                    except Exception as exc:
                        await ws.send_str(json.dumps(
                            {"type": "error", "text": str(exc)}))
        finally:
            gcs.clients.discard(ws)
        return ws

    async def ports(_req):
        out = []
        if serial is not None:
            for p in serial.tools.list_ports.comports():
                out.append({"device": p.device, "description": p.description})
        logs = sorted(os.listdir(LOG_DIR)) if os.path.isdir(LOG_DIR) else []
        return web.json_response({
            "ports": out, "pyserial": serial is not None,
            "logs": [os.path.join("logs", n) for n in logs if n.endswith(".tlm")][-30:],
        })

    async def camera_stream(req):
        resp = web.StreamResponse(headers={
            "Content-Type": "multipart/x-mixed-replace; boundary=frame",
            "Cache-Control": "no-cache"})
        await resp.prepare(req)
        last = -1
        try:
            while True:
                try:
                    frame, last = await gcs.camera.wait_frame(last)
                except asyncio.TimeoutError:
                    continue
                if frame:
                    await resp.write(b"--frame\r\nContent-Type: image/jpeg\r\n"
                                     b"Content-Length: " + str(len(frame)).encode()
                                     + b"\r\n\r\n" + frame + b"\r\n")
        except (ConnectionResetError, asyncio.CancelledError):
            pass
        return resp

    app.router.add_get("/", index)
    app.router.add_get("/ws", ws_handler)
    app.router.add_get("/api/ports", ports)
    app.router.add_get("/camera/stream", camera_stream)
    app.router.add_static("/static/", os.path.join(WEB_DIR, "static"))
    return app


async def amain(args):
    gcs = GroundStation()
    app = make_app(gcs)
    runner = web.AppRunner(app)
    await runner.setup()
    site = web.TCPSite(runner, args.host, args.port)
    await site.start()
    url = f"http://localhost:{args.port}"
    print(f"AircraftControl ground station on {url}  (Ctrl+C to quit)")
    tasks = [asyncio.create_task(gcs.heartbeat_task()),
             asyncio.create_task(gcs.retry_task()),
             asyncio.create_task(gcs.manual_task()),
             asyncio.create_task(gcs.broadcast_task())]
    if args.link:
        try:
            await gcs.connect(args.link)
        except Exception as exc:
            print(f"could not open link {args.link}: {exc}")
    if not args.no_browser:
        webbrowser.open(url)
    try:
        await asyncio.Event().wait()
    finally:
        for t in tasks:
            t.cancel()
        await gcs.camera.stop()
        await gcs.disconnect()
        await runner.cleanup()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--link", help="serial:PORT[@BAUD] | udp[:PORT] | replay:FILE[@SPEED]")
    ap.add_argument("--host", default="127.0.0.1",
                    help="0.0.0.0 lets a tablet on the same network open the screen")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--export-csv", metavar="LOG.tlm",
                    help="convert a telemetry log to CSV files and exit")
    args = ap.parse_args(argv)
    if args.export_csv:
        export_csv(args.export_csv)
        return 0
    try:
        asyncio.run(amain(args))
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
