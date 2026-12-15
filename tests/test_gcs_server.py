#!/usr/bin/env python3
"""The ground station hands the browser every telemetry frame, not just the
latest one: 25 Hz attitude frames must all reach the graphs (no simulator
needed)."""
import asyncio
import os
import socket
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
    fails += asyncio.run(live_video())
    for f in fails:
        print("  FAIL", f)
    print("gcs server:", "OK" if not fails else "FAILED")
    return 1 if fails else 0


def packets(codec, frame, data, t_ms=0, chunk=1400):
    """The Pi program's UDP packets (pi/vio/src/live.cpp) for one frame."""
    n = max(1, (len(data) + chunk - 1) // chunk)
    return [b"AV" + bytes([1, codec]) + frame.to_bytes(4, "little") + i.to_bytes(2, "little")
            + n.to_bytes(2, "little") + t_ms.to_bytes(4, "little") + data[i * chunk:(i + 1) * chunk]
            for i in range(n)]


async def live_video():
    """Live video from the Pi program: MJPEG over UDP (a frame with a lost
    piece is dropped and counted), H.264 over TCP (a viewer starts at a key
    frame)."""
    fails = []
    g = gcs.GroundStation()
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    g.settings.update(camera_source="pi", camera_video_port=port)
    cam = g.camera
    await cam.start()
    if not cam.status.startswith("waiting"):
        return ["camera did not listen: " + cam.status]
    jpeg = b"\xff\xd8" + bytes(range(256)) * 12 + b"\xff\xd9"
    u = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    for p in packets(2, 0, jpeg, 0):
        u.sendto(p, ("127.0.0.1", port))
    for p in packets(2, 1, jpeg, 66)[:-1]:          # frame 1 loses its last piece
        u.sendto(p, ("127.0.0.1", port))
    for p in packets(2, 2, jpeg, 133):
        u.sendto(p, ("127.0.0.1", port))
    await asyncio.sleep(0.3)
    u.close()
    if cam.frame != jpeg or cam.frame_id != 2:
        fails.append("MJPEG over UDP: frames %d" % cam.frame_id)
    if cam.vstats.lost != 1 or cam.vstats.transport != "udp" or cam.codec != "jpeg":
        fails.append("MJPEG over UDP stats: %r" % cam.vstats.info())
    # H.264 over TCP: a P frame before any key frame is not shown to a new viewer.
    q = asyncio.Queue()
    q.wants_key = True
    cam.h264_clients.add(q)
    sps_idr = b"\x00\x00\x00\x01\x67\x42\xc0\x1e" + b"\x00\x00\x00\x01\x68\xce" + b"\x00\x00\x00\x01\x65" + b"\x11" * 3000
    p_frame = b"\x00\x00\x00\x01\x41" + b"\x22" * 500
    _r, w = await asyncio.open_connection("127.0.0.1", port)
    for i, au in enumerate([p_frame, sps_idr, p_frame]):
        w.write(b"AV" + bytes([1, 1]) + i.to_bytes(4, "little") + (0).to_bytes(2, "little")
                + (1).to_bytes(2, "little") + (i * 50).to_bytes(4, "little") + len(au).to_bytes(4, "little") + au)
    await w.drain()
    await asyncio.sleep(0.3)
    w.close()
    got = [q.get_nowait() for _ in range(q.qsize())]
    if got != [sps_idr, p_frame]:
        fails.append("H.264 viewer got %d frames, first %r" % (len(got), got[0][:6] if got else None))
    if cam.codec != "h264" or cam.vstats.transport != "tcp" or len(cam._gop) != 2:
        fails.append("H.264 over TCP: codec %s transport %s gop %d" % (cam.codec, cam.vstats.transport, len(cam._gop)))
    path, err = cam.start_recording()
    if err or not path.endswith(".h264"):
        fails.append("H.264 recording: %s %s" % (path, err))
    else:
        await cam._video_frame(1, 200, p_frame)       # not written: the file starts at a key frame
        await cam._video_frame(1, 250, sps_idr)
        cam.recording["file"].flush()
        size = os.path.getsize(path)
        cam.recording["file"].close()
        cam.recording = None
        os.remove(path)
        if size != len(sps_idr):
            fails.append("H.264 recording starts at a key frame: %d bytes" % size)
    await cam.stop()
    return fails


if __name__ == "__main__":
    sys.exit(main())
