#!/usr/bin/env python3
"""
Mock SkateSense device for developing the web app without hardware.

Serves components/server/webpage/ and implements the /ws protocol of
components/server/skate_api.h with synthetic IMU data: start a session in the
browser, and a fake "trick" capture arrives every few seconds while ARMED.

    pip install "websockets>=10,<14"
    python3 tools/mock_device.py [--port 8080] [--pending]
    open http://localhost:8080/

Options for automated screenshots: --pending starts with a capture waiting for
a label; ?tab=<record|dataset|settings> preselects a tab and ?hold=<s> delays the
page "load" event so a headless browser screenshot sees live data.
"""

import argparse
import asyncio
import http
import json
import math
import mimetypes
import random
import time
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import websockets

WEB = Path(__file__).resolve().parent.parent / "components" / "server" / "webpage"
ACC_LSB, GYR_LSB = 2048, 16.4

LABELS = {
    "trick": ["ollie", "kickflip", "pop_shove_it", "varial_kickflip", "impossible", "no_trick"],
    "quality": ["clean", "sketchy", "fail", "bail"],
    "obstacle": ["flat"],
}

state = {
    "state": "IDLE", "session": False, "rider": "", "trick": "ollie", "obstacle": "flat",
    "pending": None, "calibrating": False, "storage_ok": True, "total": 0, "last_id": 0, "next_id": 1,
    "rev": 0, "dead": 0, "unsaved": 0, "autosave": 20, "ram_max": 100, "file_bytes": 0, "fs_total": 1769472, "fs_used": 8192,
    "thr": {"gyro_dps": 500, "acc_g": 4.0, "hold_ms": 20}, "imu": {"ok": True, "samples": 0},
    "notice": {"seq": 0, "level": "info", "msg": ""},
}
samples = []          # [id, trick, quality, rider, t_unix_ms, peak_gyro, peak_acc, obstacle, unsaved]
capture = None        # list of [6] rows (full 500)
capture_seq = 0
clients = set()
t0 = time.time()


def notice(msg, level="info"):
    state["notice"] = {"seq": state["notice"]["seq"] + 1, "level": level, "msg": msg}


def synth(t, trick=False):
    """One sample: gravity on Z + noise; a 'trick' is a flip around X with impacts."""
    ax, ay, az = random.gauss(0, 0.03), random.gauss(0, 0.03), 1 + random.gauss(0, 0.03)
    gx, gy, gz = (random.gauss(0, 3) for _ in range(3))
    if trick:
        if 0 <= t < 0.4:
            gx += 900 * math.sin(math.pi * t / 0.4)
            gz += 300 * math.sin(2 * math.pi * t / 0.4)
            az += 1.5 * math.sin(math.pi * t / 0.4)
        if 0.55 <= t < 0.62:
            az += 6 * math.exp(-(t - 0.55) * 40)
    return [round(ax * ACC_LSB), round(ay * ACC_LSB), round(az * ACC_LSB),
            round(gx * GYR_LSB), round(gy * GYR_LSB), round(gz * GYR_LSB)]


def make_capture():
    global capture, capture_seq
    capture_seq += 1
    capture = [synth(i / 200 - 1.0, trick=True) for i in range(500)]
    peak_g = max(math.sqrt(sum(v * v for v in r[3:])) / GYR_LSB for r in capture)
    peak_a = max(math.sqrt(sum(v * v for v in r[:3])) / ACC_LSB for r in capture)
    state["pending"] = {"seq": capture_seq, "age_ms": 0, "auto_skip_ms": 60000,
                        "peak_gyro": round(peak_g), "peak_acc": round(peak_a, 2), "trigger": "gyro"}
    state["state"] = "PENDING_LABEL"
    state["_since"] = time.time()


def flush(why):
    n = state["unsaved"]
    for s in samples:
        if s[8]:
            s[8] = 0
            state["file_bytes"] += 6050
            state["fs_used"] += 6050
    state.update(unsaved=0, rev=state["rev"] + 1)
    notice(f"Stored {n} samples to flash ({why})")


def counts():
    c = {}
    for s in samples:
        c[(s[1], s[2])] = c.get((s[1], s[2]), 0) + 1
    return [[t, q, n] for (t, q), n in c.items()]


def state_msg():
    s = {k: v for k, v in state.items() if not k.startswith("_")}
    if state["pending"]:
        age = int((time.time() - state["_since"]) * 1000)
        s["pending"] = dict(state["pending"], age_ms=age, auto_skip_ms=max(0, 60000 - age))
    s["counts"] = counts()
    s["imu"] = {"ok": True, "samples": int((time.time() - t0) * 200)}
    return {"t": "state", **s}


def capture_msg():
    if not capture:
        return None
    return {"t": "capture", "seq": capture_seq, "decim": 4, "trigger_index": 50, "d": capture[::4]}


HELLO = {"t": "hello", "fw": "mock", "rate": 200, "live_decim": 8, "capture_len": 500, "trigger_index": 200,
         "acc_lsb_per_g": ACC_LSB, "gyro_lsb_per_dps": GYR_LSB, "auto_skip_s": 60, "label_name_max": 23,
         "labels_max": 32, "rider_max": 31, "thr_limits": {"gyro": [50, 1900], "acc": [0.5, 14], "hold": [0, 100]}, "labels": LABELS}


def info_msg():
    return {"t": "info", "fw": "mock", "build": "now", "idf": "v6.1", "chip": "ESP32 rev 3.1, 2 cores",
            "uptime_s": int(time.time() - t0), "wifi_connected": True, "sta_ip": "172.20.10.5",
            "ap_ip": "192.168.111.1", "ap_ssid": "SkateSense-Setup", "hostname": "skatesense.local",
            "heap_internal_free": 98000, "heap_internal_min": 81000, "heap_internal_largest": 61000,
            "psram_free": 4100000, "psram_total": 4192000, "fs_total": state["fs_total"],
            "fs_used": state["fs_used"], "file_bytes": state["file_bytes"],
            "imu": {"present": True, "who_am_i": "0x68", "samples": 1, "fifo_overflows": 0, "i2c_errors": 0,
                    "triggers": capture_seq, "triggers_ignored": 0, "captures": capture_seq, "capture_drops": 0,
                    "live_drops": 0, "pins": "SDA 14, SCL 25, INT 4"},
            "calib": {"valid": True, "mount": "+Z", "acc_off": [12, -30, 41], "gyro_off": [-20, 7, 3]},
            "thr": state["thr"]}


def handle_cmd(m):
    """Returns a direct reply or None; mutates the mock state like recorder_task would."""
    global capture
    cmd = m.get("cmd")
    if cmd == "session_start":
        state.update(session=True, rider=m["rider"], trick=m["trick"], obstacle=m.get("obstacle", LABELS["obstacle"][0]))
        if state["state"] == "IDLE":
            state["state"] = "ARMED"
        notice(f"Session started: {m['rider']}")
    elif cmd == "session_stop":
        state.update(session=False, state="IDLE", pending=None)
        capture = None
        notice("Session stopped")
        flush("session end")
    elif cmd == "select_trick":
        state["trick"] = m["trick"]
    elif cmd == "label" and state["pending"]:
        sid = state["next_id"]
        samples.append([sid, state["trick"], m["quality"], state["rider"], int(time.time() * 1000),
                        state["pending"]["peak_gyro"], state["pending"]["peak_acc"], state["obstacle"], 1])
        state["unsaved"] += 1
        state.update(next_id=sid + 1, last_id=sid, total=len(samples), rev=state["rev"] + 1,
                     state="ARMED", pending=None, file_bytes=state["file_bytes"] + 6050,
                     fs_used=state["fs_used"] + 6050)
        capture = None
        notice(f"Saved #{sid} {state['trick']} / {m['quality']} ({state['unsaved']} unsaved)")
        if state["unsaved"] >= state["autosave"]:
            flush("auto-save")
    elif cmd == "skip" and state["pending"]:
        state.update(state="ARMED", pending=None)
        capture = None
        notice("Capture discarded (skipped)")
    elif cmd in ("undo", "delete") and samples:
        sid = m.get("id", samples[-1][0])
        state["unsaved"] -= sum(1 for s in samples if s[0] == sid and s[8])
        samples[:] = [s for s in samples if s[0] != sid]
        state.update(total=len(samples), last_id=samples[-1][0] if samples else 0, rev=state["rev"] + 1)
        notice(f"Deleted #{sid}")
    elif cmd == "set_thresholds":
        state["thr"] = {"gyro_dps": m["gyro_dps"], "acc_g": m["acc_g"], "hold_ms": m.get("hold_ms", 20)}
        notice("Thresholds saved")
    elif cmd == "flush":
        flush("manual") if state["unsaved"] else notice("Nothing to store - all samples are on flash")
    elif cmd == "set_autosave":
        state["autosave"] = int(m["every"])
        notice(f"Auto-save after {state['autosave']} samples")
        if state["unsaved"] >= state["autosave"]:
            flush("auto-save")
    elif cmd == "calibrate":
        notice("Calibrated: mount +Z")
    elif cmd == "clear_all":
        samples.clear()
        state.update(total=0, last_id=0, next_id=1, unsaved=0, rev=state["rev"] + 1, file_bytes=0, fs_used=8192)
        notice("Dataset cleared, ids restart at 1", "warn")
    elif cmd and cmd.startswith("label_"):
        cat, name = m.get("cat"), m.get("name")
        lst = LABELS[cat]
        if cmd == "label_add" and name not in lst:
            lst.append(name)
        elif cmd == "label_remove" and name in lst and len(lst) > 1:
            lst.remove(name)
        elif cmd == "label_reorder" and sorted(m.get("names", [])) == sorted(lst):
            lst[:] = m["names"]
        notice(f"{cmd} {cat} {name or ''}")
        return "labels"
    elif cmd == "get_samples":
        return {"t": "samples", "rev": state["rev"], "items": samples}
    elif cmd == "get_info":
        return info_msg()
    elif cmd == "get_capture":
        return capture_msg()
    elif cmd == "get_state":
        return state_msg()
    return None


async def ws_handler(ws, path=None):
    clients.add(ws)
    try:
        async for raw in ws:
            m = json.loads(raw)
            if m.get("cmd") == "hello":
                await ws.send(json.dumps(HELLO))
                await ws.send(json.dumps(state_msg()))
                if capture:
                    await ws.send(json.dumps(capture_msg()))
                continue
            reply = handle_cmd(m)
            if reply == "labels":
                websockets.broadcast(clients, json.dumps({"t": "labels", "labels": LABELS}))
                reply = None
            if reply:
                await ws.send(json.dumps(reply))
            else:
                websockets.broadcast(clients, json.dumps(state_msg()))
    finally:
        clients.discard(ws)


async def ticker():
    """Live data (5 x 25 Hz per frame), heartbeat state, and fake triggers while ARMED."""
    n = 0
    armed_since = None
    while True:
        await asyncio.sleep(0.2)
        n += 1
        t = time.time()
        rows = [synth(0) for _ in range(5)]
        if state["state"] == "ARMED":
            armed_since = armed_since or t
            phase = (t - armed_since) % 6
            if phase < 1:
                rows = [synth(phase + k * 0.04, trick=True) for k in range(5)]
            if t - armed_since > 6:
                make_capture()
                armed_since = None
                websockets.broadcast(clients, json.dumps(state_msg()))
                websockets.broadcast(clients, json.dumps(capture_msg()))
        else:
            armed_since = None
        websockets.broadcast(clients, json.dumps({"t": "live", "d": rows}))
        if n % 10 == 0:
            websockets.broadcast(clients, json.dumps(state_msg()))


async def process_request(path, headers):
    url = urlparse(path)
    if url.path == "/ws":
        return None  # WebSocket upgrade
    if url.path == "/__hold":
        await asyncio.sleep(float(parse_qs(url.query).get("s", ["3"])[0]))
        return http.HTTPStatus.OK, [("Content-Type", "image/gif")], b"GIF89a\x01\x00\x01\x00\x00\x00\x00;"
    if url.path == "/api/export":
        body = json.dumps({"version": 1, "fw": "mock", "sample_rate_hz": 200, "samples": []}).encode()
        return http.HTTPStatus.OK, [("Content-Type", "application/json")], body
    if url.path.startswith("/api/"):
        return http.HTTPStatus.OK, [("Content-Type", "application/json")], b'{"ssid":"MyPhone","password":"secret","ip":"172.20.10.5"}'
    name = "index.html" if url.path == "/" else url.path.lstrip("/")
    f = WEB / name
    if not f.is_file() or WEB not in f.resolve().parents:
        return http.HTTPStatus.NOT_FOUND, [], b"not found"
    body = f.read_bytes()
    if name == "index.html":
        q = parse_qs(url.query)
        inject = ""
        if "tab" in q:
            inject += f"<script>localStorage.setItem('ss_tab', {json.dumps(q['tab'][0])});</script>"
        if "hold" in q:
            inject += f'<img src="/__hold?s={float(q["hold"][0])}" alt="" style="display:none">'
        body = body.replace(b"</head>", inject.encode() + b"</head>")
    ctype = mimetypes.guess_type(name)[0] or "application/octet-stream"
    return http.HTTPStatus.OK, [("Content-Type", ctype), ("Cache-Control", "no-store")], body


async def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--pending", action="store_true", help="start with a session and a capture waiting for a label")
    args = ap.parse_args()
    if args.pending:
        LABELS["obstacle"] += ["pyramid", "quarter"]
        state.update(session=True, rider="Ann", trick="kickflip", obstacle="pyramid")
        samples.extend([[i, LABELS["trick"][i % 6], LABELS["quality"][i % 4], "Ann", int(time.time() * 1000) - i * 60000,
                         700, 4.2, LABELS["obstacle"][i % 3], 1 if i > 9 else 0] for i in range(1, 13)])
        state.update(total=len(samples), last_id=12, next_id=13, rev=1, file_bytes=9 * 6050, fs_used=9 * 6050 + 8192, unsaved=3)
        make_capture()
    async with websockets.serve(ws_handler, "0.0.0.0", args.port, process_request=process_request):
        print(f"Mock SkateSense on http://localhost:{args.port}/")
        await ticker()


if __name__ == "__main__":
    asyncio.run(main())
