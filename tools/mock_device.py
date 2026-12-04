#!/usr/bin/env python3
"""
Mock SkateSense device for developing the web app without hardware.

Serves components/server/webpage/ and implements the /ws protocol of
components/server/skate_api.h with synthetic IMU data: start a session in the
browser, and a fake "trick" capture arrives every few seconds while ARMED.
A model test (Test tab) gets a fake classification every few seconds while
TESTING, logged to an in-memory CSV (GET /api/test_log).

    pip install "websockets>=10,<14"
    python3 tools/mock_device.py [--port 8080] [--pending]
    open http://localhost:8080/

Options for automated screenshots: --pending starts with a capture waiting for
a label; ?tab=<record|test|dataset|settings> preselects a tab and ?hold=<s> delays the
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
    "state": "IDLE", "session": False, "rider": "", "stance": "regular", "trick": "ollie", "obstacle": "flat",
    "pending": None, "calibrating": False, "storage_ok": True, "total": 0, "last_id": 0, "next_id": 1,
    "rev": 0, "dead": 0, "file_bytes": 0, "fs_total": 1769472, "fs_used": 8192,
    "thr": {"gyro_dps": 500, "acc_g": 4.0, "hold_ms": 20}, "imu": {"ok": True, "samples": 0},
    "notice": {"seq": 0, "level": "info", "msg": ""},
    "test": {"model_ok": True, "rider": "", "stance": "regular", "expected": "", "n": 0, "n_expected": 0,
             "n_correct": 0, "log_rows": 0, "log_bytes": 0,
             "gate": {"acc_g": 8.0, "gyro_dps": 600}, "rejected": 0,
             "ram_n": 0, "ram_max": 150, "unsaved": 0, "dropped": 0},
}
MODEL = {"ok": True, "name": "Impo1.0", "version": 1, "threshold": 0.6, "gate_max": {"acc_g": 16, "gyro_dps": 2000},
         "labels": ["hospitalflip", "impossible", "kickflip", "ollie", "varial_kickflip"]}
test_results = []     # results in RAM, oldest first (max 150)
test_capture = None   # {"id", "d"}
test_log = []         # CSV rows
test_next_id = 1
samples = []          # [id, trick, quality, rider, t_unix_ms, peak_gyro, peak_acc, obstacle, stance]
capture = None        # list of [6] rows (full 500)
capture_seq = 0
clients = set()
t0 = time.time()


def notice(msg, level="info"):
    state["notice"] = {"seq": state["notice"]["seq"] + 1, "level": level, "msg": msg}


def synth(t, trick=False, rock=None):
    """One sample: gravity on Z + noise; a 'trick' is a kickflip (one full roll
    around X while airborne) between a pop and a landing impact. rock = wall
    clock time: the idle board slowly rocks around X (for the 3D view)."""
    ax, ay, az = random.gauss(0, 0.03), random.gauss(0, 0.03), 1 + random.gauss(0, 0.03)
    gx, gy, gz = (random.gauss(0, 3) for _ in range(3))
    if rock is not None:
        phi = 0.3 * math.sin(0.6 * rock)
        gx += math.degrees(0.3 * 0.6 * math.cos(0.6 * rock))
        ay, az = ay + math.sin(phi), az - 1 + math.cos(phi)
    if trick:
        if -0.06 <= t < 0:
            az += 4 * math.sin(math.pi * (t + 0.06) / 0.06)          # pop
            gy += 600 * math.sin(2 * math.pi * (t + 0.06) / 0.06)
        if 0 <= t < 0.4:                                              # airborne: ~0 g, 360 deg roll
            ax, ay, az = random.gauss(0, 0.05), random.gauss(0, 0.05), random.gauss(0.1, 0.05)
            gx += 360 * math.pi / (2 * 0.4) * math.sin(math.pi * t / 0.4)
            gz += 150 * math.sin(2 * math.pi * t / 0.4)
        if 0.4 <= t < 0.47:
            az += 6 * math.exp(-(t - 0.4) * 40)                      # landing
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


def make_test_result():
    global test_capture, test_next_id
    tst = state["test"]
    acc, gyro = round(random.uniform(2, 16), 1), random.randint(200, 1800)
    if acc < tst["gate"]["acc_g"] or gyro < tst["gate"]["gyro_dps"]:
        tst["rejected"] += 1
        tst["last_reject"] = {"seq": test_next_id * 100, "acc_g": acc, "gyro_dps": gyro}
        return False
    rows = [synth(i / 200 - 1.0, trick=True) for i in range(500)]
    labels = MODEL["labels"]
    exp = state["test"]["expected"]
    weights = [random.random() ** 3 for _ in labels]
    weights[labels.index(exp) if exp and random.random() < 0.7 else random.randrange(len(labels))] += 2
    total = sum(weights)
    p = [round(w / total, 3) for w in weights]
    top = max(range(len(p)), key=lambda i: p[i])
    up = int((time.time() - t0) * 1000)
    r = {"id": test_next_id, "cap": test_next_id, "t": int(time.time() * 1000), "up": up, "exp": exp,
         "top": labels[top], "score": p[top], "ok": p[top] >= MODEL["threshold"], "p": p,
         "gyro": gyro, "acc": acc, "trig": "gyro",
         "dsp": 18, "nn": 3, "saved": False, "rider": state["test"]["rider"], "stance": state["test"]["stance"]}
    test_next_id += 1
    test_results.append(r)
    del test_results[:-150]
    test_capture = {"t": "test_capture", "id": r["id"], "decim": 2, "trigger_index": 100, "d": rows[::2]}
    tst["n"] += 1
    if exp:
        tst["n_expected"] += 1
        tst["n_correct"] += r["top"] == exp
    sync_test_counts()
    return True


def sync_test_counts():
    tst = state["test"]
    tst.update(ram_n=len(test_results), unsaved=sum(not r["saved"] for r in test_results),
               log_rows=len(test_log), log_bytes=sum(len(x) + 1 for x in test_log))


def save_tests():
    for r in test_results:
        if not r["saved"]:
            test_log.append(f'{r["id"]},{r["t"]},,{r["up"]},{r["cap"]},Impo1.0 v1,"{r["rider"]}",{r["stance"]},{r["exp"]},'
                            f'{r["top"]},{r["score"]},{int(r["ok"])},' + ",".join(map(str, r["p"])))
            r["saved"] = True
    sync_test_counts()


def test_msg():
    return {"t": "test", "results": test_results[-30:]}   # like the firmware: the latest 30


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
    s["imu"] = {"ok": True, "samples": int((time.time() - t0) * 200), "mount": "+Z"}
    return {"t": "state", **s}


def capture_msg():
    if not capture:
        return None
    return {"t": "capture", "seq": capture_seq, "decim": 2, "trigger_index": 100, "d": capture[::2]}


HELLO = {"t": "hello", "fw": "mock", "rate": 200, "live_decim": 8, "capture_len": 500, "trigger_index": 200,
         "acc_lsb_per_g": ACC_LSB, "gyro_lsb_per_dps": GYR_LSB, "auto_skip_s": 60, "label_name_max": 23,
         "labels_max": 32, "rider_max": 31, "thr_limits": {"gyro": [50, 1900], "acc": [0.5, 14], "hold": [0, 100]}, "labels": LABELS,
         "model": MODEL}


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
    if cmd == "session_start" and state["state"] == "TESTING":
        notice("Stop the model test first", "error")
    elif cmd == "session_start":
        state.update(session=True, rider=m["rider"], trick=m["trick"], obstacle=m.get("obstacle", LABELS["obstacle"][0]),
                     stance=m.get("stance", "regular"))
        if state["state"] == "IDLE":
            state["state"] = "ARMED"
        notice(f"Session started: {m['rider']} ({state['stance']})")
    elif cmd == "session_stop":
        state.update(session=False, state="IDLE", pending=None)
        capture = None
        notice("Session stopped")
    elif cmd == "select_trick":
        state["trick"] = m["trick"]
    elif cmd == "label" and state["pending"]:
        sid = state["next_id"]
        samples.append([sid, state["trick"], m["quality"], state["rider"], int(time.time() * 1000),
                        state["pending"]["peak_gyro"], state["pending"]["peak_acc"], state["obstacle"], state["stance"]])
        state.update(next_id=sid + 1, last_id=sid, total=len(samples), rev=state["rev"] + 1,
                     state="ARMED", pending=None, file_bytes=state["file_bytes"] + 6050,
                     fs_used=state["fs_used"] + 6050)
        capture = None
        notice(f"Saved #{sid} {state['trick']} / {m['quality']}")
    elif cmd == "skip" and state["pending"]:
        state.update(state="ARMED", pending=None)
        capture = None
        notice("Capture discarded (skipped)")
    elif cmd in ("undo", "delete") and samples:
        sid = m.get("id", samples[-1][0])
        samples[:] = [s for s in samples if s[0] != sid]
        state.update(total=len(samples), last_id=samples[-1][0] if samples else 0, rev=state["rev"] + 1)
        notice(f"Deleted #{sid}")
    elif cmd == "set_thresholds":
        state["thr"] = {"gyro_dps": m["gyro_dps"], "acc_g": m["acc_g"], "hold_ms": m.get("hold_ms", 20)}
        notice("Thresholds saved")
    elif cmd == "calibrate":
        notice("Calibrated: mount +Z")
    elif cmd == "clear_all":
        samples.clear()
        state.update(total=0, last_id=0, next_id=1, rev=state["rev"] + 1, file_bytes=0, fs_used=8192)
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
    elif cmd == "test_start":
        if state["session"]:
            notice("Stop the recording session first", "error")
        else:
            tst = state["test"]
            if state["state"] != "TESTING":
                tst.update(n=0, n_expected=0, n_correct=0, rejected=0)
                tst.pop("last_reject", None)
            tst.update(rider=m.get("rider", ""), stance=m.get("stance", "regular"), expected=m.get("expected", ""))
            state["state"] = "TESTING"
            notice(f"Model test started: {tst['rider'] or '(no name)'}")
    elif cmd == "test_stop" and state["state"] == "TESTING":
        state["state"] = "IDLE"
        notice(f"Model test stopped ({state['test']['n']} results)")
    elif cmd == "test_set_gate":
        state["test"]["gate"] = {"acc_g": m["min_acc_g"], "gyro_dps": m["min_gyro_dps"]}
        notice(f"Test threshold: {m['min_acc_g']} g and {m['min_gyro_dps']} dps")
    elif cmd == "test_expect":
        state["test"]["expected"] = m.get("expected", "")
    elif cmd == "test_save":
        n = state["test"]["unsaved"]
        save_tests()
        notice(f"Saved {n} test results to flash" if n else "Nothing to save - all results are on flash")
        return "test"
    elif cmd == "test_clear":
        global test_capture
        test_results.clear()
        test_capture = None
        state["test"].update(n=0, n_expected=0, n_correct=0, rejected=0, dropped=0)
        sync_test_counts()
        notice("Test results cleared from RAM", "warn")
        return "test"
    elif cmd == "test_log_clear":
        test_log.clear()
        for r in test_results:
            r["saved"] = False
        sync_test_counts()
        notice("Test log on flash deleted (results in RAM kept)", "warn")
        return "test"
    elif cmd == "get_test":
        return "get_test"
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
            if reply == "get_test":
                await ws.send(json.dumps(test_msg()))
                if test_capture:
                    await ws.send(json.dumps(test_capture))
                continue
            if reply == "test":
                websockets.broadcast(clients, json.dumps(test_msg()))
                websockets.broadcast(clients, json.dumps(state_msg()))
                continue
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
        rows = [synth(0, rock=t + k * 0.04) for k in range(5)]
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
        elif state["state"] == "TESTING":
            armed_since = armed_since or t
            if t - armed_since > 5:
                armed_since = None
                if make_test_result():
                    websockets.broadcast(clients, json.dumps(test_msg()))
                    websockets.broadcast(clients, json.dumps(test_capture))
                websockets.broadcast(clients, json.dumps(state_msg()))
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
    if url.path == "/api/test_log":
        header = "result,t_unix_ms,time_utc,uptime_ms,capture,model,rider,stance,expected,detected,score,confident," + \
                 ",".join("p_" + n for n in MODEL["labels"])
        body = "\n".join([header] + test_log).encode() + b"\n"
        return http.HTTPStatus.OK, [("Content-Type", "text/csv")], body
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
                         700, 4.2, LABELS["obstacle"][i % 3], "goofy" if i % 5 == 0 else "regular"] for i in range(1, 13)])
        state.update(total=len(samples), last_id=12, next_id=13, rev=1, file_bytes=12 * 6050, fs_used=12 * 6050 + 8192)
        make_capture()
    async with websockets.serve(ws_handler, "0.0.0.0", args.port, process_request=process_request):
        print(f"Mock SkateSense on http://localhost:{args.port}/")
        await ticker()


if __name__ == "__main__":
    asyncio.run(main())
