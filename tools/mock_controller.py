#!/usr/bin/env python3
"""Fake flight controller: preview the web page in a browser without the board.

Serves the real page straight out of src/flight_controller_threaded/index_html.h and
plays the controller's part: the /events stream (flight data, motors, RAM/CPU monitor,
attachments, module health, temperature, arm state), the arm/disarm/reboot buttons, the
light's mode state machine, the GPS + environment readings, the camera target, and the
throttle WebSocket with its failsafe. Everything is simulated; nothing talks to hardware.

Run it from anywhere (Python 3.8+, no packages needed):

    python3 tools/mock_controller.py
    python3 tools/mock_controller.py --att1 GROVE_AI --att2 ENVIRONMENTAL

then open http://localhost:8000 in Chrome. The page is re-read on every load, so edit
index_html.h and just refresh. Attachment types: NONE, LIGHT, GROVE_AI, PORTENTA_AI,
ENVIRONMENTAL.

Extra test hooks (not on the real controller):
    POST /mock/disarm?reason=tilted%20past%2075%20deg   -> failsafe disarm with that reason
    POST /mock/attach?att1=LIGHT&att2=NONE                -> change what is plugged in

Camera frames: on the real drone the page loads them straight from each AI module's
address (192.168.4.10 / .11). Here a small script is added to the served page so it asks
this server instead, which draws a test picture with the target in it. The firmware's
page is not changed.
"""
import argparse
import base64
import hashlib
import http.server
import json
import math
import os
import random
import re
import socketserver
import struct
import threading
import time
from urllib.parse import parse_qs, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_PAGE = os.path.join(HERE, "..", "src", "flight_controller_threaded", "index_html.h")
TYPES = ("NONE", "LIGHT", "GROVE_AI", "PORTENTA_AI", "ENVIRONMENTAL")

# Same numbers as the firmware (PWM counts at 250 Hz / 12 bit; 1 count = 0.977 us)
US_PER_COUNT = 1e6 / 250 / 4096
MIN_PWM, ARMED_IDLE_PWM, PILOT_FULL_PWM = 1138, 1178, 2048
LIGHT_STATES = 6
LIGHT_TIMEOUT_S = 6.0
PILOT_TIMEOUT_S, FS_HOLD_S, FS_DESCENT_PCT_S, FS_DISARM_S = 1.0, 2.0, 5.0, 3.0

T0 = time.time()
lock = threading.Lock()
S = {
    "armed": False,
    "att": ["LIGHT", "GROVE_AI"],
    "reboot_until": 0.0,
    # light
    "light_mode": 0, "light_last_press": 0.0, "light_first": True, "light_seq": 0,
    # throttle
    "pilot": 0.0, "pilot_at": 0.0, "pilot_src": None, "limit": 70,
    "fs_thr": 0.0, "fs_zero_since": 0.0, "link": "OK", "applied": 0.0,
    # dev mode (live PID tuning): same defaults and ranges as the firmware
    "gains": {"roll": [1.6, 1.0, 0.35], "pitch": [1.6, 1.0, 0.35], "yaw": [0.0, 0.0, 0.5]},
    "dlpf": 0.0, "trim": [0.0, 0.0], "saved": False, "saved_copy": None,
    # disarm reasons for the page
    "disarm_reason": "", "disarm_seq": 0,
}


def now():
    return time.time()


def page_html(path):
    src = open(path, encoding="utf-8").read()
    m = re.search(r'R"rawliteral\((.*)\)rawliteral"', src, re.S)
    if not m:
        raise SystemExit("Couldn't find the R\"rawliteral( ... )rawliteral\" page in " + path)
    html = m.group(1)
    hook = ('<script>/* mock_controller.py: load camera frames from this server */'
            'try{for(const k of AI_KEYS)MODULES[k].ip=location.host;}catch(e){}</script>')
    i = html.rfind("</body>")
    return (html[:i] + hook + html[i:]) if i >= 0 else html + hook


def disarm(reason):
    with lock:
        if S["armed"]:
            S["armed"] = False
            S["pilot"] = 0.0
            S["disarm_reason"] = reason
            S["disarm_seq"] += 1
            print("[mock] DISARMED:", reason)


# ---------------- light: same state machine as the firmware ----------------
def light_toggle():
    with lock:
        t = now()
        idle = t - S["light_last_press"] >= LIGHT_TIMEOUT_S
        if S["light_first"] and S["light_mode"] == 0:
            S["light_first"] = False
        S["light_mode"] = 0 if (S["light_mode"] != 0 and idle) else (S["light_mode"] + 1) % LIGHT_STATES
        S["light_last_press"] = t
        S["light_seq"] += 1
        return S["light_mode"]


# ---------------- throttle failsafe (same timings as the firmware) ----------------
def pilot_step(dt):
    with lock:
        if not S["armed"]:
            S.update(link="OK", applied=0.0)
            return
        pilot = S["pilot"]
        if S["pilot_src"] == "web":
            age = now() - S["pilot_at"]
            if age > PILOT_TIMEOUT_S:
                if S["link"] == "OK":
                    S["fs_thr"], S["fs_zero_since"] = pilot, 0.0
                    print("[mock] throttle link lost: holding %.0f %%" % (pilot * 100))
                if age > PILOT_TIMEOUT_S + FS_HOLD_S:
                    S["link"] = "DESCEND"
                    S["fs_thr"] = max(0.0, S["fs_thr"] - FS_DESCENT_PCT_S / 100 * dt)
                else:
                    S["link"] = "HOLD"
                pilot = S["fs_thr"]
                if pilot <= 0:
                    S["fs_zero_since"] = S["fs_zero_since"] or now()
                    if now() - S["fs_zero_since"] > FS_DISARM_S:
                        threading.Thread(target=disarm, args=("throttle link lost (descended to idle)",)).start()
            else:
                if S["link"] != "OK":
                    print("[mock] throttle link back")
                S["link"] = "OK"
        S["applied"] = pilot


def pilot_loop():
    last = now()
    while True:
        time.sleep(0.02)
        t = now()
        pilot_step(t - last)
        last = t


# ---------------- dev mode: live PID tuning ----------------
DEFAULT_GAINS = {"roll": [1.6, 1.0, 0.35], "pitch": [1.6, 1.0, 0.35], "yaw": [0.0, 0.0, 0.5]}


def attitude(t):
    return 1.5 * math.sin(t * 0.9), 1.0 * math.sin(t * 0.7 + 1)


def dev_json():
    t = now()
    r, p = attitude(t)
    g = S["gains"]
    i_roll = 6 * math.sin(t / 5) if S["armed"] else 0.0
    i_pitch = 3 * math.cos(t / 6) if S["armed"] else 0.0
    d = {a: dict(zip(("kp", "ki", "kd"), g[a])) for a in ("roll", "pitch", "yaw")}
    d.update(dlpf=S["dlpf"], trim={"roll": S["trim"][0], "pitch": S["trim"][1]},
             i_us={"roll": round(i_roll, 1), "pitch": round(i_pitch, 1), "yaw": 0.0},
             att={"roll": round(r - S["trim"][0], 2), "pitch": round(p - S["trim"][1], 2)},
             yawOn=False, saved=S["saved"], armed=S["armed"])
    return json.dumps(d)


def dev_num(q, k):
    if k not in q:
        return None
    try:
        return float(q[k])
    except ValueError:
        return -1.0


def dev_route(path, q):
    """Returns (code, body) like the firmware's /dev handlers."""
    if path == "/dev/pid" and "dlpf" in q:
        v = dev_num(q, "dlpf")
        if not (0 <= v <= 200):
            return 409, "D filter must be 0..200 Hz"
        S["dlpf"], S["saved"] = v, False
    if path == "/dev/pid" and "axis" in q:
        axes = {"rp": ("roll", "pitch"), "roll": ("roll",), "pitch": ("pitch",), "yaw": ("yaw",)}.get(q["axis"])
        if not axes:
            return 409, "axis must be roll, pitch, yaw or rp"
        vals = [dev_num(q, k) for k in ("kp", "ki", "kd")]
        if any(v is not None and not (0 <= v <= 20) for v in vals):
            return 409, "gains must be 0..20"
        for a in axes:
            for i, v in enumerate(vals):
                if v is not None:
                    S["gains"][a][i] = v
        S["saved"] = False
        print("[mock] tune %s -> %s" % (q["axis"], S["gains"][axes[0]]))
    if path == "/dev/level":
        if S["armed"]:
            return 409, "Disarm first"
        r, p = attitude(now())
        S["trim"], S["saved"] = [round(r, 2), round(p, 2)], False
    if path == "/dev/save":
        if S["armed"]:
            return 409, "Disarm before saving (writing flash pauses the CPU briefly)"
        S["saved_copy"], S["saved"] = json.dumps([S["gains"], S["dlpf"], S["trim"]]), True
    if path == "/dev/defaults":
        S["gains"] = json.loads(json.dumps(DEFAULT_GAINS))
        S["dlpf"], S["trim"], S["saved"], S["saved_copy"] = 0.0, [0.0, 0.0], False, None
    return 200, dev_json()


# ---------------- simulated data ----------------
def flight_line(t):
    roll = 1.5 * math.sin(t * 0.9) + random.uniform(-0.15, 0.15)
    pitch = 1.0 * math.sin(t * 0.7 + 1) + random.uniform(-0.15, 0.15)
    yaw = (t * 3) % 360 - 180
    with lock:
        armed, applied, limit = S["armed"], S["applied"], S["limit"]
    if armed:
        base = ARMED_IDLE_PWM + applied * limit / 100 * (PILOT_FULL_PWM - ARMED_IDLE_PWM)
        r, p = roll * 4, pitch * 4                       # a little attitude correction
        motors = [base + r + p, base - r + p, base + r - p, base - r - p]
    else:
        motors = [MIN_PWM] * 4
    us = [m * US_PER_COUNT for m in motors]
    return "Orientation: %.1f, %.2f, %.2f|Motors: %.0f, %.0f, %.0f, %.0f" % (yaw, roll, pitch, *us)


def monitor_report(t):
    up = int((t - T0) * 1000)
    tasks = [("flight", "RUN", 24, 1, 5120, 180), ("web", "BLK", 5, 0, 2900, 35), ("cli", "BLK", 3, 0, 2600, 2),
             ("async_tcp", "BLK", 3, -1, 6100, 12), ("wifi", "BLK", 23, 0, 3300, 20), ("IDLE0", "RDY", 0, 0, 900, 700),
             ("IDLE1", "RDY", 0, 1, 900, 640), ("ipc0", "SUS", 24, 0, 520, 0), ("ipc1", "SUS", 24, 1, 520, 0)]
    free = 151000 + int(3000 * math.sin(t / 7))
    lines = ["S,%d,2500000,2,%d,%d,0" % (up, 150 + random.randint(-15, 15), len(tasks)),
             "C,0,%d" % (110 + random.randint(-10, 10)), "C,1,%d" % (200 + random.randint(-20, 20)),
             "H,internal,327680,%d,140000,110592" % free, "H,psram,0,0,0,0"]
    lines += ["T,%s,%s,%d,%d,%d,%d" % task for task in tasks]
    return "|".join(lines)


def env_json(t):
    fix = t - T0 > 10        # GPS searches for the first 10 s
    d = {"from": "192.168.4.3", "seq": int((t - T0) / 3), "ms": int((t - T0) * 1000),
         "utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()) if fix else None,
         "fix": fix, "lat": 30.267153 + 0.00002 * math.sin(t / 20) if fix else None,
         "lon": -97.743057 + 0.00002 * math.cos(t / 20) if fix else None,
         "alt_m": 149.2 if fix else None, "speed_kmh": 0.4 if fix else None, "course_deg": 271.0 if fix else None,
         "sats": 9 if fix else 3, "hdop": 0.9 if fix else 4.2, "gps_chars": int((t - T0) * 480), "gps_bad_checksums": 0,
         "temp_c": 22.4 + 0.3 * math.sin(t / 30), "humidity_pct": 41.3, "pressure_hpa": 1009.8, "gas_kohm": 84.2,
         "iaq": 38 if t - T0 > 20 else None, "iaq_rating": "Excellent" if t - T0 > 20 else "Warming up", "error": None}
    return json.dumps(d, separators=(",", ":"))


def target(t):
    dx, dy = 70 * math.cos(t * 0.6), 45 * math.sin(t * 0.9)
    return dx, dy, 60, 44


def camera_svg(t):
    dx, dy, w, h = target(t)
    cx, cy = 160 + dx, 120 + dy
    return ('<svg xmlns="http://www.w3.org/2000/svg" width="320" height="240">'
            '<defs><linearGradient id="g" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#6d8fb3"/>'
            '<stop offset="1" stop-color="#2b3d52"/></linearGradient></defs>'
            '<rect width="320" height="240" fill="url(#g)"/><rect y="170" width="320" height="70" fill="#3d5236"/>'
            '<circle cx="%.0f" cy="%.0f" r="14" fill="#e8c39e"/><rect x="%.0f" y="%.0f" width="20" height="26" rx="6" fill="#c0392b"/>'
            '<text x="8" y="232" font-family="monospace" font-size="11" fill="#fff">MOCK CAMERA %s</text></svg>'
            % (cx, cy - 8, cx - 10, cy + 6, time.strftime("%H:%M:%S")))


def ev(name, data, i):
    return "id: %d\nevent: %s\ndata: %s\n\n" % (i, name, data)


# ---------------- HTTP / SSE / WebSocket ----------------
class Handler(http.server.BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):
        pass

    def send_body(self, code, body, ctype="text/plain"):
        b = body.encode() if isinstance(body, str) else body
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(b)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        if self.command != "HEAD":
            self.wfile.write(b)

    def rebooting(self):
        if now() < S["reboot_until"]:
            self.send_body(503, "rebooting")
            return True
        return False

    def do_HEAD(self):
        if not self.rebooting():
            self.send_body(200, "")

    def do_POST(self):
        self.route("POST")

    def do_GET(self):
        self.route("GET")

    def route(self, method):
        if self.rebooting():
            return
        u = urlparse(self.path)
        q = {k: v[0] for k, v in parse_qs(u.query).items()}
        p = u.path
        if p == "/":
            try:
                return self.send_body(200, page_html(self.server.page), "text/html; charset=utf-8")
            except SystemExit as e:
                return self.send_body(500, str(e))
        if p == "/events":
            return self.events()
        if p == "/ws":
            return self.websocket()
        if p == "/vision/img":
            return self.send_body(200, camera_svg(now()), "image/svg+xml")
        if p == "/esc/arm" and method == "POST":
            with lock:
                S.update(armed=True, pilot=0.0, pilot_src=None, link="OK")
            print("[mock] ARMED")
            return self.send_body(200, "ARMED")
        if p == "/esc/disarm":
            disarm("web")
            return self.send_body(200, "DISARMED")
        if p == "/reboot" and method == "POST":
            disarm("reboot")
            S["reboot_until"] = now() + 3
            return self.send_body(200, "Rebooting")
        if p.startswith("/acc/light/"):
            if "LIGHT" not in S["att"]:
                return self.send_body(409, "No light attached")
            if p == "/acc/light/toggle":
                return self.send_body(200, str(light_toggle()))
            if p == "/acc/light/state":
                return self.send_body(200, str(S["light_mode"]))
            if p == "/acc/light/sync":
                try:
                    m = int(q.get("mode", "-1"))
                except ValueError:
                    m = -1
                if not 0 <= m < LIGHT_STATES:
                    return self.send_body(400, "mode must be 0-5")
                with lock:
                    S["light_mode"] = m
                    S["light_seq"] += 1
                return self.send_body(200, str(m))
        if p == "/dev/pid" and method == "GET":
            return self.send_body(200, dev_json(), "application/json")
        if p in ("/dev/pid", "/dev/ireset", "/dev/level", "/dev/save", "/dev/defaults") and method == "POST":
            code, body = dev_route(p, q)
            return self.send_body(code, body, "application/json" if code == 200 else "text/plain")
        if p == "/mem":
            return self.send_body(200, "free 151232 B, lowest 140000 B, largest block 110592 B, page 76000 B")
        if p == "/mock/disarm":
            disarm(q.get("reason", "mock failsafe"))
            return self.send_body(200, "ok")
        if p == "/mock/attach":
            for i, k in enumerate(("att1", "att2")):
                if q.get(k, "").upper() in TYPES:
                    S["att"][i] = q[k].upper()
            S["light_mode"], S["light_first"] = 0, True
            return self.send_body(200, "att1: %s, att2: %s" % tuple(S["att"]))
        self.send_body(404, "not found")

    def events(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True
        last = {"status": 0.0, "env": 0.0, "ai": 0.0, "pilot": 0.0}
        seen = {"light": -1, "disarm": S["disarm_seq"], "armed": None}
        try:
            while now() >= S["reboot_until"]:
                t = now()
                i = int((t - T0) * 1000)
                out = ev("flightData", flight_line(t), i)
                att = S["att"]
                if t - last["status"] >= 2.5 or seen["armed"] != S["armed"]:
                    last["status"] = t
                    seen["armed"] = S["armed"]
                    out += ev("attachments", "att1: %s, att2: %s" % tuple(att), i)
                    out += ev("monitoringData", monitor_report(t), i)
                    out += ev("temperature", "temp: %d" % (41 + random.randint(-1, 1)), i)
                    for key, typ, ev_name in (("env", "ENVIRONMENTAL", "envHealth"), ("grove", "GROVE_AI", "groveHealth"),
                                              ("portenta", "PORTENTA_AI", "portentaHealth")):
                        state = "OK (%d ms since last)" % random.randint(200, 2500) if typ in att else "WAITING (no contact yet)"
                        out += ev(ev_name, "%s: %s" % (key, state), i)
                    out += ev("escState", "ARMED" if S["armed"] else "DISARMED", i)
                if S["disarm_seq"] != seen["disarm"]:
                    seen["disarm"] = S["disarm_seq"]
                    out += ev("disarmReason", S["disarm_reason"], i)
                if "LIGHT" in att and S["light_seq"] != seen["light"]:
                    seen["light"] = S["light_seq"]
                    out += ev("lightMode", str(S["light_mode"]), i)
                if "ENVIRONMENTAL" in att and t - last["env"] >= 3:
                    last["env"] = t
                    out += ev("envData", env_json(t), i)
                if ("GROVE_AI" in att or "PORTENTA_AI" in att) and t - last["ai"] >= 0.5:
                    last["ai"] = t
                    dx, dy, w, h = target(t)
                    out += ev("aiData", "dx: %.1f, dy: %.1f, w: %.0f, h: %.0f, conf: %d, cls: 0" % (dx, dy, w, h, random.randint(78, 93)), i)
                if S["armed"] and t - last["pilot"] >= 0.25:
                    last["pilot"] = t
                    out += ev("pilot", "thr: %.0f, link: %s, limit: %d" % (S["applied"] * 100, S["link"], S["limit"]), i)
                self.wfile.write(out.encode())
                self.wfile.flush()
                time.sleep(0.05)
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass

    def websocket(self):
        key = self.headers.get("Sec-WebSocket-Key")
        if not key:
            return self.send_body(400, "WebSocket only")
        accept = base64.b64encode(hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest()).decode()
        self.send_response(101)
        self.send_header("Upgrade", "websocket")
        self.send_header("Connection", "Upgrade")
        self.send_header("Sec-WebSocket-Accept", accept)
        self.end_headers()
        self.wfile.flush()
        self.close_connection = True
        r = self.rfile
        try:
            while True:
                head = r.read(2)
                if len(head) < 2:
                    return
                op, n = head[0] & 0x0F, head[1] & 0x7F
                if n == 126:
                    n = struct.unpack(">H", r.read(2))[0]
                elif n == 127:
                    n = struct.unpack(">Q", r.read(8))[0]
                mask = r.read(4) if head[1] & 0x80 else b"\0\0\0\0"
                data = bytes(b ^ mask[k % 4] for k, b in enumerate(r.read(n)))
                if op == 8:          # close
                    return
                if op != 1:
                    continue
                msg = data.decode(errors="replace")
                if msg == "kill":
                    disarm("Cut motors (web)")
                elif msg.startswith("t:") and S["armed"]:
                    try:
                        pct = float(msg[2:])
                    except ValueError:
                        continue
                    if 0 <= pct <= 100:
                        with lock:
                            S.update(pilot=pct / 100, pilot_at=now(), pilot_src="web")
        except (ConnectionResetError, OSError):
            return


class Server(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def main():
    ap = argparse.ArgumentParser(description="Fake flight controller for previewing the web page.")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--page", default=DEFAULT_PAGE, help="path to index_html.h")
    ap.add_argument("--att1", default="LIGHT", type=str.upper, choices=TYPES)
    ap.add_argument("--att2", default="GROVE_AI", type=str.upper, choices=TYPES)
    a = ap.parse_args()
    S["att"] = [a.att1, a.att2]
    page_html(a.page)        # fail early if the page can't be found
    threading.Thread(target=pilot_loop, daemon=True).start()
    srv = Server(("127.0.0.1", a.port), Handler)
    srv.page = a.page
    print("Mock controller: http://localhost:%d  (port 1: %s, port 2: %s)" % (a.port, a.att1, a.att2))
    print("Page: %s  (re-read on every load)  Ctrl+C to stop" % os.path.abspath(a.page))
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
