"""Preview the 33541 live field view on a PC, without the robot.

Serves the same page the Control Hub serves (TeamCode/src/main/assets/fieldview33541.html) and
the same data (/33541/pose, like web/FieldView.json), either from a made-up run or from a real
TeleOp log (33541_shooter_<time>.csv has x, y, heading and the drive state every loop).

    python tools/fieldview_mock.py                      made-up run (drives, stops, gets hit, comes back)
    python tools/fieldview_mock.py --replay LOG.csv     replay a TeleOp log in real time (--speed 2 = twice as fast)

Then open http://127.0.0.1:8033/33541 . Only this PC can reach it (127.0.0.1).
"""
import argparse
import bisect
import csv
import json
import math
import os
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

PAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "TeamCode", "src", "main", "assets",
                    "fieldview33541.html")
SAMPLE_S = 0.02
BUF = 4096


# ------------------------------------------------------------------ made-up run
# (time s, x in, y in, heading deg); the robot drives smoothly between them, stands still where
# two keys share a pose (the counter hit then holds that spot).
KEYS = [
    (0, 0, 0, 0), (3, 0, 0, 0),
    (8, 36, 30, 90), (14, 36, 30, 90),
    (19, 10, -24, 180), (21, -30, -30, 200), (26, -30, -30, 200),
    (31, -40, 40, 270), (36, -40, 40, 270),
    (41, 0, 0, 360), (44, 0, 0, 360),
]
# hits while standing: (time, push x, push y in, turn deg); the hold brings it back in ~1.3 s
HITS = [(10.5, 0, -9, 25), (23.0, 7, 4, -30), (33.0, 0, -12, 40)]
PERIOD = KEYS[-1][0]


def smooth(u):
    return u * u * (3 - 2 * u)


def made_up_pose(t):
    t = t % PERIOD
    for (t0, x0, y0, h0), (t1, x1, y1, h1) in zip(KEYS, KEYS[1:]):
        if t0 <= t <= t1:
            u = smooth((t - t0) / (t1 - t0)) if t1 > t0 else 1
            x, y, h = x0 + (x1 - x0) * u, y0 + (y1 - y0) * u, h0 + (h1 - h0) * u
            standing = (x0, y0, h0) == (x1, y1, h1)
            break
    hold = (x, y, h) if standing else None
    for th, dx, dy, dh in HITS:
        if th <= t < th + 2.5 and standing:
            a = t - th
            k = (1 - math.exp(-a / 0.05)) * math.exp(-a / 0.35) * (1 + 0.05 * math.sin(a * 9))   # shove, then back
            x, y, h = x + dx * k, y + dy * k, h + dh * k
    return x, y, math.radians(h), hold


class MadeUp:
    op = "33541 TeleOp (made-up run)"
    setup, field = True, False

    def __init__(self):
        self.t0 = time.monotonic()

    def now(self):
        return time.monotonic() - self.t0

    def active(self):
        return True

    def pose(self, t):
        x, y, h, hold = made_up_pose(t)
        return x, y, h, hold, "HOLDING spot" if hold else "driver"


# ------------------------------------------------------------------ replay of a TeleOp log
class Replay:
    setup, field = True, False

    def __init__(self, path, speed):
        self.op = "replay: " + os.path.basename(path)
        self.speed = speed
        self.t, self.x, self.y, self.h, self.d = [], [], [], [], []
        with open(path, newline="") as f:
            for row in csv.DictReader(f):
                try:
                    t, x, y, h = float(row["t"]), float(row["x"]), float(row["y"]), float(row["heading"])
                except (KeyError, TypeError, ValueError):
                    continue
                if any(math.isnan(v) for v in (t, x, y, h)) or (self.t and t <= self.t[-1]):
                    continue
                self.t.append(t); self.x.append(x); self.y.append(y); self.h.append(math.radians(h))
                self.d.append(row.get("drive", ""))
        if len(self.t) < 2:
            raise SystemExit("No x / y / heading rows in " + path + " (logs from before 20 Dec 2026 have none).")
        self.t0 = time.monotonic()

    def now(self):
        return min(self.t[-1], self.t[0] + (time.monotonic() - self.t0) * self.speed) - self.t[0]

    def active(self):
        return self.t[0] + self.now() < self.t[-1]

    def pose(self, t):
        i = max(0, min(len(self.t) - 1, bisect.bisect_right(self.t, self.t[0] + t) - 1))
        d = self.d[i]
        return self.x[i], self.y[i], self.h[i], None, d


def make_json(src, run, since):
    now = src.now()
    seq = int(now / SAMPLE_S) + 1
    oldest = max(0, seq - BUF)
    start = since if (run == 1 and oldest <= since <= seq) else oldest
    pts = []
    for k in range(start, seq):
        x, y, h, _, _ = src.pose(k * SAMPLE_S)
        pts += [round(k * SAMPLE_S, 3), round(x, 2), round(y, 2), round(h, 3)]
    x, y, h, hold, state = src.pose(now)
    x1, y1, h1, _, _ = src.pose(max(0, now - 0.05))
    return {
        "run": 1, "seq": seq, "from": start, "active": src.active(), "op": src.op,
        "age": 0.01 if src.active() else 5.0, "loop": 9.3,
        "pos": True, "hdg": True, "setup": src.setup, "field": src.field,
        "x": round(x, 2), "y": round(y, 2), "h": round(h, 4),
        "v": round(math.hypot(x - x1, y - y1) / 0.05, 1), "w": round((h - h1) / 0.05, 3),
        "state": state if not hold else "HOLDING spot (%.1f in off)" % math.hypot(x - hold[0], y - hold[1]),
        "hold": [round(hold[0], 2), round(hold[1], 2)] if hold else None,
        "hh": round(math.radians(hold[2]), 4) if hold else (round(h, 4) if state == "holding heading" else None),
        "pts": pts,
    }


def path_info(text, start):
    """Like FieldView.json, but roughly (straight between the points): control/PathPlan.java does the real one."""
    if not start:
        return {"text": text}
    speed, *points = text.split(";")
    way, at, stops = 0, (start["x"], start["y"]), speed.endswith("s")
    speed = speed.rstrip("s")
    for p in points:
        f = p.split(",")
        stops += "s" in f[3]
        to = float(f[0]), float(f[1])
        way += math.dist(at, to)
        at = to
    return {"text": text, "in": round(way), "s": round(0.6 + way / (0.6 * float(speed)) + 1.9 * stops, 1), "warn": ""}


def serve(src, port):
    class Handler(BaseHTTPRequestHandler):
        start = None
        start_saved = False
        path = None

        def do_POST(self):
            u = urlparse(self.path)
            if u.path == "/33541/path" and self.headers.get("X-33541-Start") == "1":
                points = parse_qs(u.query).get("points", [""])[0]
                Handler.path = None if points == "clear" else points
                self.send_response(204)
                self.end_headers()
                return
            if u.path != "/33541/start" or self.headers.get("X-33541-Start") != "1":
                self.send_error(403)
                return
            q = parse_qs(u.query)
            point = q.get("point", [""])[0]
            pose = None
            if point != "clear":
                try:
                    x, y, h = map(int, point.split(","))
                    if abs(x) > 72 or abs(y) > 72 or not 0 <= h < 360:
                        raise ValueError()
                    pose = dict(x=x, y=y, h=h)
                except ValueError:
                    self.send_error(400)
                    return
            if q.get("legacy") != ["1"] or not Handler.start_saved:
                Handler.start, Handler.start_saved = pose, True
            self.send_response(204)
            self.end_headers()

        def do_GET(self):
            u = urlparse(self.path)
            if u.path in ("/33541", "/33541/"):
                with open(PAGE, "rb") as f:
                    body, kind = f.read(), "text/html; charset=utf-8"
            elif u.path == "/33541/pose":
                q = parse_qs(u.query)
                run = int(q.get("run", ["-1"])[0])
                since = int(q.get("since", ["0"])[0])
                data = make_json(src, run, since)
                data["start"] = Handler.start
                if Handler.path:
                    data["path"] = path_info(Handler.path, Handler.start)
                body, kind = json.dumps(data).encode(), "application/json"
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", kind)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *a):
            pass

    print("33541 field view preview: http://127.0.0.1:%d/33541  (Ctrl+C to stop)" % port)
    ThreadingHTTPServer(("127.0.0.1", port), Handler).serve_forever()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--replay", help="a 33541_shooter_<time>.csv TeleOp log")
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed (2 = twice as fast)")
    ap.add_argument("--port", type=int, default=8033)
    a = ap.parse_args()
    serve(Replay(a.replay, a.speed) if a.replay else MadeUp(), a.port)
