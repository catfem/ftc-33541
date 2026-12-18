"""
LIVE ADB WATCH of the per-pollen log (TeamCode tuning/PollenLog.java).

Follows the newest /sdcard/FIRST/data/33541_pollen_*.csv on the Control Hub over adb while the
robot runs, and prints every burst as it ends (each pollen's aim, real speed, how far off, its
gap, how long the supply held it, how long after the restart its hit came and how long before
the hit the supply stopped on a likely touch), every gamepad 2 report, and a running per-pollen counter
(IN / LOW / HIGH and the speeds that went IN). A new OpMode run (a new file) is picked up by
itself. Ctrl+C to stop.

    python tools/live_watch.py                 follow the hub live (USB or adb connect)
    python tools/live_watch.py --file X.csv    the same for a pulled file, then exit

adb: $ADB, else the Android SDK's platform-tools, else adb on the PATH.
"""
import os
import queue
import shutil
import subprocess
import sys
import threading
import time

DIR = "/sdcard/FIRST/data"
N = 4


def find_adb():
    cands = [os.environ.get("ADB", "")]
    home = os.environ.get("LOCALAPPDATA", "")
    if home:
        cands.append(os.path.join(home, "Android", "Sdk", "platform-tools", "adb.exe"))
    cands.append(os.path.expanduser("~/Library/Android/sdk/platform-tools/adb"))
    cands.append(os.path.expanduser("~/Android/Sdk/platform-tools/adb"))
    for c in cands:
        if c and os.path.isfile(c):
            return c
    return shutil.which("adb") or "adb"


def fnum(s):
    try:
        v = float(s)
        return None if v != v else v
    except ValueError:
        return None


class Watch:
    def __init__(self):
        self.bursts = {}       # burst -> {pollen: row}
        self.reports = {}      # burst -> {pollen: result}
        self.shown = set()
        self.leads = []
        self.ins = [[] for _ in range(N)]
        self.cnt = [{"IN": 0, "LOW": 0, "HIGH": 0, "MISS": 0} for _ in range(N)]

    def row(self, line):
        p = line.strip().split(",")
        if len(p) < 13 or p[0] == "t":
            return
        kind, b = p[1], int(p[2]) if p[2] else 0
        if kind == "POLLEN":
            k = int(p[3])
            self.bursts.setdefault(b, {})[k] = dict(aim=fnum(p[4]), trim=fnum(p[5]), exit=fnum(p[6]),
                                                     gap=fnum(p[7]), wait=fnum(p[8]), lead=fnum(p[9]),
                                                     volts=fnum(p[10]), target=fnum(p[11]),
                                                     early=fnum(p[13]) if len(p) > 13 else None)
            if len(self.bursts[b]) == N and b not in self.shown:
                self.shown.add(b)
                self.show_burst(b)
        elif kind == "REPORT":
            k, res = int(p[3]), p[12]
            rep = self.reports.setdefault(b, {})
            old = rep.get(k)
            if old in self.cnt[k - 1]:
                self.cnt[k - 1][old] -= 1
                ex = self.bursts.get(b, {}).get(k, {}).get("exit")
                if old == "IN" and ex is not None and ex in self.ins[k - 1]:
                    self.ins[k - 1].remove(ex)
            rep[k] = res
            if res in self.cnt[k - 1]:
                self.cnt[k - 1][res] += 1
                ex = self.bursts.get(b, {}).get(k, {}).get("exit")
                if res == "IN" and ex is not None:
                    self.ins[k - 1].append(ex)
            if k == N:
                self.show_report(b)
        elif kind == "UNDO":
            for k, res in self.reports.pop(b, {}).items():
                if res in self.cnt[k - 1]:
                    self.cnt[k - 1][res] -= 1
                ex = self.bursts.get(b, {}).get(k, {}).get("exit")
                if res == "IN" and ex is not None and ex in self.ins[k - 1]:
                    self.ins[k - 1].remove(ex)
            print(f"  burst {b}: report UNDONE")
            self.show_counter()

    def show_burst(self, b):
        rows = self.bursts[b]
        r1 = rows[1]
        print(f"\nBURST {b}  ({r1['volts'] or 0:.2f} V, target {r1['target'] or 0:.0f})")
        print("  pollen   aim  trim  speed   off   gap  wait  lead  early")
        for k in range(1, N + 1):
            r = rows[k]
            off = None if r["exit"] is None or r["aim"] is None else r["exit"] - r["aim"]
            print("    %d   %5s %5s  %5s %5s %5s %5s %5s  %5s" % (
                k, fmt(r["aim"]), fmt(r["trim"], "+"), fmt(r["exit"]), fmt(off, "+"),
                fmt(r["gap"]), fmt(r["wait"]), fmt(r["lead"]), fmt(r["early"])))
            if r["lead"] is not None:
                self.leads.append(r["lead"])
        if self.leads:
            ls = sorted(self.leads)
            print(f"  supply restart -> hit seen: median {ls[len(ls) // 2]:.0f} ms over {len(ls)} pollen"
                  f" (POLLEN_LEAD_S ~ {(ls[len(ls) // 2] - 40) / 1000:.3f} s)")

    def show_report(self, b):
        rep = self.reports.get(b, {})
        print(f"  burst {b} report: " + "  ".join(f"{k}:{rep.get(k, '?')}" for k in range(1, N + 1))
              + f"   ({sum(1 for v in rep.values() if v == 'IN')}/4 IN)")
        self.show_counter()

    def show_counter(self):
        print("  COUNTER  pollen  IN LOW HIGH  speeds that went IN")
        for k in range(N):
            c, ins = self.cnt[k], self.ins[k]
            rng = f"{min(ins):.0f}-{max(ins):.0f} (avg {sum(ins) / len(ins):.0f})" if ins else "-"
            print(f"             {k + 1}    {c['IN']:3d} {c['LOW']:3d} {c['HIGH']:4d}  {rng}")
        sys.stdout.flush()


def fmt(v, sign=""):
    if v is None:
        return "--"
    return f"{v:+.0f}" if sign else f"{v:.0f}"


def newest(adb):
    out = subprocess.run([adb, "shell", f"ls -t {DIR}/33541_pollen_*.csv 2>/dev/null | head -1"],
                         capture_output=True, text=True).stdout.strip()
    return out or None


def follow(adb):
    w, cur, proc = Watch(), None, None
    q = queue.Queue()
    print("Watching the hub's per-pollen log (Ctrl+C to stop)...")
    while True:
        f = newest(adb)
        if f and f != cur:
            if proc:
                proc.kill()
            cur, w = f, Watch()
            print(f"\n=== {os.path.basename(f)} ===")
            proc = subprocess.Popen([adb, "shell", f"tail -n +1 -f {f}"], stdout=subprocess.PIPE,
                                    stderr=subprocess.DEVNULL, text=True, bufsize=1)
            threading.Thread(target=lambda p=proc: [q.put((p, ln)) for ln in p.stdout], daemon=True).start()
        elif not f and cur is None:
            print("  no 33541_pollen_*.csv on the hub yet (run the new TeleOp); waiting...", end="\r")
        end = time.time() + 2
        while time.time() < end:
            try:
                p, ln = q.get(timeout=0.2)
                if p is proc:
                    w.row(ln)
            except queue.Empty:
                pass


def main():
    if "--file" in sys.argv:
        w = Watch()
        with open(sys.argv[sys.argv.index("--file") + 1]) as f:
            for ln in f:
                w.row(ln)
        w.show_counter()
        return
    try:
        follow(find_adb())
    except KeyboardInterrupt:
        print("\nstopped")


if __name__ == "__main__":
    main()
