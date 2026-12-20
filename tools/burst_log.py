"""One line per burst of a 33541 shooter log: when each pollen was seen, at what speed, what the
robot aimed for, when the supply restarted, and the gamepad 2 report.

    python tools/burst_log.py 33541_shooter_20261218_150000.csv [more logs]

Pull the logs first:  adb pull /sdcard/FIRST/data/  (they are 33541_shooter_*.csv)

What to look at for the aimed burst (README-33541.md):
  - "restart -> seen": how long pollen 3 / 4 took from their supply restart to their hit. The robot
    counts on FEED_LEAD3_S / FEED_LEAD4_S plus ~30-50 ms (touch -> seen). Much longer = the
    pollen waited at the roller (harmless, slower); shorter = it came before the flywheel was there.
  - "seen" vs "aim": pollen 3 / 4 should leave within ~50 rpm of their aim.
Older logs (before 18 Dec 2026) have no supply column: no restart times then.
"""
import csv
import math
import sys


def num(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return math.nan


def bursts(path):
    # A row cut short (the OpMode stopped mid-write) or a corrupt one is skipped.
    rows = [r for r in csv.DictReader(open(path, newline="", errors="replace")) if None not in r.values()]
    reports = {}
    for r in rows:
        st = r.get("stage", "")
        if st.startswith("REPORT_burst"):
            p = st.split("_")
            reports[int(p[1][5:])] = p[2]          # the last report of a burst wins
    i = 0
    while i < len(rows):
        if rows[i].get("feeding") != "1":
            i += 1
            continue
        j = i
        while j < len(rows) and rows[j].get("feeding") == "1":
            j += 1
        t0 = num(rows[i]["t"])
        hits, aims, restarts, last, prev_supply = [], [], [], 0, None
        for k in range(i, min(len(rows), j + 40)):
            r = rows[k]
            h = int(num(r["hits"]) or 0) if not math.isnan(num(r["hits"])) else 0
            if h > last and h <= 4:
                hits.append((num(r["t"]) - t0, num(r["exit"])))
                last = h
            if k < j:
                a = num(r["aim"])
                if not aims or (not math.isnan(a) and a != aims[-1]):
                    aims.append(a)
                s = r.get("supply")
                if s is not None and s != "":
                    if prev_supply == "0" and s == "1":
                        restarts.append(num(r["t"]) - t0)
                    prev_supply = s
        yield dict(no=int(num(rows[i]["burst"]) or 0), t=t0, v=num(rows[i]["volts"]), hits=hits,
                   aims=[a for a in aims if not math.isnan(a)], restarts=restarts,
                   report=reports.get(int(num(rows[i]["burst"]) or 0), "-"))
        i = j


def main():
    for path in sys.argv[1:]:
        print(f"== {path}")
        print(" burst   V    | seen after supply start (ms) : speed | aims | supply restarts (ms) -> pollen seen after | report")
        for b in bursts(path):
            seen = "  ".join(f"{1000 * t:4.0f}:{e:4.0f}" for t, e in b["hits"])
            aims = "/".join(f"{a:.0f}" for a in b["aims"][:4]) or "-"
            lat = []
            for r in b["restarts"]:
                nxt = [t for t, _ in b["hits"] if t > r]
                lat.append(f"{1000 * r:.0f}->{1000 * (nxt[0] - r):.0f}" if nxt else f"{1000 * r:.0f}->-")
            print(f" {b['no']:4d} {b['v']:5.2f} | {seen:46s} | {aims:19s} | {' '.join(lat) or '-':24s} | {b['report']}")


if __name__ == "__main__":
    main()
