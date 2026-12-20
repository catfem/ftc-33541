"""Pollen 2-4 timing of a per-pollen burst from a 33541 shooter log: hold (hit seen -> supply
restart), restart -> touch (touch = hit seen - 45 ms), restart -> flywheel at its aim, and how long
the flywheel was already at its aim before the touch; pollen 1 -> 4 for bursts with all 4 seen.

    python tools/burst_timing.py 33541_shooter_20261219_042306.csv [more]

Compare restart -> touch with RobotConstants.POLLEN_LEAD_S (per pollen).
"""
import csv, sys, statistics as st
SEEN_AFTER_TOUCH = 45
def rows(p):
    out = []
    for r in csv.DictReader(open(p, newline='', errors='replace')):
        try: out.append((float(r['t']), float(r['rpm']), int(float(r['burst'])), int(float(r['hits'])),
                         float(r['aim']) if r['aim'] not in ('', 'NaN') else float('nan'), int(float(r['supply'])), r['feeding'] != '0'))
        except (ValueError, KeyError, TypeError): pass
    return out
res = {2: [], 3: [], 4: []}; totals = []
for p in sys.argv[1:]:
    R = rows(p)
    hit = {}                                   # (burst, k) -> time of the k-th hit flag
    for a, b in zip(R, R[1:]):
        if b[2] == a[2] and b[3] > a[3]: hit[(b[2], b[3])] = b[0]
    starts = {}
    for a, b in zip(R, R[1:]):
        if b[6] and not a[6]: starts.setdefault(b[2], b[0])
    for bn in {k[0] for k in hit}:
        if all((bn, k) in hit for k in (1, 2, 3, 4)) and bn in starts:
            totals.append(((hit[(bn, 1)] - starts[bn]) * 1000, (hit[(bn, 4)] - hit[(bn, 1)]) * 1000))
    for i in range(1, len(R)):
        a, b = R[i - 1], R[i]
        if a[5] == 0 and b[5] == 1 and b[6] and 1 <= b[3] <= 3 and a[2] == b[2]:
            k = b[3] + 1; bn = b[2]
            if (bn, k) not in hit or (bn, k - 1) not in hit: continue
            tr, aim = b[0], b[4]
            tat = next((r[0] for r in R[i:i + 120] if r[0] <= hit[(bn, k)] and r[1] >= aim - 22), None)
            touch = hit[(bn, k)] - SEEN_AFTER_TOUCH / 1000
            # when would the flywheel have been at aim had the supply never stopped? = tat if no hold mattered
            res[k].append(dict(hold=(tr - hit[(bn, k - 1)]) * 1000, trav=(touch - tr) * 1000,
                               at=(tat - tr) * 1000 if tat else float('nan'), sat=(touch - tat) * 1000 if tat else float('nan')))
def q(X, key):
    v = sorted(x[key] for x in X if x[key] == x[key]); n = len(v)
    return f"{v[n//2]:4.0f} ({v[n//10]:4.0f} to {v[(9*n)//10]:4.0f})" if n else "-"
for k in (2, 3, 4):
    X = res[k]
    if X: print(f"pollen {k}: n {len(X):3d} | hit{k-1} -> restart {q(X,'hold')} | restart -> touch {q(X,'trav')} | restart -> flywheel at aim {q(X,'at')} | at aim before touch {q(X,'sat')} ms")
if totals:
    a = sorted(t[0] for t in totals); b = sorted(t[1] for t in totals); n = len(b)
    print(f"bursts with all 4 seen: {n} | supply start -> pollen 1 seen {a[n//2]:.0f} ms | pollen 1 -> pollen 4 seen {b[n//2]:.0f} ({b[n//10]:.0f} to {b[(9*n)//10]:.0f}) ms")
