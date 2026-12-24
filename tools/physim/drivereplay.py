"""FTC 33541: does the simulated robot drive like the real one? Replays the drive commands of real TeleOp logs in
drivesim2d.py and compares how far both went. Do this before tuning, and again after a change to the drive train.

  adb pull /sdcard/FIRST/data/ logs        (33541_shooter_*.csv, builds from 22 Dec 2026 on: they log the drive's power)
  python drivereplay.py logs/33541_shooter_*.csv [alu | wood]     (the simulated robot; without a name: alu)

Only drives from standing still, one way at a time, up to 3 s: open loop, the battery voltage from the log.
sim/real 1.00 = the same. Too high: more `stick` (gearbox friction) or `drag` in drivesim2d.ALU; only the short
drives off: `mu` (grip) / `inertia_k`; `mass` is what the scale says (11.35 kg). "backward" is left out of that as long as the forward pod doesn't count that way.
"""
import csv
import glob
import math
import sys
from multiprocessing import Pool

import drivesim2d as D


def load(name):
    out = []
    with open(name, errors='replace') as fh:
        for r in csv.DictReader(fh):
            try:
                q = [float(r[k]) for k in ('t', 'x', 'y', 'heading', 'cmd_forward', 'cmd_right', 'cmd_turn', 'vread')]
            except (KeyError, TypeError, ValueError):
                continue                                   # an older log, or a line cut off
            if all(map(math.isfinite, q)) and (not out or q[0] > out[-1][0]):
                q[3] = math.radians(q[3])
                out.append(q + [r['drive'] or ''])
    return out


def drives(name):
    rows, out, i = load(name), [], 1
    while i < len(rows):
        if rows[i][8].startswith('driver') and not rows[i - 1][8].startswith('driver'):
            j = i
            while j + 1 < len(rows) and rows[j + 1][0] - rows[i][0] < 3 and rows[j + 1][8].startswith('driver'):
                j += 1
            pre = [q for q in rows[max(0, i - 20):i] if rows[i][0] - q[0] < 0.25]
            gap = max([b[0] - a[0] for a, b in zip(rows[i:j], rows[i + 1:j + 1])] or [9])
            if rows[j][0] - rows[i][0] > 0.4 and gap < 0.12 and math.dist(pre[-1][1:3], pre[0][1:3]) < 0.3:
                out.append(rows[i - 1:j + 1])
            i = j
        i += 1
    return out


def kind(seg):
    f, s, t = (sum(abs(q[k]) for q in seg) / len(seg) for k in (4, 5, 6))
    if max(f, s, t) < 0.15:
        return None                                        # a touch of the stick: friction decides, not the drive
    if f > 4 * max(s, t):
        return ('forward', 0) if sum(q[4] for q in seg) > 0 else ('backward', 0)
    if s > 4 * max(f, t):
        return ('right', 1) if sum(q[5] for q in seg) > 0 else ('left', 1)
    return ('turning', 2) if t > 4 * max(f, s) else None


def moved(path):
    """(t, x, y, heading) -> forward, left (in, the robot's own axes), turned (rad)"""
    f = l = h = 0.0
    for p, q in zip(path, path[1:]):
        dh = math.remainder(q[3] - p[3], 2 * math.pi)
        c, s, dx, dy = math.cos(p[3] + dh / 2), math.sin(p[3] + dh / 2), q[1] - p[1], q[2] - p[2]
        f, l, h = f + dx * c + dy * s, l - dx * s + dy * c, h + dh
    return f, l, h


class Replay:
    """In place of drivesim2d.Robot: gives the logged powers."""
    hLocked = pLocked = False
    has_pose, ppTryT = True, 0.0
    omega = vx = vy = 0.0
    wheels = D.Robot.wheels
    g = dict(D.TUNED, YAW_FF=0.0, START_S=0.0)             # the logged powers are what the motors got

    def __init__(s, seg, world):
        s.seg, s.w, s.k = seg, world, 0
        s.startT, s.uBefore, s.lastLoop = [None] * 4, [0.0] * 4, 0.0

    def localize(s, now, pp):
        c, sn = math.cos(s.w.h), math.sin(s.w.h)
        s.vx, s.vy, s.omega = (s.w.vX * c + s.w.vY * sn) / D.IN, (-s.w.vX * sn + s.w.vY * c) / D.IN, s.w.w

    def assist(s, now, *_):
        while s.k + 1 < len(s.seg) and s.seg[s.k + 1][0] - s.seg[0][0] <= now:
            s.k += 1
        s.w.voc = s.seg[s.k][7]
        return s.seg[s.k][4:7]


def one(job):
    seg, robot = job
    D.R_B = D.I_BASE = 0.0                                 # the logged voltage is under load already
    w = D.World(**dict(robot, loop=0.012, read_cost=0.0, jitter=0.0, pp_lag=0.0, vel_noise=0.0, w_noise=0.0))
    tr = w.run(Replay(seg, w), lambda t: (0, 0, 0), seg[-1][0] - seg[0][0])
    k = kind(seg)
    a, b = moved(seg), moved([(p[0], p[1], p[2], math.radians(p[3])) for p in tr])
    return k[0], abs(a[k[1]]), abs(b[k[1]]), a[2], b[2]


if __name__ == '__main__':
    robot = D.KINDS[sys.argv.pop() if sys.argv[-1] in D.KINDS else 'alu'][0]
    files = sorted(f for a in sys.argv[1:] for f in glob.glob(a))
    segs = [s for f in files for s in drives(f) if kind(s)]
    if not segs:
        sys.exit(__doc__)
    with Pool() as pool:
        res = pool.map(one, [(s, robot) for s in segs], chunksize=2)
    print('%d logs, %d clean drives from standing still; simulated robot: %s' % (len(files), len(segs), robot))
    for n in ('forward', 'backward', 'left', 'right', 'turning'):
        z = [r for r in res if r[0] == n]
        if z:
            a, b = sum(r[1] for r in z), sum(r[2] for r in z)
            print('  %-9s %3d drives: real %7.1f, simulated %7.1f %s   sim/real %.2f' % (
                n, len(z), a, b, 'rad' if n == 'turning' else 'in ', b / max(a, 1e-9)), end='')
            if n in ('left', 'right'):                     # with the turn power the hold needed then: the weight's offset (cg)
                print('   | turned meanwhile (deg, + = left, median): real %+.1f, simulated %+.1f' % tuple(
                    math.degrees(sorted(r[k] for r in z)[len(z) // 2]) for k in (3, 4)), end='')
            print()
