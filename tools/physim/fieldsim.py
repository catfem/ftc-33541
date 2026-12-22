"""FTC 33541: whole drives on a field with walls, hits and bad pods, for the position code (team, 22 Dec 2026: "our site
is not perfect, it will always go slightly off and exceptionally off").

  python fieldsim.py out.txt [alu | wood] [drives per fault]      writes what the robot code would read, and the truth

A driver who sees the robot goes from place to place, every third time to a wall to push against it for a moment (like
for a shot with the back on the wall), and gets hit now and then. The robot is drivesim2d's. Faults of the pods:
  good     nothing but 1 % of scale and a gyro that drifts 0.5 deg a minute
  uneven   + a tile edge now and then: a pod is off the floor for 0.03-0.12 s
  bumps    + a real bump every ~5 s of driving: 0.1-0.5 s
  blind    the forward pod counts nothing going backward (our robot since 22 Dec), else like uneven
Rows: id fault dt  power forward, left, turn (since the last read)  volts  Pinpoint x y heading  gyro rate  raw forward,
sideways  driver (1) or not  true x y heading  pushing on a wall (1). Inches, radians; x = away from the start wall.
"""
import math
import random
import sys
from multiprocessing import Pool

import drivesim2d as D

FIELD, START_Y = 141.0, 12.75            # wall to wall; the start is this far off the middle (in)
HALF_IN = 6.45                           # the robot's middle to each side
LEFT_WALL, RIGHT_WALL = FIELD / 2 - START_Y, -FIELD / 2 - START_Y
FORWARD_LEFT, SIDEWAYS_AHEAD = 28.2 / 25.4, 169.6 / 25.4
TICKS = 2000 / (32 * math.pi) * 25.4


class Driver:
    """In place of drivesim2d.Robot: powers from a human who sees where the robot is."""
    hLocked = pLocked = False
    has_pose, ppTryT = True, 0.0
    omega = vx = vy = 0.0
    wheels = D.Robot.wheels
    g = D.TUNED

    def __init__(s, world, seed):
        s.startT, s.uBefore, s.lastLoop = [None] * 4, [0.0] * 4, 0.0
        s.w, s.rng, s.rows = world, random.Random(seed), []
        s.n, s.cmd, s.until, s.goal, s.press, s.lastT = 0, (0, 0, 0), 0.0, None, 0, 0.0

    def localize(s, now, pp):
        s.lastLoop = now
        c, sn = math.cos(s.w.h), math.sin(s.w.h)
        s.vx, s.vy, s.omega = (s.w.vX * c + s.w.vY * sn) / D.IN, (-s.w.vX * sn + s.w.vY * c) / D.IN, s.w.w
        s.rows.append((now, s.cmd, s.w.V))

    def new_goal(s, now):
        r = s.rng
        s.n += 1
        s.until = now + 6
        s.speed = r.choice((0.45, 0.7, 1.0))
        if s.n % 3 == 0:                                   # push against a wall, square to it
            k = r.choice((0, 0, 1, 2, 3))                  # back wall most often: that is where we shoot
            along = r.uniform(-45, 45)
            x, y = (((-4, along), (FIELD - 2 * HALF_IN + 4, along), (64 + along, LEFT_WALL - HALF_IN + 4),
                     (64 + along, RIGHT_WALL + HALF_IN - 4))[k])
            h = math.pi / 2 * r.choice((0, 0, 0, 1, 2, 3)) if k == 0 else math.pi / 2 * r.randrange(4)
            s.goal, s.press = (x, y, h), (k + 1)
        else:
            s.goal, s.press = (r.uniform(12, 116), r.uniform(-65, 40), r.uniform(-math.pi, math.pi)
                               if r.random() < 0.5 else s.w.h), 0

    def assist(s, now, *_):
        if s.goal is None or now > s.until:
            s.new_goal(now)
        x, y = s.w.x / D.IN, s.w.y / D.IN
        dx, dy = s.goal[0] - x, s.goal[1] - y
        dh = math.remainder(s.goal[2] - s.w.h, 2 * math.pi)
        d = math.hypot(dx, dy)
        if s.press:
            wall = ((x < 0.4), (x > FIELD - 2 * HALF_IN - 0.4), (y > LEFT_WALL - HALF_IN - 0.4), (y < RIGHT_WALL + HALF_IN + 0.4))[s.press - 1]
            if wall and s.until > now + 1.5:
                s.until = now + s.rng.uniform(0.4, 1.2)    # there: press a moment, then away
            if d < 14 and abs(dh) > 0.12:
                dx = dy = 0.0                              # square up before the wall
                d = 1.0
        elif d < 4 and abs(dh) < 0.15:
            s.until = min(s.until, now + s.rng.uniform(0.1, 0.8))
            s.cmd = (0, 0, 0)
            return s.cmd
        c, sn = math.cos(s.w.h), math.sin(s.w.h)
        p = min(s.speed, 0.12 + d / 30) if not s.press else min(s.speed, 0.35 + d / 40)
        fx, fy = dx / max(d, 1e-6) * p, dy / max(d, 1e-6) * p
        f, st = fx * c + fy * sn, -(-fx * sn + fy * c)
        t = 0 if abs(dh) < 0.05 else -max(-0.7, min(0.7, 0.9 * dh + math.copysign(0.08, dh)))
        s.cmd = tuple(a + (b - a) * 0.6 for a, b in zip(s.cmd, (f, st, t)))    # a thumb takes time
        k = max(1.0, sum(abs(q) for q in s.cmd))
        s.cmd = tuple(q / k for q in s.cmd)
        return s.cmd


def drive(job):
    robot, fault, k = job
    r = random.Random('%s%d' % (fault, k))
    T = 60.0
    D.DT, D.HALF = 0.001, HALF_IN * D.IN
    w = D.World(**dict(robot, vel_noise=0.0, w_noise=0.0, seed=k))
    drv = Driver(w, k)
    I = D.IN
    walls = [dict(t0=0, t1=1e9, n=n, d=d * I) for n, d in
             (((-1, 0), HALF_IN), ((1, 0), FIELD - HALF_IN), ((0, 1), LEFT_WALL), ((0, -1), -RIGHT_WALL))]
    hits, t = [], 4.0
    while t < T:
        a, f = r.uniform(-math.pi, math.pi), r.uniform(30, 160)
        hits.append((t, t + r.uniform(0.1, 0.5), f * math.cos(a), f * math.sin(a), r.uniform(-.15, .15), r.uniform(-.15, .15), 1.4))
        t += r.uniform(5, 14)
    tr = w.run(drv, lambda now: (0, 0, 0), T, hits, rec_every=0.001, walls=walls)
    # the pods and the gyro on that way
    scale = (1 + r.gauss(0, 0.01), 1 + r.gauss(0, 0.01))
    drift, gscale = r.gauss(0, math.radians(0.5) / 60), 1 + r.gauss(0, 0.002)
    off, v, gap = [0.0, 0.0], [0.0, 0.0], [0.0, 0.0]       # off the floor until; the pod wheels' speeds
    next_big = [r.expovariate(1 / 5.0) for _ in (0, 1)]
    cf = cl = 0.0
    px = py = mh = 0.0
    x0, y0, h0 = tr[0][1:4]
    out, i, last, press = [], 0, None, 0
    p = tr[0]
    tile = [None, None]
    jit, jh = [0.0, 0.0], 0.0                              # everything shakes while it drives (real logs: ~1 in/s, 0.05 rad/s)
    for q in tr[1:]:
        dt = q[0] - p[0]
        dh = math.radians(q[3] - p[3])
        m = math.radians(p[3]) + dh / 2
        dx, dy = q[1] - p[1], q[2] - p[2]
        f, l = dx * math.cos(m) + dy * math.sin(m), -dx * math.sin(m) + dy * math.cos(m)
        roll = (f - FORWARD_LEFT * dh, l + SIDEWAYS_AHEAD * dh)      # what each wheel rolls on the floor
        got = [0.0, 0.0]
        here = (int((q[1] + 200) // 23.5), int((q[2] + 200) // 23.5))
        for a in (0, 1):
            speed = roll[a] / dt
            if fault != 'good' and tile[a] is not None and here != tile[a] and r.random() < 0.25:
                off[a] = max(off[a], q[0] + r.uniform(0.03, 0.12))
            tile[a] = here
            if fault == 'bumps' and abs(speed) > 8:
                next_big[a] -= dt
                if next_big[a] < 0:
                    off[a], next_big[a] = max(off[a], q[0] + r.uniform(0.1, 0.5)), r.expovariate(1 / 5.0)
            if fault == 'blind' and a == 0 and speed < 0:
                v[a] = 0.0
            elif q[0] < off[a]:
                v[a] *= math.exp(-dt / 0.03)                          # in the air: runs out
            else:
                v[a] = speed
            got[a] = v[a] * dt * scale[a]
            if q[0] - int(q[0] / 0.02) * 0.02 < dt:         # a new shake every 20 ms, it doesn't add up
                new = r.gauss(0, 0.016) if math.hypot(q[4], q[5]) > 2 and not (fault == 'blind' and a == 0) else 0.0
                got[a], jit[a] = got[a] + new - jit[a], new
        cf, cl = cf + got[0], cl + got[1]
        dmh = dh * gscale + drift * dt
        if q[0] - int(q[0] / 0.02) * 0.02 < dt:
            new = r.gauss(0, 0.0008) if math.hypot(q[4], q[5]) > 2 else 0.0
            dmh, jh = dmh + new - jh, new
        gf, gl = got[0] + FORWARD_LEFT * dmh, got[1] - SIDEWAYS_AHEAD * dmh
        gm = mh + dmh / 2
        px, py, mh = px + gf * math.cos(gm) - gl * math.sin(gm), py + gf * math.sin(gm) + gl * math.cos(gm), mh + dmh
        p = q
        while i < len(drv.rows) and drv.rows[i][0] <= q[0]:
            t, cmd, volts = drv.rows[i]
            if last is not None and t - last > 1e-6:
                x, y, h = q[1], q[2], math.radians(q[3])
                near = min(x, FIELD - 2 * HALF_IN - x, LEFT_WALL - HALF_IN - y, y - RIGHT_WALL - HALF_IN) < 1.2
                slow = math.hypot(q[4], q[5]) < 1.5
                out.append('%s%d %s %.5f %.4f %.4f %.4f %.3f %.5f %.5f %.6f %.5f %d %d %d %.4f %.4f %.5f %d' % (
                    fault + '-', k, fault, t - last, cmd[0], -cmd[1], -cmd[2], volts, px, py, mh, math.radians(0) + dmh / dt,
                    round(cf * TICKS), round(cl * TICKS), 1 if any(cmd) else 0, x - x0, y - y0, h - h0,
                    1 if near and slow and any(cmd) else 0))
            last = t
            i += 1
    return '\n'.join(out)


if __name__ == '__main__':
    n = int(sys.argv.pop()) if sys.argv[-1].isdigit() else 22
    robots = D.KINDS[sys.argv.pop()] if sys.argv[-1] in D.KINDS else D.TEAM
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    jobs = [(robots[k % len(robots)], f, k) for f in ('good', 'uneven', 'bumps', 'blind') for k in range(n)]
    with Pool() as pool:
        res = pool.map(drive, jobs, chunksize=1)
    with open(sys.argv[1], 'w') as fh:
        fh.write('\n'.join(res) + '\n')
    print('%d drives of 60 s' % len(jobs))
