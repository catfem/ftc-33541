"""2D contact simulation of one pollen through the shooter exit, on the CAD geometry.

Side view of the 19 Dec build (CAD "Car.step" / "Car (1).step"): y = back(+)/front(-), z = up, mm.
Bodies (all from the CAD):
  roller        r 25, axis (67, 266), turns clockwise (drives the pollen up and to the front)
  front stack   top 48 mm gecko wheel, axis (-28, 200), feeds up at the supply surface speed
  push wheel    48 mm, axis (85, 200), feeds up at the same speed (chain + 30T:30T)
  cross-bar     "Shooter Part 4", fixed; BAR_OLD = Car.step (19 Dec 02:18), BAR_NEW = Car (1).step
                (19 Dec 17:01)
Pollen: hollow ball, R 35.56 mm, 24.5 g, I = 2/3 m R^2. Each contact: normal force = spring k*overlap
+ damper set by the restitution e (never pulling), friction mu*N*tanh(slip / 0.05 m/s). The roller
slows by the friction it gives (J 950 g cm^2, motor ignored over the ~15 ms). Gravity included.

Unknowns (pollen stiffness, restitution, grip, how fast the stack really moves the pollen) are swept.
Run: python tools/physim/exit2d.py          (SHOOTER-MATH-33541.md section 21)
"""
from math import pi, sqrt, tanh, log, atan2, degrees, hypot
import itertools, statistics

RPM = 2 * pi / 60
m, Rb = 0.0245, 2.8 * 0.0254 / 2
I = 2 / 3 * m * Rb ** 2; J = 950e-7; g = 9.81
ROLLER = (0.067, 0.266, 0.025); STACK = (-0.028, 0.200, 0.024); PUSH = (0.085, 0.200, 0.024)
# cross-bar outline in the side plane (y, z mm), face toward the roller first
BAR_OLD = [(-23.5, 234.6), (-23.6, 234.3), (-23.8, 233.9), (-24.1, 233.7), (-24.5, 233.6), (-44.6, 233.6),
           (-47.6, 236.6), (-47.6, 254.3), (-45.6, 256.3), (-37.5, 256.3), (-36.8, 256.1), (-36.0, 255.8),
           (-35.4, 255.4), (-35.0, 254.8), (-23.6, 235.1), (-23.5, 234.8)]
BAR_NEW = [(-22.4, 235.6), (-22.5, 234.9), (-23.0, 234.2), (-23.6, 233.8), (-24.4, 233.6), (-44.6, 233.6),
           (-47.6, 236.6), (-47.6, 254.3), (-45.6, 256.3), (-28.6, 256.3), (-27.9, 256.1), (-27.4, 255.8),
           (-26.9, 255.3), (-26.6, 254.7), (-22.4, 236.1), (-22.4, 235.8)]


def closest_on_poly(p, poly):
    best = None
    for i in range(len(poly)):
        a = poly[i]; b = poly[(i + 1) % len(poly)]
        ax, ay = b[0] - a[0], b[1] - a[1]; L2 = ax * ax + ay * ay
        t = 0 if L2 == 0 else max(0, min(1, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / L2))
        q = (a[0] + t * ax, a[1] + t * ay); d = hypot(p[0] - q[0], p[1] - q[1])
        if best is None or d < best[0]: best = (d, q)
    return best


def squeeze_path(bar):
    """Pollen centre on rays from the roller axis: how much a pollen touching the roller would be
    squeezed against the stack and the bar (mm), from 240 deg (below-front) to 160 deg."""
    def sq(phi, dist):
        from math import cos, sin
        c, s = cos(phi), sin(phi); lo, hi = 25.0, 25.0 + 2 * Rb * 1000 + 30
        if dist((67 + c * hi, 266 + s * hi)) > Rb * 1000: return 0.0
        for _ in range(50):
            mid = (lo + hi) / 2
            if dist((67 + c * mid, 266 + s * mid)) > Rb * 1000: lo = mid
            else: hi = mid
        return max(0.0, 25.0 + Rb * 1000 - lo)
    stack = lambda p: hypot(p[0] + 28, p[1] - 200) - 24
    barf = lambda p: closest_on_poly(p, bar)[0]
    return [(k / 10, sq(k / 10 * pi / 180, stack), sq(k / 10 * pi / 180, barf)) for k in range(2400, 1599, -5)]


def shoot(bar, wr0=4438, vst=2.9, v0=1.0, mur=0.8, must=0.9, mub=0.8, k_r=6000, k_s=4020, k_b=6000, e=0.5,
          slip=0.05, dt=4e-6, trace=False):
    """One pollen from between the stack and the push wheel to free flight. Returns exit speed,
    launch angle (deg above horizontal, toward the front), spin, roller drop, contact times."""
    bar = [(y / 1000, z / 1000) for y, z in bar]
    zeta = -log(e) / sqrt(pi * pi + log(e) ** 2)
    y, z = 0.0285, 0.205
    vy, vz, w = 0.0, v0, 0.0                 # w: pollen spin, + = counter-clockwise (y right, z up)
    wr = -wr0 * RPM                          # roller turns clockwise
    t = 0.0; touched = False; last = None; path = []; free = 0; hist = {}
    while t < 0.08:
        Fy, Fz, Tq, Troll = 0.0, -m * g, 0.0, 0.0
        bodies = []
        for nm, (cy, cz, r), ws in (('roller', ROLLER, wr), ('stack', STACK, vst / STACK[2]), ('push', PUSH, -vst / PUSH[2])):
            d = hypot(y - cy, z - cz); pen = r + Rb - d
            if pen > 0: bodies.append((nm, (y - cy) / d, (z - cz) / d, pen, (cy, cz), ws))
        d, q = closest_on_poly((y, z), bar)
        if Rb - d > 0: bodies.append(('bar', (y - q[0]) / d, (z - q[1]) / d, Rb - d, None, 0.0))
        for nm, ny, nz, pen, ctr, ws in bodies:
            k = k_r if nm == 'roller' else k_s if nm in ('stack', 'push') else k_b
            mu = mur if nm == 'roller' else must if nm in ('stack', 'push') else mub
            ry, rz = -Rb * ny, -Rb * nz                               # contact point from the pollen centre
            pvy, pvz = vy - w * rz, vz + w * ry                       # pollen surface velocity there
            if ctr is None: bvy = bvz = 0.0; py = pz = 0.0
            else:
                py, pz = y + ry - ctr[0], z + rz - ctr[1]
                bvy, bvz = -ws * pz, ws * py                          # body surface velocity there
            vn = (pvy - bvy) * ny + (pvz - bvz) * nz                  # separating speed
            N = max(0.0, k * pen - 2 * zeta * sqrt(k * m) * vn)
            ty, tz = -nz, ny
            u = (bvy - pvy) * ty + (bvz - pvz) * tz
            F = mu * N * tanh(u / slip)
            fy, fz = N * ny + F * ty, N * nz + F * tz
            Fy += fy; Fz += fz; Tq += ry * fz - rz * fy
            if nm == 'roller': Troll += py * (-fz) - pz * (-fy)
            hist[nm] = hist.get(nm, 0) + dt
        vy += Fy / m * dt; vz += Fz / m * dt; w += Tq / I * dt; wr += Troll / J * dt
        y += vy * dt; z += vz * dt; t += dt
        if bodies: touched = True; last = (t, y, z, [b[0] for b in bodies]); free = 0
        elif touched:
            free += 1
            if free > 250: break
        if trace and int(round(t / dt)) % 125 == 0: path.append((y * 1000, z * 1000, [b[0] for b in bodies]))
    sp = hypot(vy, vz)
    return dict(v=sp, elev=degrees(atan2(vz, -vy)), spin=w * Rb / sp, drop=wr0 + wr / RPM,
                last=last[3] if last else [], at=(last[1] * 1000, last[2] * 1000) if last else None,
                contact={k: round(v * 1000, 1) for k, v in hist.items()}, path=path,
                roll=sp / (-wr * ROLLER[2] / 2))


def sweep():
    """54 cases: restitution 0.3/0.5/0.7, grip 0.6/0.8/1.0, stack 1.0/2.9 m/s, stiffness x0.5/1/2."""
    rows = []
    for e, mu, vst, kx in itertools.product((0.3, 0.5, 0.7), (0.6, 0.8, 1.0), (1.0, 2.9), (0.5, 1.0, 2.0)):
        kw = dict(e=e, mur=mu, mub=mu, must=min(1.1, mu + 0.1), vst=vst, k_r=6000 * kx, k_s=4020 * kx, k_b=6000 * kx)
        rows.append((kw, shoot(BAR_OLD, **kw), shoot(BAR_NEW, **kw)))
    return rows


def draw(fname, S=4):
    """Side view PNG (no libraries): roller red, stack + push wheel blue, old bar dashed grey, new bar
    black, pollen centre path + launch direction old orange / new green, pollen outline at release."""
    import math, zlib, struct
    Y0, Y1, Z0, Z1 = -95, 125, 165, 345
    W, H = (Y1 - Y0) * S, (Z1 - Z0) * S
    img = bytearray([255] * (W * H * 3))
    def px(y, z): return (y - Y0) * S, (Z1 - z) * S
    def dot(x, y, col, r):
        for dx in range(-r + 1, r):
            for dy in range(-r + 1, r):
                X, Y = int(x + dx), int(y + dy)
                if 0 <= X < W and 0 <= Y < H: i = (Y * W + X) * 3; img[i:i + 3] = bytes(col)
    def line(p, q, col, r=1, dash=0):
        (x0, y0), (x1, y1) = px(*p), px(*q); n = int(max(abs(x1 - x0), abs(y1 - y0), 1))
        for k in range(n + 1):
            if dash and (k // dash) % 2: continue
            dot(x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n, col, r)
    def circle(c, R, col, r=1, dash=False):
        n = max(60, int(R * 6))
        for k in range(n):
            if dash and k % 2: continue
            a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
            line((c[0] + R * math.cos(a0), c[1] + R * math.sin(a0)), (c[0] + R * math.cos(a1), c[1] + R * math.sin(a1)), col, r)
    def poly(P, col, r=1, dash=0):
        for i in range(len(P)): line(P[i], P[(i + 1) % len(P)], col, r, dash)
    for y in range(-75, 125, 25): line((y, Z0), (y, Z1), (235, 235, 235))      # 25 mm grid
    for z in range(175, 345, 25): line((Y0, z), (Y1, z), (235, 235, 235))
    circle((67, 266), 25, (200, 0, 0), 2); circle((67, 266), 3, (200, 0, 0), 2)
    circle((-28, 200), 24, (0, 90, 220), 2); circle((85, 200), 24, (0, 90, 220), 2)
    poly(BAR_OLD, (150, 150, 150), 2, dash=3); poly(BAR_NEW, (0, 0, 0), 2)
    for bar, col in ((BAR_OLD, (240, 140, 0)), (BAR_NEW, (0, 160, 60))):
        r = shoot(bar, trace=True); P = r['path']
        for a, b in zip(P[:-1], P[1:]): line(a[:2], b[:2], col, 2)
        y, z = r['at']; circle((y, z), Rb * 1000, col, 1, dash=True)
        ang = math.radians(r['elev'])
        line((y, z), (y - 60 * math.cos(ang), z + 60 * math.sin(ang)), col, 3)
    raw = b''.join(b'\x00' + bytes(img[r * W * 3:(r + 1) * W * 3]) for r in range(H))
    def chunk(t, d): return struct.pack('>I', len(d)) + t + d + struct.pack('>I', zlib.crc32(t + d) & 0xffffffff)
    open(fname, 'wb').write(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', W, H, 8, 2, 0, 0, 0))
                            + chunk(b'IDAT', zlib.compress(raw, 9)) + chunk(b'IEND', b''))


if __name__ == '__main__':
    import sys
    if len(sys.argv) > 2 and sys.argv[1] == '--png':      # python tools/physim/exit2d.py --png out.png
        draw(sys.argv[2]); print('wrote', sys.argv[2]); sys.exit()
    for nm, bar in (('OLD bar (Car.step)', BAR_OLD), ('NEW bar (Car (1).step)', BAR_NEW)):
        P = squeeze_path(bar)
        st = [a for a, s, b in P if s > 0]; bb = [a for a, s, b in P if b > 0]
        print(f"{nm}: front stack squeezes {max(st):.1f}..{min(st):.1f} deg (max {max(s for a, s, b in P):.2f} mm), "
              f"bar {max(bb):.1f}..{min(bb):.1f} deg = {(max(bb) - min(bb)) * pi / 180 * 60.6:.0f} mm of path "
              f"(max {max(b for a, s, b in P):.2f} mm)")
    print("\nBase case (e 0.5, grip 0.8 / stack 0.9, stack 2.9 m/s, k 6000 / 4020 N/m, roller 4438 rpm):")
    for nm, bar in (('OLD', BAR_OLD), ('NEW', BAR_NEW)):
        r = shoot(bar)
        print(f"  {nm}: exit {r['v']:.2f} m/s = {r['roll']:.2f} x (roller surface / 2), launch {r['elev']:.0f} deg, "
              f"roller drop {r['drop']:.0f} rpm, last touch {'+'.join(r['last'])} at y {r['at'][0]:.0f} z {r['at'][1]:.0f}, "
              f"contact ms {r['contact']}")
    rows = sweep()
    print(f"\nSweep, {len(rows)} cases (restitution 0.3/0.5/0.7, grip 0.6/0.8/1.0, stack 1.0/2.9 m/s, stiffness x0.5/1/2):")
    for key, nm in (('v', 'exit m/s'), ('roll', 'x roller/2'), ('elev', 'launch deg'), ('drop', 'drop rpm')):
        a = sorted(r[1][key] for r in rows); b = sorted(r[2][key] for r in rows); dd = sorted(r[2][key] - r[1][key] for r in rows)
        print(f"  {nm:10s} OLD {a[0]:6.2f}..{a[-1]:6.2f} (median {statistics.median(a):6.2f})   NEW {b[0]:6.2f}..{b[-1]:6.2f} "
              f"(median {statistics.median(b):6.2f})   NEW-OLD median {statistics.median(dd):+.2f}, {sum(x > 0 for x in dd)} of {len(dd)} higher")
    lastc = {}
    for r in rows:
        for i, nm in ((1, 'OLD'), (2, 'NEW')):
            k = nm + ' ' + '+'.join(sorted(set(r[i]['last']))); lastc[k] = lastc.get(k, 0) + 1
    print('  last touch:', lastc)
    sens = {'OLD': [], 'NEW': []}
    for kw, a, b in rows:
        if kw['mur'] > 0.9: continue
        for nm, bar in (('OLD', BAR_OLD), ('NEW', BAR_NEW)):
            lo = shoot(bar, **dict(kw, mur=kw['mur'] * 0.9, mub=kw['mub'] * 0.9, must=kw['must'] * 0.9))
            hi = shoot(bar, **dict(kw, mur=kw['mur'] * 1.1, mub=kw['mub'] * 1.1, must=kw['must'] * 1.1))
            sens[nm].append(abs(hi['v'] - lo['v']) / 2 / (ROLLER[2] / 2 * RPM))
    for nm in ('OLD', 'NEW'):
        print(f"  {nm}: 10% more or less grip moves the exit speed by {statistics.median(sens[nm]):.0f} rpm-equivalent (median)")
