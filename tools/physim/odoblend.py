"""Pods weighed against the drive motors (22 Dec 2026): how far off is the position after 25 s of driving?

Random driving on the mecanum physics (drivesim2d.World), in the open and with walls and robots hitting ours. The
pods lose part of their motion on bumps. Compared: pods alone, a fixed blend with the motors' estimate (powers x
time + heading), and the robot's way (OdometryBlend.java: only what a pod provably missed is put back).

Usage: python odoblend.py        (~10 s, 10 processes)
"""
import math, random, statistics as st
import drivesim2d as D
from multiprocessing import Pool

FREE, G = 93.27, 386.0


class Rec(D.Robot):
    def wheels(s, f, st, t, V):
        u = D.Robot.wheels(s, f, st, t, V); w = s.world
        s.rec.append((s.now, u[0], u[1], u[2], u[3], V, w.x/D.IN, w.y/D.IN, w.h, w.w, s.pLocked)); return u
    def assist(s, now, *a): s.now = now; return D.Robot.assist(s, now, *a)
class Driver:
    def __init__(s, seed):
        r = random.Random(seed); s.seg = []; t = 1.0
        while t < 60:
            L = r.uniform(.5, 2.2); a = r.choice([0, 90, 180, -90, r.uniform(-180, 180)]); p = r.choice([1, 1, r.uniform(.35, 1)])
            tr = r.choice([0, 0, 0, r.uniform(-.6, .6)]); s.seg.append((t, t+L, p*math.cos(math.radians(a)), p*math.sin(math.radians(a)), tr)); t += L
            if r.random() < .5: t += r.uniform(.3, 1.2)
    def __call__(s, t):
        for a, b, f, q, tr in s.seg:
            if a <= t < b: return f, q, tr
        return 0, 0, 0
def make(a):
    seed, T, crowded = a; r = random.Random(100+seed)
    g = dict(D.BASE); g.update(H_KP=2.2, H_KD=.24, H_KS=.017, H_DB=.0016, H_KB=.16, H_LOCK_W=.47, LOCK='brake', VEL='mixed', P_KP=.215, P_KD=.035, P_KS=.05, P_DB=.25)
    w = D.World(mass=r.uniform(11, 18), mu=r.uniform(.8, 1.2), voc=r.uniform(12, 13.2), loop=.024, jitter=.5, seed=seed)
    rb = Rec(g); rb.world = w; rb.rec = []
    hits = [D.hit(t0, r.uniform(80, 400), r.uniform(.05, .4), r.uniform(-180, 180), r.uniform(-.1, .1), 1.5) for t0 in [r.uniform(2, T) for _ in range(int(T/6))]]
    walls = [D.wall(0, 99, a, at_in=q) for a, q in ((0, 60), (180, 40), (90, 45), (-90, 45))]
    w.run(rb, Driver(seed), T, hits=hits if crowded else (), walls=walls if crowded else ()); return dict(seed=seed, m=w.m, mu=w.mu, rec=rb.rec)
def trace(q):
    """per loop: dt, motor model inputs (fwd cmd, left cmd), V, truth increments robot frame, heading, driving"""
    o = []; R = q['rec']
    for a, b in zip(R, R[1:]):
        h = (a[8]+b[8])/2; dx, dy = b[6]-a[6], b[7]-a[7]
        f = sum(a[1:5])/4; l = -(a[1]-a[2]-a[3]+a[4])/4
        o.append((b[0]-a[0], f, l, a[5], dx*math.cos(h)+dy*math.sin(h), -dx*math.sin(h)+dy*math.cos(h), h, b[10]))
    return o
def losses(tr, r, kind):
    """share of its motion each pod reads, per loop"""
    n = len(tr); out = [[1.]*n, [1.]*n]
    if kind == 'perfect': return out
    for ax in (0, 1):
        t = 0; nxt = r.uniform(.5, 2); end = -1; k = 1
        for i, z in enumerate(tr):
            t += z[0]
            if t >= nxt:
                L = r.uniform(.04, .25) if kind == 'bumps' else r.uniform(.4, 1.2); end = t+L; k = r.choice([0, 0, r.uniform(0, .5)]); nxt = end+r.uniform(.8, 3)
            if t < end: out[ax][i] = k
            elif kind == 'rough': out[ax][i] = .97
    return out
class Fixed:
    """The motors get a fixed weight."""
    def __init__(s, P): s.P = P; s.m = 0.; s.p = 0.; s.gap = False; s.tg = 0.; s.lost = 0.; s.vb = 0.; s.fills = 0; s.last = [0., 0.]; s.buf = []
    def step(s, dt, cmd, V, d):
        """d = pod increment (in). returns the increment to use"""
        P = s.P; p = d/dt
        goal = cmd*V/12*FREE; s.m += (goal-s.m)*(1-math.exp(-dt/P['tau']))
        return d*(1-P['w'])+s.m*dt*P['w'], 0.
class Gaps:
    """Pod speed p against what the robot can do. A stop AND a return faster than its grip allows = the pod missed that part."""
    def __init__(s, P): s.P = P; s.m = 0.; s.p = 0.; s.on = False; s.b = []; s.fills = 0; s.v0 = 0.; s.pp = 0.
    def step(s, dt, cmd, V, d):
        P = s.P; p = d/dt; pv = s.p; add = 0.
        goal = cmd*V/12*FREE; s.m += (goal-s.m)*(1-math.exp(-dt/P['tau']))
        lim = P['a']*G*dt+P['dv']
        if not s.on:
            sg = math.copysign(1, pv)
            if abs(pv) > P['vmin'] and (pv-p)*sg > lim and p*sg > -P['neg']: s.on = True; s.v0 = pv; s.b = [(dt, p, s.m)]; s.T = dt
        else:
            sg = math.copysign(1, s.v0); s.T += dt
            jump = (p-pv)*sg > lim
            jump2 = (p-s.pp)*sg > lim+P['a']*G*dt and p*sg > pv*sg          # a return split over two loops
            # how fast could it be by now if it had really stopped / slowed to the slowest reading?
            if (jump or jump2) and p*sg > P['back']*abs(s.v0):
                T = s.T; c = 0.; ma, mb = s.b[0][2], s.m
                for ddt, q, mm in s.b:
                    c += ddt; x = c/T; line = s.v0+(p-s.v0)*x; mot = mm+(s.v0-ma)*(1-x)+(p-mb)*x
                    v = P['wm']*mot+(1-P['wm'])*line
                    if (v-q)*sg > 0: add += (v-q)*ddt
                s.on = False; s.fills += 1
            elif s.T > P['tmax'] or p*sg < -P['neg']: s.on = False
            else: s.b.append((dt, p, s.m))
        s.pp = pv; s.p = p
        return d+add, add
def run(a):
    q, P, kind = a; tr = trace(q); r = random.Random(q['seed']*7+1); L = losses(tr, r, kind); A = [Fixed(P), Fixed(P)] if 'w' in P else [Gaps(P), Gaps(P)]
    x = y = X = Y = 0.; miss = got = wrong = 0.
    for i, (dt, f, l, V, df, dl, h, hold) in enumerate(tr):
        pf, pl = df*L[0][i]+r.gauss(0, .001), dl*L[1][i]+r.gauss(0, .001)
        uf, af = A[0].step(dt, f, V, pf); ul, al = A[1].step(dt, l, V, pl)
        miss += abs(df-pf)+abs(dl-pl); got += abs(af)+abs(al); wrong += (abs(af) if hold else 0)+(abs(al) if hold else 0)
        x += uf*math.cos(h)-ul*math.sin(h); y += uf*math.sin(h)+ul*math.cos(h); X += df*math.cos(h)-dl*math.sin(h); Y += df*math.sin(h)+dl*math.cos(h)
    return math.hypot(x-X, y-Y), miss, got, sum(getattr(q, "fills", 0) for q in A), wrong

if __name__ == '__main__':
    ways = {'pods alone': dict(w=0., tau=.2), 'fixed 5 % motors': dict(w=.05, tau=.2), 'fixed 10 % motors': dict(w=.1, tau=.2), 'motors alone': dict(w=1., tau=.2),
            'the robot (gaps)': dict(tau=.2, a=1.5, dv=6., vmin=8., back=.5, tmax=1.5, wm=.5, neg=6.)}
    with Pool(10) as p:
        for name, crowded in (('open field', False), ('walls + hits', True)):
            drives = p.map(make, [(s, 25., crowded) for s in range(20)])
            print(name + ': inches off after 25 s, mean / worst of 20 drives')
            for w, P in ways.items():
                line = '  %-18s' % w
                for kind, what in (('perfect', 'good pods'), ('bumps', 'short bumps'), ('long', 'off the floor 0.4-1.2 s')):
                    o = p.map(run, [(q, P, kind) for q in drives])
                    line += ' | %s %6.1f /%6.1f' % (what, st.mean(z[0] for z in o), max(z[0] for z in o))
                print(line)
