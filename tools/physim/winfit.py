"""Fit the landing model PhySim2 uses to the reported pollen of 33541 pollen logs:
x = seen speed + shift[k] + Normal(0, sigma); IN if lo <= x <= hi; a fraction lands at random.

    python tools/physim/winfit.py 33541_pollen_20261219_042306.csv [more]

Prints the best fit, each pollen's IN band, and a profile over sigma (the data often pin sigma
only loosely). Use the result as -Dlo -Dhi -Dsigma -Dshift (and -Dbias = the simulator's own
seen - true per pollen, so it lands on the seen speed).
"""
import csv, math, sys
obs = []
for p in sys.argv[1:]:
    P, Rp = {}, {}
    for r in csv.DictReader(open(p, newline='', errors='replace')):
        b, k = int(r['burst']), int(r['pollen'])
        if r['kind'] == 'POLLEN': P[(b, k)] = r
        elif r['kind'] == 'REPORT': Rp[(b, k)] = r['result']
    for (b, k), res in Rp.items():
        if res not in ('IN', 'LOW', 'HIGH') or (b, k) not in P: continue
        try: v = float(P[(b, k)]['exit'])
        except ValueError: continue
        if v == v: obs.append((k, v, res))
print(f"{len(obs)} reported pollen with a seen speed")
Phi = lambda z: 0.5 * (1 + math.erf(z / math.sqrt(2)))
def nll(x):
    lo, hi, ls, s2, s3, s4, lr = x
    sg = math.exp(ls); r = 1 / (1 + math.exp(-lr)); sh = [0, 0, s2, s3, s4]; L = 0
    if hi < lo + 50: return 1e9
    for k, v, res in obs:
        m = v + sh[k]; pl = Phi((lo - m) / sg); ph = 1 - Phi((hi - m) / sg); pi = max(1e-12, 1 - pl - ph)
        p = {'LOW': pl, 'HIGH': ph, 'IN': pi}[res]
        L -= math.log(max(1e-12, (1 - r) * p + r / 3))
    return L
def nm(f, x0, step, it=4000):
    n = len(x0); S = [list(x0)] + [[x0[j] + (step[j] if j == i else 0) for j in range(n)] for i in range(n)]
    F = [f(s) for s in S]
    for _ in range(it):
        o = sorted(range(n + 1), key=lambda i: F[i]); S = [S[i] for i in o]; F = [F[i] for i in o]
        c = [sum(S[i][j] for i in range(n)) / n for j in range(n)]
        xr = [c[j] + (c[j] - S[-1][j]) for j in range(n)]; fr = f(xr)
        if fr < F[0]:
            xe = [c[j] + 2 * (c[j] - S[-1][j]) for j in range(n)]; fe = f(xe)
            S[-1], F[-1] = (xe, fe) if fe < fr else (xr, fr)
        elif fr < F[-2]: S[-1], F[-1] = xr, fr
        else:
            xc = [c[j] + 0.5 * (S[-1][j] - c[j]) for j in range(n)]; fc = f(xc)
            if fc < F[-1]: S[-1], F[-1] = xc, fc
            else:
                S = [S[0]] + [[S[0][j] + 0.5 * (s[j] - S[0][j]) for j in range(n)] for s in S[1:]]; F = [F[0]] + [f(s) for s in S[1:]]
    i = min(range(n + 1), key=lambda i: F[i]); return S[i], F[i]
best = None
for st in ([4290, 4480, math.log(40), 0, 0, 0, -3], [4250, 4550, math.log(80), -30, -50, -60, -2], [4300, 4450, math.log(25), 20, -20, -40, -4]):
    x, fv = nm(nll, st, [20, 30, 0.3, 20, 20, 20, 1])
    if best is None or fv < best[1]: best = (x, fv)
x, fv = best; lo, hi, ls, s2, s3, s4, lr = x
print(f"fit: window {lo:.0f}-{hi:.0f} (seen speed of pollen 1), sigma {math.exp(ls):.0f} rpm, random {100/(1+math.exp(-lr)):.1f}%, "
      f"pollen 2/3/4 land as if {s2:+.0f} / {s3:+.0f} / {s4:+.0f} rpm vs pollen 1  (-log L {fv:.1f})")
print(f"  = each pollen's IN band (seen speed): " + "  ".join(f"p{k} {lo - s:.0f}-{hi - s:.0f}" for k, s in ((1, 0), (2, s2), (3, s3), (4, s4))))
# fit without random, for comparison
f0 = lambda y: nll(list(y) + [-20])
x0, fv0 = nm(f0, x[:6], [20, 30, 0.3, 20, 20, 20])
print(f"no-random fit: -log L {fv0:.1f} (random adds {fv0 - fv:.1f}); sigma {math.exp(x0[2]):.0f}")
print("profile (sigma fixed, random 0):")
for sgf in (50, 75, 100, 125, 150, 200, 250):
    f1 = lambda y: nll([y[0], y[1], math.log(sgf), y[2], y[3], y[4], -20])
    y, fvp = nm(f1, [x[0], x[1], x[3], x[4], x[5]], [20, 30, 20, 20, 20])
    print(f"  sigma {sgf:3d}: -log L {fvp:6.1f} (+{fvp - fv:4.1f}) window {y[0]:.0f}-{y[1]:.0f}, shifts {y[2]:+.0f} {y[3]:+.0f} {y[4]:+.0f}")
