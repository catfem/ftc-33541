import json, math
B = json.load(open('pw_bursts.json'))
P = []
for d in B:
    if not d['st'] or len(d['exits']) < 4 or d['dbl']: continue
    e = d['exits']
    for k in range(4):
        s = d['st'][k]
        if s not in ('IN', 'LOW', 'HIGH'): continue
        if k == 2 and e[3] - e[2] > 150: continue          # pollen 3 knocked by pollen 4: not its speed
        P.append((k, e[k], s))
print(len(P), 'pollen from', sum(1 for d in B if d['st'] and len(d['exits']) == 4 and not d['dbl']), 'bursts')
Phi = lambda x: 0.5 * (1 + math.erf(x / math.sqrt(2)))
def nll(th, m):
    lo, hi, sg = th[0], th[1], abs(th[2]) + 20
    sh = [0, 0, 0, 0] if m == 'M0' else [0, th[3], th[4], th[4]] if m == 'M3' else [th[3], 0, 0, 0]
    tot = 0
    for k, e, s in P:
        x = e + sh[k]; pl = Phi((lo - x) / sg); ph = 1 - Phi((hi - x) / sg); pi = max(1e-9, 1 - pl - ph)
        tot -= math.log(max(1e-9, {'LOW': pl, 'HIGH': ph, 'IN': pi}[s]))
    return tot
def nelder(f, x0, step, it=3000):
    n = len(x0); pts = [x0[:]] + [[x0[j] + (step[j] if j == i else 0) for j in range(n)] for i in range(n)]
    v = [f(p) for p in pts]
    for _ in range(it):
        o = sorted(range(n + 1), key=lambda i: v[i]); pts = [pts[i] for i in o]; v = [v[i] for i in o]
        c = [sum(p[j] for p in pts[:-1]) / n for j in range(n)]
        xr = [2 * c[j] - pts[-1][j] for j in range(n)]; fr = f(xr)
        if fr < v[0]:
            xe = [3 * c[j] - 2 * pts[-1][j] for j in range(n)]; fe = f(xe)
            pts[-1], v[-1] = (xe, fe) if fe < fr else (xr, fr)
        elif fr < v[-2]: pts[-1], v[-1] = xr, fr
        else:
            xc = [(c[j] + pts[-1][j]) / 2 for j in range(n)]; fc = f(xc)
            if fc < v[-1]: pts[-1], v[-1] = xc, fc
            else: pts = [pts[0]] + [[(p[j] + pts[0][j]) / 2 for j in range(n)] for p in pts[1:]]; v = [v[0]] + [f(p) for p in pts[1:]]
    return pts[0], v[0]
for m, x0 in (('M0', [4400, 5100, 150]), ('M1', [4400, 5100, 150, 0]), ('M3', [4400, 5100, 150, 0, 0])):
    th, f = nelder(lambda t: nll(t, m), x0, [100, 100, 50] + [80] * (len(x0) - 3))
    print(m, 'lo %.0f hi %.0f sigma %.0f' % (th[0], th[1], abs(th[2]) + 20), 'shifts', [round(x) for x in th[3:]], 'AIC %.1f' % (2 * f + 2 * len(x0)))
