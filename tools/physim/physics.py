"""First-principles numbers for SHOOTER-MATH-33541.md sections 11-18: motor, PIDF, ball contact,
rubber compounds, flight, feeding, statistics. Run: python tools/physim/physics.py"""
from math import pi, sqrt, erf, exp, tanh, comb, atan2, cos, sin, radians

RPM = 2 * pi / 60
A, B, C = 12281.39, 2563.13, 158.58
J_CAD = 950e-7
print("== 11 DC motor from the goBILDA 5203 spec ==")
Ts, Is, If, Wf = 0.144, 9.2, 0.25, 6000 * RPM
R = 12 / Is; kt = Ts / Is; ke = (12 - If * R) / Wf
print(f"R {R:.3f} ohm, kt {kt:.5f} Nm/A, ke {ke:.5f} V s/rad, free {Wf:.1f} rad/s, Pmax {Ts*Wf/4:.1f} W at {Wf/2/RPM:.0f} rpm")
A_th = Ts / J_CAD / RPM
print(f"A from spec + CAD inertia: {A_th:.0f} rpm/s (measured {A:.0f}, ratio {A/A_th:.3f}); J if torque is spec: {Ts/(A*RPM):.3e}")
J = J_CAD
tq = lambda rpms: rpms * RPM * J          # rpm/s -> N m
BE = A / 6; BF = B - BE
for V in (12.9, 12.4):
    push = A * V / 12 - BE * 4.45; drag = BF * 4.45 + C
    w = 4450 * RPM
    print(f" {V} V at 4450: motor torque {tq(push)*1000:.1f} mNm -> {tq(push)*w:.1f} W, drag {tq(drag)*1000:.1f} mNm -> {tq(drag)*w:.1f} W, net {tq(push-drag)*w:.1f} W")
print(f" C as torque {tq(C)*1000:.2f} mNm; viscous B_fr {tq(BF/1000)*1e6:.2f} uNm per rpm")
Pnet1 = tq(A * 12.4 / 12 - BE * 4.45 - BF * 4.45 - C) * 4450 * RPM
Pnet2 = tq(2 * A * 12.4 / 12 - 2 * BE * 4.45 - BF * 4.45 - C) * 4450 * RPM
print(f" recovery of 0.97 J: 1 motor {0.97/Pnet1*1000:.0f} ms ({Pnet1:.1f} W), 2 motors {0.97/Pnet2*1000:.0f} ms ({Pnet2:.1f} W); 75 ms gap returns {Pnet1*0.075:.2f} J")
print(f" battery: 1.6 V / 9.2 A = {1.6/9.2:.3f} ohm; supply 0.5 V -> {0.5/(1.6/9.2):.1f} A")

print("\n== 12 controller ==")
tau = 1000 / B
kP = (tau / 0.07 - 1) / (A * tau)
print(f"tau {tau:.4f}, kP {kP:.3e} (clip 2e-4..3e-3), kF {B/1000/A:.3e}, kS {C/A:.4f}, 1/kF {A*1000/B:.0f} rpm per unit power")
print(f" closed-loop tau check: tau/(1+kP*A*tau) = {tau/(1+kP*A*tau):.3f}")
print(f" Euler step 0.4 ms: k*dt = {B/1000*0.0004:.5f}; one-step error vs exact ~ (k dt)^2/2 = {(B/1000*0.0004)**2/2:.1e}")

print("\n== 13 ball contact ==")
m, Rb = 0.0245, 2.8 * 0.0254 / 2
I = 2 / 3 * m * Rb ** 2
rr = 0.025
print(f"ball R {Rb*1000:.2f} mm, I shell {I:.3e} kg m2, roller r {rr*1000:.0f} mm")
w0 = 4438
vs = w0 * RPM * rr
v = vs / 2
print(f"window centre 4438 rpm: roller surface {vs:.3f} m/s, rolling exit v {v:.3f} m/s, ball spin {v/Rb:.0f} rad/s = {v/Rb/RPM:.0f} rpm")
print(f"dv/drpm = rr/2*2pi/60 = {rr/2*RPM*1000:.4f} mm/s per rpm; 4278 -> {4278*RPM*rr/2:.3f}, 4598 -> {4598*RPM*rr/2:.3f}, sigma 117 -> {117*RPM*rr/2:.3f} m/s ({117/4438*100:.1f}%)")
for v0 in (0.0, 1.0, 2.9):
    Pr = m * (5 * v / 3 - v0) / 2; Pb = m * (v / 3 - v0) / 2
    W = vs * Pr; KE = 5 / 6 * m * v * v - 0.5 * m * v0 * v0
    for Jx, nm in ((J_CAD, "CAD J"), (Ts / (A * RPM), "J from A")):
        dw = rr * Pr / Jx / RPM
        print(f" v0 {v0:.1f}: roller impulse {Pr*1000:.1f} mNs, bar {Pb*1000:+.1f} mNs, roller work {W:.3f} J, ball KE gain {KE:.3f} J, heat {W-KE:.3f} J, drop ({nm}) {dw:.0f} rpm")
print(f" with the moving front stack 2.9 m/s behind: v = (vs+2.9)/2 = {(vs+2.9)/2:.2f} m/s = +{2.9/2:.2f} m/s, worth {2*1.45/rr/RPM:.0f} roller rpm")

def contact(N, mur, mub, L, v0, vback=0.0, slip=0.05, dt=2e-6, Jx=J_CAD, wr0=4438 * RPM):
    x, vb, wb, wr, t, heat = 0.0, v0, 0.0, wr0, 0.0, 0.0
    E0 = 0.5 * Jx * wr * wr
    while x < L and t < 0.05:
        ur = wr * rr - (vb + wb * Rb); ub = vback - (vb - wb * Rb)
        Fr = mur * N * tanh(ur / slip); Fb = mub * N * tanh(ub / slip)
        vb += (Fr + Fb) / m * dt; wb += Rb * (Fr - Fb) / I * dt
        wr -= Fr * rr / Jx * dt
        heat += (abs(Fr * ur) + abs(Fb * ub)) * dt
        x += max(vb, 0) * dt; t += dt
    return vb, wb * Rb / max(vb, 1e-9), (wr0 - wr) / RPM, t, heat, wr * rr / 2
print(" numeric contact (bar fixed, entry 1.0 m/s, slip 0.05 m/s), exit speed / spin ratio / drop / time:")
print("   L mm   N N   mu   v exit  wR/v  drop rpm  t ms")
for L in (0.03, 0.066):
    for N in (5, 10, 20, 30):
        for mu in (0.4, 0.8):
            ve, sr, dr, tc, h, vr = contact(N, mu, mu, L, 1.0)
            print(f"   {L*1000:4.0f} {N:5.0f} {mu:4.1f}  {ve:6.3f}  {sr:4.2f}  {dr:6.0f}  {tc*1000:5.1f}  {ve/vr*100:5.1f}% of rolling  heat {h:.2f} J")
# grip needed to reach rolling in L: slip phase 1 (bar slip -> 0) then phase 2 (roller slip -> 0)
for L in (0.03, 0.066):
    for mu in (0.4, 0.8):
        lo, hi = 0.5, 80.0
        for _ in range(40):
            mid = (lo + hi) / 2
            r_ = contact(mid, mu, mu, L, 1.0)
            if r_[0] > 0.98 * r_[5]: hi = mid
            else: lo = mid
        print(f" rolling within 2% by L={L*1000:.0f} mm, mu {mu}: N >= {hi:.1f} N (k at 0.15 in = {hi/(0.15*0.0254):.0f} N/m)")
# exit speed sensitivity to N when grip-limited
for L, mu in ((0.03, 0.4),):
    a = contact(5, mu, mu, L, 1.0)[0]; b = contact(5.5, mu, mu, L, 1.0)[0]
    print(f" grip-limited (L 30 mm, mu 0.4, N 5): +10% N -> exit +{(b-a)/a*100:.1f}% = {(b-a)/(rr/2*RPM):.0f} rpm-equivalent")

print("\n== 14 compounds ==")
def gent(S): return 0.0981 * (56 + 7.62336 * S) / (0.137505 * (254 - 2.54 * S))
for S in (15, 30):
    print(f" Shore {S}A -> E ~ {gent(S):.3f} MPa (Gent)")
print(f" 30A/15A stiffness ratio {gent(30)/gent(15):.2f}")
for k in (3000, 6000, 10000):
    print(f" ball k {k} N/m: N at 0.10 in {k*0.00254:.1f}, 0.15 in {k*0.00381:.1f}, 0.20 in {k*0.00508:.1f} N")
ks = 6000; kw15 = 6000; kw30 = kw15 * gent(30) / gent(15)
for nm, kw in (("15A", kw15), ("30A", kw30)):
    ke_ = 1 / (1 / ks + 1 / kw)
    print(f" series ball 6000 + wheel {nm} {kw:.0f}: k {ke_:.0f} N/m, N at 4.3 mm {ke_*0.0043:.1f} N, ball share of squeeze {ke_/ks*100:.0f}%")

print("\n== 15 flight ==")
rho, g = 1.204, 9.81
Aball = pi * Rb ** 2
for Cd in (0.45, 0.5, 0.6):
    print(f" Cd {Cd}: terminal {sqrt(2*m*g/(rho*Cd*Aball)):.1f} m/s")
print(f" area {Aball*1e4:.2f} cm2, weight {m*g:.4f} N")
def fly(v0, th, Cd=0.5, spin=True, xs=(0.5, 1.0, 1.5, 2.0), dt=1e-4):
    vx, vy = v0 * cos(radians(th)), v0 * sin(radians(th))
    om = v0 / Rb if spin else 0.0           # topspin, rolled off the bar
    x = y = t = 0.0; out = {}; ymax = 0
    def acc(vx, vy):
        sp = sqrt(vx * vx + vy * vy)
        S = om * Rb / sp
        CL = S / (2.022 * S + 0.981) if spin else 0.0
        q = 0.5 * rho * Aball * sp / m
        ax = -q * Cd * vx + q * CL * vy        # topspin: lift = speed x (0,0,-1) rotated: (vy, -vx)
        ay = -g - q * Cd * vy - q * CL * vx
        return ax, ay
    while t < 3:
        k1 = acc(vx, vy); k2 = acc(vx + k1[0] * dt / 2, vy + k1[1] * dt / 2)
        k3 = acc(vx + k2[0] * dt / 2, vy + k2[1] * dt / 2); k4 = acc(vx + k3[0] * dt, vy + k3[1] * dt)
        nvx = vx + dt / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]); nvy = vy + dt / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
        nx, ny = x + (vx + nvx) / 2 * dt, y + (vy + nvy) / 2 * dt
        for X in xs:
            if x < X <= nx and X not in out: out[X] = (y + (ny - y) * (X - x) / (nx - x), t)
        x, y, vx, vy, t = nx, ny, nvx, nvy, t + dt
        ymax = max(ymax, y)
        if y < -1.0: break
    return out, ymax, x
vc = 4438 * RPM * rr / 2
print(f" exit {vc:.2f} m/s; no air: peak {vc**2*sin(radians(60))**2/2/g:.3f} m, range {vc**2*sin(radians(120))/g:.2f} m at 60 deg")
for th in (50, 60, 70):
    for spin in (False, True):
        o, ym, _ = fly(vc, th, spin=spin)
        s = "  ".join(f"x{X}: {o[X][0]*100:+5.0f} cm" for X in sorted(o))
        print(f" {th} deg {'topspin' if spin else 'no spin'}: peak {ym*100:.0f} cm | {s}")
print(" height change per +100 rpm (cm), Cd 0.5, topspin:")
for th in (50, 60, 70):
    lo_, _, _ = fly(vc - 50 * RPM * rr / 2, th); hi_, _, _ = fly(vc + 50 * RPM * rr / 2, th)
    print(f"  {th} deg: " + "  ".join(f"x{X}: {(hi_[X][0]-lo_[X][0])*100:+.1f}" for X in sorted(hi_) if X in lo_))
o0, _, _ = fly(vc, 60, spin=False); o1, _, _ = fly(vc, 60, spin=True)
print(f" topspin vs none at 60 deg, x1.5: {(o1[1.5][0]-o0[1.5][0])*100:+.0f} cm")
oa, _, _ = fly(vc, 60, Cd=0.45); ob, _, _ = fly(vc, 60, Cd=0.6)
print(f" Cd 0.45 vs 0.6 at 60 deg, x1.5: {(oa[1.5][0]-ob[1.5][0])*100:+.1f} cm")
# rpm-equivalent of Cd change at 60 deg
l60, _, _ = fly(vc - 50 * RPM * rr / 2, 60); h60, _, _ = fly(vc + 50 * RPM * rr / 2, 60)
per = (h60[1.5][0] - l60[1.5][0]) / 100
print(f"  at 60 deg x1.5: Cd 0.45 vs 0.6 = {(oa[1.5][0]-ob[1.5][0])/per:.0f} rpm-equivalent; topspin on/off = {(o1[1.5][0]-o0[1.5][0])/per:.0f} rpm")
for dth in (1, 2):
    p1, _, _ = fly(vc, 60 + dth)
    print(f"  launch angle +{dth} deg at 60, x1.5: {(p1[1.5][0]-o1[1.5][0])*100:+.1f} cm = {(p1[1.5][0]-o1[1.5][0])/per:.0f} rpm-equivalent")

for N in (10, 20):
    for mu in (0.4, 0.8):
        a = contact(N, mu, mu, 0.03, 1.0)[0]; b = contact(N * 1.1, mu, mu, 0.03, 1.0)[0]
        print(f" L 30 mm, N {N}, mu {mu}: +10% grip -> exit {(b-a)/a*100:+.1f}% = {(b-a)/(rr/2*RPM):.0f} rpm-equivalent")
for v0 in (0.5, 1.0, 1.5):
    print(f" entry {v0} m/s, N 20, mu 0.8, L 66: drop {contact(20, 0.8, 0.8, 0.066, v0)[2]:.0f} rpm, exit {contact(20, 0.8, 0.8, 0.066, v0)[0]:.3f}")
print("\n== 16 feeding ==")
vst = 1150 * RPM * 0.024
print(f" front stack 1150 rpm x 24 mm = {vst:.2f} m/s at 12 V")
for gap in (0.097, 0.072, 0.067):
    print(f"  gap {gap*1000:.0f} ms: one diameter in that time = {0.0711/gap:.2f} m/s = {0.0711/gap/vst*100:.0f}% of the wheel speed; wheel moves {vst*gap*1000:.0f} mm")

print("\n== 17 statistics ==")
def wilson(k, n, z=1.96):
    p = k / n; d = 1 + z * z / n; c = (p + z * z / (2 * n)) / d
    h = z * sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return c - h, c + h
for k, n, nm in ((6, 27, "per-pollen all 4"), (0, 26, "nonstop all 4"), (1, 19, "slip, stop <=40 ms"), (27, 80, "slip, stop >40 ms")):
    lo, hi = wilson(k, n); print(f" {nm}: {k}/{n} = {k/n*100:.0f}%, 95% CI {lo*100:.0f}-{hi*100:.0f}%")
def fisher(a, b, c, d):          # two-sided, table [[a,b],[c,d]]
    n1, n2, k = a + b, c + d, a + c
    def pr(x): return comb(n1, x) * comb(n2, k - x) / comb(n1 + n2, k)
    p0 = pr(a); return sum(pr(x) for x in range(max(0, k - n2), min(k, n1) + 1) if pr(x) <= p0 * (1 + 1e-9))
print(f" Fisher exact, slips 1 of 19 vs 27 of 80: p = {fisher(1, 18, 27, 53):.4f}")
p = 0.6948
dist = [comb(4, k) * p ** k * (1 - p) ** (4 - k) for k in range(5)]
print(" binomial IN count at p 0.695: " + " ".join(f"{k}:{dist[k]*100:.1f}%" for k in range(5)) + f" | x27 bursts: " + " ".join(f"{k}:{27*dist[k]:.1f}" for k in range(5)))
p2 = 2.67 / 4
d2 = [comb(4, k) * p2 ** k * (1 - p2) ** (4 - k) for k in range(5)]
print(" binomial at the robot's 2.67/4 = 0.6675: " + " ".join(f"{k}:{27*d2[k]:.1f}" for k in range(5)) + " (robot: 4 IN 6, 3 IN 11, 0 IN 0)")
sd1 = sqrt(4 * p2 * (1 - p2)); p3 = 1.27 / 4; sd2 = sqrt(4 * p3 * (1 - p3))
se = sqrt(sd1 ** 2 / 27 + sd2 ** 2 / 26)
print(f" IN/burst SD (binomial) per-pollen {sd1:.2f}, nonstop {sd2:.2f}; difference 1.40 +- {se:.2f} (z = {1.40/se:.1f})")
print(f" bursts needed to see a 10-point change in all-4 (22 -> 32%), 80% power: n = {((1.96*sqrt(2*0.27*0.73)+0.84*sqrt(0.22*0.78+0.32*0.68))/0.10)**2:.0f} per side")

print("\n== 20 battery ==")
from math import log
topV = lambda V: (A * V / 12 - C) * 1000 / B
Vfor = lambda w: (B * w / 1000 + C) * 12 / A
for w, nm in ((4278, "window bottom"), (4438, "window centre"), (4598, "window top"), (4638, "centre + 200 rpm headroom")):
    print(f" full power reaches {w} ({nm}) from {Vfor(w):.2f} V (loaded)")
print(f" top speed {A*1000/12/B:.0f} rpm per volt; push {A/12:.0f} rpm/s per volt")
for V in (13.0, 12.6, 12.4, 12.2, 12.0, 11.8, 11.6, 11.4):
    T = topV(V); t = log((T - 4200) / (T - 4450)) / (B / 1000)
    print(f"  {V:4.1f} V: top {T:4.0f}, 4200 -> 4450 in {t*1000:4.0f} ms, accel at 4450 {A*V/12-B*4.45-C:5.0f} rpm/s")
k = B / 1000
print(f" voltage read 0.25 s old: 60 ms prediction off {A*1000/12/B*(1-exp(-k*0.06)):.0f} rpm per volt (0.67 V sag: {0.67*A*1000/12/B*(1-exp(-k*0.06)):.0f} rpm)")
print(f" drive motors at stall 4 x 9.2 A x 0.15 ohm = {4*9.2*0.15:.1f} V; burst: (3.5-1.8) A shooter + 2.9 A supply = {(3.5-1.8+2.9)*0.15:.2f} V")
pin = lambda s: 0.73 * (0.5 * (1 + erf((4598 - s) / 117 / sqrt(2))) - 0.5 * (1 + erf((4278 - s) / 117 / sqrt(2)))) + 0.09
for V in (13.2, 13.4, 13.7, 14.0):
    tr = max(0, V - 13.2) * 180; q = pin(4438 - tr)
    print(f"  per-pollen aims at {V} V (hold load): -{tr:.0f} rpm -> {4*q:.2f} IN/burst, all 4 {100*q**4:.0f}%")
