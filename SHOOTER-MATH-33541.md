# FTC 33541 shooter: every equation, with the numbers

Everything the robot code, the simulator (`tools/physim/PhySim2.java`) and the 19 Dec analysis
calculate, with the values plugged in. Speeds are flywheel rpm, accelerations rpm/s, time s
(ms where marked), voltage V. Numbers are for the 19 Dec build unless marked.

Symbols:

```
ω      flywheel speed (rpm)                    u      motor power, 0..1
V      battery voltage (V)                      t      time (s)
A,B,C  flywheel model constants (Shooter Test)  J      spinning inertia (kg·m²)
s      speed a pollen leaves at (rpm)           LO,HI  scoring window edges (rpm)
σ      landing scatter (rpm)                    r      share of pollen that land at random
```

---

## 1. Flywheel model (`control/FlywheelModel.java`)

One motor (goBILDA 5203, 6000 rpm), 10T:10T chain (1:1), roller + 60 mm steel flywheel:

```
dω/dt = A·u·V/12 − B·ω/1000 − C
```

Shooter Test calibration, 19 Dec 01:54:  A = 12281.39   B = 2563.13   C = 158.58

**Top speed** (dω/dt = 0, u = 1):

```
ω_top = (A·u·V/12 − C) · 1000 / B

12.0 V: (12281.39 − 158.58) · 1000 / 2563.13 = 4730 rpm
12.5 V: 4929     12.9 V: 5089     13.4 V: 5289
```

**Prediction** (exact solution with constant u, used to time the supply release):

```
ω∞ = ω_top(u, V)          k = B/1000 = 2.563 /s         time constant τ = 1/k = 0.390 s
ω(t) = ω∞ + (ω0 − ω∞) · e^(−k·t)

example: from 4300 at full power, 12.9 V, 60 ms later: 5089 + (4300 − 5089)·e^(−2.563·0.06) = 4412
```

Above ω∞ the motor does not brake (FLOAT): it coasts, `ω(t) = floor + (ω0 − floor)·e^(−t/SHOOTER_COAST_TAU)`.

**Power to hold a speed** (steady state at ω_aim):

```
u_hold = (B·ω_aim/1000 + C) / A · 12/V
at 4450 rpm, 12.9 V: (2563.13·4.45 + 158.58) / 12281.39 · 12/12.9 = 0.876

controller near the aim:  u = clip( (u_hold + kP·(ω_aim − ω)) · 12/V , 0, 1 )
far below the aim:        u = 1   (full power; bang-bang)
kF = (B/1000)/A
```

**Acceleration left at a speed** (full power):

```
dω/dt at 4450, 12.9 V: 12281.39·12.9/12 − 2563.13·4.45 − 158.58 = 13202 − 11406 − 159 = 1638 rpm/s
dω/dt at 4450, 12.4 V (supply running, 0.5 V sag):                                   1126 rpm/s
dω/dt at 4830, 12.9 V:  664 rpm/s        at 4000, 12.9 V: 2791 rpm/s
```

---

## 2. Speed sensor

The hub reports encoder ticks/s averaged over ~50 ms, 28 ticks per motor turn, 1:1 to the roller:

```
1 tick per 50 ms = 20 ticks/s = 20/28 · 60 = 42.86 rpm   (the smallest speed step)
```

So a speed change shows ~30 ms late (`SHOT_SENSOR_LAG = 0.03`), and the detector compares with
the power applied 30 ms earlier.

---

## 3. Hit and touch detection (`tuning/PollenDetector.java`)

Each loop i (about every 8–14 ms):

```
missing_i = ω_pred(ω_(i−1), u(t_(i−1) − 0.03), Δt, V) − ω_i       (model speed minus measured)
r         = Σ missing over the last 20 ms
fall      = max(ω over the last 80 ms) − ω_i

sure hit:      r > 130  and  fall ≥ 160  and  t − t_lastHit ≥ 0.055  and supply fed within 0.5 s
likely touch:  r > 40   and  fall ≥ 85   and  t − t_lastHit ≥ 0.055  and supply fed within 0.5 s
pollen speed = the highest ω of the last 80 ms (speed right before it touched)
```

Replayed on the three 19 Dec logs through the real detector (183 hits of pollen 1–3):

| Likely-touch thresholds (r, fall) | Flagged first | Before the sure hit (median, 10–90%) | False flags |
|---|---|---|---|
| 130, 160 (= sure hit) | 4 | 14 ms | 0 |
| 80, 85 | 162 | 14 ms (7–36) | 2 |
| **40, 85 (used)** | **173** | **18 ms (7–39), max ~80** | **3** |

---

## 4. Per-pollen release (`tuning/BurstController.java`)

After pollen k's hit the supply holds pollen k+1, and releases it at the first loop where:

```
t − t_hit ≥ 0.03                                   (speed reading still falling; POLLEN_DROP_S)
u' = 1 if ω < aim − 15, else u_hold
| ω_pred(ω, u', 0.06 s) − aim | ≤ 60                (at its aim when it touches; POLLEN_LEAD_S, POLLEN_TOL_RPM)
   or held ≥ 0.6 s, or the flywheel stopped climbing below the aim
```

Early stop (from 57da7c0): stop the supply at the first likely touch; if no sure hit in 0.1 s, run on.

```
old stop ≈ touch + 52 ms (sure hit seen, median) + ~10 ms (one loop late)  ≈ touch + 61 ms (measured 34–80)
new stop ≈ touch + (52 − 18) + 0                                           ≈ touch + 34 ms
```

---

## 5. Energy taken by one pollen

```
J = 950 g·cm² = 950·10⁻⁷ = 9.5·10⁻⁵ kg·m²        (flywheel 551 + tube ~205 + hubs ~100 + shaft ~50)
ω = 4450 rpm · 2π/60 = 466.0 rad/s
E = ½·J·ω² = ½ · 9.5·10⁻⁵ · 466.0² = 10.3 J stored
```

A drop of Δω rpm takes:

```
ΔE = ½·J·(ω² − (ω − Δω)²)
220 rpm: 0.99 J (9.6% of E)          290 rpm: 1.30 J (12.6% of E)
small-drop form: Δω = ΔE / (J·ω) = 1.0 / (9.5·10⁻⁵ · 466) = 22.6 rad/s = 216 rpm per joule
```

Where that joule goes (estimate: ball 24.5 g, 2.8 in = 71.1 mm, R = 35.6 mm, roller r = 25 mm):

```
roller surface speed  v_s = ω·r = 466 · 0.025 = 11.65 m/s
ball centre (rolls on a fixed surface)  v = v_s/2 = 5.83 m/s
moving:   ½·m·v²               = ½ · 0.0245 · 5.83²   = 0.416 J
spinning: ½·(⅔·m·R²)·(v/R)² = ⅓·m·v² (thin shell)    = 0.277 J
total ≈ 0.69 J; the rest of the ~1 J is squeeze and slip losses
```

So the drop per pollen is set by the shot itself (the ball must leave this fast). Only more
stored energy (J·ω²) or more motor power during the gaps makes it smaller.

---

## 6. Why a nonstop burst spreads ~670 rpm

Per pollen:

```
Δω_net ≈ − drop + (dω/dt) · gap
real gaps (supply full speed): 97 / 72 / 67 ms;   recovery at 4450, 12.4 V: 1126 · 0.075 ≈ 84 rpm
real seen speeds, 19 Dec nonstop: 4743 / 4454 / 4275 / 4070  →  drops 290 / 178 / 206 = 674 rpm
scoring window: 4598 − 4278 = 320 rpm wide
```

Simulator burst model (nonstop, flywheel at full power, 0.5 ms steps):

```
dω/dt = A·u·V/12 − B·ω/1000 − C,  u = 1
V = V_oc − 1.6·u·max(0, 1 − ω/ω_top) − 0.5 (supply) − 0.3 (while a pollen is in contact)
each touch removes DROP = 520 · 0.65 = 338 rpm over 25 ms
gaps between touches = 0.097, 0.072, 0.067 s · 12/V
```

Forced start speed, 12.9 V: the spread from pollen 1 to 4 is 613–808 rpm for any start from
4400 to 4900. The best start (4550–4600) gives Σ P(IN) = 1.32 per burst; 12.5 V: 1.24;
13.4 V: 1.44; all 4 IN under 1% at every voltage.

---

## 7. Mechanical options

Split B into the motor's own back-EMF part and the roller/drive drag. A bare 6000 rpm motor at
12 V reaches 6000 rpm, so its back-EMF term must cancel A there:

```
B_emf = A / 6000 · 1000 = 12281.39 / 6 = 2046.9
B_fr  = B − B_emf = 2563.13 − 2046.9 = 516.2         C = 158.58 is drag too
```

At 4450 rpm:

```
motor push = A·V/12 − B_emf·4.45          drag = B_fr·4.45 + C = 2297 + 159 = 2456
12.9 V: push 13202 − 9109 = 4094, net 1638, drag takes 2456/4094 = 60%
12.4 V: push 12691 − 9109 = 3582, net 1126, drag takes 69%
```

How each change enters the model:

```
n motors:                 A → n·A,   B_emf → n·B_emf
roller geared g:1 up:     A → A/g,   B_emf → B_emf/g²     (roller turns g× the motor)
drag × f:                 B_fr → f·B_fr,  C → f·C
k× the inertia:           everything ÷ k   (dω/dt and the drop per pollen)
```

Results at 4450 rpm, 12.4 V (top speed at 12.9 V):

| Change | dω/dt (rpm/s) | Top speed |
|---|---|---|
| Now | 1126 | 5089 |
| Drag halved | 3582 − 1228 = 2354 | 5693 |
| Geared 1.5:1 up | 8461 − 4048 − 2456 = 1956 | 6061 |
| Geared + drag halved | 3184 | 7469 |
| 2 motors | 7164 − 2456 = 4708 | 5693 |
| 2× inertia | 1126 / 2 = 563 | 5089 |
| 2 motors + 2× inertia | 2354 | 5693 |

Best gear ratio (motor only): the motor's push at the roller is proportional to (1 − a/g)/g with
a = 4450/6000 = 0.742. Setting the derivative to zero gives g* = 2a = 1.48, where it is
0.337 instead of 0.258 at 1:1 (+31%; with the drag included +74%).

Each row's burst then goes through §6 and §8 for the IN numbers in the README.

---

## 8. Where pollen land

### 8a. The robot's scoring window (`tuning/ShotWindow.java`)

Logistic edges, fitted to the reports (19 Dec base + the team's own reports):

```
sig(x) = 1 / (1 + e^(−x))
chanceIn(v, k) = sig((v + shift_k − Lo) / s_lo) · sig((Hi − v − shift_k) / s_hi)

each edge: maximise  Σ_IN log sig(±(v − e)/s)  +  Σ_LOW-or-HIGH log sig(∓(v − e)/s)  over e and s
each pollen's shift: maximise  log-likelihood − shift² / (2·250²)     (pulled toward 0)
```

Plans:

```
nonstop:    start s* = argmax over s ≤ top − 30 of  Σ_k chanceIn(s − offset_k, k)
            offsets (19 Dec base) = 0, 290, 468, 674
per-pollen: aim_k = middle of { v : chanceIn(v, k) ≥ max − 0.005 },  pollen 2–4 at most top − 200;
            plus the driver's trim
```

### 8b. The analysis and simulator landing model

A pollen leaving at true speed s:

```
lands at x = s + N(0, σ)
P(IN | s)   = (1 − r)·[Φ((HI − s)/σ) − Φ((LO − s)/σ)] + r/3
P(LOW | s)  = (1 − r)·Φ((LO − s)/σ) + r/3
P(HIGH | s) = (1 − r)·[1 − Φ((HI − s)/σ)] + r/3
Φ = standard normal CDF
```

Fitted by maximum likelihood on 80 reported pollen of the 19 Dec nonstop bursts, with the speed
the robot reads corrected to the true speed (true = seen − 11 / 67 / 139 / 118 rpm for pollen 1–4,
the sensor lag in a nonstop burst):

| Fit | LO | HI | σ | r | log-likelihood |
|---|---|---|---|---|---|
| Seen speed | 4331 | 4628 | 68 | 0.32 | −62.7 |
| **True speed (used)** | **4278** | **4598** | **117** | **0.27** | **−60.9** |
| No random share, one Gaussian | | | 354 | 0 | −69.4 |

Per burst:

```
expected IN = Σ_k P(IN | s_k)          P(all 4 IN) = Π_k P(IN | s_k)   (pollen independent)
```

**The ceiling** (every pollen at the window centre, s = (4278 + 4598)/2 = 4438):

```
Φ(160/117) = Φ(1.368) = 0.9143       in the window: 2·0.9143 − 1 = 0.8285
P(IN) = 0.73 · 0.8285 + 0.27/3 = 0.6948
expected IN = 4 · 0.6948 = 2.78         all 4 = 0.6948⁴ = 0.233 = 23%
```

Same formula, other landing qualities:

| r | σ 117 | σ 80 | σ 50 |
|---|---|---|---|
| 0.27 | 2.78 IN, 23% | 3.15, 38% | 3.28, 45% |
| 0.15 | 3.02, 32% | 3.45, 55% | 3.60, 65% |
| 0.05 | 3.22, 42% | 3.69, 73% | 3.86, 87% |

---

## 9. The supply stop, measured (19 Dec test, 39 bursts)

Touch time = the last loop before the speed reading starts its fall. From the shooter log:

| Touch → supply stop | Next pollen came in during the hold | This pollen reported IN |
|---|---|---|
| 0–40 ms | 1 of 19 (5%) | 13 of 14 |
| 40–55 ms | 7 of 18 (38%) | 7 of 13 |
| 55–70 ms | 8 of 25 (32%) | 13 of 16 |
| 70+ ms | 12 of 37 (32%) | 22 of 27 |

Simulator supply model (B19):

```
pollen k+1 touches after need_k seconds of supply running:  need = 0.097, 0.072, 0.067 (± 0.009)
running time counts at rate max(1, V/12); after a stop the stack still moves for COAST (+ 10 ms
for the old one-loop-late stop)
COAST fitted to the robot's 27% coming in during a hold (old code, 12.9 V):
  0 ms → 16%    5 ms → 27% (used)    10 ms → 35%    20 ms → 44%
```

---

## 10. Matching the phone videos to the logs (19 Dec)

The videos are 4× slow motion (29 fps files):

```
real time = video time / 4
burst 2:  0.30 s → 75 ms (log 71)      1.85 s → 462 ms (log 434)
burst 4:  0.50 s → 125 ms (log 130)    1.60 s → 400 ms (log 397)
```

The time between videos (37 / 59 / 43 s) equals the time between bursts 2→3→4→5 of the 13:32 hub
run (37.5 / 58.3 / 42.3 s). The phone clock is ~42 s behind the laptop. The hub's clock reads the
laptop's time − 14 h.
