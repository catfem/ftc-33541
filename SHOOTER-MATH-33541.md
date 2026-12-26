# FTC 33541 shooter: every equation, with the numbers

Everything the robot code, the simulator (`tools/physim/PhySim2.java`) and the 19 Dec analysis
calculate, with the values plugged in. Speeds are flywheel rpm, accelerations rpm/s, time s
(ms where marked), voltage V. Numbers are for the 19 Dec build unless marked.

- Sections 1–10: what the robot code and the simulator run on, fitted to the robot's logs.
- Sections 11–19: the physics from first principles: motor and battery, the PIDF, how the ball
  is squeezed and gripped, the rubber compounds and the fabric, the flight, the feed, the whole
  chain with its scatter budget, the statistics of the tests, and the simulator step by step.
- Section 20: the battery, measured in the logs, and what it does to the shots.
- Section 21: the exit, the new cross-bar of the 19 Dec evening CAD ("Car (1).step"), in a 2D
  contact model of one pollen (`python tools/physim/exit2d.py`).
  Where a number is an estimate (not measured on this robot) it is marked **(est.)**.
  Script for sections 11–18 and 20: `python tools/physim/physics.py`.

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

Each loop i (~25 ms with the drive, 5–7 ms without; changed 22 Dec 2026, README "The pollen counter"):

```
missing_i = ω_pred(ω_(i−1), u(t − 0.03), Δt, V) − ω_i             (model speed minus measured, in 6 ms steps)
M         = Σ missing
lost      = M(t) − M(t − 0.065)                                     (between readings: a straight line)
fall      = max(ω over the last 80 ms) − ω_i

sure hit:      lost > 140  and  fall ≥ 100  and  t − t_lastHit ≥ 0.068  and supply fed within 0.5 s
one more:      M − M_start ≥ 310·(pollen so far) + 125  and  lost > 140  and  t − t_lastHit ≥ 0.068
hit over:      less than 20 rpm lost in the last 20 ms, or 0.5 s
likely touch:  lost in the last 20 ms (or loop) > 40  and  fall ≥ 85  and  t − t_lastHit ≥ 0.068  and supply fed within 0.5 s
pollen speed = the highest ω of the last 80 ms (speed right before it touched)
```

The likely-touch thresholds, from the detector before 22 Dec (sure hit: 130 rpm in 20 ms, fall 160):

Replayed on the three 19 Dec logs through the real detector (183 hits of pollen 1–3):

| Likely-touch thresholds (r, fall) | Flagged first | Before the sure hit (median, 10–90%) | False flags |
|---|---|---|---|
| 130, 160 (= sure hit) | 4 | 14 ms | 0 |
| 80, 85 | 162 | 14 ms (7–36) | 2 |
| **40, 85 (used)** | **173** | **18 ms (7–39), max ~80** | **3** |

---

## 4. Per-pollen release (`tuning/BurstController.java`)

After pollen k's hit the supply holds pollen k+1, and releases it at the first loop where (23 Dec 2026):

```
supply speed s:   ds/dt = (V/12 − s) / 0.06 s,   far moved = ∫ s dt           (control/FeedMotor, SUPPLY_SPIN_S; braking 0.02 s)
battery then:     V = V_now − 0.166 · (6.4 · (1 − s) + 1.05 + the intake's push)   (SUPPLY_START_AMPS, SUPPLY_RUN_AMPS)
lead  = until far moved since the last touch = travel(k+1) = 0.068-0.072 s     (POLLEN_TRAVEL_S)
ω_arr = min(top of the window, ω_pred(ω, full power, lead, that battery))
        in the first 0.045 s after the hit the reading still falls (POLLEN_DROP_S): from the speed before it instead,
        ω_pred(ω_before − 330, full power, t − t_touch − 0.05)              (POLLEN_TAKES_RPM, POLLEN_CONTACT_S)
aim − 0 ≤ ω_arr ≤ the highest speed that scores as well as the aim, at least aim + 60   (POLLEN_TOL_RPM, POLLEN_OVER_RPM)
   or held ≥ 0.6 s, or the flywheel stopped climbing below the aim
```

Stop ahead (25 Dec): the supply stops 0.075 s of travel before pollen k+2 could touch behind the one on its way (`POLLEN_STOP_MARGIN_S`; 0.035 while
driving), and waits up to 0.06 s to see that one's hit. No hit: 0.02 s of travel more, and it looks again, twice per pollen; then it runs on.

The aims (`ShotWindow.planPerPollen`, 25 Dec): `best = max P(all 4 in)`; of all fours with `P ≥ (1 − g) · best` the fastest one (`g` = 0.02 from 12.8 V at rest, `BURST_GIVE_UP`; 0.005 up to 12.4 V, `BURST_GIVE_UP_WEAK`; a straight line in between), where the
seconds between two pollen are what the flywheel needs from `aim(k) − 330` back to the speed that is still `aim(k+1)` after the supply's start.
(Until then: the largest `ln P − 0.25 · seconds`, which gave pollen away for time.) Pollen 2-4 aim at most 100 rpm under the battery's top speed (200 while driving).

The speed at the touch, for the reports and the log (25 Dec):

```
ω_touch = mean of the readings from 115 to 55 ms before the hit is seen, each carried on by the model to the touch
```

The highest reading in that time, as before, is up to 40 rpm too high: of ~12 readings with 28 rpm of jitter the highest one is ~1.6 · 28 = 45 rpm over the mean.

Was it a pollen? 60 ms after the hit: `lost = ω the model expects without a pollen − mean reading`. A pollen takes ~330 rpm; `lost < 0.55 · 330 = 181` → the count goes back.
Real logs, 600 hits: 568 pollen, 32 not; at 181 rpm 2 false ones stay and 4 of the real ones go.

The window (`ShotWindow.fit`, 23 Dec): each window (low edge, width, softness; per pollen a shift z and a share q that falls short at any speed) weighs as much
as it makes the reports likely, times the prior `N(width; 471, 50) · N(z; 0, 100) · e^(−q/0.15)` (0.3 until 25 Dec). 15% of all pollen land anywhere (`SHOT_STRAY`). The chance is
the average over all of them. For the 120 reports: edges 4097-4581 rpm on average; pollen 4: "q = 0.3" is ~70 times likelier than "needs 125 rpm more".

Early stop (from 57da7c0): stop the supply at the first likely touch; if no sure hit in 0.06 s (0.1 until 24 Dec), run on.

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
total ≈ 0.69 J; the rest is heat from slipping while the ball gets up to speed (§13)
```

So the drop per pollen is set by the shot itself (the ball must leave this fast). Only more
stored energy (J·ω²) or more motor power during the gaps makes it smaller. §13 gets the same
200–300 rpm from momentum alone.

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

---

## 11. Motor and battery from first principles

goBILDA 5203 (6000 rpm, 1:1) spec at 12 V: stall torque τ_s = 0.144 N·m, stall current 9.2 A,
free current 0.25 A, free speed ω_f = 6000 rpm = 628.3 rad/s.

```
DC motor:  V = i·R + k_e·ω        τ = k_t·i
R   = 12 / 9.2               = 1.304 Ω
k_t = 0.144 / 9.2            = 0.01565 N·m/A
k_e = (12 − 0.25·1.304)/628.3 = 0.01858 V·s/rad
torque line: τ = τ_s·(u·V/12 − ω/ω_f)        (what FlywheelModel's A and B come from)
best power:  P_max = τ_s·ω_f/4 = 0.144·628.3/4 = 22.6 W, at 3000 rpm
```

From torque to the model (J in kg·m², 1 rpm/s = 2π/60 rad/s²):

```
A = τ_s / J · 60/(2π) = 0.144 / 9.5·10⁻⁵ · 9.549 = 14475 rpm/s   (spec + CAD inertia)
measured A = 12281 = 0.848 × that  →  either 85% of the spec torque reaches the roller (chain,
motor spread) or J = 0.144·9.549/12281 = 1.12·10⁻⁴ kg·m² (the logs can't tell which)
```

Power at 4450 rpm (466 rad/s), as torque = (rpm/s)·(2π/60)·J:

| | Motor torque | Motor power | Drag torque | Drag power | Left to speed up |
|---|---|---|---|---|---|
| 12.9 V | 40.7 mN·m | 19.0 W | 24.4 mN·m | 11.4 W | 7.6 W |
| 12.4 V (supply on) | 35.6 | 16.6 | 24.4 | 11.4 | 5.2 |

```
drag = viscous B_fr·ω + constant C:  5.14 µN·m per rpm  and  1.58 mN·m
time to put back one pollen's 0.97 J:   t = ΔE / P_net
   1 motor:  0.97 / 5.2 W  = 186 ms         (a 75 ms nonstop gap returns 5.2·0.075 = 0.39 J)
   2 motors: 0.97 / 21.8 W =  44 ms         (fits inside the 67–97 ms gaps)
```

Battery (the simulator's sag):

```
V = V_oc − R_b·I,     R_b = 1.6 V / 9.2 A = 0.174 Ω (battery + wires)
shooter: I = 9.2·u·(1 − ω/ω_top)     supply: 0.5 V = 2.9 A     a pollen in contact: 0.3 V more
```

---

## 12. Speed controller (PIDF, `control/PIDFController.java`)

```
e = ω_target − ω_measured
d_f ← 0.8·d_f + 0.2·(e − e_prev)/Δt                   (filtered derivative)
u   = kP·e + kI·∫e dt + kD·d_f + kF·ω_target + kS·sign(ω_target)
u   = clip(u, 0, V/12) · 12/V                          (battery-corrected)
```

The gains come from the flywheel model (`FlywheelModel.applyGains`):

```
kF = (B/1000)/A = 2.5631/12281.39 = 2.087·10⁻⁴   (1/kF = 4792 rpm per unit power)
kS = C/A        = 158.58/12281.39 = 0.0129
kF·ω + kS = (B·ω/1000 + C)/A = u_hold                 (the feedforward IS the hold power)
open loop:  τ = 1000/B = 0.390 s
P on a first-order plant:  τ_cl = τ/(1 + kP·A·τ)  →  kP = (τ/τ_cl − 1)/(A·τ)
SHOOTER_RESPONSE_TAU τ_cl = 0.07 s:  kP = (0.390/0.07 − 1)/(12281·0.390) = 9.55·10⁻⁴
                                     (kept within 2·10⁻⁴ … 3·10⁻³); kI = kD = 0
check: 0.390/(1 + 9.55·10⁻⁴·12281·0.390) = 0.070 s
```

During a burst the BurstController replaces this with full power (bang-bang) or `hold()` (§1).

---

## 13. Ball contact: squeeze, grip and the speed drop

The ball (R = 35.56 mm, m = 24.5 g, hollow: I = ⅔·m·R² = 2.07·10⁻⁵ kg·m²) is squeezed by δ
between the roller (r = 25 mm, fabric, surface speed v_s = ω·r) and a backing surface (the
cross-bar, fixed; or the front stack, moving at v_back).

**Forces** (the old `ShooterPlant` model, smoothed Coulomb friction):

```
normal force           N  = k·δ                       (k = ball + surface stiffness, §14)
slip at the roller     u_r = v_s − (v + ω_b·R)
slip at the backing    u_b = v_back − (v − ω_b·R)
friction               F_r = μ_r·N·tanh(u_r/0.05 m/s)      F_b = μ_b·N·tanh(u_b/0.05 m/s)
ball                   m·dv/dt = F_r + F_b                  I·dω_b/dt = R·(F_r − F_b)
roller                 J·dω/dt = (motor − drag) − F_r·r
```

**Once the ball rolls on both surfaces** (no slip, u_r = u_b = 0):

```
v   = (v_s + v_back)/2          ω_b·R = (v_s − v_back)/2
fixed bar:     v = v_s/2,  ω_b = v_s/(2R)   (topspin)
window centre 4438 rpm: v_s = 4438·(2π/60)·0.025 = 11.62 m/s → v = 5.81 m/s, ω_b = 163 rad/s (1560 rpm)
one roller rpm = (2π/60)·0.025/2 = 1.309 mm/s of ball speed
   window 4278–4598 rpm = 5.60–6.02 m/s;   σ 117 rpm = 0.153 m/s = 2.6% of the speed
moving front stack (2.9 m/s) behind it instead: v = (11.62 + 2.9)/2 = 7.26 m/s,
   +1.45 m/s = 1108 rpm-worth. The logs show no such jump, so the bar (or nothing) is behind the ball.
```

**The speed drop from momentum alone** (doesn't depend on μ or N, as long as the ball reaches
rolling). The impulses P = ∫F dt, ball entering at v_0 with no spin:

```
m·(v − v_0) = P_r + P_b          I·ω_b = R·(P_r − P_b)
→ P_r = ½·[m·(v − v_0) + I·ω_b/R] = ½·m·(5v/3 − v_0)        (shell: I·ω_b/R = ⅔·m·v)
roller:  Δω = r·P_r / J            work by the roller  W = v_s·P_r
ball energy after: ½mv² + ½Iω_b² = (5/6)·m·v² = 0.689 J
```

| Entry speed v_0 | Roller impulse | Roller work | Ball gains | Heat (slip) | Drop, CAD J | Drop, J from A |
|---|---|---|---|---|---|---|
| 0 m/s | 118.6 mN·s | 1.38 J | 0.69 J | 0.69 J | 298 rpm | 253 rpm |
| 1.0 | 106.4 | 1.24 | 0.68 | 0.56 | 267 | 227 |
| 2.9 (stack speed) | 83.1 | 0.97 | 0.59 | 0.38 | 209 | 177 |

The robot measured 178–290 rpm per pollen, so the physics agree with the logs. A faster entry
means a smaller drop: about 30 rpm less per +1 m/s (r·m/(2J) = 3.2 rad/s per m/s).

**When there's not enough grip.** Stepping the force equations at 2 µs (bar fixed, entry
1.0 m/s, the roller slowing as it pushes) over a contact length L:

| L | N | μ | Exit speed | Share of the rolling speed | Drop | Contact time |
|---|---|---|---|---|---|---|
| 30 mm | 5 N | 0.4 | 2.46 m/s | 43% | 96 rpm | 19 ms |
| 30 mm | 10 N | 0.8 | 4.87 | 88% | 219 | 11 |
| 30 mm | 20 N | 0.8 | 5.48 | 100% | 250 | 8 |
| 66 mm | 5 N | 0.8 | 5.10 | 93% | 231 | 23 |
| 66 mm | 10 N | 0.8 | 5.48 | 100% | 250 | 18 |

Only μ·N counts (5 N × 0.8 = 10 N × 0.4). Grip needed to reach full rolling (within 2%):

```
L 30 mm: μ·N ≥ 9.8 N   (μ 0.8: N ≥ 12.2 N;  μ 0.4: N ≥ 24.4 N)
L 66 mm: μ·N ≥ 4.4 N   (μ 0.8: N ≥ 5.6 N;   μ 0.4: N ≥ 11.1 N)
```

With enough grip, the exit speed is set by the roller alone (v = v_s/2: steady shots). With too
little, the exit speed follows the grip: **10% less grip gives ~5% less speed, worth 90–180 rpm**.
That is as big as the whole landing scatter (σ 117), so a pollen whose holes or seam land on the
contact patch, or one squeezed 0.1 instead of 0.2 in, can land at random.

---

## 14. Rubber compounds and the fabric

**Shore A hardness → Young's modulus** (Gent's relation, an estimate below ~40A):

```
E (MPa) = 0.0981·(56 + 7.62336·S) / (0.137505·(254 − 2.54·S))
15A gecko (lower stacks):  E ≈ 0.56 MPa
30A gecko (top stack):     E ≈ 1.14 MPa       → 30A is ~2.0× as stiff as 15A
```

For the same squeeze, a stiffer compound pushes harder (N = k·δ with k ∝ E·contact size).
Softer rubber grips better (more contact area, more adhesion), so 15A has the higher μ but the
lower N.

**Squeeze → normal force.** The ball and the surface squeeze in series:

```
1/k = 1/k_ball + 1/k_surface          N = k·δ
```

The ball's stiffness is not measured **(est. 3000–10000 N/m)**:

| k_ball | δ = 0.10 in (2.54 mm) | 0.15 in | 0.20 in |
|---|---|---|---|
| 3000 N/m | 7.6 N | 11.4 N | 15.2 N |
| 6000 N/m | 15.2 | 22.9 | 30.5 |
| 10000 N/m | 25.4 | 38.1 | 50.8 |

Example, 4.3 mm squeeze at the front stack, k_ball 6000 **(est.)**, wheel 15A 6000 → 30A 12180:
k = 3000 → 4020 N/m, N = 12.9 → 17.3 N, and the ball takes 50% → 67% of the squeeze.

**Friction coefficients (est.):** dotted anti-slip fabric (點式止滑布, PVC dots) on a plastic
ball μ ≈ 0.6–1.0, gecko 15A ≈ 1.0+, 30A a little lower, a bare plastic bar ≈ 0.3–0.4. With
§13's limits: at 0.15 in, μ 0.8 and k 6000, μ·N ≈ 18 N, about twice the 9.8 N a 30 mm contact
needs. At 0.10 in with a softer ball (k 3000, N 7.6 N), μ·N ≈ 6 N is below it: grip-limited.

**To measure k (2 minutes):** stack a known weight on a pollen on a flat plate and measure the
squeeze: k = m·g/δ (e.g. 1 kg → 9.81 N; 1.6 mm squeeze → k ≈ 6100 N/m).

---

## 15. Flight: gravity, drag and spin

```
m·dv⃗/dt = m·g⃗ − ½·ρ·C_d·A·|v|·v⃗ + ½·ρ·C_L·A·|v|²·(ω̂ × v̂)
ρ = 1.204 kg/m³,  A = π·R² = 39.7 cm²,  m·g = 0.240 N
C_d ≈ 0.5 (est.; 0.45–0.6, a ball with holes)
C_L = S/(2.022·S + 0.981),  spin ratio S = ω_b·R/v      (rolled off the bar: S = 1 → C_L = 0.33)
topspin: the spin force points down-forward (ω̂ × v̂ with ω into the page)
terminal speed  v_t = √(2·m·g/(ρ·C_d·A)) = 14.2 m/s  → at 5.8 m/s, drag = (5.8/14.2)² = 17% of the weight
```

Solved with RK4 at 0.1 ms. The exit speed is 5.81 m/s (4438 rpm). Without air, at 60°:
peak v²·sin²θ/(2g) = 1.29 m, range v²·sin2θ/g = 2.98 m.

| Launch angle **(est.)** | Peak | Height at 0.5 m | 1.0 m | 1.5 m | 2.0 m |
|---|---|---|---|---|---|
| 50°, topspin | 89 cm | +49 | +79 | +89 | +78 |
| 60°, topspin | 115 | +70 | +107 | +113 | +87 |
| 60°, no spin | 120 | +72 | +112 | +118 | +89 |
| 70°, topspin | 137 | +101 | +136 | +110 | +12 |

Heights are relative to where the pollen leaves. How far the landing point moves per +100 rpm
(cm, upward):

| Angle | 0.5 m | 1.0 m | 1.5 m | 2.0 m |
|---|---|---|---|---|
| 50° | 0.4 | 1.6 | 3.6 | 6.5 |
| 60° | 0.6 | 2.5 | 5.7 | 10.6 |
| 70° | 1.3 | 5.1 | 12.0 | 24.4 |

Other things that move it, in rpm-equivalents (60°, 1.5 m):

```
launch angle +1°            +1.8 cm  =  31 rpm
C_d 0.45 vs 0.6             +3.1 cm  =  54 rpm      (holes facing differently)
topspin on vs off           −5 cm    = −82 rpm      (grip-limited shots spin less)
entry speed +1 m/s          (§13)    =  28 rpm
```

### 15a. The hive, and the shot fitted to the reports (22 Dec, `tools/physim/shot_presets.cjs`)

The Competition Manual (TU08, figures 9-8 to 9-11) gives the goal, and the CAD gives the exit:

```
hive pivot                  43.95 in up; hives 25.5 in apart (centres at y = ±12.75 in)
raised cell                 tilted 30°, opening 20 in wide, 7.61 in side walls, 14 in peak
lip  (lower edge)           53.5 in up, 19.26 in out from the pivot
peak (upper edge)           65.6 in up, 12.26 in out from the pivot
middle of the opening       15.76 in out from the pivot
our exit                    10.6 in up
```

**Since 23 Dec evening the cell is a room, not a hole** (`tools/physim/hive.cjs`): floor, two side walls, two roof halves and a back wall, 20 in wide, 12 in deep.
A pollen that touches the rim or a wall bounces (0.35-0.55 of its speed back, some grip, with its spin), and IN means that it stays inside. Bounces make the opening
~20% bigger, mostly under the sloped roof. **Fit of 25 Dec**, to the 120 wall reports of 19–21 Dec and 66 pollen of 24–25 Dec with the place they were shot from (the overshooting bursts from
28–36 in, which nobody reported on the gamepad, count as HIGH at half weight). Middle of the fit with its 16–84% range:

```
launch angle                71.0°   (69.1–72.9)     22 Dec: 68.0 (65.2–70.3), from wall reports only
exit speed / rolling speed  1.08    (1.06–1.08)     rolling speed = roller surface speed / 2
landing scatter             100 rpm (51–137)        plus up to 30% strays that land anywhere
scoring window              3906–4321 rpm           (3833–3944, 4241–4389), with the new grip
pollen 2, 3, 4 land like    18, 27, 95 rpm          compared with pollen 1
robot centre to opening     48.3 in                 back against the wall: 72 − 7.95 − 15.76
```

**Too fast can look LOW.** A pollen up to ~225 rpm above the window hits the cell's top edge, and in `hive.cjs` 50–60% of those drop in front of the hive. So for a pollen that left with v:

```
P(LOW | v) = P(v < lo) + 0.5 · P(hi < v < hi + 225)          (SHOT_FALLS_BACK, SHOT_FALLS_BACK_RPM)
P(HIGH | v) = P(v > hi) − 0.5 · P(hi < v < hi + 225)
```

The ten reports of 25 Dec are about 70 times likelier with it (ln evidence −47.8 → −43.6), the 120 old ones equally likely either way.

**Speed against distance is a U, not a line.** Close in, the steep shot has to be fast to still be
climbing over the lip. Far out, it has to be fast to reach. Best speed for the burst, straight on, as a
change from the speed at the wall (robot centre to opening; middle of `SimShotDatabase.LOWEST` and `HIGHEST`):

```
26 in    −51 rpm      34 in  −217 rpm      42 in  −126 rpm
28 in   −151          36 in  −208          44 in   −89
30 in   −201          38 in  −189          46 in   −50
32 in   −217          40 in  −162          48.3 in    0   (back against the wall)
```

(Until 25 Dec, with 68°: 28 in +300, 30 in +154, 32 in +44, 36 in −56, 40 in −72. Those shots overshot.)

The burst uses `aim = wall aim + table(distance, angle) + learned(distance)` for every pollen. Since 25 Dec a report from place q moves place p at most by
`own(q) · min(1, near(p,q)² / 0.72)`, where own(q) is how far q itself moved and `near = exp(−(Δr²/6² + Δβ²/25²)/2)`. How sure
the table is, by distance: `SimShotDatabase.UNSURE` (±70 rpm or better from 36 to 48 in, ±140 at 30 in, ±190 at 28 in, ±260 at 26 in). Closer than 26 in the best speed gets fewer than 2 of 4 in.
A second, separately written flight check (RK4) agreed on 484 of 486 test shots (22 Dec, before the bounces).

---

## 16. Feeding

```
front stack (1620 rpm motor, 48 mm wheels): v = 1620·(2π/60)·0.024 = 4.07 m/s at 12 V
  (team, 22 Dec: supply and intake are 1620 rpm; the CAD says 1150 = 2.89 m/s, used in the sums above)
gaps between pollen 97 / 72 / 67 ms;  one ball diameter (71.1 mm) in that time = 0.73 / 0.99 / 1.06 m/s
```

That is 25–37% of the wheel's surface speed. In one gap the wheel surface moves 194–280 mm. So
either the gecko wheels slip on the pollen (or the motor slows under the squeeze), or the pollen
are not touching each other.

Supply stop (§9): stack still moving for 5 ms after the brake (fitted), 22 ms to restart. A
supply stop that lands within 40 ms of the touch holds the next pollen (§9).

---

## 17. The whole chain, and the scatter budget

Each step feeds the next:

```
battery V ──► motor (§1, §11) ──► flywheel speed at the touch ω_touch
          ──► contact (§13):  ω_exit = ω_touch − Δω,  v = ω_exit·(2π/60)·r/2,  spin ω_b = v/R
          ──► flight (§15):   height y(x_goal; v, θ, C_d, C_L)
          ──► IN if inside the opening  ──► P(IN | s) = (1 − r)·[Φ((HI − s)/σ) − Φ((LO − s)/σ)] + r/3   (§8)
          ──► per burst:  E[IN] = Σ_k p_k,   P(4 of 4) = Π_k p_k,   counts by §18's binomial
```

Small changes multiply along the chain:

```
dy/dω_touch = dy/dv · dv/dω = (cm per m/s) · 1.309·10⁻³
60°, 1.5 m:  5.7 cm per 100 rpm
```

**Scatter budget.** Independent causes add as variances: σ_total² = Σ σ_i².

| Cause | σ (rpm-equivalent) | From |
|---|---|---|
| Speed reading steps (42.86 rpm, uniform) | 42.86/√12 = 12.4 | §2 |
| Release tolerance ±60 rpm (uniform) | 120/√12 = 34.6 | §4 |
| Launch angle ±1° **(est.)** | 31 | §15 |
| Drag spread C_d 0.45–0.6 (uniform) **(est.)** | 54/√12 = 15.6 | §15 |
| Entry speed ±0.3 m/s **(est.)** | 0.3 · 28 = 8.5 | §13 |
| Spin ±20% **(est.)** | 0.2 · 82 = 16 | §15 |
| **Known sum** | **√(12.4² + 34.6² + 31² + 15.6² + 8.5² + 16²) = 53.7** | |
| Measured (§8b) | 117 | |
| **Not explained** | **√(117² − 53.7²) = 104** | |

Rough: the 117 was fitted on nonstop bursts, and the estimates above are not measured.

Only grip-limited contact (±10% grip = 90–180 rpm, §13) is big enough to cover the 104 rpm left
over, and it is also a likely source of the 27% random landings. The most effective mechanical
work is therefore: more μ·N at the roller (squeeze held at 0.2 in, a stiffer backing, a
grippier surface) and a longer contact path, so every pollen rolls before it leaves. Raising μ·N
until the exit speed stops changing (§13: μ·N ≈ 10 N at L 30 mm) would remove it, if grip is the cause.

**Again on 25 Dec** (aluminium robot, 199 reported pollen, exits measured): σ = 98 rpm (72 to 124), target ±117 rpm (92 to 142), 4 % random
landings assumed. Common to a whole burst: 60 rpm fits about as well as 0 (1 in ln), so it is not known which part belongs to the burst. None of 27 measured
quantities explains it (best: 3.3 in ln, one single burst). P(IN) at the best aim = 0.96·[1 − 2Φ(−117/σ)] + 0.013 ≈ 0.75.
**This holds only if all bursts were reported equally often.** With weight w on every 4-of-4 burst (w = how many times less often they were reported): w = 1: σ 96; 2: 87; 3: 80;
5: 71; 8: 65; 12: 60 rpm, the target ±109 to ±125, the best speed 4283 to 4294 rpm. w is not known.

---

## 18. Statistics of the tests

**95% intervals (Wilson):**

```
p̂ = k/n,  z = 1.96:   (p̂ + z²/2n ± z·√(p̂(1−p̂)/n + z²/4n²)) / (1 + z²/n)
```

| Result | k / n | 95% interval |
|---|---|---|
| Per-pollen, all 4 IN (39fc055) | 6 / 27 = 22% | 11–41% |
| Nonstop, all 4 IN (19 Dec) | 0 / 26 = 0% | 0–13% |
| Next pollen slipped, stop ≤ 40 ms after the touch | 1 / 19 = 5% | 1–25% |
| Next pollen slipped, stop > 40 ms | 27 / 80 = 34% | 24–45% |

Fisher's exact test, 1 of 19 vs 27 of 80: p = 0.012. Stopping fast really does stop the slips.

**IN count per burst.** If each pollen goes IN with chance p, independently:

```
P(k IN) = C(4,k)·p^k·(1−p)^(4−k)
mean 4p,  SD √(4p(1−p))
```

At the robot's p = 2.67/4 = 0.6675, over 27 bursts:

| Pollen IN | 0 | 1 | 2 | 3 | 4 |
|---|---|---|---|---|---|
| Expected bursts | 0.3 | 2.7 | 8.0 | 10.7 | 5.4 |
| Robot | 0 | 10 (1 or 2 IN) | | 11 | 6 |

They match, so the pollen land independently of each other. At the ceiling (p 0.695): 0.9 / 7.9 /
27.0 / 40.9 / 23.3%.

**Per-pollen vs nonstop.**

```
SD per burst ≈ √(4·0.6675·0.3325) = 0.94,  √(4·0.3175·0.6825) = 0.93
difference 2.67 − 1.27 = 1.40,  SE = √(0.94²/27 + 0.93²/26) = 0.26  →  z = 5.4
```

**How many bursts a test needs** (5% false alarm, 80% chance to see it):

```
n per side = (1.96·√(2·p̄·(1−p̄)) + 0.84·√(p₁(1−p₁) + p₂(1−p₂)))² / Δ²
all 4 IN, 22% → 32%:   n = 308 bursts each
IN per burst:  n = 2·(1.96 + 0.84)²·σ²/Δ²,  σ 0.94:   +0.3 → 154,   +0.5 → 55 bursts each
```

So compare changes by IN per burst, not by the all-4 rate, and expect 50+ reported bursts per side.

---

## 19. The simulator, step by step (`tools/physim/PhySim2.java`)

Every robot loop (3.6 ± 0.4 ms), split into 9 steps of ~0.4 ms:

```
if u ≤ 0.02:  dω/dt = −(ω − 500)/1.65                 (FLOAT coast)
else:         dω/dt = A_g·u·V/12 − B_g·ω/1000 − C     (A_g = n·A/g,  B_g = n·B_emf/g² + B_fr)
ω ← ω + dω/dt·dt / k_inertia
pollen in contact: ω ← ω − min(left, rate·dt)          (drop spread over 25 ms)
Euler error per step ≈ (k·dt)²/2 = (2.563·0.0004)²/2 = 5·10⁻⁷  (negligible)
```

Then once per loop:

```
sensor (new value every 10–18 ms):  mean of ω over the last 50 ms, rounded to 42.857·g
battery:  V = V_oc − 1.6·u·max(0, 1 − ω/ω_top) − 0.5 (feeding) − 0.30 (contact) + U(−0.03, 0.03)
robot:    u = BurstController.update(...)  — the real robot code — else the PIDF (§12)
```

Feed (19 Dec build):

```
supply speed factor  f = max(1, V/12)
pollen 1 touches     (0.022 + 0.007·|N(0,1)|)/f s after the supply starts   (5%: 0.15–0.45 s later)
pollen k (2–4)       after need_k = max(0.03, G_k + 0.009·N(0,1)) s of supply running,
                     G = 0.097 / 0.072 / 0.067 s, counted at rate f
supply held          the stack still moves 5 ms (+10 ms with the old loop order);  restart 22 ms
each touch           drop = 338·U(0.9, 1.1)/k_inertia rpm over 25 ms        (520 × 0.65)
```

Landing:

```
x = ω_touch + shift_k + 117·N(0,1):  LOW if x < 4278, HIGH if x > 4598, else IN
with chance 0.27, replaced by LOW / IN / HIGH at random (a third each)
pollen 3 → LOW if pollen 4 leaves > 150 rpm faster (only with -Dcollide)
learn mode: the result goes back to the robot code as a gamepad 2 report
```

The 19 Dec README tables use 8 seeds × 120 bursts per row; the printed numbers are IN per burst, all 4,
burst time, touch → stop, slips and early stops.

---

## 20. Battery

Measured from the hub logs of 18–19 Dec (30 runs). The robot reads the battery every 0.25 s
(`Robot.java`), so short dips are only partly seen.

**Internal resistance.** Where the shooter's current changes between two voltage reads (with
nothing feeding):

```
shooter battery current  I = u·(u·V − k_e·ω)/R_m        (PWM duty u; k_e 0.01858, R_m 1.304 Ω, §11)
ΔV = −R_b·ΔI
618 steps with |ΔI| > 2 A:  least squares 0.125 Ω, median 0.185 Ω (middle half 0.15–0.22)
per run: mostly 0.10–0.20 Ω;  the weakest run (hub 12:10, laptop 19 Dec 02:10) 0.32 Ω
```

The simulator's 1.6 V / 9.2 A = 0.174 Ω is in that range.

**Sag in a burst** (the second before the supply starts, minus the lowest read in the next
0.6 s): median 0.67 V, 90% under 1.08 V. Matches the arithmetic:

```
shooter 1.8 A (holding 4450) → 3.5 A (full power at ~4000), supply ~2.9 A:
ΔI ≈ 1.7 + 2.9 = 4.6 A,   × 0.15 Ω ≈ 0.69 V
```

**Big dips from other loads.** With the shooter off, the battery read dropped as low as 7.3 V:

```
4 drive motors near stall: 4 × 9.2 A = 36.8 A,  × 0.15 Ω = 5.5 V  →  13 V reads ~7.5 V
```

The battery was below 10 V for 121 s in the hub-07:44 run (laptop 18 Dec 21:44) and 13 s in the
hub-12:10 run. Driving hard while the flywheel spins up or recovers takes its voltage.

**Weak batteries in the logs.** Fresh batteries started a run at 13.5–14.1 V. Three runs
started at 12.1–12.7 V and shot at 10.2–11.1 V (hub 07:44, 11:44 and 12:10). The 28-minute
run fell from 13.35 to 12.26 V at its bursts, and the 10-minute 19 Dec test from 12.91 to 12.33 V.

**What voltage does to the flywheel** (loaded voltage, as the hub reads it while shooting):

```
top speed  ω_top = (A·V/12 − C)·1000/B:   +399 rpm per volt
push       A·V/12:                         +1023 rpm/s per volt
full power reaches the window bottom 4278 from 10.87 V, centre 4438 from 11.27 V, top 4598 from 11.67 V,
centre + the 200 rpm per-pollen headroom from 11.77 V
per-pollen recovery 4200 → 4450:  t = τ·ln((ω_top − 4200)/(ω_top − 4450))
```

| Volts | Top speed | 4200 → 4450 | Speed-up at 4450 |
|---|---|---|---|
| 13.0 | 5129 | 122 ms | 1740 rpm/s |
| 12.6 | 4969 | 153 | 1331 |
| 12.4 | 4889 | 176 | 1126 |
| 12.2 | 4810 | 206 | 922 |
| 12.0 | 4730 | 249 | 717 |
| 11.8 | 4650 | 317 | 512 |
| 11.6 | 4570 | 439 | 308 |
| 11.4 | 4490 | 772 | 103 |

Below ~11.3 V under load the flywheel can't reach the window at all.

**Did voltage change the results?**

| Bursts | Volts | IN per burst | Change per volt |
|---|---|---|---|
| Per-pollen, 19 Dec test (27) | 12.54–13.10 | 2.67 | +0.06 ± 1.54 |
| Nonstop, 19 Dec build (26) | 12.01–13.26 | 1.27 | −0.05 ± 0.56 |

In the range the team shot, the battery made no measurable difference to IN. In the nonstop
burst the start speed rose 370 rpm per volt (full power minus the headroom), and pollen 1 went
HIGH either way. The battery changes the time: simulated per-pollen bursts (8 × 120) take
862 ms at 12.9 V, 1709 ms at 12.2 V and 502 ms at 13.9 V (open-circuit), for 2.65 / 2.66 /
2.42 IN.

**Two things in the code:**

1. *The voltage read is up to 0.25 s old.* A burst's 0.67 V sag makes the 60 ms prediction
   57 rpm/V × 0.67 = 38 rpm too fast at full power. Simulated with reads every 0.25 s vs every
   loop: 2.62 vs 2.65 IN at 12.9 V, 2.67 vs 2.66 at 12.2 V. That's within noise, so it doesn't matter.
2. *The high-battery trim lowers every per-pollen aim.* (**24 Dec 2026: now 50 rpm per volt, and the
   battery value no longer follows the flywheel's own push.** README "No more overshoot on a full
   battery". What follows is why.) `BATTERY_START_RPM_PER_V` was 180 rpm per
   volt above 13.2 V (`startBatteryTrim`) was fitted on 17 Dec for the nonstop start speed, where
   a higher battery means more speed regained between pollen. `pollenAim()` also subtracts it.
   For one pollen the physics gives a much smaller effect:

   ```
   extra push during an 8–25 ms contact:     1023 rpm/s/V × 0.008–0.025 s = 8–26 rpm per volt
   speed reading's lag (25 ms × the push):   ~26 rpm per volt
   ```

   The per-pollen test never went above 13.10 V, so the trim has never been tested with this
   method. On a fresh battery it moves every aim off the window centre:

   | Battery under the hold | Aims lowered | IN per burst | All 4 IN |
   |---|---|---|---|
   | 13.2 V | 0 | 2.78 | 23% |
   | 13.4 V | 36 rpm | 2.72 | 21% |
   | 13.7 V | 90 | 2.43 | 14% |
   | 14.0 V | 144 | 1.97 | 6% |

   (Landing model of §8b with every aim at the centre.) Simulator at 13.9 V (open-circuit),
   8 × 120 bursts: trim on 2.42 IN / 15% all 4, trim off (`-Dbattrim=0`) 2.55 / 18%.

The simulator also sees more trouble on a fresh battery: the supply runs V/12 faster, so at
13.9 V pollen 2 reaches the roller 6–10 ms sooner. Next pollen coming in during a hold: 9% (1% at
12.9 V); false early stops: 213 in ~2870 (11). There's no robot data above 13.1 V yet.

---

## 21. The exit: the new cross-bar (`tools/physim/exit2d.py`)

The 19 Dec evening CAD ("Car (1).step", 17:01) differs from the Car.step of 02:18 in one part: the
shooter's front cross-bar ("Part 4"). A sprocket and a bearing only turned on their shafts.

**Geometry** (side view from the STEP files, mm: y back + / front −, z up):

```
roller        r 25    axis (67, 266)    turns clockwise: drives the pollen up and to the front
front stack   r 24    axis (−28, 200)   top 48 mm gecko wheel, 30A
push wheel    r 24    axis (85, 200)    driven, same speed as the stack
pollen        R 35.56, comes up between the stack and the push wheel (centre y ≈ 28.5)
cross-bar     old face (−23.6, 235.1) → (−35.0, 254.8): 30° from vertical
              new face (−22.4, 236.1) → (−26.6, 254.7): 13° from vertical (1 mm closer at the bottom, 8 mm at the top)
```

**Squeeze along the path.** Put the pollen centre on a ray from the roller axis at angle φ (180° =
level with the axis, 270° = straight below) and push it out until it touches the backing at ρ_touch:

```
squeeze(φ) = (r + R) − ρ_touch(φ)        path length = Δφ · (r + R) = Δφ · 60.6 mm
```

| Backing | Squeezed from → to | Path at the pollen centre | Most squeeze |
|---|---|---|---|
| Front stack | 230° → 199.5° | 32 mm | 4.44 mm |
| Old bar | 202.5° → 195° | 8 mm | 0.39 mm |
| New bar | 207° → 178.5° | 30 mm | 2.33 mm |

**Model.** The pollen moves freely in the side plane; every body it overlaps pushes on it:

```
overlap      δ_i = r_i + R − |c − a_i|  (wheels, roller)       δ_bar = R − dist(c, bar outline)
normal       N_i = max(0, k_i·δ_i − 2ζ·√(k_i·m)·v_n)            ζ = −ln e / √(π² + ln²e)   (e = restitution)
slip         u_i = (body surface velocity − pollen surface velocity) · tangent
friction     F_i = μ_i·N_i·tanh(u_i / 0.05 m/s)
pollen       m·dv/dt = Σ (N_i·n_i + F_i·t_i) − m·g               I·dω/dt = Σ r_i × F_i
roller       J·dω_r/dt = −Σ (contact point − axis) × (force on the pollen)    (motor ignored over ~15 ms)
launch       angle of v above horizontal, toward the front, when the last contact ends
```

Base values: k = 6000 N/m at the roller and the bar, 4020 N/m at the stack and push wheel (§14);
e 0.5; μ 0.8 (stack 0.9); stack 2.9 m/s; entry 1.0 m/s; roller 4438 rpm; step 4 µs.

| Base case | Exit | × v_s/2 (rolling) | Launch | Speed lost | Last touch | Contact with the roller |
|---|---|---|---|---|---|---|
| Old bar | 4.04 m/s | 0.72 | 71° | 144 rpm | bar (y 3, z 260) | 6.9 ms |
| New bar | 4.42 m/s | 0.79 | 86° | 172 rpm | roller (y 7, z 272) | 10.9 ms |

The roller first knocks the pollen toward the front; it hits the stack and the bar and comes back.
With the old bar it slid up the bar's 60°-steep face, away from the roller. With the new bar it
is pressed between the roller and the steep bar a second time, and leaves straight up off the
roller.

**The unknowns, swept** (54 cases: e 0.3 / 0.5 / 0.7, μ 0.6 / 0.8 / 1.0, stack 1.0 / 2.9 m/s,
stiffness × 0.5 / 1 / 2):

| | Old bar | New bar | New − old (median) |
|---|---|---|---|
| Launch | 65–81° (median 68°) | 80–101° (84°) | **+16°**, steeper in all 54 |
| Exit speed | 2.07–5.76 m/s (3.99) | 2.48–5.49 (4.31) | +0.24 m/s (+6%), faster in 39 |
| Share of rolling | 0.37–1.04 (0.71) | 0.44–0.99 (0.78) | +0.05 |
| Speed lost per pollen | 82–271 rpm (162) | 101–284 (191) | +23 rpm, more in 49 |
| ±10% grip moves the exit by | 107 rpm-worth | 104 rpm-worth | the same |

Read the differences, not the absolute values. The model's speed loss on the old bar (median 162)
is a bit below the 178–290 rpm measured (§13), so the real pollen grips harder than the median
case. The pollen doesn't reach full rolling (§13's v = v_s/2) in most cases, because it bounces off
the roller first.

**What it does to the flight** (§15's model, drag and topspin, both at 4.31 m/s):

```
68°: peak 0.77 m above the exit, back at exit height 1.25 m in front
84°: peak 0.89 m above the exit, back at exit height 0.43 m in front
```

So at the same speed the pollen goes ~12 cm higher and about a third as far. The new scoring speeds
depend on where the hive is from the shooting spot, which isn't in the CAD. Simulator, per-pollen
burst at 12.9 V, last 60 of 120 reported bursts, 8 seeds, new bar's loss
`-Ddropx=0.77` (0.65 × 191/162):

| Scoring window moved by (`-Dwin`) | Keep the 19 Dec seed | Fresh window (`-Dwbuild=dec19b`) |
|---|---|---|
| 0 | 2.65 IN, 18% all 4, 963 ms | 2.29, 13%, 810 ms |
| +300 rpm | 1.97, 6%, 1345 ms | 2.23, 10%, 1371 ms |
| −300 rpm | 2.32, 10%, 738 ms | 2.43, 13%, 613 ms |
| +600 rpm (past full power at 12.9 V) | 0.57, 0% | 1.10, 0% |
| Old bar for comparison (`-Ddropx=0.65`, seed) | 2.65, 20%, 862 ms | |

(With `-Ddropx=0.73`, +12%: the same within 0.05 IN.) The extra speed loss alone costs no IN,
~100 ms per burst (each held pollen waits longer). The seed
(80 pollen, always in the fit) pulls the aims toward the old window: it pays only if the window
didn't move.

**On the robot (19 Dec, 16:53–17:38 laptop time, new bar).** Each pollen's dip in the speed reading
(highest reading 40–100 ms before the hit minus the lowest within 120 ms after):

| Run | Pollen | Dip, mean (median) | Speed before | Recovery after the dip |
|---|---|---|---|---|
| Old bar, 19 Dec 03:07 + 03:32 | 162 | 305 (300) rpm | 4414 | 2027 rpm/s |
| New bar, 16:57 (19 Dec window) | 28 | 355 (343) | 4457 | 2051 |
| New bar, 17:34 (fresh window, near full power) | 54 | 368 (386) | 4629 | 1504 |

The 16:57 run is at the same speed and recovery as the old bar: +50 rpm per pollen (one-sided
permutation p = 0.0008), against the model's +23–29. Reports: 16:57, 12 of 12 HIGH at 4243–4671;
17:34, 4 of 4 LOW at 4629–4714 (one burst). A faster pollen is always higher at a given distance,
so those two can't come from the same spot. The team put the old bar back after this.

