# FTC 33541 passdown, 21 Dec 2026

Branch `team33541-robot-i5bpk2`. The full detail is in [README-33541.md](README-33541.md) and
[SHOOTER-MATH-33541.md](SHOOTER-MATH-33541.md). This page is the short version: what is on the
robot, what we learned, what to build next, and what is open.

## In one minute

- **On the robot:** commit `cc75b83`, installed 20 Dec (APK md5 `bc87f22d`). It has the
  per-pollen burst, field-centric drive on the Pinpoint's gyro, the counter hit (standing still
  only) and the live field view web page (for home only, see below).
- **Not installed:** `71a879b`, the pin guard (G421), and the shot light (green = a burst from
  here can go in, red = it can't; 21 Dec). They're the robot-code changes since `cc75b83`, apart
  from the gate at 0.2, which the robot already runs.
- **Pushed:** everything is on `origin/team33541-robot-i5bpk2` (21 Dec).
- **Shooter today:** 2.94 of 4 pollen IN per burst on the real robot (19 Dec, 18:23–18:42,
  35 reported bursts, 8 of them all 4). The simulator gives 3.13.
- **Getting 4 of 4 every burst is now a mech job, not a code job.** No speed control can beat
  the landing scatter. Mech plan below.

## The robot

| Part | Name in the config | Notes |
|---|---|---|
| Drive | `LF` `RF` `LB` `RB` | goBILDA 435 rpm, 104 mm mecanum, brake on release |
| Intake, supply, shooter | `intake` `supply` `shooter` | flywheel 1:1 (10T:10T chain), 1 motor |
| Ball gate | servo `ballin` | closed `BALLIN_BRAKE` 0.2 at init and with the shooter off; open `BALLIN_OPEN` 0 with the shooter on |
| Odometry | `pinpoint` (goBILDA Pinpoint, Control Hub I2C) | 2 pods; heading from the Pinpoint's own gyro (navX code removed 20 Dec) |
| Shot light | servo `rgb` (goBILDA RGB Indicator Light) | add it to the configuration; missing = no light |
| Not used, ask first | `flower1` / `flower2` servos, `color` sensor | what they are for is unknown |

There is no `imu` in the config, and the code doesn't need one. The Limelight is planned and
optional. The battery plus wiring measured 0.166 Ω from the logs (a healthy one is ~0.08).

**Shooter settings on the robot:** `BURST_PER_POLLEN = true` (the supply holds before each
pollen), `POLLEN_LEAD_S = {0, 0.095, 0.037, 0.11}`, `POLLEN_TOL_RPM = 60`,
`POLLEN_EARLY_STOP = true` and scoring window `SHOT_WINDOW_BUILD = "dec19b"`.

**The team's own edits, committed 21 Dec when the team asked:** `BALLIN_BRAKE = 0.2` (was
0.16; the robot has run 0.2 since the 20 Dec install), a comment in BurstController about the
17 Dec → 18 Dec structure change, and a double space in `public class  Intake`.

**Odometry Setup:** a setup saved with the old code made the counter hit fly off towards a push
(21 Dec): the old setup guessed the sideways pod's side from the CAD. The new setup (branch
`team33541-odometry-sideways`) pushes it left too, and ignores an old saved setup. Run it again
after installing. Field-centric driving works without it.

## What we learned on 21 Dec

- **No random landings.** The team says there are none since the shooter's screws were
  tightened, and the 18:23 log fits 0% best. Both sims now use 0.
- **The misses are per pollen.** The scatter is ±120 rpm per pollen (±2.7 in of landing
  distance) plus ±60 rpm that moves a whole burst. The scoring window is ~420 rpm, about 9.5 in.
  In the log, pollen 3 at the same speed and timing went IN 6 times and LOW 4 times.
- **2/2 does not work.** We tried firing the pollen as 2 nonstop pairs with one supply hold
  between them. It got 2.1–2.6 IN per burst against 3.2 for per pollen, and was only
  ~60–120 ms faster. The second pollen of a pair leaves 200–325 rpm slower than the first. The
  code was removed and never committed.
- **Aiming lower doesn't buy speed.** Most of the ~750 ms burst is the supply bringing each
  pollen up, not the flywheel recovering.
- **Pollen 3 and 4 are the weak ones** (69–76% IN in the sim). How far each one sits from the
  flywheel varies by about ±20 ms of supply running, so sometimes one arrives while the flywheel
  is still recovering.

## Mech plan for 4 of 4 (in this order)

1. **Find what causes the landing scatter. No parts needed.** Shoot single pollen from one
   marked spot, letting the flywheel get fully back to speed each time. First shoot the same
   pollen 10 times, then 10 different pollen. Mark where each one lands.
   - Same pollen tight, different pollen spread out: **the pollen differ.** Measure and sort them,
     or go to step 2.
   - Same pollen spread out too: **it's the shooter.** Check for hood flex, the dot anti-slip
     fabric (a pollen meets either dots or gaps), and pollen entering off centre.
2. **Squeeze every pollen the same way.** Compression of 0.1–0.2 in is ±33% around 0.15 in. Use
   a rigid hood set to one compression, or a spring-loaded (floating) hood that presses with the
   same force whatever the pollen's size. Add side guides that centre the pollen on the flywheel,
   and one even grip layer. **Target: landing spread under ±1.5 in** (±60–80 rpm).
3. **Hold the next pollen at the same spot every time.** Put a stop just before the flywheel
   that each pollen rests against, and open it for one pollen at a time. **Target: ±5 ms.** If
   `ballin` sits there, it may already be that stop.
4. **Then add a second flywheel motor and a heavier flywheel.** 2× the inertia is about 75 g of
   steel ring at 35 mm radius, and 5× is about 300 g. A heavier flywheel also spins up from rest
   that much slower, so keep it spinning during a match.

What the simulator says. It runs the robot's own code, with no random landings, 6 seeds × 80
bursts, at 13.45 V unless noted:

| Change | IN per burst | All 4 | Pollen 1 → 4 |
|---|---|---|---|
| Now (per pollen) | 3.13 | 35% | 758 ms (12.6 V: 1154 ms) |
| Steps 2 + 3 (scatter ±60, steady feed) | 3.90 | 91% | 791 ms |
| Steps 2–4 (+ 2 motors, 2× flywheel), 12.6 V | 3.98 | 98% | 822 ms |
| Nonstop, 5× flywheel + 2 motors, scatter ±60, steady feed | 3.81 | 82% | 221 ms |
| **Nonstop, 5× flywheel + 2 motors, scatter ±30, steady feed** | **4.00** | **100%** | **220 ms** |

No single change gets there: the landing scatter and the feed spacing both have to come down.
Only steps 2 and 3, plus 2 motors and a 5× flywheel, make the fast nonstop burst score 4 of 4.

**Code work that comes with each mech change** (not started):
- New flywheel motor or mass: a Shooter Test run (it fits a new flywheel model), and the hit
  thresholds (`SHOT_ON_RPM`, `SHOT_OFF_RPM`, `SHOT_MIN_FALL_RPM`, `SHOT_TOUCH_*`) divided by the
  inertia factor.
- Nonstop with a heavy flywheel: the rpm dips run together, so the code can't count the hits.
  Gamepad 2 reports would need a sensor at the shooter entry. The `color` sensor is a candidate:
  ask first.
- A new hood or squeeze: a fresh scoring window, learned from gamepad 2 reports.

## Open items

- **Shot light:** put the goBILDA light on a servo port and add it to the configuration as a
  servo named `rgb`; save the Odometry Setup (without it the light stays yellow); then, after a
  burst scores, tap gamepad 2 START, and again from a second angle. README "Shot light".

- **Install `71a879b` (pin guard)?** It's ready, but only when the team wants it.
- **Install the sideways setup fix and run the Odometry Setup again** (5 turns by hand, a push
  forward, a push left). Until then the old setup can send the robot off towards a push.
- **Live field view:** the web page (`http://192.168.43.1:8080/33541`) is for home only. R704.D
  allows only the Driver Station app to show data at events, and the DS map is the legal one
  there.
- **Not approved, do not build:** turning the web page off by default, the gate at START, and a
  time limit on the counter hit.
- **Unknown:** what `flower1`, `flower2` and the `color` sensor are for. Ask before using them.

## Team rules for the code

- Nothing learns on its own. Learning comes only from gamepad 2 reports or a calibration the
  team runs on purpose. Manual trims are fine.
- Never make a movement slower to fix something. If a fix can't be done otherwise, say so.
- Driving is the driver's: no hold pulls the robot back while a stick is used.
- Install only when no OpMode is running.
- Never ask `hardwareMap` for a name that isn't in the config.

## How to

- **Build and install:** in PowerShell, `.\install-robot.ps1`. It refuses while an OpMode is
  running.
- **Logs on the hub:** `/sdcard/FIRST/data/33541_shooter_<time>.csv` (every loop) and
  `33541_pollen_<time>.csv` (one row per pollen). Settings are in `/sdcard/FIRST/settings/`.
  Read them with `tools/burst_log.py`, and watch live with `tools/live_watch.py`.
- **Shooter sim** (the robot's own code): `sh tools/physim/run.sh learn 80 101 13.45 ...`. The
  full command and options are in the README section "21 Dec: 2/2, where the misses come from".
- **Browser sims:** `tools/physim/gamesim2d.html` (a full BioBuzz match, all 4 robots) and
  `tools/physim/drivesim2d.html` (counter hit and pin guard). Open them in a browser. Private
  online copies:
  - game sim: https://claude.ai/artifact/NPPJnvJzE77AQZSC7P2LB2
  - drive sim: https://claude.ai/artifact/YGS1q1fEQM275NcTtWFWL9
