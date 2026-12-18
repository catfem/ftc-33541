# FTC 33541 robot code

Mecanum drive, intake, supply and flywheel shooter, for the 19 Dec 2026 build. Built on FTC SDK 12.0 (`master`).
Motors in the Driver Station configuration: `intake`, `supply`, `shooter`, and the drive `LF`, `RF`, `LB`, `RB`.
Servo `ballin`: the ball gate. It closes to 0.16 (`BALLIN_BRAKE`) at init and stays there while the shooter
is off, so loading can't push pollen through (overflow); it opens to 0 (`BALLIN_OPEN`) whenever
the shooter is on (A / Y), so a burst never waits for it.

## OpModes

| OpMode | What it does |
|---|---|
| **33541 TeleOp** | Driving, the mechanism, bursts, gamepad 2 reports |
| **33541 Shooter Test + Log** | Step test + bursts, then calibrates the flywheel model from its log |
| **33541 Calibrate from latest log** | Calibrates from the newest log on the hub; START applies it, STOP cancels |
| **33541 Auto: Shoot Preload** | Spins up from rest and shoots the preload with the TeleOp burst (see Auto below) |

## Controls (TeleOp)

**Gamepad 1:**

| Button | Action |
|---|---|
| Left stick | Drive (up = forward) and strafe |
| Right stick (left-right) | Turn |
| Left bumper (hold) | Slow drive (`DRIVE_SLOW_SCALE` 35%), for lining up a shot |
| A / Y | Shooter on at the A / Y speed |
| B | Shooter off |
| dpad up / down | ±50 rpm |
| Right trigger | Shooter off: load (intake + supply). Shooter on: a burst (below). Hold it until all 4 pollen are out |
| Left trigger | Reverse (unjam) |
| X | Model control on/off (off = plain PIDF) |

**Drive motors:** `LF`, `RF`, `LB`, `RB` (mecanum, robot-centric, brake when the sticks are let go).
They must all be in the robot configuration. If one is missing, TeleOp still starts, shows
"NO DRIVING: ... not in the robot configuration" and only the mechanism works. If a side drives
backwards, flip `REVERSE_LEFT_DRIVE` / `REVERSE_RIGHT_DRIVE`; if strafing goes the wrong way, check
that LF / RF / LB / RB are on the right wheels.

**Gamepad 2 (after each burst it rumbles):**

| Button | Action |
|---|---|
| A / X / Y / B | Pollen 1→4 is IN / LOW / HIGH / MISS |
| dpad left / right | Pick a pollen (the same one the report marks) |
| dpad up / down | That pollen's trim ±25 rpm (`POLLEN_TRIM_RPM`, saved) |
| Right bumper | Submit |
| Left bumper | Clear |
| share / back | Undo |

## The 19 Dec 2026 build ("Car.step")

Changed to fix the wobble and the random shots. What the CAD shows (details in `RobotConstants`):

- Solid shooter side plates (no pockets); roller 15 mm back and 26 mm lower, motor above it.
- The push wheel is now **driven** (chain from the front stack, then 30T:30T gears), and 2 mm
  closer (~6 mm squeeze at the supply exit). A stopped supply now really holds every pollen.
- **The shot changed:** the roller now pinches the pollen against the supply's top gecko wheels
  (the front stack, 30A; the lower stacks are 15A) instead of the cross-bar. Both surfaces move,
  so the pollen leaves at about (roller + front stack surface speed) / 2. The front stack runs
  ~2.9 m/s at 12 V, worth ~1100 rpm on the roller: **the speeds that score are much lower than on
  17–18 Dec**, they move with the supply speed (battery), and a pollen shot while the supply is
  stopped leaves slow.
- So the old reports don't apply: the scoring window starts **empty** in its own file
  (`33541_shooter_window_dec19.txt`; the old `33541_shooter_window.txt` is left on the hub). Until
  the first IN is reported, every pollen aims at the A speed + its trim. **Lower the A speed with
  gamepad 1 dpad down first** (the saved A speed is still 5000; the simulator puts the new window
  around 3200–3800 rpm, but the launch angle also changed, so start near 3800 and report).

## The burst: per-pollen speed control (`BURST_PER_POLLEN`, 19 Dec 2026)

Every pollen has its own aim speed: the scoring window's best speed for that pollen
(`ShotWindow.planPerPollen`) plus its trim. Pollen 1 waits at its aim before the supply starts.
After each pollen's hit, the supply holds the next one until the flywheel model says the flywheel
will be at that pollen's aim when it touches the roller (`POLLEN_LEAD_S` after the supply
restarts, within `POLLEN_TOL_RPM`); then it runs until that pollen's hit. When the flywheel is
already there, the supply doesn't stop. This only works because the push wheel is now driven.

The Driver Station shows a table per pollen: aim, trim, last speed, how long the supply held it,
and this run's IN / LOW / HIGH counter.

Simulated on the 19 Dec build (8 seeds × 120 bursts, learning from every report, landing scatter
±200 rpm as on 18 Dec):

| | IN per burst | All 4 IN | Trigger → pollen 4 |
|---|---|---|---|
| Per-pollen, 12.5 / 12.9 / 13.4 V | 3.45 / 3.41 / 3.40 | 54 / 54 / 52% | 0.68 / 0.60 / 0.54 s |
| 18 Dec nonstop burst, same build | 1.56 / 1.73 / 1.75 | 0 / 1 / 0% | 0.33 / 0.32 / 0.31 s |

At 12.9 V: with less landing scatter (what the wobble fix should give) ±150 / ±120 rpm → all 4 IN
78% / 83%. If the front stack added no speed: per-pollen still 3.43 IN (56% all 4) but ~1.5 s.
**`POLLEN_LEAD_S` matters:** 0.06 s is a guess; off by ±0.03–0.04 s, all 4 IN falls to 29–45%.
Measure it: the Driver Station and the pollen log show "supply restart → hit seen" per pollen; set
`POLLEN_LEAD_S` to about that minus 40 ms (the hit is seen ~40 ms after the touch).

## The 18 Dec burst (`BURST_PER_POLLEN = false`: no supply stops, no slow feed)

The team decided on 18 Dec that the supply never brakes and never slows during a burst:

1. **Spin-up:** the supply waits until the flywheel holds pollen 1's start speed. With the shooter
   on and the trigger let go, the flywheel already waits AT that start speed, not the A / Y speed
   (`SHOOTER_WAIT_AT_START`; the Driver Station shows "READY at start speed ..." and gamepad 1
   rumbles), so the supply starts the moment the trigger is pulled. 18 Dec robot log: holding the
   A speed made the supply wait 134–395 ms while the flywheel coasted down to the start speed.
   Simulated (12 seeds × 60 bursts), trigger → pollen 4 median: 12.5 V 0.55 → 0.38 s, 13.4 V
   0.43 → 0.36 s, pollen IN per burst unchanged (1.03 → 1.05, 1.15 → 1.19).
2. **Feeding:** the supply then runs at full power (no battery slow-down) until the trigger is
   released. The 4 pollen go ~65–90 ms apart, and pollen 4 is out ~0.25 s after pollen 1.
3. **Flywheel:** held at the start speed until pollen 1 hits, then full power, never above the
   start speed (a late pollen doesn't leave faster than pollen 1).
4. **Start speed:** the scoring window's plan, the start with the most pollen expected IN
   (`ShotWindow.plan`, using the learned burst shape: how far below pollen 1 each pollen leaves).
   At most `BURST_START_HEADROOM_RPM` (150 rpm) below full power on this battery.
5. **Counting:** a burst with fewer than 4 pollen counted teaches the window pollen 1 only. Pollen
   this close together often look like one hit (simulated: about half the bursts).

Removed with this change, all kept in the git history (commit `f9b3c9f` and earlier): the aimed
burst (supply stops before pollen 3 and 4, ~1.7 s), the 17 Dec burst (short fixed stops), the 12%
nonstop feed, the fast burst switch, the supply's constant-speed slow-down
(`SUPPLY_CONST_VOLTS`), and the dpad left / right burst switches. The supply motor still uses
`BRAKE` when it is told to stop (trigger released), so pollen don't drift into the flywheel.

**Simulated with this code** (today's flywheel, shooter off between bursts, the 17 Dec window,
8 runs × 120 bursts per battery, every burst reported):

| Burst | All 4 IN, 12.4 / 12.8 / 13.4 V | IN per burst | Trigger → pollen 4 |
|---|---|---|---|
| **No stops, no slow feed (now)** | 0% / 0% / 0% | 1.02 / 1.14 / 1.23 | 0.48 s |
| Aimed burst (removed) | 7% / 18% / 20% | 2.38 / 2.75 / 2.79 | 1.69 s |
| 12% nonstop feed (removed) | 5% / 22% / 23% | 2.29 / 2.78 / 2.80 | 1.60 s |
| No stops, flywheel 3× heavier | 0% / 1% / 8% | 1.66 / 2.12 / 2.50 | 1.9 s (slow spin-up) |
| No stops, flywheel 5× heavier | 0% / 1% / 14% | 0.69 / 1.52 / 2.65 | 3.1 s (slow spin-up) |

Per pollen at 12.8 V: pollen 1 IN 82%, pollen 2 37%, pollen 3 2%, pollen 4 0%. Each pollen takes
~550 rpm and the flywheel wins back only ~100 rpm before the next, so pollen 3 and 4 hit at ~3800
and ~3500 rpm, far below the scoring window (~4320–4960 rpm). No start speed fixes that: the
spread from pollen 1 to pollen 4 (~1300 rpm) is twice the window. In the simulator, only a much
heavier flywheel (or a mech that holds pollen back) brings pollen 3 and 4 up. The simulator was
fitted to the 17 Dec logs; if the real robot does better than this, the real reports will show it.

## What limits the shooter now (18 Dec 2026)

**The speed control is not the limit.** In the 18 Dec test (10 aimed bursts) the flywheel was
at its aim when each pollen hit, within about one encoder step (43 rpm): pollen 1 40 ± 44 rpm
below its aim, pollen 3 13 ± 21, pollen 4 52 ± 33. But the same pollen at the same measured
speed lands differently from shot to shot. 17 Dec reports: pollen 1 at 5143 rpm 3 IN and 3 HIGH,
pollen 3 at 4286 rpm 5 IN and 2 LOW, pollen 4 at 4371 rpm 1 IN and 3 LOW. The simulator fits
this as landing scatter worth ±200 rpm. No speed controller can remove it. 16010 removes it
mechanically: every ball enters the flywheel at the same speed with no spin (squeezing
transfer wheels), and grip tape on the hood.

| Landing scatter (simulated, aimed burst) | 13.0 V | 12.6 V | Nonstop 12%, 13.0 V |
|---|---|---|---|
| ±200 rpm (today's fit) | 2.79 | 2.66 | 2.75 |
| ±150 rpm | 2.98 | 2.81 | 2.95 |
| ±100 rpm | 3.11 | 2.91 | 3.07 |

Pollen 2 stays the weakest at any scatter (IN 13–45%): it comes ~80 ms after pollen 1, already
in the push wheel, and hits ~550 rpm slower. Only a mech that holds pollen 2 back could aim it.

**The battery is.** The flywheel motor turns 1:1 (10T → 10T), and 4800–4900 rpm is ~96% of its
full-power speed (5095 rpm at 13.0 V, 4779 at 12.2 V). So on a tired battery it can't reach
pollen 1's aim, and it climbs slowly between pollen. On 18 Dec (12.4–12.6 V) pollen 1 was held
at ~4750 rpm, the most the battery allowed. A 1.2× step-up (for example 12T on the motor, 10T on the
flywheel, then `SHOOTER_GEAR_RATIO = 1.2` and a Shooter Test run) leaves headroom:

| Battery (simulated aimed burst) | 1:1 (now) | 1.2× | 1.4× |
|---|---|---|---|
| 12.2 V | 2.08 | 2.73 | 2.64 |
| 12.4 V | 2.42 | 2.70 | 2.64 |
| 12.6 V | 2.66 | 2.70 | 2.66 |
| 13.0 V | 2.79 | 2.74 | 2.66 |

Without a gear change: shoot on a charged battery (13 V+). TeleOp warns `!! BATTERY` when the
battery costs the burst 0.15 IN per burst or more (the window's plan with and without the
full-power limit). (These tables were simulated with the aimed burst, before the stops were
removed.)

## Auto (Shoot Preload)

Auto runs the TeleOp burst with the right trigger held from the start: the flywheel spins up from
rest to the start speed, then the supply runs at full power with no stops. It ends 0.5 s after the
4th pollen is counted, or `AUTO_FEED_TIME` (3 s) after the supply started. It uses the A window
(the near shot, `SHOOTER_AUTO_RPM` 5000), so it is right when Auto shoots from the TeleOp spot.
Auto learns nothing (no reports). `AUTO_BURST = false` brings back the fixed times: 1.5 s of
spin-up, then 3 s of feeding.

Simulated (8 seeds × 120 Auto runs per battery, the 17 Dec window, nothing learned): 1.03 / 1.10 /
1.19 IN of 4 at 12.4 / 12.8 / 13.4 V, Auto start → pollen 4 ~1.7 s (mostly spin-up from rest).

## What the robot learns, and when

Nothing changes while you drive. Settings change only when:

- **A gamepad 2 report is submitted.** The reported pollen go into the scoring window
  (`tuning/ShotWindow`). The window picks each pollen's next aim (the start speed with
  `BURST_PER_POLLEN` off).
- **You change a pollen's trim** (gamepad 2 dpad up / down). Saved at once. Submitting the same burst
  again replaces its report, and share/back undoes it.
- **A calibration is run.** "Shooter Test + Log" or "Calibrate from latest log" refits the flywheel
  model (`control/FlywheelModel`, which sets the PIDF gains) and the burst gap. Run one after
  anything on the shooter changes (roller, chain, motor, friction).

The settings are saved on the hub in `/sdcard/FIRST/settings/`:

- `33541_shooter_pidf.txt`: model, gains, speeds, per-pollen trims (`pollenTrim1`–`4`)
- `33541_shooter_window_dec19.txt`: the reports for the 19 Dec build (`33541_shooter_window.txt`:
  the old build's, no longer read)

The learned state from 17 Dec is backed up in `backups/v17dec-learned/`.

## Code map

| Path | Contents |
|---|---|
| `RobotConstants.java` | Every name and number, with the reason behind it |
| `subsystems/` | Intake, Supply (full power), Shooter (PIDF + battery compensation) |
| `control/` | `FlywheelModel` (motor + flywheel physics), `PIDFController` |
| `tuning/` | `BurstController` (one burst: per-pollen aims, supply hold, spin-up, flywheel power, counting, reports, counters), `PollenDetector`, `ShotWindow`, `BallReport`, `ShooterCalibrator`, `ShooterGainStore`, `ShooterLog`, `PollenLog` |
| `opmodes/` | The OpModes above; `FeedControl` = the trigger logic shared by TeleOp, the test and Auto |

Every run logs each loop to `/sdcard/FIRST/data/33541_shooter_<time>.csv`, and one row per pollen
(aim, trim, speed, gap, supply hold, restart → hit) plus every report to
`/sdcard/FIRST/data/33541_pollen_<time>.csv`.

**Live watch:** `python tools/live_watch.py` follows the newest pollen log on the hub over adb while
you drive: each burst as it ends, each report, a running per-pollen counter (IN / LOW / HIGH and
the speeds that went IN) and the measured lead. `--file <pulled csv>` replays a file.
`python tools/burst_log.py <log>` prints one line per burst: when each pollen was seen, its speed,
the aims and the report (the supply-restart columns apply to logs from the aimed burst only).

## Install and simulate

- `.\install-robot.ps1`: build and install over USB. It refuses while an OpMode is running.
- `sh tools/physim/run.sh learn 120 1 12.9` runs a physics simulation of bursts on the 19 Dec build
  with the real robot code (Git Bash): driven push wheel, the front-stack pinch (`-Dstack=1100`
  rpm-worth at 12 V), the 18 Dec flywheel, robot starting with no window at `-Dtarget=3800`.
  `-Dperpollen=0` runs the 18 Dec nonstop burst, `-Dlead=s` / `-Dtol=rpm` / `-Dtrims=a,b,c,d` the
  robot's per-pollen settings, `-Dg19=s` the pollen spacing in supply-running time,
  `-Dbuild=dec17 -Dplant=today -Dcold=1 -Dlo=4320 -Dhi=4960 -Dsigma=200 -Dbias=0,0,0,-160
  -Dcollide=0.35 -Dtight=0.08` the 17 Dec build as calibrated on 18 Dec.
  `-Dwindow=backups/v17dec-learned/33541_shooter_window.txt` starts from a saved window,
  `-Dauto=burst` / `-Dauto=old` runs Auto with the TeleOp burst / the fixed times,
  `-Dinertia=k` a k× heavier flywheel, `-Dgear=g` the flywheel geared g:1 up, `-Dsigma=rpm` the
  landing scatter. See `tools/physim/PhySim2.java`.

Older history (all experiments, tags and stashes of 16–18 Dec 2026) is kept in the git tag
`archive/old-history-2026-12-18`.
