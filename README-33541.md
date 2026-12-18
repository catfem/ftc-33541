# FTC 33541 robot code

Intake, supply and flywheel shooter (no drivetrain). Built on FTC SDK 12.0 (`master`).
Motors in the Driver Station configuration: `intake`, `supply`, `shooter`.

## OpModes

| OpMode | What it does |
|---|---|
| **33541 TeleOp** | Driving the mechanism, bursts, gamepad 2 reports |
| **33541 Shooter Test + Log** | Step test + bursts, then calibrates the flywheel model from its log |
| **33541 Calibrate from latest log** | Calibrates from the newest log on the hub; START applies it, STOP cancels |
| **33541 Auto: Shoot Preload** | Spins up from rest and shoots the preload with the aimed burst (see Auto below) |

## Controls (TeleOp)

**Gamepad 1:**

| Button | Action |
|---|---|
| A / Y | Shooter on at the A / Y speed |
| B | Shooter off |
| dpad up / down | ±50 rpm |
| Right trigger | Shooter off: load (intake + supply). Shooter on: an aimed burst (below). Hold it until all 4 pollen are out |
| Left trigger | Reverse (unjam) |
| X | Model control on/off (off = plain PIDF) |
| dpad left | Aimed burst on/off (off = the 17 Dec burst with fixed stops), for this run only |
| dpad right | Nonstop feed (FTC 16010's way, below) on/off, for this run only. Its reports are scored, not learned |

**Gamepad 2 (after each burst it rumbles):**

| Button | Action |
|---|---|
| A / X / Y / B | Pollen 1→4 is IN / LOW / HIGH / MISS |
| Right bumper | Submit |
| Left bumper | Clear |
| share / back | Undo |

## The burst (aimed burst, 18 Dec 2026)

With model control on (the default), every pollen has an **aim speed** and leaves at it:

1. **Spin-up:** the supply starts only once the flywheel holds pollen 1's start speed.
2. **Pollen 1 and 2:** pollen 2 always comes ~80 ms after pollen 1 (it is already in the push
   wheel) and leaves ~550 rpm slower. The start speed is the best one for the two together.
3. **Pollen 3 and 4:** the supply stops after pollen 1. It restarts when the flywheel model says
   the flywheel will be at the pollen's aim when it gets there. Then the same for pollen 4.
4. **Late pollen:** a late pollen finds the flywheel waiting at its aim. If pollen 3 hasn't come
   0.2 s after its restart, the supply gives it one more short push. If it hasn't come after
   0.45 s, the robot goes on to pollen 4.
5. **Counting:** pollen 3 and 4 count only once the supply has restarted for them. An earlier hit
   is a pollen counted twice, or pollen 3 that came pressed against pollen 2 (5 of 58 bursts on
   17 Dec). That burst then teaches the window only pollen 1, because its count may be one behind.
   So does a burst that ends with fewer than 4 counted: pollen 3 right behind pollen 2 can look
   like one hit, and then pollen 4 is counted as pollen 3 (simulator: 16 of 480 bursts).

The aims come from the scoring window: the speed where that pollen most often went IN. Pollen 3
and 4 aim at least `BURST_HEADROOM_RPM` (300 rpm) below the full-power speed on this battery, so
the flywheel gets there in time and can hold it. Pollen 1 may go up to `BURST_START_HEADROOM_RPM`
(150 rpm) below it: it is held before the supply starts, and a higher pollen 1 lifts pollen 2 too.
Old burst: `BURST_AIMED = false`, or gamepad 1 dpad left for one run.

**"!! FLYWHEEL WEAK" on the Driver Station:** at full power the flywheel stopped climbing below an
aim, so it is weaker than its saved model (roller rubbing, weak battery). The burst then goes on
without waiting for that aim, but it gets slow and fewer pollen go IN (simulated, motor 8% weaker
than its model: 2.1 IN per burst, 2.4 s). Fix the rub, then run **Shooter Test + Log**.

Why: the old burst shot pollen 3 and 4 whenever the supply brought them. They left 600–850 rpm
below pollen 1, at a speed that changed with the battery and the timing. Reports of 17 Dec:
pollen 3 was LOW 18 times and IN 11 times; pollen 4 LOW 22 and IN 7.

Physics simulation of this code: today's flywheel, late pollen as often as on 17 Dec, shooter off
between bursts unless noted. 48 runs of 120 bursts each; the last 60 of each run count, after the
reports have taught the window. Each number is good to about ±0.02:

| Case | Old burst | Aimed burst | Aimed: trigger → pollen 4 |
|---|---|---|---|
| 12.6 V battery | 1.18 | 2.67 | 1.81 s |
| 13.0 V | 1.28 | 2.78 | 1.68 s |
| 13.4 V | 1.39 | 2.85 | 1.44 s |
| 13.0 V, shooter kept spinning between bursts | 1.27 | 2.80 | 1.68 s |
| Flywheel model on the hub out of date | 1.29 | 2.82 | 1.60 s |
| Pollen taking 20% less speed | 1.73 | 3.04 | 1.54 s |
| Pollen taking 20% more speed | 0.99 | 2.65 | 1.80 s |
| Flywheel of 17 Dec (less friction), 13.2 V | 1.53 | 2.84 | 1.30 s |

The old burst takes 1.0 s from the trigger to pollen 4.

**The limit.** The pollen of one speed scatter like ±200 rpm (fitted on 118 reported pollen), so
even a perfect speed goes IN only 89% of the time. Pollen 2 always leaves ~550 rpm below pollen 1,
and 8% of the time pollen 3 comes pressed against pollen 2. With that, no controller can get more
than 2.88 IN per burst at 13.0 V; the aimed burst gets 2.8. More needs the mechanism: a heavier
flywheel (smaller drop per pollen, so pollen 1 and 2 can both go IN: 20% less drop gives 3.04),
less roller friction (the flywheel tops out ~160 rpm lower than on 17 Dec), and a fresh battery
(pollen 2 goes IN 27% of the time on 12.6 V, 39% on 13.4 V).

The aimed burst is slower because the flywheel climbs back up before pollen 3 and before pollen 4.
How fast it climbs depends on the battery and on friction: with the less-worn flywheel of 17 Dec
the default takes 1.3 s. Trading IN for speed (13.0 V, each change ±0.02):

| Setting | IN per burst | Trigger → pollen 4 |
|---|---|---|
| Defaults | 2.78 | 1.68 s |
| `BURST_AIM_SLACK` 0.02 | −0.04 | 1.56 s |
| `BURST_HEADROOM_RPM` 450 | −0.08 | 1.42 s |
| `BURST_AIM_SLACK` 0.05 | −0.09 | 1.48 s |
| `BURST_AIM_SLACK` 0.10 | −0.25 | 1.38 s |
| `BURST_AIM_SLACK` 0.15 | −0.34 | 1.32 s |

`BURST_HEADROOM_RPM` moves only pollen 3 and 4. `BURST_START_HEADROOM_RPM` 150 against 300 (96
runs each): 12.6 V 2.64 against 2.49 IN per burst (pollen 2 IN 25% against 10%), 13.0 V and 13.4 V
+0.02, an out-of-date flywheel model or a weak flywheel ±0, the same burst time.

## Nonstop feed (FTC 16010's way, 18 Dec 2026)

This mech is FTC 16010 Astra Machina's. Their "Behind the Bot" video (FUN Robotics Network, 11 Nov
2026, https://www.youtube.com/watch?v=FqK4_qYN9fA) describes how they shoot with it:

- **Flywheel:** one fixed speed, held by a "fusion" controller: full power (bang-bang) when the
  error is over 80 ticks/s, else feedforward (kS + kV × target) plus a small P. Our aimed burst
  already does this for pollen 1 (full power up to 15 rpm below the aim, then `hold`).
- **Transfer:** a servo gate stops early shots. Behind it, two sets of squeezing wheels act as a
  "secondary shooter": every ball enters the flywheel at the same speed with no spin. They call
  that the key to consistency. The 4 pollen go through without stopping.
- **Shooter:** top spin, low compression, grip tape on the hood (same path and contact time every
  shot), fixed angle.

On our robot each pollen takes ~550 rpm off the flywheel and getting it back takes ~0.5 s. Fed
nonstop at full supply speed, the pollen come 70–90 ms apart: pollen 3 and 4 hit at ~3900 and
~3600 rpm and go LOW. So in the nonstop feed (`BURST_NONSTOP`, gamepad 1 dpad right once) the
supply slows to `SUPPLY_NONSTOP_SLOW` (12%) at pollen 1's hit and never stops: pollen 3 and 4
come ~0.6 s apart. The aimed burst's supply stops are where pollen 4 stuck on 18 Dec. The one
speed is the aimed burst's pollen 1 start speed from the scoring window, not the A speed: on
17 Dec pollen 1 went HIGH 21 of 28 times at 4971 rpm and more.

Simulated with the robot code (48 seeds × 60 bursts, shooter off between bursts, the 17 Dec window):

| Case | IN per burst | Trigger → pollen 4 |
|---|---|---|
| Aimed burst (default), 13.0 V | 2.79 | 1.77 s |
| 16010 exactly: nonstop at full supply speed | 1.19 | 0.50 s |
| **Nonstop, supply 12% after pollen 1, 13.0 V** | **2.75** | **1.64 s** |
| Nonstop, supply 15% / 10% | 2.69 / 2.75 | 1.38 / 1.88 s |
| 12%, 12.2 / 12.6 / 13.4 V battery (aimed: 2.08 / 2.66 / 2.78) | 1.93 / 2.54 / 2.82 | 1.6 s |
| 16010 exactly, flywheel 2× / 3× / 4× heavier | 2.01 / 2.45 / 2.46 | 1.1 / 2.1 / 2.7 s |

About the same as the aimed burst on a charged battery, a bit worse on a tired one. The simulator
can't show the two things this mode is for: whether pollen 4 still sticks without the stops, and
whether the supply moves pollen at 12% power (~0.11 at 13 V). If pollen 3 and 4 never come, raise
`SUPPLY_NONSTOP_SLOW`. Even a 4× heavier flywheel doesn't make 16010's full-speed feed work here.

## Fast burst, and looking for time (18 Dec 2026)

Gamepad 1 dpad right cycles **aimed burst → nonstop feed → fast burst → aimed burst** (not while
shooting). Every TeleOp, Shooter Test and Auto run starts with the aimed burst. The fast burst
(`BURST_FAST`, Auto: `AUTO_FAST`) spins up with A / Y first, then on the trigger runs the supply at
full power with no stops: all 4 pollen are out in ~0.35 s.

Goal: all 4 pollen IN; a shorter burst is better but not required. Simulated with the robot code
(today's flywheel, shooter off between bursts, the 17 Dec window, 8 seeds × 120 bursts each,
trigger → pollen 4 median). Seed-to-seed noise is about ±2 points on "all 4 IN":

| Case | All 4 IN, 12.4 / 12.8 / 13.4 V | IN per burst (avg) | Trigger → pollen 4 (avg) |
|---|---|---|---|
| **Aimed burst (default)** | 7% / 18% / 20% | 2.64 | 1.69 s |
| Nonstop feed (12% after pollen 1) | 5% / 22% / 23% | 2.62 | 1.60 s |
| Fast burst | 0% / 0% / 0% | 1.15 | 0.34 s |
| Aimed, `BURST_HEADROOM_RPM` 200 / 400 / 500 | 16% / 14% / 11% (avg) | 2.75 / 2.54 / 2.35 | 1.92 / 1.50 / 1.34 s |
| Aimed, `BURST_START_HEADROOM_RPM` 50 / 250 | 14% / 13% (avg) | 2.63 / 2.59 | 1.68 / 1.70 s |
| Aimed, `FEED_LEAD3_S`/`FEED_LEAD4_S` 0.12/0.16 | 16% (avg) | 2.67 | 1.60 s |

No setting saves time for free. Lower aims (more headroom) save time and lose pollen. Longer
feed leads look free in the simulator (−90 ms), but the 17 Dec logs show pollen 3 touching the
flywheel ~85 ms after the supply restarts and pollen 4 100–140 ms after, which is what the current
leads (0.08 / 0.12 s) match; longer leads would send pollen 3 and 4 in before the flywheel is
back. They stay as they are. What limits "all 4 IN" is pollen 2: it always comes ~70 ms behind
pollen 1, ~550 rpm slower, and the scoring window (~640 rpm wide, ±200 rpm landing spread) can't
hold both well. Only hardware moves this: a heavier flywheel, a step-up gear (more speed in hand
on a tired battery), or 16010's squeezing transfer and grip tape on the hood.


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

Without a gear change: shoot on a charged battery (13 V+). TeleOp now warns `!! BATTERY` when the
battery costs the aimed burst 0.15 IN per burst or more (the window's plan with and without the
full-power limit).

## Auto (Shoot Preload)

Auto runs the TeleOp burst with the right trigger held from the start: the flywheel spins up from
rest to the start speed, then the supply runs with the burst's stops. It ends 0.5 s after the 4th
pollen is counted, or `AUTO_FEED_TIME` (3 s) after the supply started. It uses the A window (the
near shot, `SHOOTER_AUTO_RPM` 5000), so it is right when Auto shoots from the TeleOp spot. Auto
learns nothing (no reports). `AUTO_BURST = false` brings back the fixed times: 1.5 s of spin-up,
then 3 s of nonstop feeding.

Simulated (48 seeds × 120 Auto runs per battery, the 17 Dec window, nothing learned):

| Battery | Old Auto, IN of 4 | New Auto, IN of 4 | Auto start → pollen 4, old / new |
|---|---|---|---|
| 12.6 V | 1.14 | 2.64 | 1.9 s / 2.9 s |
| 13.0 V | 1.20 | 2.77 | 1.9 s / 2.8 s |
| 13.4 V | 1.27 | 2.79 | 1.9 s / 2.5 s |

**Not true on the robot yet (18 Dec test, 10 aimed TeleOp bursts):** pollen 4 stuck in the
supply in 4 of 10 (the driver reversed it by hand; Auto can't, it stops 3 s after the supply
starts), and pollen 1 at ~4700 rpm went LOW in the one real report (the other report's
"pollen 1" was the freed pollen 4 of a stuck burst). Treat these numbers as an upper
bound until that is fixed.

## What the robot learns, and when

Nothing changes while you drive. Settings change only when:

- **A gamepad 2 report is submitted.** The reported pollen go into the scoring window
  (`tuning/ShotWindow`). The window picks the next burst's start speed. Submitting the same burst
  again replaces its report, and share/back undoes it.
- **A calibration is run.** "Shooter Test + Log" or "Calibrate from latest log" refits the flywheel
  model (`control/FlywheelModel`, which sets the PIDF gains) and the burst gap. Run one after
  anything on the shooter changes (roller, chain, motor, friction).

The settings are saved on the hub in `/sdcard/FIRST/settings/`:

- `33541_shooter_pidf.txt`: model, gains, speeds
- `33541_shooter_window.txt`: the reports

The learned state from 17 Dec is backed up in `backups/v17dec-learned/`.

## Code map

| Path | Contents |
|---|---|
| `RobotConstants.java` | Every name and number, with the reason behind it |
| `subsystems/` | Intake, Supply (constant speed), Shooter (PIDF + battery compensation) |
| `control/` | `FlywheelModel` (motor + flywheel physics), `PIDFController` |
| `tuning/` | `BurstController` (one burst: aims, spin-up, supply stops or the nonstop feed), `PollenDetector`, `ShotWindow`, `BallReport`, `ShooterCalibrator`, `ShooterGainStore`, `ShooterLog` |
| `opmodes/` | The OpModes above; `FeedControl` = the trigger logic shared by TeleOp, the test and Auto |

Every run logs each loop to `/sdcard/FIRST/data/33541_shooter_<time>.csv`.
`python tools/burst_log.py <log>` prints one line per burst: when each pollen was seen, its speed,
the aims, when the supply restarted, and the report.

## Install and simulate

- `.\install-robot.ps1`: build and install over USB. It refuses while an OpMode is running.
- `sh tools/physim/run.sh learn 40 1 13.0 -Dplant=today -Dcold=1 -Dlo=4320 -Dhi=4960 -Dsigma=200 -Dbias=0,0,0,-160 -Dcollide=0.35 -Dtight=0.08`
  runs a physics simulation of bursts with the real robot code (Git Bash). `-Daimed=off` runs the
  old burst, `-Dwindow=backups/v17dec-learned/33541_shooter_window.txt` starts from a saved
  window, `-Dauto=aimed` / `-Dauto=old` (with mode `fixed`) runs the new / old Auto,
  `-Dstrategy=16010 -Dslow=0.12` the nonstop feed (`-Dinertia=k`: a k× heavier flywheel,
  `-Dgear=g`: the flywheel geared g:1 up, `-Dsigma=rpm`: landing scatter). See
  `tools/physim/PhySim2.java`.

Older history (all experiments, tags and stashes of 16–18 Dec 2026) is kept in the git tag
`archive/old-history-2026-12-18`.
