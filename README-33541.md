# FTC 33541 robot code

Intake, supply and flywheel shooter (no drivetrain). Built on FTC SDK 12.0 (`master`).
Motors in the Driver Station configuration: `intake`, `supply`, `shooter`.

## OpModes

| OpMode | What it does |
|---|---|
| **33541 TeleOp** | Driving the mechanism, bursts, gamepad 2 reports |
| **33541 Shooter Test + Log** | Step test + bursts, then calibrates the flywheel model from its log |
| **33541 Calibrate from latest log** | Calibrates from the newest log on the hub; START applies it, STOP cancels |
| **33541 Auto: Shoot Preload** | Spin up 1.5 s, feed 3 s |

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

The aims come from the scoring window: the speed where that pollen most often went IN. Every aim
stays `BURST_HEADROOM_RPM` below the full-power speed on this battery. Old burst:
`BURST_AIMED = false`.

Why: the old burst shot pollen 3 and 4 whenever the supply brought them. They left 600–850 rpm
below pollen 1, at a speed that changed with the battery and the timing. Reports of 17 Dec:
pollen 3 was LOW 18 times and IN 11 times; pollen 4 LOW 22 and IN 7.

Physics simulation, today's flywheel, 13.0 V battery, cold start, 240 bursts each:

| Burst | Pollen IN per burst | Trigger → pollen 4 |
|---|---|---|
| Old (fixed 50/40 ms stops) | 1.3 | 1.0 s |
| Old with 200/80 ms stops | 1.8 | 1.2 s |
| **Aimed, headroom 300 (default)** | **2.8** | **1.7 s** |
| Aimed, headroom 450 | 2.4 | 1.45 s |
| Aimed, headroom 600 | 1.9 | 1.25 s |

The aimed burst is slower because the flywheel climbs back up between pollen 3 and 4. How fast it
climbs depends on the battery and on friction: with the less-worn flywheel of 17 Dec the default
takes 1.3 s. For a faster burst, raise `BURST_HEADROOM_RPM` (lower aims) or `BURST_AIM_SLACK`.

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
| `tuning/` | `BurstController` (one burst: aims, spin-up, supply stops), `PollenDetector`, `ShotWindow`, `BallReport`, `ShooterCalibrator`, `ShooterGainStore`, `ShooterLog` |
| `opmodes/` | The OpModes above; `FeedControl` = the trigger logic shared by TeleOp and the test |

Every run logs each loop to `/sdcard/FIRST/data/33541_shooter_<time>.csv`.

## Install and simulate

- `.\install-robot.ps1`: build and install over USB. It refuses while an OpMode is running.
- `sh tools/physim/run.sh learn 40 1 13.0 -Dplant=today -Dcold=1 -Dlo=4320 -Dhi=4960 -Dsigma=200 -Dbias=0,0,0,-160 -Dcollide=0.35 -Dtight=0.08`
  runs a physics simulation of bursts with the real robot code (Git Bash). `-Daimed=off` runs the
  old burst, `-Dwindow=backups/v17dec-learned/33541_shooter_window.txt` starts from a saved
  window. See `tools/physim/PhySim2.java`.

Older history (all experiments, tags and stashes of 16–18 Dec 2026) is kept in the git tag
`archive/old-history-2026-12-18`.
