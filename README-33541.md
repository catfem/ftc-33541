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
| Right trigger | Shooter off: load (intake + supply). Shooter on: a burst. 0.5 s spin-up, then only the supply runs, with short stops before pollen 3 and 4 |
| Left trigger | Reverse (unjam) |
| X | Model control on/off (off = plain PIDF) |

**Gamepad 2 (after each burst it rumbles):**

| Button | Action |
|---|---|
| A / X / Y / B | Pollen 1→4 is IN / LOW / HIGH / MISS |
| Right bumper | Submit |
| Left bumper | Clear |
| share / back | Undo |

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
| `tuning/` | `BurstController` (one burst: start speed, waits, late caps), `PollenDetector`, `ShotWindow`, `BallReport`, `ShooterCalibrator`, `ShooterGainStore`, `ShooterLog` |
| `opmodes/` | The OpModes above; `FeedControl` = the trigger logic shared by TeleOp and the test |

Every run logs each loop to `/sdcard/FIRST/data/33541_shooter_<time>.csv`.

## Install and simulate

- `.\install-robot.ps1`: build and install over USB. It refuses while an OpMode is running.
- `sh tools/physim/run.sh learn 40 1 12.9 -Ddropx=1.25 -Dlo=4360 -Dhi=5160 -Dsigma=120 -Dbias=4,260,50,-25`
  runs a physics simulation of bursts with the real robot code (Git Bash). See `tools/physim/PhySim2.java`.

Older history (all experiments, tags and stashes of 16–18 Dec 2026) is kept in the git tag
`archive/old-history-2026-12-18`.
