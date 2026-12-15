# Team 33541 shooter simulator

Tunes the shooter + supply PIDF (`ShooterFeedController`) in a physics model. The model is
fitted to measurements from our own robot, so the tuning is done against the real robot.

| File | What it does |
|---|---|
| `ShooterPlant.java` | Physics: shooter and supply motors, flywheel, balls, battery |
| `ShooterSim.java` | Runs the robot's real controller code in the physics and searches for the best gains |
| `SysIdFit.java` | Fits the physics to logs recorded on the robot, writes `robot.properties` |
| `robot.properties` | The fitted robot numbers (created by `SysIdFit`; `ShooterSim` uses it automatically) |
| `logs/` | Put the robot logs here |

All commands run from the repo root in PowerShell. Any JDK 8+ works; Android Studio's is at
`C:\Program Files\Android\Android Studio\jbr\bin`.

## 1. Measure

1. **Weigh one ball** in grams (a kitchen scale is fine).
2. Install the robot code and run **33541: Shooter SysId** on the Driver Station.
   Battery charged, robot on blocks or safely on the floor.
   - Dpad left/right picks the test, **right bumper starts it**, **A or B stops it**.
   - **SHOOTER STEP**: run once (21 s).
   - **SUPPLY STEP**: **take the balls out first**, run once (11 s).
   - **BURST**: load 4 balls (X sets how many are loaded), set the ball blocker (Y) the way
     you shoot, pick the target with dpad up/down. Run 3 times at 3000 RPM and 3 times at
     4500 RPM (or the speeds you actually shoot at).
3. Optional but better: **film the shots in slow motion** (240 fps) next to a ruler and work
   out the average ball speed leaving the shooter for each target RPM. Without it the fit
   still matches the shooter's speed, but the ball exit speed is only an estimate.

Each test saves `/sdcard/FIRST/sysid/33541_<test>_<date>.csv` on the Control Hub.

## 2. Copy the logs to this folder

With the laptop on the robot's Wi-Fi:

```powershell
& "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe" connect 192.168.43.1:5555
```
```powershell
& "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe" pull /sdcard/FIRST/sysid tools/shooter-sim/logs
```

(or use Android Studio's Device Explorer and copy `/sdcard/FIRST/sysid`).
`SysIdFit` also looks in subfolders, so it doesn't matter if they land in `logs/sysid/`.

## 3. Fit the simulator to the robot

```powershell
javac -d build/sim TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/*.java tools/shooter-sim/*.java
```
```powershell
java -cp build/sim SysIdFit --ball-mass 25 --queue-slip 0.45 tools/shooter-sim/logs/2-flywheels/33541_*_step_*.csv tools/shooter-sim/logs/2-flywheels/33541_burst_20261215_022*.csv
```

(That leaves out `33541_burst_20261215_021215.csv`, whose balls came out irregularly.)

Use your ball weight; add `--exit-speed 3000:3.9,4000:5.2` if you filmed the shots.
`--queue-slip` is how fast the ball queue moves compared with the supply wheel's surface. It
is measured, not fitted: in the burst logs each ball shows as a sharp dip in shooter speed,
and between two dips the supply turned about 150 ticks (0.16 m of wheel surface) for one
ball (2.8 in = 0.071 m), so 0.071 / 0.16 = 0.45. Left free, the fit can trade ball spacing
against ball energy and land on the wrong pair (it once put balls 55 ms apart; the robot's
are about 90 ms apart). Burst logs where the balls came out irregularly (seconds apart)
don't fit the queue model; leave them out. It prints the fitted
numbers and how closely the simulation now matches each log ("Match quality", RMS error in
RPM; around 50-80 RPM is the encoder's own resolution). `tools/shooter-sim/fit/` gets a CSV
per log with measured and simulated speeds side by side; open it in Excel and chart the
columns to check the match by eye.

## 4. Check the per-ball drop

SysIdFit fits one ball drag for every speed, and on the 2026-12-15 logs that drag was right
at 4000 RPM but too small at 3000 RPM: there the robot's flywheel lost more speed per ball
than the simulation's. So compare, at each RPM you logged, the flywheel speed when each ball
touches it: on the robot, each ball is a sharp dip in shooter speed in the burst log; in the
simulation, run the gains that were on the robot when you logged (feed at full speed, no
kick) and read the speeds at contact. Raise the drag at that RPM until they agree.
On 2026-12-15 that took 2.5x the fitted drag at 3000 RPM (robot 3092/2865/2825 RPM at
balls 1-3) and 1.75x at 4000 RPM (robot 4057/3833/3582/3473 RPM), with the battery at
12.6 V as in the logs (`vBatt`).

## 5. Tune

```powershell
java -cp build/sim ShooterSim --drag-scale 3000:2.5,4000:1.75
```

Takes a few minutes. The feed has two speeds: a slower start, so the motor refills the
flywheel between balls, then full speed after `feedFinishRevs` supply revolutions, because the
last ball has no ball behind it to push it into the supply wheel and only gets out if the
wheel drags it up fast. The simulator pushes every ball the same way, so it can't show the last
ball sticking; check that on the robot. A faster start feed gives a quicker burst but a bigger
speed drop on the later balls; `--burst-weight W` sets how much the tuner values speed (cost
per second until the last ball is out; default 3, which favours even speeds).

Copy the **TUNED GAINS** (PID, feed speeds, boost and kick) into
`ShooterFeedController.Gains.tuned()`
(`TeamCode/.../control/ShooterFeedController.java`), install, and test. Each run starts the
first ball 110-150 supply ticks from the flywheel, as in the robot's logs
(`ShooterSim.firstBallTicksMin/Max`); change that if you load the balls differently. If the robot
changes (new flywheel, different balls, new wheels), record new logs and repeat.

## 6. Fine-tune on the field: shot rating

`33541: Shooter Bot` has a shot-rating tuner (`TeamCode/.../control/ShotTuner.java`). After
each burst, rate every ball on gamepad2: **A** short, **B** in, **Y** long, **X** didn't come
out (**Back** takes back the last rating, **RB** finishes early, **LB** skips the burst). The
Driver Station then lists the suggested changes and why; **RB** applies and saves them, **LB**
skips them. Outside rating, **Back** undoes the last applied changes; holding the **right stick
button** for 1.5 s goes back to `Gains.tuned()`.

What it changes:

| Ratings | Change |
|---|---|
| A ball didn't come out | Supply goes full speed sooner (`feedFinishRevs` -0.4) |
| All in | Start feed 4% faster (quicker bursts), never back up to a speed that made balls fall short |
| Later balls shorter than the first | Start feed 5-15% slower, kick starts sooner; that speed becomes the ceiling |
| Later balls longer | Start feed 6-10% faster |
| Short and long mixed | Shooter P -10%, I -15% |
| Mostly short / mostly long | Shooter target RPM +/-2-3% |
| One later ball short | Start feed 5% slower |

It also looks at the burst it recorded: supply slow to reach its speed (and not at full power)
→ supply P +15%; supply below/above its target → supply F (and I) up / F down; supply speed
swinging → supply P and I down; flywheel overshooting → shooter I down, kick ends sooner; flywheel holding its speed
(before RT) with 8%+ more/less power than F gives → shooter F up/down (at most x1.3 a burst).
The start feed it changes is the one for the RPM you shot at (`feedRpm` up to 3000, `feedRpmHigh`
from 4000, both in between).

The gains are saved on the Control Hub in `/sdcard/FIRST/sysid/33541_shooter_gains.properties`
and loaded by both OpModes at every start (the SysId logs record them in a `# gains:` line).
Each rated burst is logged as `33541_rated_<date>.csv` (same columns as the burst logs, plus
the ratings, the changes and the gains in the header), so `adb pull /sdcard/FIRST/sysid`
brings back the gains and the rated bursts together. When the saved gains work well, copy them
into `Gains.tuned()` so a reset keeps them.

In the simulator, against robots that differ from the fitted one (balls 25% lighter to 40%
harder, battery 12.3-12.9 V, 3000 and 4000 RPM), rating each burst against a fixed exit speed
(+/-2%) got all four balls in within 2-5 bursts, then sped the feed up until just before a
ball started falling short.

