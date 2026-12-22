# FTC 33541 passdown, 21 Dec 2026 (midday)

This page covers what's on the robot, what changed today, what to do next and what's open.
Full detail is in [README-33541.md](README-33541.md) (controls, every tuning result, the sims)
and [SHOOTER-MATH-33541.md](SHOOTER-MATH-33541.md) (the shooter's physics and math).
`TeamCode/README.md` covers the team's own OpModes (Shooter Bot, Hardware Check).

**Since this handoff (22 Dec, installed 22 Dec 09:53, not pushed).** The A speed now follows the
robot's distance and angle to the selected hive cell ("speed by distance", gamepad 1 START turns it
off). With the back against the wall it is the tuned burst, unchanged. The light is green wherever
the right speed gets 2 of 4 or more in: 28 in from the opening out to the wall, up to 69 in at an angle.
Reports of bursts shot away from the wall teach the speed for that distance and leave the wall tune alone.
**Auto aim:** gamepad 1 right bumper turns the robot to the selected cell and keeps it there, right stick = off.
**To check on the robot:** that auto aim turns the right way and stops on the hive; a few reported bursts from 28–34 in, where the simulated speed is least sure.
With it off, the light uses 569 fixed-speed best spots at 25 speeds (32–51 in straight on at 4,400 rpm).
Both use the Limelight-corrected field pose after a valid fix, otherwise the field page's saved INIT
placement and heading. With neither, INIT in line with your hive, the robot's back against the wall
on the initially raised cell's side, front facing the hive.
Presets start on red each run. Click the gamepad 2 right stick for blue. The light works with
the shooter off, previewing A first and keeping the last aim after B. Without saved marks it
starts on the start-side cell. Gamepad 2's left stick cycles cells and any saved marks.
The field page labels both hives, outlines the target cell, dots the best spots and shows the
nearest one with a diamond and heading. Aim is separate, within 6°.
With a field pose, select the cell and tap gamepad 2 START at a scoring spot to set the
circle radius and midpoint of a manual ±45° arc. Run **33541: RGB Test**
for a red/yellow/green cycle every 2 seconds. The physical LED and preset locations still
need a field check. See [Shot light](README-33541.md#shot-light-21-dec-2026) for the sim run.

## In one minute

- **On the robot now:** commit `d4e08f2` (ball gate closed 0 / open 0.25), installed 22 Dec 22:03 (APK md5 `5a9b2c77`, compared with the hub). Paths not known to be tried on the robot yet. Before it: `e2e2b4f` (22:01, gate open 0.23), `8315409` (19:24, gate closed 0 / open 0.2), `45ad5ae` (19:21, gate closed at -0.03, taken back), `f8f8e08` (19:14, gate flipped: closed 0 / open 0.2; paths from the web page), `31eafc9` (15:15, color sensor counts balls, light breathes after INIT). At that install the robot start took 6 s instead of 1 s, reason unknown. Before that: `a828ea4` (14:56, flowers down 0.66 / 0.63), `0c40f5d` (14:51, down 0.48 / 0.45 by mistake), `527fc8f` (14:42), `5af7424` (14:39), `9875d6a` (14:24), `fd0dd2c` (14:10), `cbf8ec3` (13:44), `227aba6` (12:42), `984ddfc` (11:48), `d60df64` (11:26), `faa5a10` (11:00), `2cb7df0` (09:53), and
  `12d2d3f`, installed 21 Dec 12:08 (md5 `c07bdf1a`), which has
  everything merged to `master` (PR #1 and PR #2), the new Odometry Setup (`9a3f682`) and the
  fix for **the chassis swinging back and forth while standing still** (`8aff067`: the heading
  hold's damping was too strong for the hub's real loop speed). After `8aff067` only the README
  and this page changed.
- **New in `2cb7df0`, not tried on the robot yet:** left / right driving was the wrong way round; the team fixed the wiring,
  so the drive code is the normal one. Right trigger with the shooter off now runs the supply at
  800 rpm held by a PID (`SUPPLY_INTAKE_RPM`); bursts still feed at full power. The Odometry Setup now
  drives the robot itself (gamepad 1, hold A) instead of being turned and pushed by hand. Also new: speed
  by distance and auto aim (README).
- **Left / right: fixed by the team, 22 Dec** (they found the wrong wheel with 33541: Hardware Check). It was
  stuck because one side's front and back motors were swapped, after the hub's configuration was changed at
  09:42. The drive code was not changed. If it ever sticks or reverses again, check the plugs and the names LF /
  LB / RF / RB with Hardware Check (wheels off the floor), not the code.
- **Open: the supply jams while intaking.** Log 09:54: 36 of 64 s at power 1.00 and ~0 rpm, so the PID gives
  all it has. The battery dropped as much with the old build (1.1-1.5 V), so it most likely jammed before the
  PID too. It sticks with only 2 pollen in (team), so it is a real
  jam, not a full supply. The team is fixing it mechanically; no code change. No shots were fired today.
- **22 Dec: any Odometry Setup works** (installed 11:00). The team's floor makes the pods inexact, and the setup used to
  refuse then. Now it warns and goes on (Y = use it as it is), old setups count too, and TeleOp checks each
  pod's direction in the first moments of driving (forward and sideways; the counter hit waits).
- **22 Dec 11:05: the team ran the new Odometry Setup** (directions checked). Forward pod 1.6 mm left of the turning
  point, sideways pod 151.1 mm behind it, counting down going left. On 21 Dec, pushed by hand: 28.2 and 169.6 mm, the same directions.
- **22 Dec, installed 11:26: position from the pods alone again.** `faa5a10` also filled in what a pod missed on a bump
  with an estimate from the motors. The team found that too inaccurate; it is out of the code. (A better one is back in the code since the afternoon, see below.)
- **OPEN, 22 Dec: the forward odometry pod does not count BACKWARD. Keep the counter hit off (gamepad 1 dpad right) until it is fixed.**
  Logs 22 Dec 10:33-11:25: forward pod ~9300 in forward, ~117 in backward; straight back at full power, no strafing: 0 where the motors
  say 237 in. The sideways pod counts both ways, and strafing doesn't move the forward pod. On 21 Dec (last log 10:28) it still counted
  backward, so something changed between then and 22 Dec 10:33. So the position creeps forward, and a hold that has to drive back never
  sees itself arrive (11:08: backward at 0.94 power, 9-13 in "off"). Check the pod, its spring and height, its cable and its Pinpoint plug.
  Then run the Odometry Setup again: the 11:05 one only drove forward and left, so it couldn't notice.
  **Log 11:49-11:56: still so (0 in counted where the motors say 247 in back), but the pod's encoder, cable and plug are fine:** at 11:56, robot
  standing, motors at 0, its wheel was rolled (by hand, it looks like) and counted backward too, up to 4.4 in at 35 in/s. So it is mechanical: driving
  backward the wheel doesn't roll on the floor. Look at the spring, the arms, the height, the screws, and for something that rubs.
  The setup of 11:50 was run with this fault as well: run it again after the repair.
- **22 Dec, installed 12:42, not tried on the robot yet: counter hit fixed sideways and tuned in the simulator** (README "tuned on a simulated robot that drives
  like ours"). In `984ddfc` (the build before): pushed forward, it pushed sideways with 0.06-0.11 where 0.8-0.9 was due; and in directions not
  driven yet that run it gave up when shoved. New: both fixed, back on its spot ~15 % sooner. **Heading hold and auto aim
  control the turning speed the Pinpoint's gyro reports** (team idea, `control/TurnLoop`): on target after 0.5 s instead of 1.3, ~0.1° off instead of
  0.6°. The pin guard now also lets go of a robot 0.35-0.75 in from our spot (it never did). The supply's speed is only read while it runs (most likely what made the loop 26 ms instead of 20 since 09:53). Tested on the PC and against today's logs only. To try: drive
  a little each way, push it left / right / turned, watch for swinging (then `TURN_KP` 0.18 -> 0.14). The next log
  shows whether the Pinpoint's own x / y speeds (`pp_vx`, `pp_vy`) are as good as the counted ones (`vx`, `vy`).
- **OPEN, 22 Dec: the Pinpoint's I2C cable fails now and then** (11:07, 11:09, 11:16, 11:18, 11:19, 11:22: `SDA_STUCK`, no data; no position at all
  in the 11:14 run). Up to `d60df64` heading and position then froze for 1-2 s; since `984ddfc` it reads again at once. (11:49-11:56: no freeze, but no failed read either, so not proven yet.) Expansion Hub 2 (LF,
  LB, intake, supply) also stopped answering at 11:18: check the cable between the hubs.
- **22 Dec, installed 11:48, not tried on the robot yet: the counter hit measures with the pods' own count** (README "The counter hit measures with"): the field
  position has 30 % and none while it is impossible, failed reads are thrown away, and it stops pushing a way a pod counts nothing in.
  Tested on the PC and against today's logs only.
- The motor estimate of `faa5a10` changed the position by 0.6 in in all runs together: it was not what made it inaccurate.
- **22 Dec, installed 13:44, not tried on the robot yet: the position gets a prediction and the walls** (README "The position: pods + prediction + walls").
  Where a pod is off the floor or counts nothing one way, the way the motors should have moved the robot counts; pushing on a wall corrects the position; gamepad 1
  left stick held down 0.5 s = "standing flat against a wall now". Real logs: a 9 min drive no longer spreads over 418 in but 188 (the field allows ~128).
  Simulated with good pods: no worse than before. **To do:** repair the forward pod; measure the field wall to wall and the robot from its turning point to its front, left and right
  (`FIELD_SIZE_IN`, `ROBOT_*_IN`, then `ROBOT_SIZE_UNSURE_IN` = 0); a log of 3 s pushing on a wall forward, sideways and backward.
- **23 Dec, built, not on the robot yet: the whole auto system** (README "Auto"). One OpMode, **33541 Auto**: ready-made autos and your own from the web page
  (tab Auto), chosen after INIT with a gamepad (which one, red / blue, start delay, half speed). It loads, waits, lowers the flower arms and shoots on the way, keeps the
  time, and TeleOp goes on from where it ended. The installed build (`d4e08f2`) still has the older "Auto: Drive Path" and "Auto: Shoot Preload".
  Simulator only. First runs: half speed, free space, no balls, a hand on STOP; then with 4 pollen. Repair the forward pod before a path that drives backward.
- **23 Dec, built, not on the robot yet: the RGB light has a color per state** (README "The RGB light"): purple = 4 of 4 balls, purple / green = and shoot from here,
  blue = wait for the flywheel, orange = supply stuck, red flashing = spit a ball out, white blink = ball counted; green / red / yellow as before. "33541: RGB Test" shows them all.
- **23 Dec: the hives' frame was drawn and checked a quarter turn wrong**, and the alliance was taken from x instead of y. Fixed in the page, the path check and the autos.
- **22 Dec, built, not on the robot yet: the pollen counter works at ~25 ms per loop** (README "The pollen counter"). It missed pollen since the drive made the loop slower.
  TeleOp and Auto both use it. Real 21 Dec bursts: 4 counted in 29 of 32 (before 8). First check on the robot: 4 pollen, one burst, "Last burst" on the Driver Station shows 4 speeds.
- **The robot is aluminium now, ~12 kg** (it was a wooden prototype). The simulator has both: last word `alu` or `wood`.
- **Next:** test standing still and the counter hit on the real robot (step 3 below).
- **Not pushed:** branch `team33541-odometry-sideways` (`9a3f682`, `8aff067`, `12d2d3f` and this
  page) is only on this laptop. `master` on GitHub is `8429866`.
- **Shooter:** per-pollen burst, unchanged since 19 Dec apart from the PR #1 review fixes (kept:
  the team said "do not undo"). 2.94 of 4 IN per burst on the real robot (19 Dec); getting to
  4 of 4 needs mech work (plan below).

## Branches and commits

| Where | Commit | What |
|---|---|---|
| `master` (GitHub `catfem/ftc-33541`) | `8429866` | PR #1 (per-pollen burst, drive, counter hit, pin guard, shot light, review fixes) + PR #2 (Shooter Bot, Hardware Check, JUnit tests) |
| `team33541-odometry-sideways` (local only) | `9a3f682` | Odometry Setup step 3 (push left); old setups ignored. **On the hub.** |
| same branch | `8aff067` | Heading hold retuned for the real loop. **Not on the hub.** |
| same branch | (this page) | Passdown |
| `team33541-robot-i5bpk2` | `3824e09` | PR #1's branch (merged) |
| `codex/33541-teleop-interlocks` | `f913fdf` | PR #2's branch (merged) |
| `team33541-robot` | `bfc968e` | Older team branch, kept |

The local `master` now tracks `origin/master`. It used to track `upstream/master`, the FTC SDK.

## The robot

| Part | Name in the config | Notes |
|---|---|---|
| Drive | `LF` `RF` `LB` `RB` | goBILDA 435 rpm, 104 mm mecanum, brake on release, no drive encoders used (`RUN_WITHOUT_ENCODER`) |
| Intake, supply, shooter | `intake` `supply` `shooter` | flywheel 1:1 (10T:10T chain), 1 motor |
| Ball gate | servo `ballin` | closed `BALLIN_BRAKE` 0 at init and with the shooter off (-0.03 was tried and taken back 22 Dec); open `BALLIN_OPEN` 0.25 with the shooter on (0.2, then 0.23 earlier on 22 Dec; flipped 22 Dec evening; before: 0.2 closed / 0 open) |
| Odometry | `pinpoint` (goBILDA Pinpoint, Control Hub I2C bus 1) | 2 pods; the heading is the Pinpoint's own gyro (the navX code was removed 20 Dec) |
| Shot light | servo `rgb` (goBILDA RGB Indicator Light) | must be in the configuration; if it's missing there's just no light |
| Flowers | servos `flower1` `flower2` | mirrored: opposite ways. Up (0) at START and then not held; gamepad 1 X = down 0.66 / 0.63 (`FLOWER_1_DOWN`, `FLOWER_2_DOWN`), held, and back up (22 Dec). Model control on/off moved from X to gamepad 2 both triggers |
| Color sensor | `color` (REV Color Sensor V3, Control Hub I2C 0) | at the intake: counts the balls in and out, only watches (22 Dec). `subsystems/BallSensor`, `BallCounter` |

- There's no `imu` in the config, and the code doesn't need one. The Control Hub's built-in
  BHI260AP answers on I2C bus 0, but nothing uses it.
- The Limelight is planned and optional. If a Limelight 3A named `limelight` is added, the code
  already uses it.
- Battery plus wiring: 0.166 Ω, measured from the logs (a healthy one is ~0.08).

## OpModes

| OpMode | Whose | What it does |
|---|---|---|
| **33541 TeleOp** | ours | Driving (field-centric, heading hold, counter hit), intake/supply/shooter, bursts, gamepad 2 reports, shot light |
| **33541 Odometry Setup** | ours | Checks the pods and the gyro, drives the robot itself while A is held (3 turns left + right, ~20 in forward, ~20 in left) to measure the pods, saves |
| **33541 Shooter Test + Log** | ours | Step test + bursts, then fits the flywheel model from its log |
| **33541 Calibrate from latest log** | ours | Refits from the newest log on the hub: START applies, STOP cancels |
| **33541 Auto** | ours | The autonomous: a ready-made auto or one from the web page, chosen after INIT with a gamepad; writes `33541_path_<time>.csv` and the shooter and pollen logs |
| **Motor Test** | ours | One motor at a time |
| **33541: Shooter Bot** | team (PR #2) | The team's simpler TeleOp: latched A stop, B shooter, RT feed, Y blocker, X flowers |
| **33541: Hardware Check** | team (PR #2) | One wheel at a time at 15%, shooter encoder count check |
| **33541: Color Sensor Test** | ours (was the team's for the AndyMark sensor) | REV sensor `color`: distance, color, count; triggers run intake + supply; writes `33541_color_<time>.csv` |

The controls are in README "Controls (TeleOp)". Gamepad 1 drives and shoots. Gamepad 2 reports
each burst (A/X/Y/B = IN/LOW/HIGH/MISS per pollen) and taps START where a burst scored, for the
shot light.

**"Two teamcode packages" in Android Studio:** the second one is `TeamCode/src/test/java`, PR #2's
JUnit tests (`DriverControlsTest`, `ShooterControlTest`, 12 tests, all pass). It's not a copy.
`tools/physim/out` is simulator output and is git-ignored.

## What happened on 21 Dec

### 1. PR #1 review fixes (`3824e09`), kept

Three state fixes from the PR review:
- FeedControl resets its timer when shooting starts.
- BurstController clears its ready/steady/full-power state when the shooter turns off or the
  target changes.
- The burst starts its ready timer at the right moment.

The team asked once to undo them, then said **"do not undo."** They stay. Nothing was reverted.

### 2. PR #2 merge conflict (`f913fdf`)

Both PRs added `subsystems/Shooter.java`. Master's stayed, and PR #2's class was renamed
`subsystems/BotShooter.java` (used only by Shooter Bot). Both PRs are merged.

### 3. The counter hit flew off towards a push (`9a3f682`, installed)

- **Symptom:** the robot "wiggles and flies to where it gets hit".
- **Cause:** the old Odometry Setup guessed which side of the middle the sideways pod sits on
  from the CAD. That guess is wrong in 8 of the 16 ways the pods can be mounted. When it's
  wrong, sideways movement reads backwards: pushed left, the robot thinks it moved right. The
  counter hit then drives further left at full power and keeps going. Turning in place still
  reads right, so the spin check passed.
- **More PID gain can't fix that.** It only pushes the wrong way harder.
- **Fix:** the setup now has a step 3 that pushes the robot **left**, which measures the sideways
  pod's direction and side. It saves `setup=pinpoint2`, and a file saved by the old setup
  (`setup=pinpoint`) is ignored. The screen says "the saved setup is the OLD one" and, after
  step 3, whether the old guess was wrong for this robot.
- **Sim** (`python tools/physim/drivesim2d.py backwards`): with the right odometry, every
  standing hit comes back within 0.2 in. With the sideways pod backwards, every hit ends
  85–128 in away.
- **Not added:** a "runaway" guard that cuts the counter hit when it speeds away. Without drive
  encoders, a robot shoving ours looks the same, and in the sim it tripped falsely in 79 of 396
  runs.
- **The hub's saved setup:**

  | | Old (08:32, CAD guess) | New (11:26, measured) |
  |---|---|---|
  | Forward pod | counts +1, 25.8 mm left | counts +1, 28.2 mm left |
  | Sideways pod | counts +1, 158.5 mm **ahead** | counts **−1**, 169.6 mm **behind** |

  **22 Dec correction:** the logs only prove that the strafe motors and the sideways pod disagreed. The
  strafe itself was wired the wrong way round (team, 22 Dec), so this table's new column had the pod backwards
  to match. Both are put right now; setups saved before 22 Dec are ignored (`setup=pinpoint3` is the new kind).

  The old guess got both the sideways pod's direction and its side wrong. Turning in place still
  read right, because the two errors cancel there. A sideways push read backwards.

### 4. The chassis swung back and forth standing still (`8aff067`, installed 12:08)

**What the hub logs show** (08:30–10:28 runs):
- Holding the heading with the sticks let go, it swung ±1.5–3° about 6.5 times a second.
- The swings were 1–12° peak to peak, in 12% of the half-second windows with the flywheel off,
  and never with the flywheel on.
- It started right after driving, but also on its own 10–40 s later. Sometimes it died out in
  ~2 s, sometimes it went on for 20 s.
- It happened both with the old setup (while holding the spot) and without it (heading only).

**Cause:** the hub's loop is slower than the sim had it.
- The loop takes ~12 ms, plus ~6 ms on the loops that read the Pinpoint, which happens every
  ~30 ms. Flywheel off: median 20.3 ms, 90% under 26.7 ms. Flywheel on: median 24.4 ms.
- So the turn rate that the damping (KD) acts on is up to ~30 ms old. At KD 0.36 the damping
  overshoots, and that starts the next swing.
- The sim was tuned for 6–16 ms loops with fresh readings, so it never showed this.

**Sim changes** (`tools/physim/drivesim2d.py`):
- `World` can now model the hub's loop: the time a Pinpoint read adds (`read_cost`), motor
  powers going out at the end of the loop (`cmd_at`), how old the Pinpoint's reading is
  (`pp_lag`) and wheel stiction (`stick`).
- The defaults leave the old robots exactly as before.
- New list `REAL`: 6 builds on the robot's loop, turning inertia 0.15–1.0 × the sim's. The ones
  that turn more easily than modelled swing just like the robot did. With the old gains:
  15.4° peak to peak, 8–10 swings a second.
- New mode: `python drivesim2d.py real`.

**The search:** heading gains only, over the 11 old sim robots plus the 6 `REAL` builds. The
search changed only these:

| Constant | 20 Dec | 21 Dec (`8aff067`) |
|---|---|---|
| `HEADING_KP` | 2.2 | 2.2 (unchanged) |
| `HEADING_KD` | 0.36 | **0.24** |
| `HEADING_KS` | 0.035 | 0.017 |
| `HEADING_DEADBAND_RAD` | 0.0047 (0.27°) | 0.0016 (0.09°) |
| `HEADING_BRAKE_KD` | 0.23 | 0.16 |
| `HEADING_LOCK_RATE` | 0.41 | 0.47 |

**Result (sim):**

| | 20 Dec gains | 21 Dec gains |
|---|---|---|
| Standing still, robot loop, worst build | 15.4° swinging | 0.55° |
| Back within 2° after a hit, robot loop | 1.56 s avg | 0.54 s avg |
| Back within 2° after a hit, 11 sim robots | 0.66 s avg | 0.59 s avg |
| Full turn let go, robot loop | swings for 2 s | still after 0.5 s |
| Hard hit, heaviest sim robots: swings back past the target | 1.4° | 5.5° |
| Small turn let go, 11 sim robots: still after | 0.15 s | 0.21 s |
| Top speed | same | same |

- **Cost:** on the heaviest sim robots (18–20 kg, slow loop), a hard hit swings the heading
  further back past its target, and a small let-go turn settles 0.06 s later. On builds like
  ours (which swung), everything is faster.
- **Margin:** KD 0.30 already swings on the lightest-turning `REAL` build, so 0.24 keeps a
  ~25% margin in the sim. The real robot swung at 0.36 but only sometimes, so it's likely
  ~50%.
- **Guards re-checked with the new gains (sim, 11 robots):**
  - **Pin guard:** lets go in 11 of 11 when ours presses on a robot that stays (1.1–2.4 s after
    touching). It never lets go when others pin or push ours. 0 false let-gos in 396 ordinary
    runs, also with every gain ×1.5.
  - **Counter hit, right odometry:** every hit is back within 0.2 in.
  - **Backwards-heading guard:** no false trips. A 0.5 s shove only pauses it for 2 s, as
    before. It catches an upside-down Pinpoint after 91–131° instead of 75–111° (the new hold
    turns less hard). That only matters without a setup.

### 5. Shooting that looked like 2 and 2

- **There's no 2/2 code anywhere.** It was tried on 21 Dec morning, never committed, never
  installed. The game-sim commits changed only the browser sims and the README; no robot code.
  `ddeedc5` set the shooter sim's random landings to 0.
- **The hub logs after the 10:27 install:**
  - Trims all 0 and aims normal.
  - The supply stopped early ("a touch is likely") 22 times in 13 bursts with no hit following.
    Each time it waited the 0.10 s confirm and ran on, so the burst stuttered.
  - Only 3 of 13 bursts saw all 4 hits.
- **The team said "fixed."** They fixed it themselves; the cause wasn't recorded. **Write it here
  if you know it.**

### 6. Live field view on a phone

- The web page `http://192.168.43.1:8080/33541` worked from the laptop but not from a phone.
  The Driver Station's telemetry doesn't block it.
- Likely causes:
  - The phone isn't on the robot's Wi-Fi, or it sends the request over mobile data (turn
    mobile data off).
  - The browser forced `https://`.
  - A hotspot on the phone uses the same 192.168.43.x addresses.
- It's for home only. At events, R704.D allows only the Driver Station app to show data. The
  DS map (the ASCII map at the bottom of TeleOp telemetry) is the legal one there. It needs a
  saved Odometry Setup.

## What to do next, in order

1. ~~Install `8aff067`.~~ Done 12:08 (as `12d2d3f`).
2. **Install the 22 Dec build, then run 33541 Odometry Setup** (again only if the pods or the drive
   motors' plugs are changed):
   - ~3 ft free all round, robot still at INIT (the gyro zeroes then). Gamepad 1.
   - Hold A: it turns, then drives forward, then left. After each it asks if it went that way: A = yes,
     X = no (it then says what to change). Letting go of A stops it. Y saves.
3. **Check the standing wobble on the real robot.**
   - In TeleOp, let go of the sticks for 60 s with the flywheel off. Then bump the robot from
     each side, with the counter hit on (dpad right) and off.
   - Pull the logs. The `heading` column of `33541_shooter_<time>.csv` should stay within a few
     tenths of a degree while `drive` reads "holding heading" or "HOLDING spot".
4. **If it still swings:**
   - Builds from 22 Dec afternoon on (`control/TurnLoop`): lower `TURN_KP` (0.18 → 0.14), then `TURN_PER_RAD` (8.5 → 7).
     Sluggish coming back after a hit: raise `TURN_PER_RAD` a little, not `TURN_KP`.
   - Older builds: `HEADING_KD` down to 0.20 or 0.18; these two gains now only steer the Odometry Setup.
5. **Test the counter hit** after the setup: standing, hit from the front, the sides and the
   corners. It should drive back to its spot and stop. If it ever runs off **towards** a
   push, the setup is wrong: run it again, and answer the questions by what the robot really does.
6. **Push the branch and open a PR** for `team33541-odometry-sideways` (when the team says so).
7. **Shot light:**
   - Put the light on a servo port as `rgb`.
   - After a burst scores, tap gamepad 2 START, then score from a second angle and tap again.
   - Without a saved setup the light stays yellow.
8. **Mech plan for 4 of 4** (below).

## Shooter: settings and what we know

**Settings on the robot:**
- Per-pollen burst (`BURST_PER_POLLEN = true`): the supply holds each pollen until the flywheel
  is predicted to be back within `POLLEN_TOL_RPM` 60 of that pollen's aim.
- `POLLEN_LEAD_S = {0, 0.095, 0.037, 0.11}`, `POLLEN_WAIT_MAX_S` 0.6, `POLLEN_DROP_S` 0.03.
- Early stop on (`POLLEN_EARLY_STOP`, confirm 0.10 s).
- Trims `{0, 0, 0, 0}`.
- Scoring window `SHOT_WINDOW_BUILD = "dec19b"`.
- Speeds A 5000 / Y 4200 rpm.
- Flywheel model (19 Dec): dω/dt = A·u·V/12 − B·ω/1000 − C, with A 13272.8, B 2781.9, C 104.6.

**What we know (19–21 Dec):**
- **No random landings** since the shooter's loose screws were tightened (only 2 had been
  tightened). Both sims use 0 now.
- **The misses are per pollen.**
  - Scatter is ±120 rpm per pollen (±2.7 in of landing distance), plus ±60 rpm that moves a
    whole burst.
  - The scoring window is ~420 rpm (~9.5 in).
  - In one log, pollen 3 at the same speed and timing went IN 6 times and LOW 4 times.
- **2/2 doesn't work.** Pairs fired nonstop got 2.1–2.6 IN per burst against 3.2 for per
  pollen, and were only 60–120 ms faster. The second pollen of a pair leaves 200–325 rpm
  slower.
- **Aiming lower doesn't buy speed.** Most of the ~750 ms burst is the supply bringing each
  pollen up.
- **Pollen 3 and 4 are the weak ones** (69–76% IN in the sim). Where each one sits varies by
  ±20 ms of supply travel.

## Mech plan for 4 of 4 (in this order)

1. **Find what causes the landing scatter (no parts needed).** From one marked spot, with the
   flywheel fully back to speed each time, shoot the same pollen 10 times, then 10 different
   pollen. Mark where each lands.
   - Same pollen tight, different pollen spread: **the pollen differ.** Measure and sort them,
     or go to step 2.
   - Same pollen spread too: **it's the shooter.** Check hood flex, the dot anti-slip fabric
     (dots or gaps), and pollen entering off centre.
2. **Squeeze every pollen the same way.**
   - 0.1–0.2 in of compression is ±33% around 0.15 in.
   - Use a rigid hood at one compression, or a spring-loaded (floating) hood that presses with
     the same force whatever the pollen's size.
   - Add side guides that centre the pollen, and one even grip layer.
   - **Target: ±1.5 in landing spread** (±60–80 rpm).
3. **Hold the next pollen at the same spot every time.** Put a stop just before the flywheel and
   open it one pollen at a time. **Target: ±5 ms.** `ballin` may already be that stop.
4. **Then add a second flywheel motor and a heavier flywheel.**
   - 2× inertia ≈ 75 g of steel ring at 35 mm radius; 5× ≈ 300 g.
   - It spins up from rest that much slower, so keep it spinning during a match.

Shooter sim (the robot's own code, no random landings, 6 seeds × 80 bursts, 13.45 V unless
noted):

| Change | IN per burst | All 4 | Pollen 1 → 4 |
|---|---|---|---|
| Now (per pollen) | 3.13 | 35% | 758 ms (12.6 V: 1154 ms) |
| Steps 2 + 3 (scatter ±60, steady feed) | 3.90 | 91% | 791 ms |
| Steps 2–4 (+ 2 motors, 2× flywheel), 12.6 V | 3.98 | 98% | 822 ms |
| Nonstop, 5× flywheel + 2 motors, scatter ±60, steady feed | 3.81 | 82% | 221 ms |
| **Nonstop, 5× flywheel + 2 motors, scatter ±30, steady feed** | **4.00** | **100%** | **220 ms** |

**Code work that comes with each mech change** (not started):
- **New flywheel motor or mass:**
  - Run Shooter Test + Log, which fits a new model.
  - Divide the hit thresholds (`SHOT_ON_RPM`, `SHOT_OFF_RPM`, `SHOT_MIN_FALL_RPM`,
    `SHOT_TOUCH_*`) by the inertia factor.
- **Nonstop with a heavy flywheel:** the rpm dips run together, so hits can't be counted from
  rpm. It needs a sensor at the shooter entry (the `color` sensor is a candidate: ask first).
- **New hood or squeeze:** a fresh scoring window, learned from gamepad 2 reports.

## Drive: how it works now

- **Field-centric** on the Pinpoint's gyro. It works without the setup. Gamepad 1 back sets
  "forward here", and dpad left toggles field-centric.
- **Heading hold:**
  - When the right stick is let go, it brakes the turn (`HEADING_BRAKE_KD`), locks once the
    robot turns slower than `HEADING_LOCK_RATE` (or after 1 s), then holds with KP/KD/KS
    (values above).
  - Without a setup, a guard catches an upside-down Pinpoint: the first time it pauses the hold
    for 2 s, the second time it turns the hold off for the run.
- **Counter hit** (`POSITION_HOLD`, dpad right toggles it):
  - Only when standing: sticks let go, robot stopped. It locks the spot and heading and comes
    back if hit from any side.
  - Gains: `HOLD_KP_PER_IN` 0.215, KD 0.035, KS 0.05, deadband 0.25 in.
  - Max power 1.0, 0.3 while shooting. The heading hold gets the power first, the position hold
    at least half.
  - **Driving is the driver's:** any stick turns it off.
- **Pin guard (G421)** (`PIN_GUARD`): if the counter hit has been pressing into something that
  doesn't move for 0.6 s, it eases off and backs away. Then it waits 2 s before trying again.
  Others pushing or pinning ours: it keeps fighting.
- **Reversal cap:** a braking motor is kept at or under its stall current. The battery no
  longer drops to ~5 V in a full-speed reversal (8.6 V in the sim). It never limits speeding
  up.
- **Loop:** the Pinpoint is read at most every 20 ms (`ODO_PERIOD_S`), and the pose is carried
  forward in between. Turn rate comes from the Pinpoint's gyro (`ODO_GYRO_RATE`).

## Open items

- **Test on the real robot:** standing still, bumps, the counter hit (steps 3–5 above).
- **Push `team33541-odometry-sideways`** and open a PR, when the team asks.
- **The "2/2-looking" fix:** the team fixed it. Record what was changed (mech or settings).
- **Shot light:** configure `rgb` and mark spots (step 7 above).
- **Color sensor: works (log 22 Dec 15:16: 4 pollen one at a time, 4 counted, 0.5-0.75 in away). Still to try:** 4 in one go, red / blue nectar, spitting out. Run 33541: Color Sensor Test, compare the count, pull
  `33541_color_*.csv` and tune `COLOR_*` in `BallCounterTest`'s simulation. It stops or reverses nothing: ask the team before it does.
- **Not approved, do not build:** the web page off by default, the gate at START, a time limit
  on the counter hit.

## Team rules for the code

- **Nothing learns on its own.** Learning comes only from gamepad 2 reports or a calibration the
  team runs on purpose. Manual trims are fine.
- **Never make a movement slower to fix something.** If a fix can't be done otherwise, say so.
- **Driving is the driver's:** no hold pulls the robot back while a stick is used.
- **Install only when no OpMode is running.** No `-Force` without asking.
- **Never ask `hardwareMap` for a name that isn't in the config.** Optional devices use `tryGet`.
- **Commit on a branch, not on `master`.** Push only when asked. Never merge a PR unless asked.
- **The 3 review fixes (`3824e09`) stay.**
- **Our mech is our own** (not team 16010's). Only 16010's shooting method was tried as a
  strategy.

## How to

- **Build and install:** in PowerShell, from the project folder, run `.\install-robot.ps1`.
  - It builds offline and refuses while an OpMode is running (it watches the log grow).
  - It installs over adb and restarts the Robot Controller app.
  - If a streamed install fails with no reason, `adb install -r -t --no-streaming <apk>`
    worked on 21 Dec.
- **Build only:** `gradlew.bat :TeamCode:assembleDebug`. Gradle needs a short temp folder on
  this laptop; the script sets `-Djava.io.tmpdir=%USERPROFILE%\gt`.
- **Unit tests:** `TeamCode/src/test` (JUnit 4.13.2).
- **Logs on the hub:**
  - `/sdcard/FIRST/data/33541_shooter_<time>.csv` has one row per loop: t, stage, power, volts,
    rpm, target, feeding, burst, hits, …, x, y, heading, drive.
  - `33541_pollen_<time>.csv` has one row per pollen.
  - The hub has no clock battery, so file times can be off.
- **Read the logs:** `tools/burst_log.py`. Watch live: `tools/live_watch.py`.
- **Settings on the hub** (`/sdcard/FIRST/settings/`):
  - `33541_shooter_pidf.txt`: model, gains, speeds, trims
  - `33541_shooter_window_dec19b.txt`: gamepad 2 reports
  - `33541_odometry.txt`: the setup (must say `setup=pinpoint3`)
- **Sims:**
  - Shooter (runs the robot's own code): `sh tools/physim/run.sh learn 80 101 13.45 ...`. See
    README "21 Dec: 2/2, where the misses come from".
  - Drive (`tools/physim/drivesim2d.py`):
    - none: before/after
    - `check`: all robots + guard
    - `real`: the robot's own loop
    - `pins`: pin guard
    - `backwards`: odometry flipped
    - `tune`: gain search
  - Browser sims: `tools/physim/gamesim2d.html` (a full BioBuzz match) and
    `tools/physim/drivesim2d.html` (counter hit and pin guard). Private online copies:
    - game sim: https://claude.ai/artifact/NPPJnvJzE77AQZSC7P2LB2
    - drive sim: https://claude.ai/artifact/YGS1q1fEQM275NcTtWFWL9
- **The hub:** Control Hub `33541-RC`, Driver Station `33541-DS`. Web page (home only):
  `http://192.168.43.1:8080/33541`.
