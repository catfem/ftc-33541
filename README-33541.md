# FTC 33541 robot code

**Version Final 1, 26 Dec 2026.** What is new in it and what to try first: [PASSDOWN-33541.md](PASSDOWN-33541.md).

Mecanum drive, intake, supply and flywheel shooter, for the 19 Dec 2026 build. Built on FTC SDK 12.0 (`master`).
Motors in the Driver Station configuration: `intake`, `supply`, `shooter`, and the drive `LF`, `RF`, `LB`, `RB`.
Servo `ballin`: the ball gate. It closes to 0 (`BALLIN_BRAKE`) at init and stays there while the shooter
is off, so loading can't push pollen through (overflow); it opens to 0.23 (`BALLIN_OPEN`) whenever
the shooter is on (A / Y), so a burst never waits for it.
**Closed it holds with power, open it doesn't (23 Dec):** without power the balls pushed the closed gate open on the robot. Open it has 0.6 s
(`BALLIN_RELEASE_S`) to get there, then its power is cut. `BALLIN_HOLD = false`: no holding power when closed either.

## OpModes

| OpMode | What it does |
|---|---|
| **33541 TeleOp** | Driving, the mechanism, bursts, gamepad 2 reports |
| **33541 Shooter Test + Log** | Step test + bursts, then calibrates the flywheel model from its log |
| **33541 Calibrate from latest log** | Calibrates from the newest log on the hub; START applies it, STOP cancels |
| **33541 Auto** | The autonomous: drives, loads, waits and shoots one of the ready-made autos or your own from the field web page. Choose it, the alliance and a start delay with a gamepad after INIT (see [Auto](#auto-23-dec-2026)) |
| **33541 Odometry Setup** | Once, all on gamepad 1: the robot drives itself while A is held (turns 3 times left and right, then ~20 in forward and left), you say if it went the right way, Y saves. Measures the 2 odometry pods, checks their plugs and the gyro (see "Drive, position and battery" below) |
| **33541: Pit Check** | Before every match: every part once, PASS or FAIL with what was measured (see [Pit Check](#pit-check-24-dec-2026)) |
| **33541: Auto Calibrate** | The robot measures odometry, gyro, its size, flywheel and supply timing by itself, and guides you through the rest (see [Auto Calibrate](#auto-calibrate-24-dec-2026)) |
| **33541: Computer Drive** | **Home only, never at an event.** A computer on the robot's Wi-Fi drives the robot from the web page (see [Drive from a computer](#drive-from-a-computer-24-dec-2026)) |
| **33541: Hardware Check, RGB Test, Color Sensor Test, Motor Test** | One part at a time |

"33541: Shooter Bot", the older simple TeleOp, is hidden since 23 Dec (`@Disabled`): at START it would drive the ball gate's new arm
far past its range (`BallServos`).

## Controls (TeleOp)

**Since 26 Dec, 08:40: gamepad 1 only drives, everything else is on gamepad 2, and the two can be exchanged** ([why and how](#gamepad-1-only-drives-and-gamepad-2-can-take-over-26-dec-2026-0840)).

**Gamepad 1, the driver's:**

| Button | Action |
|---|---|
| Left stick | Move. **Field-centric** (Pinpoint gyro, works without the setup): up = away from the driver, whichever way the robot faces |
| Right stick (left-right) | Turn. Let go: the robot holds its heading |
| **Right trigger (hold)** | **The shooter on one button:** spins up **and turns to the hive at the same time**, shoots the 1 to 4 balls that are in, goes off by itself (rumble: let go). Let go earlier: it stops there. The right stick takes the turning back. See [below](#the-right-trigger-aims-too-the-walking-shot-pretrained-faster-loops-26-dec-2026-0805) |
| Left trigger | Shooter off: load (intake + supply). Shooter on (A / Y): a burst (below), and the shooter stays on. Hold it until all 4 pollen are out. Turning the shooter on while loading starts a fresh spin-up wait: the supply never feeds before the flywheel is ready. **While the left stick drives, the robot turns to the hive by itself and each pollen waits until it is aimed** ([Shooting while driving](#shooting-while-driving-23-dec-night)). In a burst the intake gives the last pollen a short push ("Intake push") |
| Left bumper (hold) | Reverse (unjam, spit out) |

**Both gamepads rumble near the end of the 2 minutes:** two long ones with 30 s left, quick left-right with 10 s left ([what for](#a-rumble-near-the-end-the-hives-tips-counted-26-dec-2026-1032)).

**START on gamepad 2** (pressed alone and let go): gamepad 2 drives with the buttons above, and gamepad 1 gets gamepad 2's. START there again, or START on gamepad 1: back. At INIT gamepad 1 always drives.

**Gamepad 2 with its left trigger held:** what was on gamepad 1's other buttons, on the same buttons. (Without the left trigger: [the reports](#gamepad-2-reports).)

| Left trigger held + | Action |
|---|---|
| **X** | Flowers (`flower1`, `flower2`, opposite ways) up / down. Down: 0.66 for both (`FLOWER_1_DOWN`, `FLOWER_2_DOWN`; the same since the servo was fixed, 24 Dec), held. Up: 0, driven there and released after 1 s (`FLOWER_HOLD_UP` = true: held). Both go up at START, nothing moves at INIT |
| A / Y | Shooter on at the A / Y speed, to have it at speed before the right trigger. Also picks the scoring window (A or Y) the bursts plan from and the reports teach |
| B | Shooter off. In a burst the feed stops too, until the trigger is let go |
| dpad up / down | All 4 pollen 50 rpm faster / slower, on top of the planned speeds (the A / Y window stays; A or Y again = back to 0) |
| Right bumper | Auto aim on/off, only to aim without shooting (the right trigger aims by itself): turns the robot to the hive cell selected on gamepad 2 and stays on it, see [Auto aim](#auto-aim-22-dec-2026) |
| back (share) | "Forward here": field-centric forward = the way the robot faces now |
| dpad left | Field-centric on / off (off = robot-centric, as before) |
| Left bumper | Nose first on / off (on at every INIT): after ~0.5 s at full stick the nearest end turns the way it drives, see [below](#nose-first-faster-on-a-long-way-26-dec-2026-0725) |
| Left bumper held 0.5 s (rumble) | Driver help next to walls and hive legs on / off (on at every INIT): soft into walls, past the legs, flat to the wall while loading, see [below](#soft-walls-past-the-hives-legs-flat-to-the-wall-26-dec-2026-1102) |
| dpad right | Counter hit on / off: standing still, hit from any side, the robot drives and turns back to its spot (driving is the driver's) |
| Left stick held down 0.5 s | Standing flat against a wall: sets the position to that wall (rumble), see [position](#drive-position-and-battery-20-dec-2026) |
| Left stick held down 0.5 s at INIT | Its back stands flat on the wall and the camera has it somewhere else (camera moved): sets the camera by the wall. In Auto it is gamepad 1's left stick, without the trigger |
| START | Speed by distance on/off (on at every INIT): the A speed follows how far the robot is from the hive, see [Shot light](#shot-light-21-dec-2026) |
| Right stick click | Driver Station screen: short / with all details |

**Drive motors:** `LF`, `RF`, `LB`, `RB` (mecanum, brake when the sticks are let go).
They must all be in the robot configuration. If one is missing, TeleOp still starts, shows
"NO DRIVING: ... not in the robot configuration" and only the mechanism works. If a side drives
backwards, flip `REVERSE_LEFT_DRIVE` / `REVERSE_RIGHT_DRIVE`; if only left / right goes the wrong way, the
front and back motors are swapped on each side: check that LF / RF / LB / RB are on the right wheels.

**22 Dec: left / right went the wrong way round, and the team fixed the wiring.** The drive code is the normal
one again, with nothing turned round in software. Run the Odometry Setup once after this rewiring; its last
question ("did it go LEFT?") also checks the plugs. Shooter Bot has its own signs, tested with the old wiring: if left / right is
now wrong there, it is `STRAFE_SIGN` in `DriverControls`.

**Supply while intaking (22 Dec).** Left trigger with the shooter off: the supply no longer runs flat out but at
`SUPPLY_INTAKE_RPM` (800, half of its 1620), held by a PID on its own encoder. When a pollen brakes it, the PID adds
power, up to full. **Shooting is unchanged: a burst feeds at full power.**
- A fixed half power would stall there. Simulated with a pollen that takes 0.28 N·m to pull in: fixed half power
  0 rpm, PID ~530 rpm, full power ~680 rpm.
- So the PID does not make the motor stronger than full power. It gives a slower grip that doesn't give up. If a
  pollen still stops it at power 1.00, only gearing helps: a slower gearbox has more torque (1150 rpm: +40%).
- The Driver Station shows "INTAKING 790 of 800 rpm, power 0.62", and the shooter log has `supply_rpm` and
  `supply_power`. Too slow or still slipping: change `SUPPLY_INTAKE_RPM`. 0 = full power as before.

**Color sensor at the intake (22 Dec).** A REV Color Sensor V3 named `color` counts the balls that go in and out
(`subsystems/BallSensor` reads it, `BallCounter` counts). **In TeleOp it only watches: no motor follows it.**
- The Driver Station line "Balls" shows how many are in the robot and which, next to be shot first: "3 of 4: pollen pollen RED".
  A burst takes the shot ones off; after 4 it is 0.
- **One ball alone dips too (23 Dec).** "3 balls, 4 shown" in the Color Sensor Test: one pollen, 79 ms, one reading of 327 between 543 and 459.
  In the real logs a single ball dips to 0.52-0.83 of its peak, balls touching each other to 0.15-0.27. The limit is 0.5 now (`COLOR_GONE`, was
  0.6), and the next ball must rise 1.8 times (`COLOR_RISE`, was 1.4). Both real logs count right with it.
- **The 4th ball going out was not counted (23 Dec).** It rolled in close (1528) and came to stand at 550, less than half of that, so it had "passed".
  Spat out, it was missed: "1 of 4" stayed with the robot empty, and the next 3 balls showed 4. Now a ball at the sensor counts again when the
  intake turns round.
- **The sensor was turned another way on 23 Dec (13:46).** Its log of 13:50, 4 loads of 4 in and out: all right with the same limits. Empty it reads 53-68,
  a ball is above 104. `COLOR_GONE` from 0.25 to 0.55 and `COLOR_BALL_IN` from 1.5 to 4 in give the same counts. FULL came 0.5-1.1 s after the
  4th ball came into view. The three real logs are unit tests now (`TeamCode/src/test/resources/color`).
- **FULL (23 Dec): a ball that stays at the sensor while the intake pulls means 4 of 4,** whatever was counted (balls put in by hand too). With
  the gate at the end of the supply the balls line up from there, and the 4th one ends at the sensor. The Driver Station shows "4 of 4 FULL",
  the light turns purple and the driver's gamepad blips 3 times.
  - Staying = the reading hardly changes for 0.4 s, or the ball is there for 1.5 s however it wobbles (`COLOR_STEADY`, `COLOR_FULL_S`, `COLOR_FULL_ANY_S`).
    In the real log of 22 Dec the 4th stands within 5 %, while a slow one going by (1.15 s) changes all the time.
  - **A jam looks the same:** if the supply jams with 2 balls and the 3rd stops at the sensor, it also says FULL, and purple hides the orange "stuck".
  - It rolls on after all: not full, the counted number is back. With the trigger released a standing ball says nothing.
  - **Never more than 4 any more.** Before, the 4th one shaking at the sensor was counted again and again (simulated, moving 0.6 in: more than 4 in
    83 % of loads, up to 35), so the light flashed red. A real 5th ball can't be seen: there is one at the sensor already. Let go at purple.
  - Simulated loads of 4 at 5-80 in/s, standing still or shaking: 4 of 4 and FULL every time; 3 balls are never full.
- **Gamepad 1 blips 3 times at 4 balls**, the most a robot may hold (G407). It rumbles long for the opponent's
  nectar (G408). Our alliance is red until gamepad 2's right stick is clicked. Pollen preloaded by hand is not counted (until FULL).
- Yellow = pollen, red / blue = nectar. Rollers, hands and walls have no ball's color and don't count.
- A pollen is past the sensor in 20-70 ms. With the SDK's setting (measured every 100 ms) read once per loop, no simulated
  load was counted right from 1 m/s up. So the sensor measures every 6 ms, and a thread of its own reads it every 8 ms, only
  while the intake runs. A burst has the hub to itself, also during the intake push.
- Simulated loads of 4 pollen counted as exactly 4 (`BallCounterTest`), balls about 4 in apart, 1 / 2 / 3 / 4 m/s:

  | Sensor to ball | 1 | 2 | 3 | 4 m/s |
  |---|---|---|---|---|
  | 0.3 in | 100 % | 100 % | 100 % | 99 % |
  | 0.8 in | 100 % | 100 % | 100 % | 97 % |
  | 1.3 in | 100 % | 100 % | 96 % | 90 % |
  | 1.8 in | 100 % | 98 % | 75 % | 59 % |

  So mount it within about 1 in of the balls. Balls that touch each other are harder (0.8 in: 100 % at 1 m/s, 77 % at 2 m/s),
  and it sees only what passes right in front of it.
- **On the robot (Color Sensor Test, 22 Dec 15:16): 4 pollen seen, 4 counted, each once and as pollen.** They were loaded one at a time.
  They pass 0.5-0.75 in from the sensor (good); nothing in front reads 5.3 in. The two quick ones were in view 83 and 203 ms, 8 and 20
  readings; the 4th stays in front of the sensor (about 1 in) and is not counted again. The same readings replayed 2 to 8 times faster still give 4.
  Balls right behind each other, made from these readings: 4 of 4, except with no gap at all at 3 times the speed or more.
  **Still to try:** 4 in one go, red and blue nectar, spitting one out.
- **33541: Color Sensor Test:** triggers run the intake and supply, the screen
  shows distance, color and count, and every reading goes into `33541_color_<time>.csv`. With nothing in front, the
  distance must be more than `COLOR_BALL_IN` (3 in). The shooter log has `color_near`, `color_red`, `color_green`, `color_blue`, `balls`, and `intake` (its power, last column).
- If the supply's encoder cable is out, it reads 0 rpm and runs at full power, as before.

<a id="gamepad-2-reports"></a>**Gamepad 2 (after each burst it rumbles):**

| Button | Action |
|---|---|
| A / X / Y / B | Pollen 1→4 is IN / LOW / HIGH / MISS |
| dpad left / right | Pick a pollen (the same one the report marks) |
| dpad up / down | That pollen's trim ±25 rpm (`POLLEN_TRIM_RPM`, saved) |
| Right bumper | Submit; nothing marked = all in. Only a full burst teaches: 4 pollen counted and all 4 reported (MISS counts as reported). Pressed while a burst with a ball out still runs, it is for that one |
| Left bumper | Clear |
| Both triggers together | Model control on/off (on at every start; off = plain PIDF) |
| share / back | UNDO: all that was learned and adjusted goes back to before the last reported burst. Again = one report further back (up to 20, since INIT). Nothing reported yet: takes back what the last burst adjusted by itself |
| Left stick click | The other hive cell. Normally not needed: the cell follows the robot (the one that opens to the half it is in); the click counts until it drives over the middle |
| Right stick click | The hive: red / blue |

START alone exchanges the two gamepads. START + A / B is how the Driver Station assigns a gamepad, so A and B are ignored while it is held
(also in the Shooter Test), and that never exchanges them.

## The 19 Dec 2026 build ("Car.step")

Changed to fix the wobble and the random shots. What the CAD shows (details in `RobotConstants`):

- Solid shooter side plates (no pockets); roller 15 mm back and 26 mm lower, motor above it.
- The push wheel is now **driven** (chain from the front stack, then 30T:30T gears), and 2 mm
  closer (~6 mm squeeze at the supply exit). A stopped supply now really holds every pollen.
- In the CAD the roller pinches the pollen against the supply's top gecko wheels (the front stack,
  30A; the lower stacks are 15A) instead of the cross-bar. If that moving stack added to the shot,
  the scoring speeds would have dropped ~1100 rpm. **The logs say they didn't** (below).

**What this build did on 19 Dec** (26 bursts reported 01:47–02:04, the 18 Dec nonstop burst,
12.1–13.3 V; `tools/burst_log.py` on the hub logs):

| Pollen | Speed it left at (read) | Reports |
|---|---|---|
| 1 | 4629–5057 | **HIGH 21 of 26**, IN 5 |
| 2 | 4286–4843 | IN 10, LOW 6, HIGH 2 |
| 3 | 4071–4586 | LOW 11, IN 5, HIGH 2 |
| 4 | 3986–4329 | **LOW 15 of 18, never IN** |

- The flywheel loses ~674 rpm from pollen 1 to pollen 4 (290 / 178 / 206), pollen seen 74 / 171 /
  243 / 310 ms after the supply starts.
- Fit of the 80 reported pollen: the window is **~4280–4600 rpm** (true speed; ~4330–4630 as read in
  the nonstop burst), only ~320 rpm wide, and **about a quarter of the pollen (27%) land at random**
  whatever the speed. That part is mechanical; no speed control fixes it.
- So the first pollen is too fast and the last ones too slow, and no single start speed fits: a 674
  rpm drop doesn't fit in a 320 rpm window. Near 4450 the motor is close to its top speed (~4730 rpm
  at 12 V, Shooter Test calibration of 01:54), so at full power it wins back only ~1000 rpm/s:
  ~70–100 rpm between pollen, against 180–290 that each pollen takes. Only holding the supply
  gives the flywheel time to climb back.
- Real result of those bursts: **1.27 IN per burst, none with all 4** (5 with 3 IN, 9 with none).
- The scoring window has its own file (`33541_shooter_window_dec19.txt`; the old
  `33541_shooter_window.txt` stays on the hub, unused). The 26 reports are a fixed base
  (`ShotWindow.SEED_19DEC`) that your reports add to; from it the robot aims pollen 1-4 at
  ~4358 / 4468 / 4448 / 4468. (Not used since the new cross-bar: next section.)

## The new cross-bar (19 Dec evening, "Car (1).step")

Compared with the Car.step of 02:18, only the shooter's front cross-bar ("Part 4") changed. A
sprocket and a bearing just turned on their shafts.

| Cross-bar | Face toward the roller | A pollen presses on it over | Most squeeze |
|---|---|---|---|
| Car.step (02:18) | 30° from vertical | 8 mm of its path | 0.4 mm (a kiss) |
| Car (1).step (17:01) | 13° from vertical, 1 mm closer at the bottom, 8 mm at the top | ~30 mm | 2.3 mm |

The front stack still squeezes each pollen 4.4 mm before the bar. The roller, flywheel, motor and
chain are the same, so the flywheel model and calibration still hold.

**What the physics says.** A 2D contact model of one pollen through the exit, on the CAD geometry
([`tools/physim/exit2d.py`](tools/physim/exit2d.py), math in [§21](SHOOTER-MATH-33541.md)). Pollen
stiffness, bounce, grip and stack speed are unknown, so it runs 54 combinations of them:

| At the same roller speed | Old bar | New bar | New − old |
|---|---|---|---|
| Launch angle (median) | 68° | 84° | **+16°**, steeper in all 54 |
| Exit speed (median) | 3.99 m/s | 4.31 m/s | +6%, faster in 39 of 54 |
| Speed lost per pollen (median) | 162 rpm | 191 rpm | +23 rpm, more in 49 of 54 |
| Exit speed change for ±10% grip | 107 rpm-worth | 104 rpm-worth | the same |

![Side view: old path orange, new path green](tools/physim/exit_old_new.png)

*Roller red, front stack and push wheel blue, old bar dashed grey, new bar black. The lines show
the pollen centre and its launch direction; the dotted circle is the pollen when it lets go.*

The pollen used to bounce off the roller and leave off the old bar's slanted face. Now the roller
presses it against the steep new bar and it leaves straight up off the roller. In the model the
new bar doesn't make the exit speed any steadier (the grip still matters as much). What it
changes is the direction.

**So the 19 Dec scoring speeds (4278–4598) probably don't hold anymore.** How far they moved
depends on where the hive is, which isn't in the CAD. The simulator (per-pollen, 12.9 V, last 60
of 120 reported bursts, 8 seeds, the new bar's speed loss `-Ddropx=0.77`; old bar: 2.65 IN, 20% all
4, 0.86 s):

| Scoring speeds moved by | Keep the 19 Dec seed | Fresh window (`-Dwbuild=dec19b`) |
|---|---|---|
| 0 | 2.65 IN, 18% all 4, 0.96 s | 2.29, 13%, 0.81 s |
| +300 rpm | 1.97, 6%, 1.35 s | 2.23, 10%, 1.37 s |
| −300 rpm | 2.32, 10%, 0.74 s | 2.43, 13%, 0.61 s |
| +600 rpm (past full power) | 0.57, 0% | 1.10, 0% |

Without the window moving, the new bar's extra speed loss costs nothing in IN, only ~100 ms per
burst. The seed is worth keeping only if the scoring speeds didn't move.

**What happened on the robot (19 Dec evening).** Logs 16:53–17:38 laptop time:

- 16:53 Shooter Test with the new bar. New flywheel calibration: A 12009, B 2467, C 670 (it says
  full power ~4600 rpm at 12 V, was 4730). Full power at 13.3 V settled at ~4900 rpm.
- 16:53–16:57, still on the 19 Dec window: 7 bursts, 3 reported, **12 of 12 HIGH** at 4243–4671.
- 17:34–17:38, fresh window (`"dec19b"`): 14 bursts at nearly full power (A speed 5000, no IN yet),
  only the first reported: **4 of 4 LOW** at 4629–4714.
- Each pollen took ~50–60 rpm more out of the flywheel than on the old bar that morning (dip 355
  and 368 vs 305 rpm, p < 0.001), as the model predicts for the new bar.
- HIGH at the lower speeds and LOW at the higher ones can't both be right from one spot.

The team then put the **old cross-bar back** and kept the fresh window (`"dec19b"`). From the
team's reports (17:50–17:54, 16 bursts, 5 reported) it settled within ~10 bursts, and the team
says **4/4 every time** now:

| Burst | Aims, pollen 1 / 2 / 3 / 4 | Speeds read | Report |
|---|---|---|---|
| 4 | 4600 / 4550 / 4550 / 4550 | 4629 / 4457 / 4500 / 4500 | HIGH ×4 |
| 9 | 4428 / 4448 / 4448 / 4458 | 4457 ×4 | IN / HIGH ×3 |
| 14 | 4477 / 4460 / 4447 / 4455 | 4543 / 4457 / 4457 / 4457 | IN ×4 |
| 15 | 4407 / 4357 / 4347 / 4357 | 4457 / 4371 / 4414 / – | IN ×4 |

The 19 Dec window would aim pollen 2–4 at 4486 / 4466 / 4576, where these reports say HIGH, so
the robot stays on `"dec19b"`. The window file still holds the new bar's first 4 LOW reports
(4629–4714); they sit above every speed the window uses now. That working state is backed up:
git tag `robot-works4of4-dec19b` (the code), and on the hub
`FIRST/settings/*.works4of4_dec19b` (window files and `33541_shooter_pidf.txt`). To go back:
copy those over the files without the suffix. The 16:53 flywheel calibration was made with the
new bar on; a "Shooter Test + Log" with the old bar would replace it.

## The burst: per-pollen speed control (`BURST_PER_POLLEN`, 19 Dec 2026)

Every pollen has its own aim speed: the scoring window's best speed for that pollen
(`ShotWindow.planPerPollen`) plus its trim. Pollen 1 waits at its aim before the supply starts.
After each pollen's hit, the supply holds the next one until the flywheel model says the flywheel
will be at that pollen's aim when it touches the roller (within `POLLEN_TOL_RPM`); then it runs
until that pollen must have touched ("Stop ahead" below; before 23 Dec: until its hit was seen).
This only works because the push wheel is now driven.

The Driver Station shows a table per pollen: aim, trim, last speed, how long the supply held it,
and this run's IN / LOW / HIGH counter.

Simulated on this build, fitted to the 19 Dec logs above (8 seeds × 120 bursts, window = the
19 Dec base, "reported" = every burst reported and learned, as an upper bound for learning):

| | IN per burst | All 4 IN | Trigger → pollen 4 |
|---|---|---|---|
| Per-pollen, reported, 12.5 / 12.9 / 13.4 V | 2.64 / 2.59 / 2.49 | 20 / 18 / 15% | 1.16 / 0.85 / 0.62 s |
| Per-pollen, nothing reported, 12.5 / 12.9 / 13.4 V | 2.54 / 2.57 / 2.51 | 16 / 19 / 15% | 1.15 / 0.87 / 0.65 s |
| 18 Dec nonstop burst, reported | 1.18 / 1.27 / 1.39 | 0% | 0.25–0.26 s |
| 18 Dec nonstop burst, nothing reported | 1.21 / 1.28 / 1.35 | 0–1% | 0.25–0.26 s |
| **Real nonstop bursts, 19 Dec (26 reported)** | **1.27** | **0 of 26** | ~0.31 s (pollen 4 seen) |

Aim order (12.5 / 12.9 V, nothing reported): the aims from the base (4358 / 4468 / 4448 / 4468)
2.54 / 2.57 IN; pollen 1 at the window's bottom and 2-4 higher (4298 / 4528 / 4508 / 4528) 2.48 /
2.46 and 0.1-0.25 s slower; pollen 1 high and 2-4 low (4538 / 4378 ×3) 2.28 / 2.16 but 0.25 s
faster; all at the middle (4438) 2.66 at 12.5 V.

**First real per-pollen runs** (19 Dec ~02:47–02:54, version 8d44f0f, A speed still 5000 so the
aims sat at 4540–4750, near the motor's top): 33 bursts, one reported, and it was **4 of 4 IN**.
Trigger → pollen 4 seen: median 1.17 s at 12.0–12.4 V, 0.67 s at 13.3–13.7 V. Supply restart → hit
seen: ~90–100 ms for pollen 2, ~170 ms for pollen 4 (touch ~40 ms earlier). **22 of 87 pollen 2–4
came while the supply was holding** (70–240 ms after the one before, leaving ~4250–4400): the supply
stops only once a hit is seen, ~40 ms after the touch, and by then the next pollen is often already
in the squeeze.

**Test of 39fc055** (19 Dec ~03:07–03:17, aims from the 19 Dec base, 12.5–13.1 V): 39 bursts, 27
reported: **2.67 IN per burst, all 4 IN in 6 (22%), 3 IN in 11, never 0** (the nonstop burst: 1.27,
0 of 26). Trigger → pollen 4 seen: median 0.86 s (0.56–1.15). Pollen 1 at 4329–4457: IN 24 of 27.
Pollen 2–4 the supply held: IN 66%. Pollen 2–4 that came during a hold anyway (28 of 105 seen): IN
52%, leaving at 4114–4329. Pollen 4 wasn't seen in 12 of 39 bursts (likely right behind pollen 3,
counted as one); reported, those went LOW 4 of 6. The reports raised pollen 4's aim from 4473 to
~4620–4710, and in the second half pollen 4 went HIGH 4 times (once in the first half).

**Early supply stop** (`POLLEN_EARLY_STOP`, after that test). The supply used to stop only once a
hit was sure, a median 61 ms after the touch (34–80), one robot loop late. In that test, when it
happened to stop within 40 ms of the touch, 1 of 19 next pollen came in (otherwise ~1 in 3), and
the pollen being shot still went IN 13 of 14. Now:
- `PollenDetector.isTouchLikely()` flags the touch with smaller thresholds (then `SHOT_TOUCH_ON_RPM` 40 and
  `SHOT_TOUCH_FALL_RPM` 85; 60 and 100 [since 24 Dec](#no-false-stops-24-dec-2026)). Replayed through the real detector on the three 19 Dec logs, it flags
  173 of 183 touches, a median 18 ms (up to ~80) before the hit is sure, with 3 false flags in ~105
  bursts and none just after a restart.
- The supply stops on that flag. If no hit follows within `POLLEN_STOP_CONFIRM_S` (then 0.1 s, now 0.06), it runs on.
- `FeedControl` stops the supply in the same loop the hold starts, not one loop later.

Simulated (8 seeds × 120 reported bursts; supply coast after a stop fitted so the old code lets 27%
of pollen 2–4 in during a hold, as on the robot):

| | IN per burst | All 4 IN | In during a hold | Trigger → pollen 4 |
|---|---|---|---|---|
| Old stop, 12.5 / 12.9 / 13.4 V | 2.35 / 2.21 / 2.13 | 10 / 8 / 10% | 19 / 27 / 37% | 1.12 / 0.80 / 0.63 s |
| Same-loop stop only, 12.9 V | 2.50 | 14% | 10% | 0.83 s |
| Early stop only, 12.9 V | 2.60 | 19% | 4% | 0.85 s |
| **Both, 12.5 / 12.9 / 13.4 V** | **2.61 / 2.65 / 2.60** | **19 / 20 / 18%** | **0 / 1 / 4%** | 1.19 / 0.86 / 0.65 s |

**Seen on video** (19 Dec 03:32–03:35, 4× slow motion, run 13:32 hub = bursts 2–5): in burst 4 the
supply close-up shows pollen 2 arriving right under the roller ~70 ms after pollen 1 touched it.
The supply stopped ~50–60 ms after the touch, too late: pollen 2 sat at the roller ~50 ms, then was
pulled in and left at 4200 rpm. In bursts 2 and 4 pollen 4 followed pollen 3 ~100 ms behind; the
robot didn't count it separately (in burst 2 it counted a later dip as pollen 4).

The simulator makes a pollen that comes in during a hold cost more than the robot did (robot: IN
52% vs 66% for held ones), so expect a smaller gain on the robot than the table shows. The next
pollen now waits further back, so bursts take ~20–60 ms longer. The pollen log's `early_ms` and
the Driver Station line "supply stopped early" show how often it worked.

The random landings cap any controller near 2.8 IN per burst and ~24% all 4. `POLLEN_LEAD_S`
(supply restart → touch) is a guess (0.06 s): in the simulator 0.03 s gave 2.36 IN (13% all 4,
0.79 s) and 0.10 s gave 1.87. Measure it: the Driver Station and the pollen log show "supply
restart → hit seen" per pollen; the hit is seen ~40 ms after the touch.

### Stop ahead and aims for time (23 Dec 2026): more 4 of 4, about as fast

**Only simulated so far, not tried on the robot.** Asked for: 4/4 every time, and the shortest
burst. What changed, all of it set together in the simulator:

- **The supply stops ahead** (`POLLEN_STOP_MARGIN_S`). With the pollen landing evenly (the robot since
  its screws are tight), most bursts that were not 4 of 4 had pollen 3 or 4 slip in right behind the
  one before: the robot sees a hit ~60 ms after the touch, and pollen 3 needs only ~72 ms of supply
  behind pollen 2. Now the supply stops when the pollen on its way must have touched, waits up to
  50 ms to see the hit, and holds the next pollen as before. No hit seen (a gap, a jam, no ball): it
  runs on, and does not stop ahead again for that pollen. The supply always runs at full power.
- **The next pollen goes as soon as it can.** The old code thought the flywheel would go on
  speeding up until the pollen arrived, although it holds the aim: pollen 4 often waited ~90 ms for
  nothing. And it no longer waits for the reading to settle after a hit: until then it counts from
  the speed before the hit, less what a pollen takes (`POLLEN_TAKES_RPM`).
- **The aims count the time too** (`BURST_TIME_WEIGHT`, `ShotWindow.planPerPollen`). Almost all of a
  burst is the flywheel winning back the speed each pollen took. So pollen 1 leaves near the top of
  its window and the later ones lower in theirs. More weight = faster, but more LOW. (Until 25 Dec; now
  "4 of 4 first, then the fastest", see "4 of 4 more often".)
- **The aims follow the battery at once** when the robot stops driving, so the flywheel is ready
  when it aims (autos: at most 19 rpm short, before up to 100).

Simulated (5 seeds × 80 bursts, 18 ms loop; scatter = how much one shot's landing varies):

| | 4 of 4 before | 4 of 4 now | Trigger → pollen 4 before | now |
|---|---|---|---|---|
| 13.2 V, scatter 40 rpm | 80% | 93% | 0.74 s | 0.77 s |
| 13.2 V, scatter 80 rpm | 74% | 84% | 0.75 s | 0.78 s |
| 12.8 V, scatter 40 rpm | 75% | 91% | 0.82 s | 0.88 s |
| 12.8 V, scatter 80 rpm | 73% | 82% | 0.85 s | 0.93 s |
| 12.4 V, scatter 40 rpm | 72% | 87% | 0.99 s | 1.09 s |
| 12.4 V, scatter 80 rpm | 69% | 79% | 1.03 s | 1.15 s |
| 13.2 V, scatter 150 rpm (loose screws) | 43% | 42% | 0.72 s | 0.79 s |
| 25 ms loop (12.6 and 13.2 V) | 81% | 84% | 0.82 s | 0.82 s |
| feed 25% faster than measured | 52% | 71% | 0.74 s | 0.76 s |
| feed 25% slower than measured | 94% | 98% | 0.96 s | 1.09 s |

What makes it faster still, in this order: **a full battery** (13.2 instead of 12.4 V: 0.3 s), and
**reports from shots near the top of pollen 1's window**: raise pollen 1's trim (gamepad 2 dpad) by
25-75 rpm for a few bursts and report them. If they go in, the robot learns that pollen 1 may leave
faster, and every 50 rpm saves ~30 ms. No code gets to 100%: what is left are pollen that
slip past the standing supply and the scatter itself.

### Auto adjust (23 Dec 2026): the shooter corrects itself when a pollen takes too much or the speed isn't reached

**Only simulated and replayed on the 23 Dec logs so far, not tried on the robot.** The team asked for it after the new grip layer. The
burst used fixed numbers for what a pollen takes (330 rpm) and how strong the flywheel is. When the real ones differ, it
failed badly in the simulator: a pollen that takes 450+ rpm was counted as two, and the next one was fed into a slow flywheel.
In the first bursts with the new layer pollen 1 took 429 and 490 rpm (log 14:03).

`tuning/AutoAdjust` measures three things while shooting and uses them at once:

| Measured | When | What changes |
|---|---|---|
| Speed one pollen takes | at every pollen seen alone | the pollen counter, and when the next pollen is let go. Only more than normal counts, never less |
| How hard the flywheel's motor pushes | climbing and holding between bursts, so before the first shot too | the timing, and the highest speed the aims may ask for |
| Pollen 2-4 leaving more than 60 rpm below the aim | when the supply let it go at the right time | its supply waits for 30 rpm more next time (6 less when it was fast enough), 120 at most |

Since the night of 23 Dec only a full burst (4 pollen counted) adjusts the first and the third; after any other they go back to how they were before it.

It can't see where a pollen lands. The scoring window and the aims are still learned only from gamepad 2 reports, and the
supply still runs at full power. Since 25 Dec what it learned is saved after every full burst, and its steps are calmer ("Consistent learning").
The Driver Station shows a line "AUTO ADJUST: ..." and says WEAK when the flywheel pushes less than 93% of its calibration
(rubbing, hot motor). The pollen log has the columns `takes`, `push`, `extra`. Off: `AUTO_ADJUST = false`.

Simulated with the 23 Dec robot (5 seeds x 60 bursts, 16 ms loop, scatter 60 rpm; +-2-3% is chance):

| | 4 of 4 before | now | Trigger -> pollen 4 before | now |
|---|---|---|---|---|
| normal, 12.4 V | 93% | 91% | 1.00 s | 1.00 s |
| normal, 13.0 V | 92% | 96% | 0.74 s | 0.76 s |
| battery 11.7 V | 81% | 81% | 1.53 s | 1.54 s |
| new layer that wears in (first 6 bursts) | 79% | 92% | 0.87 s | 0.92 s |
| a pollen takes 20% / 35% / 50% more | 80 / 56 / 33% | 94 / 95 / 94% | 0.88 / 0.86 / 0.81 s | 0.94 / 1.01 / 1.07 s |
| flywheel 5% / 10% weaker than calibrated | 47 / 0% | 93 / 61% | 0.86 / 0.83 s | 1.12 / 1.55 s |
| flywheel 15% weaker | 0% | 0% | - | - |
| misses like the real robot's (pollen 2 and 4 ~50 rpm short), 12.5 / 13.0 V | 62 / 64% | 87 / 85% | 0.92 / 0.70 s | 0.97 / 0.80 s |

The bursts that got better take 0.05-0.3 s longer: before, the pollen went into a flywheel that was too slow. A flywheel that is
10% weaker or more can't be fixed by code: find what rubs, or run Shooter Test + Log.

Replayed on the 23 Dec logs: push 97-101%, pollen 2 and 4 found too slow (they left ~70-80 rpm below their aims), pollen 1 and 3
not. So expect those two to wait a little longer.

Simulate: `-Ddropk=1.2,1,1.18,0.95` (what pollen 1-4 take, x `-Ddropx`), `-Dwear=1.4,5` (a new layer, worn in after 5 bursts),
`-Dweak=0.95`, `-Dforget=1` (with `-Dauto=burst`), `-Drow=1` (one line per burst), `-Dset=AUTO_ADJUST=0` (as before).

### Intake push (23 Dec 2026): the last pollen joins the line

**Only simulated so far, not tried on the robot.** Team: the last pollen sits between the intake and the supply and sometimes doesn't come up.
Log of 14:03: in 6 of 14 bursts of 4 only 3 were counted going out. Where all 4 went, the supply ran 155-240 ms before the 4th in most
of them (30-150 ms before the 2nd and 3rd): it usually starts behind a gap.

In a burst (TeleOp, Shooter Test and Auto, `control/IntakePush`) the intake now runs along with the supply:

- for the first 0.35 s of supply running (`INTAKE_PUSH_S`; 0 = off) at 70% power (`INTAKE_PUSH_POWER`): about 2 pollen lengths, mostly before
  the first shot, when the flywheel only has to hold its speed;
- again at full power when the supply then runs 0.25 s without a hit (`INTAKE_PUSH_AGAIN_S`): the last one still hangs. Only once a
  pollen is out, so that no 5th ball comes in (G407);
- never while the supply holds a pollen back: the push would shove the line into the flywheel too early.

The color sensor doesn't count during the push. The shooter log shows the push in the column `intake`.

Simulated 4 of 4 (6 seeds x 60 bursts, 16 ms loop, pollen 1 coming from the gate as in the log; +-2-3% is chance). How far a hanging pollen has to be
pushed is a guess (0.03-0.2 s at full intake speed), and the simulator can't tell whether the roller grips it:

| | no push | push | Trigger -> pollen 4 | with the push |
|---|---|---|---|---|
| last pollen hangs in 43% of the bursts, 12.4 / 13.0 V | 52 / 54% | 91 / 91% | - | 1.25 / 0.98 s |
| it never hangs, 12.4 / 13.0 / 11.7 V | 89 / 93 / 84% | 92 / 92 / 86% | 1.20 / 0.97 / 1.74 s | 1.22 / 0.98 / 1.80 s |
| the push makes the whole line 15% faster, 12.4 / 13.0 / 11.7 V | - | 89 / 82 / 77% | - | 1.17 / 0.93 / 1.73 s |

If pollen come out too close together with the push (last row), lower `INTAKE_PUSH_POWER`. Full power for 0.35 s cost the flywheel its battery:
78% instead of 85% at 11.7 V. In the older cases, where pollen 1 comes at once, the push costs 1-3% of the bursts and up to 0.1 s.

Simulate: `-Dgate=1 -Df0=0.14 -Dfs=0.03` (pollen 1 from the gate), `-Dhang=0.43`, `-Dpush=0`, `-Dpushpower=1`, `-Dagain=0.25`, `-Disag=0.4` (the intake's
current x 0.4: what the supply's own pulses seem to draw).

**What it costs (measured later the same day, with the supply's real start current in the simulator and pollen 1's timing corrected):** when
nothing hangs, the push costs 3-6 points of 4 of 4 (12.4 V: 90 -> 87%, 11.7 V: 74 -> 68%) and 0.03-0.1 s. When the last pollen hangs in 43% of the
bursts it still wins clearly: 52 -> 86% (12.4 V), 54 -> 88% (13.0 V), 41 -> 68% (11.7 V). At 50% power it costs 2 points and hanging bursts
gain 1-4 more, but the simulator can't tell whether the weaker push still moves the pollen. If the 4th comes up every time on
the robot, try `INTAKE_PUSH_POWER = 0.5`.

### When pollen 1 comes (23 Dec 2026): no useless stop before the first shot

**Only simulated so far, not tried on the robot.** The robot expected pollen 1 to touch the flywheel 0.03 s after the supply starts. Since the gate
moved, the line starts further back: in 27 real bursts of 23 Dec it took 98-244 ms of supply running (median 134). So nearly every burst
had a useless stop before pollen 1, the supply stood for 0.18 s (median), for two reasons:

- at ~75 ms the supply stopped to wait for a hit that couldn't come yet;
- at 40-70 ms the supply's own start current made the flywheel dip, and that was taken for pollen 1's touch.

Now it expects pollen 1 after ~0.11 s (`POLLEN_TRAVEL_S[0]`; since the evening counted as travel, see the next section), counted from
what the supply really ran, and ignores dips much earlier (`POLLEN_FIRST_EARLY_S`). A sure hit still stops the supply at any time.

Simulated (24 seeds x 60 bursts each; 0.11, 0.125 and 0.14 are equally good):

| | 4 of 4 before | now | Trigger -> pollen 4 before | now | Supply standing before pollen 1 |
|---|---|---|---|---|---|
| 12.4 V | 85% | 86% | 1.26 s | 1.16 s | 67 -> 12 ms |
| 13.0 V | 87% | 89% | 1.05 s | 0.96 s | 67 -> 9 ms |
| 11.7 V | 68% | 68% | 1.77 s | 1.69 s | 105 -> 29 ms |
| pollen 1 right at the flywheel (as before the gate moved) | 86% | 83% | 1.03 s | 1.04 s | 4 -> 3 ms |

The real robot stood longer than the simulated one, so it may gain more. If the gate moves again, measure again: in the shooter log, how long
`supply` is 1 until 60 ms before `hits` becomes 1.

Simulate: `-Dgate=1 -Df0=0.08 -Dfs=0.05 -Dsamps=0.7 -Dvread=0.25 -Disag=0.7`, `-Dfirst=0.03 -Dfirstearly=1` (as before).

### The whole opening counts, and the burst waits less (23 Dec 2026, evening)

**Only simulated so far, not tried on the robot.** Asked for: aim for "inside", not for one best speed; a speed window instead of a fixed
speed; as short as possible with 4 of 4 in; the hive's real shape; and bursts with a wrong timing since the intake push.

**What the logs of 23 Dec 15:46-16:04 show (19 bursts):**

- The intake push works: 17 of 18 full bursts had all 4 out (before: 8 of 14).
- **The push does cost battery**, as the team guessed: with it the battery falls to 10.4-10.95 V when a burst starts, without it to ~11.3 V. The supply then
  starts slower, pollen 2 needed 131 ms of supply instead of 101 ms, and the fixed times in the code were wrong: 17 of 18 bursts had a useless
  supply stop before pollen 3 (72 ms on average), 7 of 18 before pollen 2.
- **In 9 of the 19 bursts the speed by distance was wrong** (−109 to +294 rpm): the OpMode was started with INIT in the middle of the field instead of at the
  robot's start spot, so the robot thought it stood beside the hive.

**What changed:**

- **The feed counts travel, not time** (`control/FeedMotor`, `POLLEN_TRAVEL_S`). Every pollen needs about the same travel of the line, ~0.07 s at full speed on 12 V.
  The supply needs ~0.06 s to get up to speed at every start and follows the battery. The robot also counts what the supply and the intake take from the battery.
- **The flywheel gains next to nothing while the supply starts**, so the robot waits for the speed the pollen will really have when it arrives.
- **A speed window per pollen.** A pollen goes as soon as it will arrive inside its window, and the flywheel speeds on to the window's upper end meanwhile, so the next
  one has less to win back. Pollen 1 no longer waits for the exact start speed either.
- **The window is an average over everything the reports allow** (`ShotWindow.fit`), not the single best fit, which put the low edge ~80 rpm off. The hive's shape says how wide
  it is (471 rpm at the wall), and a few strays no longer make it look narrow.
- **Pollen 4 is not aimed higher any more.** 9 of its 28 reports are LOW, just as often at 4414 as at 4329 rpm. So more speed doesn't help those; waiting for it only cost time.
- **The hive is a house, not a square** (`tools/physim/hive.cjs`): sloped roof, side walls, and pollen that bounce off the rim, the roof and the back wall. The robot now knows the
  lowest and the highest speed for every distance and angle, see [Speed by distance](#shot-light-21-dec-2026).
- **Beside the hive, right under it and beyond 74 in the speed no longer changes**: nothing goes in from there, so the position must be wrong.

Simulated with the supply as measured (old = `c3c0402`; 4 possible true windows, 960 bursts per row):

| Battery at rest | 4 of 4 old | new | Trigger → pollen 4 old | new |
|---|---|---|---|---|
| 11.5 V | 51% | 62% | 1.82 s | 1.80 s |
| 11.8 V | 70% | 78% | 1.55 s | 1.44 s |
| 12.1 V | 77% | 83% | 1.28 s | 1.20 s |
| 12.4 V | 69% | 86% | 1.07 s | 1.05 s |
| 12.7 V | 72% | 83% | 0.95 s | 0.97 s |
| 13.0 V | 68% | 85% | 0.85 s | 0.87 s |

INIT in the middle of the field, 12.6 V: 14 → 84%. From 34 in at 60°: 34 → 55%. If the supply took nothing from the battery (the simulator before today) 4 of 4 is the same, but the new
burst is ~0.08 s slower. Whole autos take the same time as before.

**What is left is the flywheel winning back ~330 rpm three times.** Faster only with a fuller battery (12.6 instead of 11.8 V: 0.5 s) or less loss in the wiring. The intake push costs
0.06-0.11 s; `INTAKE_PUSH_S = 0.2` would save about half of that, if the 4th pollen still comes up then. `BURST_TIME_WEIGHT` 0.6 instead of 0.25: ~0.1 s faster on a low battery, ~10% fewer 4 of 4.

Simulate: `-Dline=0.072,0.072,0.068,0.072 -Dg19s=0.018 -Dsamps=0.7 -Disag=0.7 -Dvread=0.055`; away from the wall `-Drange= -Dbearing= -Dspotlo= -Dspothi=`.

### Shots from the side, away from the wall and while driving (23 Dec, night)

**Only simulated, not on the robot yet.** What changed, and why:

- **A report moves the speed for its place, by as much as it is worth.** Before, a burst had to be all LOW or all HIGH to move anything away from the wall, by
  120 rpm, and close to the wall only the wall's window learned (burst 20 of 23 Dec, 45 in and -6 deg: IN / LOW / LOW / LOW, and the next one was as low). Now every report is
  kept with its place and the speed each pollen really left with, and the most likely correction is worked out from all of them (`DistanceSpeed.fit`):
  big steps where the simulated table is a guess (closer than 32 in), small ones where it is good. An IN counts too. Each pollen keeps its own aim as before.
- **When the shot changes (new grip layer), the old reports fade.** If a burst fits a window about 120 rpm away better than the learned one, the older reports
  count less, by up to 80 % (`CHANGE_RPM`, `CHANGE_CHANCE`, `FADES`). As long as they fit, all count alike.
- **Only full bursts.** Fewer than 4 pollen counted or reported: no learning, and the auto adjust goes back to how it was before that burst. (How strong the
  flywheel's motor is, is measured between the bursts, so that goes on.)
- **Undo (gamepad 2 share / back)** goes back to the whole state before the last reported burst, step by step.
- **Driving while shooting:** its own section, next.

Simulated, 4 of 4 in, 24 reported bursts, 10 runs per place (7 places away from the wall: 30-60 in, 0-35 deg, table right or 100-250 rpm off):

| | First 6 bursts | All 24 | Last 12 |
|---|---|---|---|
| Away from the wall, before → now | 64 → 78% | 80 → 85% | 89 → 89% |
| The same, 12% of the pollen land at random | 44 → 54% | 55 → 58% | 55 → 55% |
| At the wall, nothing changed | | 93 → 93% | 91 → 92% |
| At the wall, the shot got 120 rpm weaker | | 55 → 55% | 62 → 72% |
| At the wall, the shot got 200 rpm weaker (12 / 28 runs) | 0 → 2% | 34 → 56% | 66 → 87% |

This needs the right position. **Turning matters as much as speed:** on 23 Dec several bursts were shot 5-14 deg beside the cell by the robot's own position.
At 48 in 8 deg costs about 0.6 of the 4 pollen. The middle of the opening is within 2 deg of the best aim from every side, so no extra table is needed for shots from the side.

### Shooting while driving (23 Dec, night)

Hold the right trigger while the left stick drives (speed by distance on, position known):

- **The robot turns to the hive by itself** and you keep driving. The right stick takes the turning back until the trigger is let go. Auto aim need not be on.
- Since 26 Dec the right trigger does that standing too, from the press on. The left trigger (shooter on) only while driving.
- **It aims beside the hive on purpose:** a pollen flies 0.6-0.9 s and drifts along with the robot, at 30 in/s across about 18 in. The flywheel's speed counts
  that in too: driving away it needs more, driving at the hive from far less, from close up much more (`DrivingShot`, from 2 in/s on, all of it from 4; 6 and 12 until 25 Dec).
- **Each pollen waits until it is aimed:** within 6° to start, 9° during the burst, and only where at least half can go in. If you turn round or stop, a pollen on its
  way is held again. Let go of the stick and it waits at most 0.6 s more, so a wrong position never blocks the burst. The screen says "WAITS: ..." and why.
- **Until the 4th pollen is out the left stick drives slowly** (since 25 Dec, 16 in/s, 12 on a weak battery: [why](#the-first-runs-of-it-shots-off-the-wall-went-too-far-and-shooting-while-driving-25-dec-2026)). The table below is from before that.
- **Standing nothing changes:** no turning by itself, no waiting, the same bursts to the last digit (`PhySim2`, 12 and 13 V, at the wall and from 40 in / 30°).
- The light now counts the drive as well (before it did not, although this page said so): red = driving this fast this way, few go in.
- **These bursts have their own learning** since 25 Dec: [why and how](#the-long-run-of-25-dec-shots-while-driving-learn-for-themselves). Before, a report of one taught nothing.

Pollen in, of 4 (six robots of ~12 kg, 648 drives, shot at 30-60 in; 0.3 / 0.5 / 0.75 / 1 = how far the left stick is pushed). Before = heading held, trigger pulled while driving:

| Drive | 0.3 | 0.5 | 0.75 | 1 | Before → now, all |
|---|---|---|---|---|---|
| Across | 3.9 | 3.9 | 3.5 | 3.5 | 0.1 → 3.7 |
| Across, close to the hive | 3.6 | 3.6 | 3.4 | 3.1 | 0.3 → 3.4 |
| Away from the hive | 3.9 | 3.8 | 3.8 | 3.7 | 0.3 → 3.8 |
| Away at an angle | 4.0 | 3.8 | 3.8 | 3.9 | 0.2 → 3.9 |
| In a curve | 3.9 | 3.8 | 3.5 | 3.4 | 0.3 → 3.7 |
| Stop and go | 3.8 | 3.8 | 3.3 | 3.2 | 0.1 → 3.5 |
| Left and right all the time | 4.0 | 3.3 | 2.7 | 2.4 | 0.4 → 3.1 |
| At the hive | 3.8 | 3.1 | 2.3 | 1.8 | 0.8 → 2.8 |
| At the hive, at an angle | 3.5 | 2.3 | 1.8 | 1.7 | 0.2 → 2.3 |
| **All** | **3.8** | **3.5** | **3.1** | **3.0** | **0.3 → 3.3** |

Standing in the same simulation: about 3.8 of 4. **So: slowly, across or away. Not at the hive:** closer than ~34 in few go in at any speed. A burst takes ~0.4 s longer than
one pulled without aiming, more when the robot has to turn far first.

What helped, in this order: the flywheel stays at the next pollen's aim instead of the most that scores (2.75 → 3.27; it can only coast down, and the aim drops when
the driver stops), holding a pollen again until it is aimed, the speed table for driving away / at the hive, counting how fast the aim swings over when the robot speeds up.

Repeat it: `WalkingSim` (the robot, with the real `BurstController`, `ShotLight` and `WalkingShot`) prints when and how each pollen leaves, `node tools/physim/walkin.cjs <its output>`
flies them; `node tools/physim/driving_shots.cjs` makes the tables of `DrivingShot`. Settings: `SHOT_LEAD_*` and `SHOT_WALK_*`.

### The evening log of 23 Dec (23 bursts in TeleOp, 2 in auto)

| | Before (`c3c0402`, 15:46-16:04) | This build, 19:39-20:10 |
|---|---|---|
| Time between hits, middle (feed start → 1 → 2 → 3 → 4) | 190 / 363 / 496 / 434 ms | 174 / 366 / 312 / 258 ms |
| Flywheel speed at the hit against the aim | 13-59 rpm too slow | 7-18 rpm above |
| Trigger → pollen 4, middle | | 1.14 s (0.70-1.53) |

What went wrong, and what the code does now:

- **10 of 23 bursts were shot with the wrong hive cell picked.** The robot stood in the other half; the light, the speed by distance and auto aim were still for the
  start-side cell. Now the cell follows the robot (6 in over the middle). With auto aim on, driving over the middle turns the robot to the other cell.
- **In auto the robot was pushed ~60 in away while it shot.** The sideways speed had the wrong sign for the whole run: which way a pod counts was decided once, in the first few mm.
  Now it is checked all the time (`PodCount`).
- **One burst counted a pollen that wasn't there**, 26 ms after the supply started: the battery dip of its own start. Of 279 first hits since 21 Dec the earliest real one came after 68 ms,
  so a hit in the first 55 ms (`POLLEN_FIRST_SEEN_S`) is none.
- **Letting the trigger go and pulling it again before pollen 1 came** now goes on counting where the line stopped.

**No setting makes the burst faster without losing pollen.** Pollen 2 needs more travel than thought (0.088 s, the others ~0.06), so the supply often stops once just before it. In the
simulator with these numbers (12.2 V, 900 bursts per row):

| | 4 of 4 | Trigger → pollen 4 |
|---|---|---|
| as it is | 82% | 1.13 s |
| travel per pollen as measured | 79% | 1.12 s |
| stops later (`POLLEN_STOP_MARGIN_S` 0.05) | 73% | 1.09 s |
| never stops ahead | 61% | 1.05 s |
| `BURST_TIME_WEIGHT` 0.5 | 76% | 1.09 s |

So those numbers stay. Two bursts waited 0.5-0.75 s for a pollen that hung in the supply: that is the mech.

### No false stops (24 Dec 2026)

The team: "the shot is unstable and slow". The logs of 23 and 24 Dec say why. **It was not the camera:** `limelight` is not in the
robot configuration yet, so it aimed nothing.

- **The battery and the flywheel.** One and the same build went from ~1.1 s to 1.3-2.2 s for a burst within one evening: the battery had 0.3 V
  less and the flywheel needed ~2.5 % more power for the same speed. That costs ~0.1 s per pollen. Charge the battery, and check if the flywheel rubs.
- **False stops, fixed.** The flywheel's reading jitters by two steps (43 rpm each) by itself. The early supply stop took that for a pollen's touch
  3.8 times in every burst, and each time the supply stood for 0.1 s.
- **The place.** In 3 of the 5 bursts of 24 Dec the robot thought it stood 72-100 deg beside the hive's opening. Without the camera its position is only
  as good as the INIT spot. "Speed by distance" and auto aim use it.

What changed: a touch needs 60 / 100 rpm (`SHOT_TOUCH_*`), a stop without a pollen ends after 0.06 s (`POLLEN_STOP_CONFIRM_S`) and comes again only after the
line has moved on (`POLLEN_STOP_AGAIN_S`), the speed is smoothed over 0.03 s for the waiting (`SHOOTER_SMOOTH_S`), and a pollen waits until its speed is really there (`POLLEN_TOL_RPM` 0).

Replayed on 76 real bursts (248 pollen): **3.8 -> 0.6 false touches in a burst**, and 243 pollen are still seen early (before: 246). On the robot, the supply's
real stops did not get fewer that afternoon: there was a second cause, pollen 2 (next two sections).
Simulated, the build on the robot (`d8a8cdc`) -> this one, 1200 to 2400 bursts each:

| Battery | All 4 in | Typical burst | Slow burst (1 of 10) | Slowest of 60 |
|---|---|---|---|---|
| 11.8 V | 45 -> 50 % | 1.61 -> 1.59 s | 1.78 -> 1.69 s | 2.01 -> 1.80 s |
| 12.4 V | 69 -> 70 % | 1.13 -> 1.13 s | 1.27 -> 1.24 s | 1.44 -> 1.36 s |
| 12.9 V | 75 -> 74 % | 0.93 -> 0.94 s | 1.07 -> 1.04 s | 1.28 -> 1.14 s |
| 13.3 V | 76 -> 74 % | 0.84 -> 0.84 s | 0.99 -> 0.96 s | 1.22 -> 1.07 s |

So it gets steadier, not more accurate: 1-2 % is noise here. The simulator has only 0.2 false stops in a burst, the real robot had 3.8, so the real gain should be bigger.
A lower fall (60 / 85) is as good in the simulator, but has 1.8 false touches in a real burst instead of 0.7.

At 11.8 V no program helps much: charge the battery first.

### The first real runs with it (24 Dec 2026, 15:06 to 15:48)

18 runs of one afternoon on **one battery charge**: 8 with the old build (`d8a8cdc`, 14:00-14:27), 10 with this one. Nobody reported a burst on gamepad 2, so
how many went IN is not known. "4 hits" below = 4 pollen left the flywheel.

| | Old build | New build |
|---|---|---|
| Battery at rest | 13.46 -> 12.4 V | 12.6 -> 11.3 V (under load down to 7.8 V) |
| Bursts of 4 hits, typical | 1.15 s (23 bursts) | 1.40 s (10 bursts) |
| Pollen to pollen, robot standing | 0.31 s, the flywheel alone needs 0.24 | 0.43 s, the flywheel alone needs 0.34 |
| ... so on top of what the battery allows | 74 ms | 63 ms |
| Auto, first burst, same place, 12.0 V | 1.44 and 1.44 s | 1.22 s |
| Supply interrupted before pollen 1 / 2 / 3, per burst | 0.48 / 0.61 / 0.48 | 0.08 / 0.92 / 0.33 |
| Auto aim while driving, error (rms) | 18 deg (5 s of driving) | 3.5 deg (32 s) |
| Turn power shaking | 5.6 per s | 1.4 per s |
| Loop time in TeleOp | 4.3-5.4 ms | 3.7-4.2 ms |

- **Slower only because of the battery.** At 11.3 V the flywheel climbs half as fast as at 12.7 V. At the same voltage the new build is a little faster, but
  that is too few bursts to be sure.
- **Pollen 2 is stopped for nothing in 11 of 12 bursts, ~60 ms.** Not a false touch (the speed doesn't fall): the supply stops because pollen 2 "must have touched"
  (`POLLEN_STOP_MARGIN_S`). `POLLEN_TRAVEL_S` says 72 ms for pollen 2, the logs say 84 / 86 / 76 / 89 ms (86 bursts in four sets since 23 Dec 15:46). Fixed, next section.
- **One pollen 4 came 0.7 s after the supply had started** (15:26, burst 2: 2.27 s): the supply ran at full speed and nothing came until the intake's push. It hung on the way.
- **The light goes red for a moment in the middle of a burst** (17-33 % of the time on the low battery): every start of the supply pulls the battery down by ~1 V, and
  the light takes that for a battery that can't give the speed (`SHOT_LIGHT_SHORT_RPM`). Fixed, next section.
- **The camera works** (in the configuration since 15:22). 15:24: found the hive on the way and moved the robot by 5 in, then 88 % of the run on the field's place; after 300-400 in of
  driving the pods were 2-3 in off when it saw the tags again; standing, the place stays within 0.4 in. Its own error is 2.3 in too far, as measured on 23 Dec.
  15:48: the robot thought it stood **120 in and 87 deg** from where it was (wrong INIT spot). The camera put it right, but only after it stood still in front of the hive: it
  had seen the tags for 18 s in short looks.
- **15:08, still without the camera:** also a wrong INIT spot. The walls had pulled the robot back by 33 in, then the wall fix gave up (as it should on a field without walls)
  and the robot thought it was outside of the field for the rest of that run.
- **No wobble when standing:** 582 looks of 2 s with the new build, the heading moves 0.0 deg in most and less than 0.4 deg in 9 of 10 of the long runs.

### Pollen 2 is let through, and the light knows the battery (24 Dec 2026, evening)

**Pollen 2.** `POLLEN_TRAVEL_S` is now {0.068, 0.090, 0.067, 0.072} (was {0.072, 0.072, 0.068, 0.072}). Measured on 86 real bursts: 68, 84, 67, 65 ms. Pollen 2 and 4
are set a little later on purpose: then the supply stops less often for nothing. On those real bursts the stop comes before pollen 2 is there in 29 % (was 69 %),
before pollen 3 in 35 % (was 34 %).

| Simulator, pollen as measured, 2100 bursts each | All 4 in | IN per burst | Typical burst | Slow burst (1 of 10) |
|---|---|---|---|---|
| 11.8 V | 49 -> 52 % | 3.40 -> 3.42 | 1.59 -> 1.56 s | 1.70 -> 1.66 s |
| 12.6 V | 71 -> 70 % | 3.69 -> 3.67 | 1.05 -> 1.02 s | 1.16 -> 1.12 s |

So a burst gets 0.03-0.04 s shorter and as many go in. If pollen 2 ever comes as early again as on 23 Dec (72 ms), it is 73 -> 69 % at 12.6 V: then measure again
(**33541: Auto Calibrate**, Supply timing).

**The light.** Three things were wrong with "this battery can't give the speed":

- **It believed every dip.** A motor that starts pulls the battery down for a moment, one that brakes pushes it up. Now it takes the voltage smoothed over 0.3 s
  (`SHOT_LIGHT_SMOOTH_S`) and of that the best of the last 5-10 s (`SHOT_LIGHT_DIP_S`): in the logs within ~0.3 V of the battery at rest.
- **With the shooter off it didn't look at all** and kept the value from the last moment the flywheel ran, for minutes. Now it looks all the time.
- **On a weak battery it asked for less.** The "needed speed" went down with the battery, so at the wall it never said red, however empty the battery was. Now it is
  the speed for a full battery. Red from 120 rpm short (`SHOT_LIGHT_SHORT_RPM`, was 60): the simulator then gets fewer than 2 of 4 in, the same limit as the edge of
  the green area. **At the wall that is ~11.4 V at rest**, further away more.

The real logs through both versions, robot inside the area: red in the middle of a burst 3.0 -> 0 s and 2.3 -> 0 s. Red for the battery in the whole run 35 -> 5 s and 14 -> 5 s,
and still 31 s in the last run (11.3 V: right). While driving fast it can still turn red for a moment: the shot really needs more speed then.
Only the light and the Driver Station's text use this. The shooting goes by the battery of the moment, as before.

### No more overshoot on a full battery (24 Dec 2026, night)

Team: "it now over shoot or nonstable on higher voltage / fresher battery". 21 logs of 24 Dec 17:50 to 22:28, 73 bursts, the first ones on a charged battery
(13.80 V at rest, 11.4 V after 25 minutes). It was right, and it had two causes:

| Battery when the flywheel gets there | Real spin-ups | Shot over its aim by (reading) | Estimated for the new code, same logs |
|---|---|---|---|
| 12.6 V and more | 4 | +78 rpm | about +5 rpm |
| 12.2-12.6 V | 8 | +64 rpm | about +21 rpm |
| below 12.2 V | 13 | +33 rpm | about +2 rpm |

- **Full power until the reading was there.** The hub's speed reading is ~30 ms old. On a full battery the flywheel gains 60-70 rpm in that time, on a weak one 30. It shot
  over, coasted down, got full power again: 4243-4414 rpm two or three times a second for as long as it waited, so pollen 1 left with whatever speed it just had. Now the burst adds
  what the motor has done since the reading (`SHOOTER_SEE_NOW`). On the real logs that is 39 rpm off instead of 68. Between pollen, full power goes on until the aim itself
  (`POLLEN_FULL_UNTIL_RPM`), or a burst would take 0.02 s longer.
- **The battery value was not smooth.** Above 13.2 V every aim is lowered a little. The voltage for that was smoothed per loop, "~1 s" when a loop was slow, 0.05 s with today's 5 ms loops. So
  the flywheel's own push (0.4 V) moved the aim by 110 rpm (4333 -> 4222), and the aim moved the power again. Now it is the battery without the flywheel's push, calmed over 3 s down and
  0.5 s up (`BATTERY_SAG_S`, `BATTERY_BACK_S`): the aim moves by a few rpm.
- **That rule is smaller now: 50 instead of 180 rpm per volt** (`BATTERY_START_RPM_PER_V`). 180 was a first guess of 17 Dec, from shots ~100 rpm too high at 13.75 V. Most of that was
  this overshoot. What is left is the harder push while the pollen touches: 34-52 rpm per volt (SHOOTER-MATH-33541.md).
- **Found on the way:** AutoAdjust can let a pollen wait for a little more speed, but the flywheel was never told to go there. Only the overshoot brought it there; without it the supply would
  have stood for 0.6 s.

| Simulator, 720-960 bursts each | All 4 in | Typical burst | Slow burst (1 of 10) | Scatter of pollen 1 |
|---|---|---|---|---|
| 12.2 V at rest | 53 -> 59 % | 1.44 -> 1.46 s | 1.53 -> 1.55 s | 11 -> 10 rpm |
| 12.8 V | 68 -> 70 % | 1.04 -> 1.05 s | 1.13 -> 1.14 s | 10 -> 8 rpm |
| 13.6 V | 73 -> 73 % | 0.84 -> 0.79 s | 0.99 -> 0.88 s | 21 -> 9 rpm |
| 13.9 V | 51 -> 68 % | 0.78 -> 0.73 s | 0.92 -> 0.81 s | 20 -> 9 rpm |

**Not measured: how much faster a full battery throws at the same flywheel speed.** Since 23 Dec no burst above 12.3 V (while shooting) was reported. So the simulator ran with three guesses,
600 bursts each:

| All 4 in | 0 rpm per volt | 50 rpm per volt | 100 rpm per volt |
|---|---|---|---|
| 13.5 V | 69 -> 64 % | 84 -> 79 % | 89 -> 85 % |
| 13.8 V | 40 -> 61 % | 68 -> 80 % | 79 -> 87 % |

At 13.5 V it is 4-5 points **worse** in all three: there the overshoot happened to help, because the aims themselves are a little low in the simulator (+15 rpm on every aim is worth as much with
the old code as with the new). **The aims come from the reports: report 3-5 bursts on a full battery.**

The simulator got the real battery sag of the flywheel (0.35 V between full power and holding, it had 0.05) and the robot's delay of one loop. With that its bursts take as long as the real ones
from 12.5 V up (0.88 / 0.87 s at 13 V while holding); below 12 V it is now ~20 % too slow (`-Dwheelamps=0`: the old sag, better there).

The three reported bursts (the run of 22:20, 40-45 in, 12.2-12.3 V): 6 of 12 IN, 3 HIGH, 3 LOW, with nearly the same speeds (4243-4329). In one burst all four left at 4286 rpm: HIGH, IN, IN, LOW. That is
scatter, no speed can fix it. The red / orange battery light worked: first after 22 of the 25 minutes of the long run, with ~11 V while driving.

### The first runs of it: shots off the wall went too far, and shooting while driving (25 Dec 2026)

Logs of 25 Dec 05:17-05:30 (four runs, 21 full bursts, battery 12.2-12.75 V, so not full). **10 bursts were reported: all 4 in 3 of 10, pollen 24 of 40 in, 11 LOW, 5 HIGH.** The team: "the non-wall shot overshot",
"the shot while moving needed further tune, and on low battery it might need to restrict the moving speed", "did the learning keep or not".

**1. Off the wall the speed was far too high.** The speed table assumed a launch of 68°. The new reports and the overshooting bursts fit a steeper one, about 71° (69-73°), and a steep shot close in needs LESS speed, not more. So the
table was flown again (`shot_presets.cjs`, now with every reported burst from its real place). For what this robot has learned, straight on:

| From the opening (in) | 28 | 32 | 36 | 40 | 44 | 48 (wall) |
|---|---|---|---|---|---|---|
| Change against the wall, before (rpm) | +300 | +44 | -56 | -72 | -54 | -4 |
| Now | -151 | -217 | -208 | -162 | -89 | -6 |

At 28 in that is about 4180 rpm now, it was about 4620. **Nobody measured the launch angle and no close burst was ever reported on gamepad 2**, so closer than 30 in it is still a good guess: report bursts from there too.

**2. "LOW" was sometimes "too fast".** At 43-46 in, above 4300 rpm, 6 of 10 were reported LOW while the good ones left with 4180-4270. A pollen up to ~225 rpm too fast hits the top edge of the cell, and in the flight simulation
half of those drop in front of the hive. The learning took each of them for "too slow" and went faster. Now a LOW can mean both (`SHOT_FALLS_BACK`, `ShotWindow`). It explains the ten new reports about 70 times better, the old ones just
as well. **If you see a pollen hit the top edge and fall in front, report it HIGH.**

**3. While driving the robot was too fast for its flywheel.** The trigger and the stick came at the same moment. In the 0.2 s until the first pollen the robot went from 0 to 30 in/s, the right speed fell by 100-250 rpm, and the flywheel
can only coast down: pollen 1 left 110-180 rpm too fast. **Now the left stick drives at most 16 in/s (`SHOT_WALK_MAX_IPS`), 12 in/s on a weak battery (`SHOT_WALK_MAX_WEAK_IPS`, 12.4 V at rest and less), while the right trigger is held with the
shooter on and pollen are left.** After the 4th pollen, or when you let go of the trigger, the stick is free again. 0 = no limit. The Driver Station says "SLOW until the pollen are out".

| Simulated, trigger and stick together (216 bursts each) | All 4 in, no limit | with it | Burst, no limit | with it |
|---|---|---|---|---|
| 12.0 V at rest | 66 % | 89 % | 1.46 s | 1.26 s |
| 12.6 V | 64 % | 92 % | 1.44 s | 1.13 s |
| 13.2 V | 73 % | 96 % | 1.32 s | 1.01 s |

Slower than 12 in/s gets worse again (8 in/s at 12.0 V: 81 %, 1.46 s). If the robot already drives at full speed when the trigger is pulled, more pollen miss: 51 % -> 70 % in the same simulation. **Let the stick go a moment before you pull, or drive slowly.**

**4. The learning was kept: yes.** The last report was at 05:29, and both files on the hub hold it (`33541_shooter_window_dec25.txt`, `33541_shot_places.txt`). Old reports count less with every new one (0.3 after ten). Not learned: bursts nobody
reports, bursts shot while driving, bursts with fewer than 4. `AutoAdjust` (what the robot corrects by itself) starts again when the app starts. The places file now holds the real speeds, so a new table can't move old reports; the file on
the hub is converted by itself.

**5. A report no longer moves another place more than its own.** The team asked if the wall and the distances pollute each other. Bursts from closer than ~41 in never touch the wall's speed; bursts from 42-52 in, nearly
straight on, teach both (60-100 % for the wall). But a report from 36 in moved 28 in more than 36 in itself, because the table is less sure there. Now it moves the others at most as far as its own place, and less with the distance
(`LIMIT` in `DistanceSpeed`: 4 in away 89 %, 8 in 23 %). The change after 3 bursts with all 4 HIGH, with what the robot has learned:

| Reported from | 28 in, before -> now | 32 in | its own place | wall |
|---|---|---|---|---|
| 36 in | -540 -> -98 rpm | -536 -> -371 | -406 -> -410 | 0 |
| 40 in | -305 -> -6 | -363 -> -57 | -222 -> -223 | 0 |

If such reports are wrong (wrong position, a mistake on the gamepad), 28 in keeps 92 % of the pollen in; before it fell to 1 % (simulated, robot without other places learned). With honest reports it learns as well as before (400 simulated
cases, within 0.2 %), and it predicts the team's 13 newest real bursts as well as before. A change at the wall now moves close places by the same amount, as long as nobody reported from there: a new grip changes every shot.

**Standing bursts, simulated from what the robot has learned** (code of this morning -> now, half of the slightly too fast ones reported LOW): if the hive's window is where the old reports say, the same (12.4 V 96 -> 94 %, 13.2 V 86 -> 91 %)
and up to 0.2 s shorter; if it is about 150 rpm lower, as the new reports hint, 26 -> 48 % and 5 -> 26 % before any new report. Then only reports move it further. 318 tests.

With speed by distance off, the light compares the A speed with the tables by the robot's own window (`ShotLight.setAhead`).

### TeleOp keeps the place where Auto ended (26 Dec 2026, 14:44)

**One empty read of the Pinpoint at INIT lost where Auto ended,** and with it the alliance. Now it is read up to 5 times, 10 ms apart, before the reset. 412 tests (1 new), not tried on the robot; installed 26 Dec, 14:46.

**Meant to be so, no faults** (the team, 26 Dec): a turn by hand at a wall while loading doesn't stay for good, and the driver helps stay on when the position is doubtful. Also left as it is: full stick against a wall pushes with ~63 %.

### Soft walls, past the hive's legs, flat to the wall (26 Dec 2026, 11:02)

Asked for by the team: "wall help, and hive leg help. Create a system which has a soft limit on walls, so it doesn't bang on it, but still keeps the control and flexibility for the driver." **411 tests (11 new), not tried on the robot; installed 26 Dec, 11:25.**

`control/DriverHelp` changes only what the driver's sticks ask for. No stick, no movement. On at every INIT; gamepad 2 with LT held: hold LB for 0.5 s = off / on.

| Help | When | What it does |
|---|---|---|
| **Soft walls** | into a wall, the hives' frame or a flower | brakes just before, touches at ~15 in/s, then pushes as hard as the stick says |
| **Leg help** | half stick or more, and a corner would catch the end of the hive's frame (up to 11 in) or a flower (up to 5 in) | bends the way by at most 35 deg, so the robot slides past |
| **Wall help** | while loading (LT), within ~10 in of a wall and at most 30 deg off | turns the robot flat to it |

**What the real logs say** (24 to 26 Dec, 103 logs, 188 min):

- 1203 times at a wall, at 27 in/s in the middle; 263 times faster than 40. 257 times at the hives' frame, 241 times at a flower.
- While loading with the front at a wall: 1.29 balls/s up to 5 deg off flat, 1.10 at 5-10 deg, 0.86 at 20-30 deg. This is a link, not a proof.

**Simulated, on 6 robots like ours (nothing measured on the real one yet):**

| | Without | With |
|---|---|---|
| Full stick at a wall, from 17 in and more | 32-58 in/s | 13-18 in/s |
| It touches the wall | | 0.03-0.2 s later |
| The wall is 2 in nearer than the robot thinks | 30 in/s | 18 in/s |
| 420 drives close past the end of the hive's frame: hit it (over 5 in/s) | 367 | 31 |
| The same drives: average time until past it | 2.1 s | 1.6 s |
| Loading, 10-30 deg off: off flat when it touches | up to 30 deg | ~1 deg |

**The driver keeps the control:**

- **The price is 0.03-0.2 s per full-speed touch.** Away from walls, along a wall, away from it and under the hives the robot drives exactly as before.
- **The right stick has the last word.** Turned by hand, the robot stays as the driver put it, until the next loading.
- **Below half stick nothing is bent.** Straight at a flower is meant: only softer. With the flower arms down, flowers don't count at all.
- **It waits as long as it can.** The logs show that the driver mostly steers clear of a leg by themselves, so it starts only when it gets tight. Played over the logs it would act 3.3 % of the time; in 1 of 4 cases the driver would have got past alone.
- **Only with a sure place on the field:** the camera, or Auto before. Otherwise the help is off. The Driver Station line shows "soft walls ON / wait for a sure position / OFF" (long screen), and "Drive" says when it helps.
- **The robot thinks it is somewhere else?** It is held back once for ~0.6 s, notices that no wall is there, and drives on.

**What it can't do:** other robots aren't in it. A leg that a corner overlaps by 9 in or more with the robot turned ~30 deg can still catch (softer). Position errors of 4 in and more leave a bang of ~30 in/s.

**Numbers** (`RobotConstants`): `HELP_TOUCH_IPS` = 15 (softer = smaller, later), `HELP_LEG_S` = 0.35 (earlier = bigger), `HELP_WALLS`, `HELP_LEGS`, `HELP_SQUARE` switch each part. The log's column `drive` says "soft wall", "past the leg", "flat to the wall".

### A rumble near the end, the hive's tips counted (26 Dec 2026, 10:32)

Asked for by the team: "implement rumble near the end of the match. count the hive tips and show the hit rate." **400 tests (8 new), not tried on the robot; installed 26 Dec, 11:25.**

**The end of the match is felt** (`control/MatchEnd`), on both gamepads, once each. The Driver Station says it too.

| Left of the 2 minutes | Feels like | Means |
|---|---|---|
| 30 s (`END_LAST_ROUND_S`) | two long rumbles | the last round: a cycle takes ~26 s |
| 10 s (`END_PARK_S`) | quick, left and right in turn | shoot what is in, then park (5 points) |

- **Counted from START.** The robot doesn't know the field's clock. START pressed late = these come late by as much.
- For those 1-2 s the other rumbles (full, ready, report wanted ...) are left out, so nothing can be mixed up.
- In practice they come too, 1:30 and 1:50 after START.

**The hive's tips, and how many balls go in** (`subsystems/HiveTips`). The camera's tags say which cell is up. Seen up on the other side = it has tipped. If 7 balls tip it, the balls shot from one tip to the next say how many went in.

- **Where:** the line "Hive" on the Driver Station, the last run's result before the next START, the log's new last columns `hive_up` (1 = the audience's cell, -1 = the far one) and `tips`, and the replay. Auto's count goes on in the TeleOp after it.
- **The first tip gives no hit rate:** nobody knows what was in the cell before.
- **The +- matters.** Simulated: 2 tips +-13 %, 4 tips +-9 %, 9 tips +-5 %. A normal match has too few tips to compare two settings.
- **The tips in the real logs of 24 to 26 Dec say 64 +- 2 %.** That is better than the 58-69 % of the part below: 7 / balls reads ~8 % too low, because the tip comes in the middle of a burst.
- **A tip is counted late,** when the robot looks at the hive the next time.
- **What it can't see:** the other robot's balls (it helps to tip, so our rate reads too high), and a tip by hand. Fewer than 7 balls since the last tip = somebody helped: counted as a tip, not in the rate. Two tips between two looks are missed.
- **Nothing learns from it.** Only gamepad 2's reports teach.

**Not built: a button that drives the robot to the shooting place.** The team wants help for the driver's own driving, not a robot that drives itself.

### Three bugs from the code review fixed: quick START, silent Pinpoint, early report (26 Dec 2026, 09:58)

Number 4, 5 and 7 of the next part. **392 tests (6 new), not tried on the robot; installed 26 Dec, 11:25.**

| Bug | Now |
|---|---|
| START pressed before the robot was ready (1.3-2.0 s after INIT): the start spot never reached the camera code | TeleOp, Auto and Computer Drive do their work before START at least once. The camera needs 15 pictures instead of 100 to place the robot, and in Auto it can move the start by 12 in at most, as planned |
| The same, no Auto before: a blue TeleOp stayed on red | The first look at the hive says which alliance it is, after START too, if the robot began with its back on the wall. A click on gamepad 2's right stick wins |
| The Pinpoint didn't answer at INIT: no position for the whole run | It is asked again once a second until START and set up when it answers. TeleOp then still goes on where Auto ended |
| Gamepad 2: right bumper or marks while a burst of 1 to 3 pollen was still being counted went to the burst before | They are kept for the burst that runs, as with 4 |

- **Once a second did no harm before:** on 25 Dec, 12:50, the silent Pinpoint was asked that often for 25 s and the hub went on. The hang of 19 Dec came from asking every ~25 ms.
- **In TeleOp nobody asks after START.** Set up, the gyro needs 0.25 s of standing still, and the driver may be driving. So with START right after INIT and "NO POSITION" on the screen: STOP, INIT again. Auto asks once more
  at START, because it stands until it has a position.
- **INIT early is still better:** then the camera has placed the robot before it moves.
- **Report a burst before the next one shoots.** A right bumper for burst 1 that only comes when burst 2 has a ball out counts for burst 2 now. Marks made before burst 2 stay with burst 1.

### What the runs of 01:31 to 08:29 show, and what could be better next (26 Dec 2026, 09:31)

33 logs pulled: 5 Autos and 9 TeleOps, the last three (08:08, 08:15, 08:29) with the build of 08:05 below. **No report on gamepad 2 in any of them.**

**1. The build of 08:05 against the one before (measured):**

| | Before | Now |
|---|---|---|
| Loop, loading while driving: middle, 95 % | 25.1 ms, 40.7 ms | **16.0 ms**, 36.5 ms |
| Loops over 50 ms while loading | 205 of 15,753 | 16 of 4,640 |
| Loop, loading while standing | 13.2 ms | **4.8 ms** |
| Right trigger until the 4th ball is out | ~2.0 s | ~2.0 s, no faster |

- **The right trigger aims:** up to 83° off at the press, at most 3° at the feed, in all 14 bursts that fed.
- **Nose first wins little:** where it turned, 59 instead of 57 in/s after 1 s.
- **Old habit:** of the 78 times the shooter went on, 16 lasted 0.2-0.9 s with nothing in (until 26 Dec the right trigger was "load"). 11 of them in the first five runs.

**2. Where a cycle's time goes.** 170 loads since 25 Dec 12:00 that began empty and ended with 4, from the last ball out to the next last ball out, 25.6 s on average:

| | Average | Middle | Way driven (middle) |
|---|---|---|---|
| Last ball out until the 1st is in | 6.4 s | 4.8 s | 125 in |
| 2nd, 3rd and 4th ball, each | 3.0-3.7 s | 2.1-2.5 s | 58 in |
| 4 in until the shooter goes on | 7.3 s | 4.7 s | 150 in for 97 in straight |
| Shooter on until the 4th ball is out | 2.1 s | 2.1 s | |

- **Finding balls is 63 % of a cycle, bringing them back 29 %, shooting 8 %.** 4 of 5 balls were picked up along the walls.
- **Always filling up to 4 is right.** Leaving with 3 when the 4th takes longer than 6-10 s gives the same balls per second, leaving earlier gives fewer.
- With 4 in, the straight way at full stick would take ~2.1 s. The driver needs 2.7 s more (middle), the best quarter 1.3 s.

**3. The hit rate from the hive itself, without reports (an estimate).** The camera sees which cell is up, so the log knows every tip: 76 tips, 976 balls since 24 Dec. If 7 balls tip it, **58 % went in, 69 % on the afternoon of
25 Dec, 67 % on 26 Dec** (only 5 tips). The reported pollen say 65 % (132 of 202). Not exact: balls shot after a tip count as misses, and nobody wrote down when a hand pushed the hive or emptied a cell.
Distance, pollen number and speed error show no clear effect.

**4. The first burst is often aimed from an unchecked position.** START came 0.5-1 s after INIT, but making the robot ready takes 1.3-2.0 s. The start spot is told to the camera code only while INIT lasts, so it was never told (34 of 41
TeleOps, 20 of 24 Autos). Without it the camera must see 100 pictures (~2 s) instead of 15 before the robot believes it. 36 of 386 bursts were shot before that, up to ~6 in and 10° wrong: about half a ball
less per such burst (estimate). The first 15 pictures say the same place as 100 (within 0.12 in and 0.6°, 303 times). **In a match INIT comes long before START, so there it should not happen. Fixed in the code (part above); until that is installed: INIT, wait for the camera, START.**

**5. One Auto shot its preload and stood still (02:13:30):** the Pinpoint didn't answer at INIT, 1 of 74 runs since 25 Dec. In the next run it did. (Asked again now, see the part above.)

**6. Blue was never run on the real robot:** 103 of 103 runs with a hive in the log were red. The code for blue is only tested on the computer.

**7. Found in the code review of 26 Dec, fixed since (part above):** number 4 (`StatusLight.breatheUntilStart`), number 5 (`Localizer` asks the Pinpoint only once), and: the right bumper pressed on gamepad 2 less than 0.7 s after a burst of 1 to 3 balls
reports the burst BEFORE as "all 4 in", if that one had no report (`BallReport`).

**8. What could be better next.** A match has ~4.7 of these cycles in TeleOp: ~12 balls in, ~1.8 tips, ~36 points (estimate). One second less per cycle or 3 % more hits are worth ~1.5 points each.

| | Wins (estimate) | Needs |
|---|---|---|
| Fix number 7 | the first burst, no lost Auto, no wrong learning | done, has to be installed |
| Run Auto and TeleOp once on blue | finds what the computer can't | practice |
| "2 tips + park" in the matches: 10-11 balls in 21 s instead of 6-7 in 13 s | ~7 points | practice |
| Hold a button and the robot drives itself to the nearest place to shoot from, the sticks always win | 1-2.5 s per cycle | **not wanted by the team (26 Dec)** |
| A webcam that looks at the floor: while loading the robot turns to the next ball, like the right trigger does to the hive | maybe 3 s per cycle, a guess | webcam, code, much testing |
| Count the tips and show the hit rate after every run | shows what helps, without reports | done, has to be installed |
| Rumble for the last shot and for parking (5 points) | a forgotten park | done, has to be installed |

**Not worth it:** still faster loops or motor commands, aiming at the lowered cell (less than 1 % of the balls), more tuning of nose first. **Code can't win:** the scatter (the biggest part of the misses), the flywheel's
spin-up (~0.9 s) and an empty battery.

### Gamepad 1 only drives, and gamepad 2 can take over (26 Dec 2026, 08:40)

The team: "Change the gp1 button, only keep LT LB RT and driving. Gp2 can take over exchange with Gp1 by pressing a button which is not used now. And they can be switched back too. But when
inited the gp1 is always gp1."

- **Gamepad 1:** both sticks, right trigger (shoot), left trigger (load), left bumper (reverse). Every other button on it does nothing.
- **Exchange: START on gamepad 2,** pressed alone, when it is let go. The new driver's gamepad rumbles long, the other one twice, and the Driver Station says "GAMEPAD 2 DRIVES". START on gamepad 2 again gives
  it back, START on gamepad 1 takes it back, also when gamepad 2's cable fell out. While gamepad 1 drives, its START does nothing.
- **Every INIT begins with gamepad 1.** Before START nothing can be exchanged. START + A / B (which gamepad is it?) exchanges nothing.
- **What is still held at the exchange** (triggers, left bumper, buttons) counts only after it was let go once: no burst and no reversing by accident. A burst that runs stops there. The new driver's sticks work at once.
- **Nothing was thrown away.** The other buttons of gamepad 1 are on gamepad 2 with its left trigger held: left trigger + X = flowers, + A = shooter on before a shot, and so on (table under [Controls](#controls-teleop)). Only nose first moved: left trigger + left bumper.
- **So the flowers need gamepad 2.** Without one the Driver Station says so before START.
- **Also fixed: presses could get lost.** The SDK writes new gamepad values at any moment, also in the middle of a loop. A press on gamepad 1 that came after the loop had looked at that button, but before it kept "how it was", never did
  anything (found by reading the SDK's source, not measured). Now each loop takes one picture of both gamepads (`control/Pads`).
- Only TeleOp. Auto, the setup and test programs keep their buttons.
- 386 tests (7 new). **Not tried on the robot.**

### The right trigger aims too, the walking shot pretrained, faster loops (26 Dec 2026, 08:05)

The team: "Pretrain the walking shot model. and make auto aim passive, when holding RT it will enable automatically. and at the same time with shooter enabling. optimize the loop, or use
simultaneously on loop", and "optimize the walking-shot speed. fastest and most accurate possible". **All simulated or calculated, 379 tests.** Its first runs on the robot: [above](#what-the-runs-of-0131-to-0829-show-and-what-could-be-better-next-26-dec-2026-0931).

**1. The right trigger aims.** From the press on the robot turns to the hive while the flywheel spins up, standing or driving. When the burst is over it stops turning, also with the trigger still held.

- Standing, the first pollen waits until the robot is within 4° (`SHOT_AIM_DEG`), 1.2 s after the press at most (`SHOT_AIM_WAIT_S`). So a robot that can't turn (a wall, another robot) or has a wrong position shoots anyway.
- The right stick takes the turning back until the trigger is let go. Still pushed from before the press, it turns the robot, and once it is let go the robot aims.
- No position: no turning, as before. The left trigger (shooter on) is unchanged: it aims only while driving.
- **Why it matters:** in 444 real bursts of 24-26 Dec the robot stood 0.8° off when the supply started (median), but 17 % were more than 2.5° off. Closer than 30 in it was 44 %.

| One button, 240 bursts each, turned away by chance (2 of 3 less than 35°) | Aims by itself: no | yes |
|---|---|---|
| Standing: all 4 in | 10 % | **70 %** |
| Standing: 4th pollen out after the press | 1.76 s | 1.78 s |
| Driving: all 4 in (before, it only turned once the robot drove) | 65 % | **68 %** |
| Driving: 4th pollen out | 1.89 s | 1.90 s |

A driver who aims well by hand loses less than in the first row. The turning costs no time, because the flywheel takes longer.

**2. The walking shot's speed is already the best one.** One button, battery and driver by chance, scatter 98 rpm, 480 bursts each:

| Left stick drives at most | 12 in/s | **16 (now)** | 22 | 30 | 45 | no limit |
|---|---|---|---|---|---|---|
| All 4 in | 67 % | **66 %** | 63 % | 59 % | 50 % | 44 % |
| 4th pollen out | 1.92 s | **1.93 s** | 1.97 s | 2.03 s | 2.17 s | 2.19 s |

Driving faster is slower AND less accurate: the drive takes the battery from the flywheel. When the supply stops, how much faster it spins, how exactly it has to be aimed: all tried, all within 1 %. **Nothing changed.** What is left is
the flywheel's spin-up (0.85 s of the 1.9) and the scatter. If the flywheel already turned at 3000 rpm at the press, the 4th pollen would be out after 1.55 instead of 1.91 s (2000 rpm: 1.71), with as many in. A
beforehand does that today; doing it by itself would cost battery all the time, so it is not built in.

**3. Pretrained** (`subsystems/DrivingSpeed`, `tools/physim/pretrain_walk.cjs`). 1000 drives by chance, each flown with 32 launches that fit the team's reports:

- **There is nothing to add to the calculated speed.** The best correction gave 69.1 instead of 69.1 %: the calculation comes from the same flights. So it still starts at 0. **This can't tell what the real robot does differently:** only reports can.
- **What it did learn is how far off the calculation can be:** 5-50 rpm always, 25-80 when driving at the hive. The learner expected 120 and 150 and believed a few unlucky reports too much. Now 80 and 130, still more than simulated, because a simulation doesn't know everything.

| All 4 in after 0 / 4 / 20 reported bursts (simulated) | Before | Pretrained |
|---|---|---|
| The calculation is right | 79 / 76 / 72 % | 79 / 77 / 74 % |
| It is off by about 60 and 80 rpm | 71 / 72 / 71 % | 71 / 72 / 72 % |
| It is far off (150 and 200) | 46 / 61 / 67 % | 46 / 57 / 66 % |

A small gain when it is about right, a little slower to learn when it is far off. Also in the right case learning from few reports costs something: they can't be told from bad luck.

**4. Faster loops while loading.** Normal loops take 3-4 ms, bursts 4-5 ms, loading 25 (driving) and 13 (standing): the slowest part, and a quarter to a half of a run (logs of 25-26 Dec). While loading the supply's speed was read in every loop, and that is the only
thing read from the Expansion Hub. Now every 30 ms (`SUPPLY_PERIOD_S`). It holds its speed the same (simulated from 13 to 50 ms).

- Estimated with a model of the hub's queue that fits the logged loop times within 1.5 ms: **loading while driving 24 -> ~20 ms, standing 13 -> ~7 ms.** Measured since: 16 and 5 ms.
- **Sending "simultaneously" doesn't help here.** Position, color sensor and camera already have their own threads. But every motor command and every reading of both hubs goes through one line, one after the other (SDK source): more threads only wait for each other.
- The color sensor stays as fast as it was. Slower readings would save 2-3 ms more, but at 20 ms fast balls (3 m/s) get miscounted.
- In a burst a faster loop wins nothing any more: 2.5 or 5 ms, the 4th pollen is out after 1.91 or 1.92 s.

**Try first:** free space, 4 pollen, turned ~30° away from the hive, press the right trigger. It should turn and spin up together. Then with its back on the wall, then driving slowly.

### The shooter on one button, and new buttons (26 Dec 2026, 00:45)

The team: "Change the button RT to LT, and reverse to LB. RT to one-buttoned shooter, and allow to shot 1-4 ball."

| Gamepad 1 | Until now | Now |
|---|---|---|
| **Right trigger** (hold) | load; shooter on: a burst | **The whole shot: spins up, shoots the 1 to 4 balls that are in, goes off by itself** (long rumble: let go) |
| **Left trigger** (hold) | reverse | load; with the shooter on (A / Y) a burst, as the right trigger did |
| **Left bumper** (hold) | slow drive | reverse. **Slow drive is gone from TeleOp:** the logs of 24 and 25 Dec show no sign that it was used |

- **How many:** hold it and everything that is in goes out. Let go earlier and it stops there, with the next ball if that one was on its way already.
- **When is it empty?** 4 counted, or the supply ran 0.7 s without another ball (`SHOT_EMPTY_S`). In 1518 real balls the next one came within 0.41 s (99 %). Waiting for the flywheel doesn't count. It
  goes by the flywheel's drops, not by the color sensor, which miscounts now and then. No ball at all for 1.5 s: "NO BALL CAME", off.
- **From a standing flywheel the first ball waits about 1 s** (279 real bursts started that way: the supply ran after 1.0 s, 90 % within 1.4). **A beforehand saves that,** the right trigger then shoots at once.
- After it the shooter is always off, so the left trigger loads. A left trigger still held then loads only after it was let go once: the gate needs the time to close.
- Fewer than 4: nothing is adjusted or learned from it, as before.
- The same buttons in the Shooter Test and the Color Sensor Test. Computer Drive keeps slow drive on its left bumper.
- Simulated: 1, 2, 3 and 4 balls at 11.8, 12.6 and 13.4 V, from standing and with A before: all out, off by itself, one burst per press. 365 tests. In the drivers' hands since 26 Dec 01:32.

### The runs of 23:23 to 00:37: no reports, and the supply takes longer (26 Dec 2026, 01:18)

19 logs pulled, 8 TeleOps and one Auto (stopped after 5 s) with build `8cd479e`, before the new buttons. 23 bursts, all 4 counted in 20.

- **No report at all.** So the real 4 of 4 rate is still not known. In this build one press of the right bumper on gamepad 2 after a burst always writes a report, also when fewer than 4 were counted. None was
  written, so the press never reached the robot: not pressed, or no gamepad 2 connected. The hub's log doesn't say which.
- **The bursts were slower:** 0.10 s (median) than the 203 before, with battery and aim taken out. The aims were the same; the supply had to run longer: 140-148 ms for pollen 2 (104-158 before)
  and 204-207 ms for pollen 4 (113-186 before). **The 4th ball sits about half a supply turn further back** (1.5 turns to the flywheel, before mostly 0.7-1.1). No supply code changed since. Cause not known.
- **Three bursts left balls inside** (3, 2 and 2 out, supply running 0.7-1.4 s); two of them at 11.5 V. With the new right trigger such a burst ends as "empty" after 0.7 s: pull it again.
- **Known faults, again:** Expansion Hub 2 dropped out once (23:30:54, 0.36 s). The color sensor's cable gave 4 read errors in the hub's log (23:26 to 23:29, "SDA stuck"): check its plug.
- Supply and intake ran backwards 28 times, 61 s together, in the last run: jams, or balls cleared by hand. The battery light came on at 136 s in it, 11.9 V at the end.

### Battery, and why the hit rates here are too low (25 Dec 2026, 21:20)

The team: "did you check about voltage?", "pull the new log", and then the important one: **"some time the 4/4 is not recorded on gp2. a lot of time."**

**1. The measured hit rates are too low.** 51 of the 467 bursts of 23-25 Dec have a complete report. If bursts with 4 of 4 were left out more often than bursts with
a miss, the real numbers are better than "65 % in, 4 of 4 in 1 of 4", and so is the limit in the next section:

| Bursts with 4 of 4 were reported | Real 4 of 4 | Real pollen in | Scatter | A perfect aim would get |
|---|---|---|---|---|
| as often as the others | 23 % | 65 % | 96 rpm | 73 % per pollen, ~29 % 4 of 4 |
| half as often | 37 % | 72 % | 87 | 80 %, ~40 % |
| a third | 47 % | 76 % | 80 | 84 %, ~49 % |
| a fifth | 60 % | 82 % | 71 | 89 %, ~62 % |
| an eighth | 70 % | 86 % | 65 | 92 %, ~73 % |
| a twelfth | 78 % | 90 % | 60 | 95 %, ~81 % |

Which row is true is **not known**: a burst without a report left no trace of where it went. **The best speed is the same in every row (4283 to 4294 rpm),** so the aims
are not wrong because of it. To know the real rate: one run in which every burst gets its report, 20 or more, misses too.

**2. How a report got lost.** Looked at in the logs:

| | Measured | Now |
|---|---|---|
| No report at all | 413 of 467 bursts | Only RB = all 4 in (built, not on the robot yet) |
| RB pressed twice | 3 times. The screen then said "nothing reported", but the first press had counted | It says "Burst 5 has its report" |
| Pressed early: the robot calls a burst finished ~0.7 s after the last pollen left (up to 1.5 s) and wiped the marks made before that | Can't be seen in the logs: single marks aren't written down. RB itself never came earlier than 2.9 s | Marks and RB are kept for that burst |
| Only RB, that early, **would have gone to the burst before.** A mistake in the one-press report of this afternoon, never on the robot | found while looking for this | Fixed, with a test |
| The robot counted fewer than 4 | 60 of 467 bursts. One of them was reported as 4 in. Of 33 counted as 3, about 5 show a drop big enough for a 4th that was not counted; in the others it stayed inside | Written down in the log, still not learned (only full bursts teach) |

**3. The battery.** 241 full bursts of 25 Dec; the voltage is the one at the burst's start:

| Battery | Bursts | Burst time (median) | Pollen more than 60 rpm off their aim |
|---|---|---|---|
| below 11.6 V | 13 | 1.38 s | 6 % |
| 11.6-12.0 | 34 | 1.10 s | 3 % |
| 12.0-12.4 | 84 | 0.87 s | 8 % |
| 12.4-12.8 | 92 | 0.77 s | 10 % |
| above 12.8 | 18 | 0.66 s | 12 % |

- **A full battery makes the burst twice as fast,** not more exact. In the reports the battery makes no clear difference to the hits, but no burst above 13.0 V was ever reported.
- **The voltage the robot calculates with is right:** while shooting it is 0.02 V beside the measured one (70 ms later) in the middle, 0.8 V at the worst tenth.
- **The deepest dips (8.5 V, a quarter of a second) come from driving against something with intake and supply on,** flywheel off. Not during a burst.

**4. Tried and not changed.** Pollen 2-4 leave 12 to 30 rpm above their aim. Taking that away (`ADJUST_UP_RPM` 15 or 8, with and without a smaller `ADJUST_EARLY_MAX`; 540 simulated
bursts each at 42 and 48 in): the same hits (71-73 %), 0-17 ms faster. Chance, so it stays.

**5. The camera can't be the judge.** The hive's tags don't move measurably when pollen go in (50 reported bursts, 12 ways to look), so the robot can't report by itself.

360 tests. Not tried on the robot.

### What the math says about the misses (25 Dec 2026, 18:15): the aim is nearly right, the scatter is the limit

**Corrected at 21:20:** the 98 rpm, the 75 % and the 3 of 10 below are only right if bursts with 4 of 4 were reported as often as the others. They were not, says the team. See the section above.

The team: "math algorithms to perfect the robot". All 199 pollen reported on 24 and 25 Dec (51 bursts, 65 % in, 11 bursts with 4 of 4), each with
what the robot measured when it left, fitted with one model: a target, a scatter, and pollen that hit the top edge and fall back.

**1. The scatter.** Pollen that leave with the same speed from the same place land as if their speed differed by **98 rpm** (72 to 124). The target
is only about +-117 rpm (92 to 142). So even a perfect aim gets about **75 % per pollen (67 to 84), and 4 of 4 in about 3 of 10 bursts.** What less scatter
would bring, with the same aim:

| Scatter | Per pollen | 4 of 4 |
|---|---|---|
| **98 rpm (now)** | **73 %** | **28 %** |
| 80 | 81 % | 43 % |
| 65 | 88 % | 59 % |
| 50 | 93 % | 75 % |
| 35 | 96 % | 86 % |

**2. Nothing the robot measures explains it.** Tried one by one: how much speed the pollen took, the battery, the gap to the one before, how long it
waited, climbing or holding, motor power, intake, turning, the angle, the sideways aim (177 of 199 left aimed within 1 in), the camera's distance, the time of day, the
burst number. None is clear (a few would look a little better by chance alone; "driving" is one single burst). So no formula can take
it out: it happens between the roller and the hive. Section 17 of SHOOTER-MATH had the same rest unexplained on 19 Dec, and names grip as the only cause big enough. **What finds
it: the slow-motion video.** Same speed, same place, 10 pollen: does the launch angle differ, or the speed, or does it slip?

**3. The aims the robot has now** get about 70 % (62 to 79) of the possible 75 %. Two things in the learning followed chance, changed:

| | Before | Now | Real reports, one burst left out and foretold (ln, higher is better) |
|---|---|---|---|
| Target closer in | up to 70 rpm wider on each side, from the physics table | as wide as at the wall; from the side still narrower | places -114.6 -> -111.9 |
| How far the 4 pollen may differ on thin data | +-100 rpm | +-50 rpm | wall -97.1 -> -97.2, the same |

The four aims of one burst now differ by about 15 rpm instead of 40; at the wall they are 5 to 20 rpm lower (pollen 3 9 higher), at 30 in 9 to 37 higher. The robot's own learning code on 18
pretend robots per case: **about 1 pollen more of 100 goes in**, at once and after 20 to 40 reported bursts; after a big change (new grip) it is 2 to 3 of 100
behind for the first 5 to 10 reported bursts. That is small, and other settings (reach, memory, how sure the table is) didn't win more. The learning is at its end.

**4. The waits are right.** With the measured scatter in the simulator (`-Dsigma=98 -Dlo=4180 -Dhi=4414`; 675 bursts each at 48 in): never giving up a hit for time 73 % and 1.19 s,
**now 72 % and 1.16 s**, giving up 10 % 69 % and 1.12 s. Not changed.

**5. The simulator was too kind.** Until today it scattered 60 rpm on a target of +-200: 97 % of the bursts 4 of 4, on the field it was 22 %. With the numbers above it
says 73 % per pollen and 30 % 4 of 4. **Every "95 %" further down in this file comes from the kind one.**

359 tests. The changes are simulated and checked against old reports, not tried on the robot.

### Consistent learning: saved, calmer, and a report in one press (25 Dec 2026, 18:00)

The team: "make it consistent learning". Looked at in all logs since 22 Dec and by replaying every report:

| What was not consistent | Measured | Now |
|---|---|---|
| Most bursts teach nothing | 53 of 496 bursts were reported, in 7 of 79 runs. On 25 Dec all 227 bursts were full ones, 179 had no report, and none of the 16 shot while driving. It wasn't the time: a report came 4 s after the burst, the next burst after 25 s | **Gamepad 2: all 4 in = only the right bumper.** Before, five presses. The screen says "Learned from 3 of 11 bursts" |
| What the shooter corrects by itself was gone with the power switch | Simulated: in the first 8 bursts after that 3.6 % of pollen 2-4 leave more than 60 rpm too slow, later 1.6 % | Saved after every full burst (`33541_shooter_adjust.txt`) |
| Its waits for pollen 2-4 ran after chance | 139 real bursts: one burst's error says nothing about the next (correlation -0.07 to 0.05), but the waits went from -16 to -80 rpm and back | Steps a third as big once it knows a pollen. Too slow twice, or 5 times on the same side: the full step again |
| How far one report moves the aims | 2 to 13 rpm mostly, 80 rpm after four HIGH in one burst | Was steady. Not changed |

- **The right bumper alone** counts only for a burst that has no report yet (fewer than 4 counted: written down, not learned). Pressed twice, or after a report with LOW in it, it changes nothing. SHARE takes it back. **Report the misses too:** with only good bursts reported the robot never hears that it shoots too low.
- **Not read back from the file:** the motor's push when the flywheel was calibrated since, or when it was WEAK (below 93 %). It measures that again while spinning up.
- **Simulated,** 900 bursts each (normal, new grip layer, pollen 2 and 4 heavier, 4 % weaker flywheel): the waits wander 40 % less, as many go in (96.7 -> 97.6 % 4 of 4 normal, that is chance), the burst takes as long (1.07 s).
- Bursts of Auto still can't be reported. Report one from the same spot in TeleOp: Auto uses the same speeds.
- 359 tests. Two tests of the autos had depended on what other tests left behind; they start fresh now, and one no longer asks that the slowest simulated robot stays 0.05 s inside the time guard (all its pollen were shot).
  **Not tried on the robot.**

### What the runs of 15:23 to 16:19 show: the flower gave 4 (25 Dec 2026, 16:45)

Read: 48 logs, 10 Autos and 3 longer TeleOps (163, 644 and 399 s), still with build `3f7184f`, and the hub's own log. No gamepad 2 reports: what went into the hive is not known. No code was changed.

**Auto**

| Start | Auto | Battery at the start | Garden | Flower | Shot in all | Done after |
|---|---|---|---|---|---|---|
| 15:23 | 3 tips | 12.3 V | not in time | 2 and 2 | 8 | 29.8 s, no third tip |
| **15:29** | **2 tips + park** | 13.8 V | 3 | **4** | **11** | 21.1 s |
| **15:31** | **2 tips + park** | 13.5 V | 2 | **4** (3 counted) | **10** | 21.3 s |
| 15:56 | Tip + garden + park | 12.8 V | 2 | - | 6 | 12.6 s |
| 15:58 | Tip + garden + park | 12.7 V | 2 | - | 6 | 12.5 s |
| 16:00 | Tip + garden + park | 12.6 V | 3 | - | 7 | 14.1 s |
| 16:03 | Tip + garden + park | 12.6 V | 3 | - | 7 | 12.9 s |
| 16:08 | Tip + garden + park | 12.6 V | 2 | - | 6 | 12.4 s |
| 16:18 | Tip + garden + park | 12.4 V | 0, the sensor saw nothing at all | - | 4 | 14.4 s |

(15:58:17: stopped after 1.9 s, the supply ran free: no pollen was loaded.)

- **At the flower a pollen comes with a new push.** 27 pushes since 13:20 brought 14 counted pollen, 13 of them within 0.4 s after the push began; the steady pushing in between brought nothing. One pollen every 1.9 pushes, before it was 3.3 from 10 pushes.
  That fits the change waiting in `543b165` (more, shorter pushes). Simulated with one every 2 pushes: 4 from the flower, parked after about 23 s.
- **At 15:29 garden and flower gave 7,** just what the second tip needs. All of them must go in.
- **The garden: still never 4.** The five stops of 2 s (with those before) got nothing more after the first 0.9 s. "Tip + garden + park" stays 1 s; twice a pollen came in while it already drove off. It has 15 s left at the end, "2 tips + park" uses them.

**TeleOp**

- 39 bursts, 4 came out in 37. Once the 4th stayed inside (it came out with the next burst), once the robot held it back: the driver drove at 13 in/s to a place where it can't score.
- The flywheel was within 60 rpm of its aim for 138 of 154 pollen, in Auto for 43 of 44.
- **A low battery makes a burst slower,** first to fourth pollen (median, volts during the burst): 0.52 s above 13.3 V (2 bursts), 0.77 s at 12.6-13.3 V (18), 0.84 s at 11.9-12.6 V (20), 1.05 s below 11.9 V (8, all at 15:24).
- **The battery light works:** in that TeleOp it flashed (12.0 V at rest at the start, 11.7 V at the end).
- At 15:39 something pushed the robot 26 in to the side in the middle of a burst. It pushed back, held its aim as well as it could and shot all 4.

**The camera's distance** learned at INIT went from 1.3 to 2.1 in. At the wall it reads 1.4-2.8 in too far (this morning 0.7-1.2), across the field the pods say 0-1 in. Both can't be right: either the robot doesn't stand quite at the wall at START, or the hive stands
about 1 in off its place. It is worth at most ~20 rpm, and the learning stops at 2.5 in. A tape measure from the wall to the hive tells.

**Wiring**

- **Expansion Hub 2 dropped out again,** 16:11:24, 0.33 s, the 6th time in two days.
- The Pinpoint failed for a moment 8 times in 24 minutes and came back by itself; the color sensor once (16:19:26).

### The flower in Auto: shorter pushes, and longer while it isn't full (25 Dec 2026, 14:00)

The team: "change the flower part", after the runs of 13:20 and 13:30 (next section): 1 and 2 pollen in 4 s, all of them within 0.2 s after a new push began.

| At a flower | before | now |
|---|---|---|
| No new ball: it pushes for | 0.5 s | **0.3 s** (`PATH_BUMP_FLOWER_AFTER_S`), then lets go for 0.25 s as before |
| New pushes in 4 s | 5 | **7** |
| "2 tips + park" stays there | up to 4 s | **up to 8 s**, about 14 pushes. With 4 in it leaves at once |

- 0.3 s is long enough: in the logs the robot springs back 0.5 in when it lets go, and is at the wall again after 0.13-0.18 s, 9 times of 9.
- The push at the garden and at other walls is the same as before. "3 tips" gets the shorter pushes too, but not more time: it has none.
- **It keeps the time to shoot.** The time guard only kept the time to drive to the end, not for the last burst. Now it stops loading when the rest of the time is needed to shoot what is in (`PathPlan.toShoot`): 5.5 s from the flower (the real runs needed 4.7 and 5.0 s).
  With a start delay it loads less. The Driver Station says "The start delay leaves less time to load".

**Simulated**, 6 robots like ours, a flower that gives a ball only with a new push (new in PathSim, `flowerPushes`). In the logs 10 pushes brought 3 pollen: one every 3.3.

| One pollen every | before: from the flower, parked after | now |
|---|---|---|
| 2 pushes | 3, 23.6 s | 4, 22.9 s |
| **3.3 pushes (the logs)** | **1, 22.9 s** | **4, 26.2 s (longest 27.7 s)** |
| 5 pushes | 1, 22.9 s | 3, 27.4 s (longest 28.7 s) |

All of them get to the end, red and blue. With a start delay of 6 s they still shoot 1 or 2 from the flower, before 1.
**Few numbers: 10 pushes in 2 Autos.** So 4 from the flower is not promised, and with 3 from the garden the second tip needs all of them, and every shot in. 350 tests. **Not tried on the robot.**

### What the runs of 13:20 and 13:30 show: 3 at most in the garden (25 Dec 2026, 13:45)

Read: 10 logs, two "2 tips + park" and two TeleOps (343 and 328 s) with build `3f7184f`, and the hub's own log. No gamepad 2 reports, so what went into the hive is not known. No code was changed.

**Auto, both ran to the end (21.7 and 22.4 s of 30)**

| | 13:20 | 13:30 |
|---|---|---|
| Preload, 4 of 4 shot after | 1.65 s | 2.03 s |
| Garden | 2 | 3 |
| Flower (4 s) | 1 | 2 |
| For the second tip (7 needed) | 3 | 5 |

- **The push to the side works:** the robot touched both walls and tried again. The 4th pollen still didn't come: the color sensor saw nothing more in the last 1.3-2 s.
- **Never 4 in the garden.** 14 Autos stood in that corner on 24-25 Dec: 3 pollen six times, 2 five times, 0 three times (without the ghost ball of the builds before 12:15; on 24 Dec 14:03 the team saw 4, the sensor counted 3).
  Also not with the nose at the side wall (13:20, 13:30). So more push doesn't help. Likely: the side plate (1.25 in, CAD) meets the corner pollen, not the intake.
- **Flower:** all 3 pollen came within 0.2 s after the robot had let go and pushed again. Steady pushing for the rest of the 0.5 s brought nothing. 2 of about 10 tries brought pollen.
- **START came 0.5 s after INIT, both times.** At 13:20 the camera gave no picture until 10.3 s; then the position jumped 2.6 in, in the middle of the second burst. At 13:30 it saw the robot 4.5 in to the side of its spot and turned 4 deg.

**TeleOp**

- 41 bursts, 157 pollen. 4 were inside at 40 of them, and 4 came out in 37; one was a second try for a pollen that stayed inside. The 4th came 0.86 and 0.91 s after the feeding began (median), 0.69 and 0.72 s after the 1st.
- The flywheel was within 60 rpm of its aim for 144 of 157 pollen.
- Battery 13.5 V at the start, about 12.3 V at rest at the end. The battery light stayed off, as it should (replayed). It only measures while nothing runs for 0.8 s: in the first TeleOp that never happened until the end.

**Wiring:** Expansion Hub 2 didn't drop out (12 minutes). The Pinpoint failed for one read three times (13:20:38, 13:30:20, 13:35:46) and came back by itself. That is not new: 18 such short faults since 24 Dec 22:15 with these three, besides the long silence of 25 Dec 12:50.

### The light says when the battery is nearly empty; what the run of 12:30 shows (25 Dec 2026, 13:00)

The team: "its voltage too low, the battery signal rgb doesn't flash". Read: the logs of 25 Dec 12:29-12:50 (one "Tip + garden + park", one TeleOp of 20 min with 30 bursts,
6 of them reported), with the build of 12:15.

**The battery sign**

- It only meant "the flywheel can't reach the speed for a burst" (~11.4 V at rest). In this run the battery went from 12.5 to 12.0 V at rest: the flywheel still got there, so the light stayed quiet.
- **Now it looks at the battery itself** (`subsystems/BatteryWatch`): below **12.2 V at rest** (`BATTERY_LOW_V`) the light flashes red / orange for 1 s every 4 s, before START too.
  In between it shows its usual color, and while the shooter is on only that. The Driver Station says "BATTERY NEARLY EMPTY". All the time red / orange = too weak for a burst, as before.
- "At rest" = no motor has run for 0.8 s, and three readings. Every battery sags while the robot drives, a full one too.
- Replayed on the 30 longer logs of 23-25 Dec: this run would have been told from minute 13 on, before all 6 reported bursts. The runs that ended at 12.3 V or more stay quiet; it comes on
  once per run and doesn't flicker. No motor does anything different. 348 tests. Not tried on the robot.

**The rest of that run**

- **The Pinpoint went silent at 19:28 min**, as pollen 1 of burst 30 left, and never answered again (26 s, to STOP): no position, no auto aim, no speed by distance, light yellow blinking. The color
  sensor on another I2C port still worked, so it is most likely the Pinpoint's plug or cable, like on 22 Dec. Once in 90 logs of 23-25 Dec. The battery gave 10.4-12.0 V at that moment.
- **14 of 24 reported pollen in** (6 LOW, 4 HIGH). A miss didn't leave with another speed than a hit: all fully reported bursts of 25 Dec, speed less aim: IN +8, LOW +6, HIGH +17 rpm.
  So the flywheel holds its speed; the pollen fly differently at the same speed.
- One burst from 39 in was HIGH four times, where the same speeds had been IN before. The robot then aimed 40-60 rpm lower between 32 and 40 in, and the next three reported bursts had 5 LOW and no HIGH. More
  reports move it back; a separate fit of all reports can't tell yet which is right (+-40 rpm).
- Bursts: 4th pollen out 1.08 s after the trigger (median of 28), first to 4th 0.89 s.
- The Auto: no pollen came in at the garden, the color sensor saw none. It drove in as at 12:17, when 3 came in: probably no pollen lay there.

### Auto didn't get all the balls: more push, into the corner, and again (25 Dec 2026, 12:40)

The team: "garden need just a little bit more push, and flower need to push harder into it too, just a little", "auto doesn't really intake all the balls", and "there's an example of good garden intake, the tip and garden and park auto".
Read: the logs of 25 Dec 12:16-12:23 (one full "2 tips + park" with the build that pushes), and every Auto and TeleOp of 24-25 Dec at a garden or a flower.

**What the logs say**

- The push works: it touched and stayed there, at both places. The ghost ball is gone: in all 13 bursts the count was what was shot.
- **Garden: 3 of 4.** The 4 pollen lie in a line that starts in the corner (manual), so the last one is 0-2.8 in from the side wall. The intake is 12.1 in wide, the robot 14.6 (CAD). At y -62 the intake ended 2.4 in from that wall: it only brushed that pollen.
- **The good example (Tip + garden + park, 24 Dec 14:03) pushed to the side as well:** 0.4 forward and 0.36 to the side wall for a second, standing still. By the team all 4 were in (the color sensor counted 3), and one fell out on the drive to the hive: the intake was off there. Since 25 Dec 11:36 it rolls slowly on that drive.
- **Flower: 1 in 4 s,** pushing steadily with 0.3. The drivers' pollen came when they let go for a moment between two pushes: 2.2 a second, 1.3 while they pushed (6 and 7 pollen: few).

**Now**

| | before | now |
|---|---|---|
| Push at a wall, `PATH_PRESS_POWER` | 0.5 | **0.6** (the drivers: 0.62) |
| Push at a flower, `PATH_PRESS_FLOWER_POWER` | 0.3 | **0.4** |
| In a corner also to the side wall, `PATH_PRESS_SIDE_POWER` | - | **0.3** |
| Way into the garden (red) | 48,-55 to 61,-62 | **48,-57 to 61,-63**: along the side wall |
| No new ball for 0.5 s (`PATH_BUMP_AFTER_S`) | pushes on | **lets go for 0.25 s and pushes again** (`PATH_BUMP_S`, 0 = never). At a wall it backs off 1-2 in (`PATH_BUMP_POWER` 0.45), at a flower the motors are just off |

The waits are the same, and with 4 in it still leaves at once. The wall fix isn't fooled by the push to the side: it only counts a push that is 1.5 times the one in the other direction.

Simulated, 6 robots, red and blue: every auto gets to its end, none is more than 0.2 s slower, 2 tips + park 20.2 s as before. It meets the wall at 14 in/s at most (18 before). The robot's side gets to the side wall every time, with a position 1.5 in wrong too.
**That the intake then gets the corner pollen is not simulated, it is an assumption** (`cornerIn` in PathSim): touching both walls its side plate is still 1 in from the wall, so it meets the outer half of that pollen. The good example says it works. 343 tests. **Not tried on the robot.**

### Auto stopped short of the wall: it pushes now (25 Dec 2026, 12:00)

*It ran on 25 Dec 12:17: see above, the numbers are higher now.*

The team: "auto now goes too soft on some position, not achieving it, and make the auto broke". Read: the 18 logs of 25 Dec 11:42-11:49 (three full "2 tips + park", one stopped after 2 s, three TeleOps with one burst and no report). Two faults:

1. **It stopped short of the wall.** Until 25 Dec 09:16 the robot thought it stood 2-3 in nearer to the hive than it did. So "x 61" was in the wall, and it pushed against the wall by mistake: 3 pollen in 0.7 s, both times.
   The camera's distance is right now (section below), so it stopped at x 59.9-60.6, touches at 62.0, motors off, and waited: 0, 2 and 3 pollen. At the flower it stood at -55.9 to -56.3 instead of -57: 1, 3 and 0.
2. **A pollen that wasn't there was counted.** The 4th preloaded one stands at the color sensor at INIT. It was shot, and with the first reading after that the counter took it for one that had rolled in: 1 before anything was loaded.
   In 9 of 9 Autos of 24-25 Dec that started with balls in. "4 of 4" was 3, so the robot left too early, and the second tip (4 + 3 more) was never possible.

**Now:**

- **Where it waits to load at a wall or a flower, it drives on until it touches and keeps pushing** while it loads: power 0.5 at a wall (`PATH_PRESS_POWER`; the drivers push with about that), 0.3 at a flower (`PATH_PRESS_FLOWER_POWER`: the
  arms' tips are at the wall there), at most 4 in past the drawn point (`PATH_PRESS_IN`). In every auto, drawn ones too: "Intake on" and a wait, with the wall or a flower in front. Not on the open floor.
- **A ball that stood at the sensor when it was last read, and is gone when it is read again, was shot.** It isn't counted.
- The push at the garden also puts the position right (the wall fix). At a flower it doesn't: the arms touch there, not the front.

Simulated, 6 robots, red and blue, every auto gets to its end and takes as long as before (2 tips + park 20.2 s). It touches the wall at 10-20 in/s; the old build ran into it at 25. The simulator has walls now, and lets balls in at a wall or
a flower only when the robot touches: strict, the real one got some without. A position 2 in wrong, either way: still 4 in every load.

**The shots were not softer.** Every Auto pollen, rated with what the reports taught (calculated, nobody reported these bursts):

| | left the robot, against the best speed | goes in | LOW | HIGH |
|---|---|---|---|---|
| START, old build (8 pollen) | +65 rpm | 65 % | 23 % | 13 % |
| START, this build (12) | -22 rpm | 65 % | 27 % | 9 % |
| 32-38 in, old build (9) | +21 rpm | 69 % | 22 % | 10 % |
| 32-38 in, this build (9) | 0 rpm | 75 % | 17 % | 8 % |

So the aims stay. **Not tried on the robot.** 341 tests.

### Auto shots: the camera's right distance (25 Dec 2026, 10:00)

The team: "The auto shot is not that accurate." Two Autos and the drives of 25 Dec 07:56-09:18 were read (10 logs). Four things were wrong, all changed:

1. **The camera's own error had grown to 3.5 in; it is about 1.0.** Measured with the robot's back on the wall at two STARTs: 0.7 and 1.2 in; with the arms at the wall behind a flower: 1.0. The learning at INIT took
   every reading that was further off at once, and one that was nearer only a little: the number could only grow. The robot thought it stood 2.5 in nearer to the hive than it did. Now one INIT moves it by a fifth, both
   ways, and all together at most 1.5 in from the measured one (`LL_READS_FAR_IN`, `LL_LEARN_SHARE`, `LL_LEARN_IN`). Averaging the 4 tags was there already and is fine: 2, 3 or 4 tags give the same distance within 0.1 in.
2. **The reports of 25 Dec stood at wrong distances.** They are learned again with the right ones and are the start of two new files (`..._dec25b.txt`). START aims at 4285 / 4279 / 4279 / 4276 rpm now; before 4316 / 4294 /
   4275 / 4317, pollen 4 up to 4367. In the reports from 43-47 in, 9 of 12 pollen at 4176-4215 rpm went in, and 5 of 12 at 4283-4415. A sudden change is believed less easily (`CHANGE_CHANCE` 0.2 -> 0.05).
3. **Pollen 2-4 left 22 rpm above their aim** (middle of 548 pollen, at every battery). The supply starts 40 rpm earlier for them and follows what they really do from there (`ADJUST_EARLY_RPM`). Simulated: +11 to +14 rpm.
4. **The 4th pollen rolled out on the way** in both Autos: 4 counted at the garden, 3 shot. See below.

Simulated, all Autos, 6 robots each, before -> now: every pollen out in both; Tip + park 6.39 -> 6.36 s, Tip + garden + park 13.1 -> 13.0, 2 tips + park 20.5 -> 20.2, 3 tips 31.9 -> 31.2 (still too long).
**On the robot since 25 Dec 11:36, and no promise:** in all reports of 25 Dec about 68 % of the pollen went in, and equal shots land differently. The speed at START explains maybe 10-15 % of the misses.

**The intake keeps the 4th pollen in** (`control/IntakeHold`, TeleOp and Auto). With balls in, no trigger held and the shooter off, the intake turns slowly inwards while a ball can roll out: the robot brakes, backs up, turns fast
or strafes, and 0.5 s longer. Driving fast straight ahead it stands: that keeps them in anyway, and a 5th ball could lie there (G407).

- **Only a slow roll,** `INTAKE_HOLD_POWER` 0.25 (0 = off), so the drive keeps its voltage: 0.04-0.1 V by the motor model. A full-power pull would cost 1.2 V at its start: not in it. In the drives of 25 Dec it would have run
  about 80 % of the time the robot moved with balls in.
- **The count is put right:** the color sensor looks 10 times a second meanwhile. The 4th one out of view for 0.6 s = 3 of 4, and the purple light goes. Reading at the full rate made a loop 24 ms long instead of 4 (logs),
  too slow for driving. A lost one is only noticed after 4 of 4 FULL: with 3 in, the last one isn't in the sensor's view.
- **Not tried on the robot.** The power is a guess: if the 4th still rolls out, 0.3; if a 5th comes in, less.

336 tests.

### The long run of 25 Dec: shots while driving learn for themselves

Logs of 25 Dec 06:58-07:24 (`64da183`, two TeleOp runs, 62 bursts, 13.1 down to 11.4 V). The team: "the walking shot maybe need a special learning, it cannot be used as same", "while walking shot, the voltage will gave to
chassis, so shooter will get less power". **30 bursts were reported completely: all 4 in 8 of 30 (27 %), pollen 84 of 120 (70 %), 28 LOW, 8 HIGH.** The version before: all 4 in 3 of 10, pollen 24 of 40 (60 %).

| Standing, reported | Bursts | All 4 in | Pollen in | LOW | HIGH |
|---|---|---|---|---|---|
| Closer than 34 in | 6 | 0 | 13 of 24 | 4 | 7 |
| 34-42 in | 16 | 5 | 50 of 64 | 13 | 1 |
| Farther than 42 in | 7 | 3 | 21 of 28 | 7 | 0 |

Pollen 4 is the weakest: 17 of 29 in, 11 LOW (the others 22-23 of 29). Only one burst shot while driving was reported: 29 in from the hive, driving at it with 6.5 in/s, LOW LOW LOW LOW.

**Why shots while driving miss, from the logs:**

1. **The calculated part was hardly there.** It began at 6 in/s and was complete at 12, but with a burst asked for the robot really drives only 5-7 in/s. In that reported burst about 130 rpm were missing. Now from 2 in/s, complete at 4
   (`SHOT_LEAD_FROM_IPS`). Standing doesn't notice: held by the hold, the robot is faster than 2 in/s in 0.06 % of the time.
2. **The next pollen slips in.** In 3 of 8 bursts while driving a pollen left ~80 ms after the one before, about 350 rpm too slow; in none of 52 standing. Now the supply stops earlier behind each pollen while driving, see below.
3. **Nothing was learned from these bursts.** Now it is.

**Voltage: true.** From the same battery the voltage while feeding is 11.35 V driving and 11.73 V standing (middle values), at the lowest 10.2 and 10.7 V. The pollen still left at their aim (+14 rpm driving, +18 standing): the control makes
up for it, but the flywheel needs longer (e.g. 89 instead of 62 ms per pollen), and on a weak battery the highest speed is lower.

**Their own learning** (`subsystems/DrivingSpeed`, file `33541_shot_driving.txt`). Speed while driving = what is right standing there + the calculated part + what the reports of bursts shot while driving say. Two numbers per distance, because
there are few reports: one for driving at all, one for driving at the hive (the other way round when driving away).

- A burst counts as shot while driving when at least 2 pollen left at 3 in/s or more. **Its report changes only this learning, and a report of a standing burst never changes it.** Neither can spoil the other.
- As before: only full bursts, all 4 reported; undo (gamepad 2 share / back) takes this back too. A burst during which the robot was pushed or the position jumped still teaches nothing ("the robot moved while it shot").
- The pollen log has four new columns: where each pollen left (`left_range`, `left_bearing`) and how fast the robot drove (`to`, `left`).
- **It needs several reports.** Simulated, the speed's error after 0 / 4 / 12 / 20 reported bursts when the calculation is far off: 182 / 115 / 73 / 58 rpm (before it was [pretrained](#the-right-trigger-aims-too-the-walking-shot-pretrained-faster-loops-26-dec-2026-0805)). When the calculation is right already, reports make it a little worse
  (all 4 in 26.3 -> 25.0-25.8 % in that test, whose best is 27 %): the price of learning from few pollen.

**Simulated while driving** (at the speeds from the logs, the pollen spaced +-25 ms, 162 bursts each, nothing learned yet):

| Battery | Before | Only the lead from 2 in/s | Now, with the earlier supply stop too |
|---|---|---|---|
| 11.6 V | 87 %, 1.82 s | 87 %, 1.83 s | 92 %, 2.03 s |
| 12.2 V | 85 %, 1.70 s | 87 %, 1.72 s | 94 %, 1.93 s |
| 13.0 V | 86 %, 1.49 s | 88 %, 1.51 s | 91 %, 1.73 s |

(All 4 in, and the time until the 4th is out.) **The simulator is too kind:** standing, only 28 % of the reported bursts had all 4 in. Use it to compare, not as a promise. The last column is `POLLEN_STOP_MARGIN_WALK_S` = 0.065 instead of 0.035:
the supply stops earlier behind each pollen, so fewer slip in, but a burst while driving takes 0.2 s longer. The team said yes to that on 25 Dec ("Yes, turn it on"). Standing bursts keep 0.075, as before. 328 tests.

### 4 of 4 more often (25 Dec 2026)

Goal: all 4 in, 95 % of the bursts, as fast as possible, on every battery that isn't too low. **Reached in the simulator from about 12.4 V at rest up (92-98 %). Not on the robot:
its first ten reported bursts (25 Dec, 12.2-12.75 V) got all 4 in 3 times, see [the first runs of it](#the-first-runs-of-it-shots-off-the-wall-went-too-far-and-shooting-while-driving-25-dec-2026).**

| Simulator, 300-400 bursts per voltage, no new reports | All 4 in, before (`8da4dca`) | now | Typical burst, before | now |
|---|---|---|---|---|
| 12.0 V at rest | 36 % | 84 % | 1.67 s | 2.25 s |
| 12.2 V | 53 % | 90 % | 1.46 s | 1.89 s |
| 12.4 V | 62 % | 92 % | 1.30 s | 1.58 s |
| 12.8 V | 78 % | 97 % | 1.07 s | 1.20 s |
| 13.2 V | 80 % | 96 % | 0.94 s | 1.01 s |
| 13.6 V | 78 % | 98 % | 0.84 s | 0.89 s |
| 13.9 V | 47 % | 97 % | 0.79 s | 0.82 s |

After 20 reported bursts: 12.4 V 92 % (1.54 s), 12.8 V 94 % (1.15 s), 13.0 V 95 % (1.06 s), 13.4 V 98 % (0.91 s), 13.8 V 94 % (0.82 s). Below 12 V it is bad (11.8 V: about 46 %, 11.6 V: about 2 %): the motor
can't reach the speed. **Slower bursts are the price: 0.03-0.13 s from 12.8 V up, 0.3 s at 12.4 V, 0.6 s at 12.0 V.** Only waiting for the speed costs that time; nothing moves slower.
Each number is the mean of two assumed scoring windows (one needs pollen 4 about 120 rpm faster, one doesn't), because the reports can't tell which one is true.

What was wrong, all seen in the logs of 24 Dec:

- **A count that was no pollen** (32 of 600 hits, replayed): the reading's jitter looked like a hit. The robot was then one pollen ahead, and the last one left without speed control. Now
  60 ms after each hit the flywheel must have lost about 180 rpm (`SHOT_REAL_SHARE`), or the count goes back (`BurstController.uncount`).
- **The speed it noted was too high**, by up to 40 rpm: it took the highest reading before the hit. Now it is the average before the hit, carried on to the touch: 0-15 rpm off. All reports since
  19 Dec were stored with the old speeds, so the aims came from wrong numbers. They were worked out again from the logs and are now the start (`ShotWindow.START_REPORTS`), in a new file:
  `SHOT_WINDOW_BUILD = "dec25"`. The robot's old file stays on the hub: `"dec19b"` brings it back.
- **A report on a full battery lowered the aims twice:** the speed was stored after the battery rule had lowered it, and then the rule lowered it again.
- **The plan traded pollen for time.** Now it takes the best chance for all 4 first, and then the fastest burst that is at most 2 % worse on a good battery (`BURST_GIVE_UP`, from 12.8 V at rest)
  and half a percent up to 12.4 V (`BURST_GIVE_UP_WEAK`), where every bit costs pollen. 5 % is faster still, but once it has learned from reports it costs hits (13.0 V: 92-96 -> 86 %).
  It keeps its plan until another one is clearly better, so the aims don't jump between two that are nearly the same.
- **Pollen 2-4 were cut off** 200 rpm under the battery's top speed. Now 100 (`POLLEN_HEADROOM_RPM`): this is most of the longer time on a weak battery, and most of the gain.
- **The next pollen slipped through** when the supply stopped too late. It now stops 0.075 s ahead (`POLLEN_STOP_MARGIN_S`), looks for the hit, and goes on in small steps (`POLLEN_LOOK_STEP_S`).

**While driving** it has its own numbers (`*_WALK_*`), because the place changes while it waits. Simulated, 432 bursts: all four on speed 413 -> 421, a burst 1.49 -> 1.34 s. (On the way there a held
pollen could stay in the robot for good; only in builds of this night, never installed. `WalkingShotTest` checks it now.)

**What the real reports say:** all 4 in 12 of 49 bursts (44 of them from 19 Dec, before the new grip). Between 4250 and 4410 rpm 70-80 % of the pollen went in, whatever the speed. If two equal shots
still land that differently, no speed control makes 95 %. Only new reports can tell: **charge the battery, robot at the wall, 5-10 bursts, report each one on gamepad 2.**

### Where the burst time goes (19 Dec evening, old cross-bar, 4/4 tune)

From the 17:50 log (14 bursts with all 4 seen): pollen 1 → pollen 4 seen takes **~800 ms**
(640–944). Pollen 2–4 each, median:

| | Pollen 2 | Pollen 3 | Pollen 4 |
|---|---|---|---|
| Hit seen → supply restart (the hold) | 144 ms | 124 | 170 |
| Restart → touch (touch = hit seen − 45 ms) | 91 | 51 | 125 |
| Restart → flywheel at its aim | 56 | 24 | 57 |
| Flywheel already at its aim before the touch | 42 | 46 | 65 |

- Most of it is the flywheel winning back the ~300 rpm (reading) each pollen takes. Near 4330
  rpm at full power it climbs only **~980 rpm/s**: the aims sit ~250–300 rpm under the motor's
  full-power speed.
- `POLLEN_LEAD_S` (0.06 s for all) is shorter than the real travel for pollen 2 and 4.
- The hub's saved flywheel model (Shooter Test 16:53, new bar on) says **496 rpm/s** there
  (the 01:54 one: 861). The robot holds each pollen until that pessimistic model says the
  flywheel will make it. The 4/4 window was learned with that model in the loop.

**Since then (18:00–18:42):** the screws that let the shooter move were tightened (no random
landings left: fitted 0%) and a new Shooter Test (18:22) saved A 13272.8, B 2781.9, C 104.6. That
model is right: 956 rpm/s near 4330 rpm, measured 980 (the 16:53 one said 496). With it the robot
lets each pollen go sooner: 18:23–18:42, 42 bursts (35 reported), pollen 1 → 4 seen **718 ms**,
gaps 260 / 207 / 268 ms. But pollen 3 and 4 left slower (~4329 rpm) and went LOW 10 and 13 times
of 35: 2.94 IN per burst, 8 of 35 all 4. The window is raising their aims (pollen 4: 4347 → 4450
by the end), which also makes the burst longer again.

That run, per pollen 2 / 3 / 4: hold 99 / 123 / 135 ms, restart → touch 104 / 41 / 124 ms
(quartiles 74–147, 31–83, 54–143: the travel varies a lot), flywheel at its aim 27 / 9 / 36 ms
before the touch.

Scoring window fitted to its 128 reported pollen (`tools/physim/winfit.py`; timing: `tools/burst_timing.py`):
random 0%, scatter 100–250 rpm (all fit about equally; 50 is clearly worse). At scatter 100 the
IN band (seen speed) is pollen 1 4243–4533, pollen 2 64 rpm lower, pollen 3 the same, pollen 4
**71 rpm higher**; at 150: 4169–4590, +51 / −45 / −117. Pollen 4 needs ~100–140 rpm more than
pollen 2 in every fit.

Simulator calibrated to that run (`-Dpa=13272.8 -Dpb=2781.9 -Dpc=104.6
-Drobotmodel=13272.8,2781.9,104.6 -Dg19=0.132,0.071,0.164 -Dcontact=0.05 -Ddropx=0.95
-Dcollide=0`, the fitted window, VOC 13.45, the hub's window file; 8 seeds × 120 bursts; it
matches holds within ~10 ms and travel within 5 ms). The window keeps learning in it, so these
are the numbers once pollen 3 / 4 are aimed right. Travel spread 20 ms (the middle case):

| Option | Scatter 100: pollen 1 → 4 | IN / burst | All 4 | Scatter 150: pollen 1 → 4 | IN / burst | All 4 |
|---|---|---|---|---|---|---|
| Now | 832 ms | 3.12 | 36% | 857 ms | 3.12 | 35% |
| **`POLLEN_LEAD_S = {0, 0.095, 0.037, 0.11}` (on the robot since 19 Dec evening)** | **764** | **3.22** | **43%** | **773** | **3.13** | **37%** |
| Same + `POLLEN_TOL_RPM` 30 | 808 | 3.15 | 40% | 831 | 3.19 | 40% |
| Same + `POLLEN_TOL_RPM` 90 | 749 | 3.02 | 31% | 757 | 3.04 | 33% |
| `POLLEN_TOL_RPM` 30 only | 895 | 3.19 | 39% | 917 | 3.19 | 41% |

The per-pollen travel against now, for the three travel spreads tried (9 / 20 / 40 ms):
**41–94 ms shorter**, IN per burst −0.11 to +0.15 (−0.05 / −0.11 at 40 ms, +0.10 / +0.01 at 20,
+0.15 / −0.01 at 9). How much it is worth depends on how much the travel really varies: the logs
can't tell that apart from the detection's own timing noise. Pollen 3's speed is the loose one
in every case (± 90–170 rpm in the simulator, ± ~55 seen on the robot).

What would cut more: a pollen held at the same spot every time (less travel spread lets the
lead be exact), or more flywheel power near 4400 rpm (second motor, faster gear).

### 21 Dec: 2/2, where the misses come from, and what the mech needs for 4 of 4

**No random landings.** The team expects none since the shooter's screws were tightened, and the
18:23 log (128 reported pollen) fits 0% best. Both sims now use 0 (`PhySim2 -Drandom` default, the
game sim's `FW.wild`).

**The misses are per pollen, not per burst.** Fitted with one share of the scatter that moves a
whole burst together (where the robot stood, the battery) and one per pollen, the log fits best
with ±60 rpm per burst and ±120 per pollen (window 4189–4569 seen rpm, −logL 77.0; per pollen only:
±150, window 4169–4590, shifts 0 / +50 / −45 / −117, −logL 78.1). In the log, pollen 3 at a seen
4329 went IN 6 times and LOW 4 times with the same timing. At the 33 in ring and 68°, 100 rpm is
2.26 in of landing distance, so ±150 rpm is ±3.4 in and the window is ~9.5 in.

**2/2 does not work** (runs at 5% random, before the team ruled random out). It got 2.1–2.6 IN per
burst against 3.2–3.25 for per pollen, and only ~60–120 ms faster. Each pollen takes ~325 rpm (true) and
the motor wins back ~100 before the next one with the supply running, so the second of a pair
leaves 200–325 rpm slower than the first. Close pollen also look like one hit (count unsure in ~2
of 3 bursts). Aiming pollen 2–4 lower barely saves time (150 rpm lower: ~45 ms faster, and
2.27 IN): most of the ~750 ms is the supply bringing each pollen up, not the flywheel.

**What 4 of 4 needs** (by hand: every pollen aimed at the window centre, no random landings):

| Landing scatter per pollen | Speed error as now (±25 / 46 / 127 / 102) | Every pollen's speed ±25 rpm |
|---|---|---|
| ±150 rpm (now, ±3.4 in) | 3.12 IN, all 4 37% | 3.33, 48% |
| ±100 rpm (±2.3 in) | 3.57, 63% | 3.84, 85% |
| ±80 rpm (±1.8 in) | 3.70, 73% | 3.95, 95% |
| ±60 rpm (±1.4 in) | 3.78, 80% | 4.00, ~100% |

The speed error of pollen 3 and 4 comes from how far each pollen sits from the flywheel when the
supply restarts (`-Dg19s`, ±20 ms of supply running now): sometimes one arrives early, while the
flywheel is still recovering.

**Mech changes, simulated** (the robot's own code in PhySim2; no random landings; 6 seeds × 80
reported bursts, the last half; 13.45 V unless noted; "scatter" = landing scatter per pollen,
"steady feed" = ±5 ms instead of ±20; "N×" = flywheel inertia N times today's ~9e-5 kg·m²):

| Change | IN / burst | All 4 | Pollen 1 → 4 |
|---|---|---|---|
| Now, per pollen | 3.13 | 35% | 758 ms (12.6 V: 1154) |
| Scatter ±100 / ±60 / ±30 | 3.60 / 3.73 / 3.77 | 64 / 75 / 76% | 743–774 ms |
| Steady feed | 3.27 | 46% | 775 ms |
| 2 motors | 3.11 | 35% | 791 ms |
| 2× / 3× flywheel | 3.16 / 3.10 | 36 / 35% | 869 / 910 ms |
| Supply 30% faster | 2.66 | 16% | 630 ms |
| **Scatter ±60 + steady feed** | **3.90** | **91%** | 791 ms (12.6 V: 3.68, 72%, 1082 ms) |
| **Scatter ±60 + steady feed + 2 motors + 2× flywheel, 12.6 V** | **3.98** (13.45 V: 3.86) | **98%** (86%) | 822 ms (13.45 V: 887) |
| Nonstop, now | 1.13 | 0% | 219 ms |
| Nonstop, 3× flywheel + 2 motors (scatter now / ±60 / ±30) | 2.80 / 3.56 / 3.71 | 24 / 61 / 72% | 220 ms |
| Nonstop, 5× flywheel + 2 motors, scatter ±60, steady feed | 3.81 (12.6 V: 3.67) | 82% (68%) | 221 ms (235) |
| Nonstop, 8× flywheel + 2 motors, scatter ±60, steady feed | 3.90 (12.6 V: 3.83) | 91% (84%) | 221 ms (235) |
| **Nonstop, 5× flywheel + 2 motors, scatter ±30, steady feed** | **4.00** | **100%** | **220 ms** |
No single change does it: the landing scatter and the feed spacing both have to come down. The
2 motors and the heavier flywheel then keep it on a tired battery. The only 4.00 in these runs is
nonstop, at 220 ms (3.6× faster than per pollen): 5× flywheel, 2 motors, steady feed and ±30 rpm
(±0.7 in) landing scatter. A heavier flywheel alone
dips less per pollen but recovers just as much slower, so per pollen it only adds time. Nonstop,
it is what makes the burst ~3.5× faster (at 5×, each pollen takes a fifth of the speed). In the
nonstop runs the hit count is unsure in most bursts (the dips run together), so reports would
need a sensor at the shooter entry.

**Mech, in order:**
1. **Find the landing scatter's cause** (no parts needed). Shoot single pollen from one marked spot,
   the flywheel fully back to speed each time: the same pollen 10 times, then 10 different pollen.
   Mark where each lands. Same pollen tight but different pollen spread → the pollen differ (size,
   weight 24–25 g, foam): measure and sort them, or make the squeeze independent of size (below).
   Same pollen spread too → the shooter: hood flex, the dot anti-slip fabric (a pollen meets dots or
   gaps), or the pollen entering off centre.
2. **Squeeze every pollen the same.** 0.1–0.2 in of compression is ±33% around 0.15 in, so a
   2.8 in pollen that is a little bigger or smaller leaves at a different speed and spin. A rigid
   hood set to one compression, or a spring-loaded (floating) hood that presses with the same force
   whatever the size; side guides that centre the pollen on the flywheel; one uniform grip layer.
   Target: under ±1.5 in of landing spread (±60–80 rpm).
3. **Hold the next pollen at the same spot every time.** A stop (gate) just before the flywheel
   that each pollen rests against, opened for one pollen at a time, so each arrives the same time
   after the release (target ±5 ms). If `ballin` is a gate there, it may already be that stop.
4. **Then 2 motors on the flywheel**, and a heavier flywheel: 2× is ~75 g of steel ring at 35 mm
   radius; 5× is ~300 g, 8× ~525 g. It spins up from rest that much slower, so keep it spinning in
   a match.
   After any flywheel change: a Shooter Test run, and the hit thresholds scale with it
   (`SHOT_ON_RPM`, `SHOT_POLLEN_RPM` and the others, ÷ the inertia factor; the sim does this, `-Ddetscale`).
   At ~5× one pollen takes only ~70 rpm, under two of the hub's 43 rpm steps: plan a sensor at the shooter entry.
   Parts for steps 2–4 are drawn in the 3D model (PASSDOWN "New shooter in the 3D model"), not built.

Feed model for these runs (`-Dg19run=0.097,0.072,0.067`): a pollen needs that much supply running
after the one before it when the supply did not stop (the 19 Dec nonstop logs), and the 18:23
numbers (`-Dg19=0.132,0.071,0.164`) when it did, so a stop and restart costs the extra travel.
The full command: `sh tools/physim/run.sh learn 80 101 13.45 -Drandom=0 -Dwindow=<hub window file>
-Dpa=13272.8 -Dpb=2781.9 -Dpc=104.6 -Dg19=0.132,0.071,0.164 -Dg19run=0.097,0.072,0.067 -Dg19s=0.02
-Dcontact=0.05 -Ddropx=0.95 -Dcollide=0 -Dlo=4169 -Dhi=4590 -Dsigma=150 -Dshift=0,50,-45,-117
-Dbias=7,-15,-41,0`, plus `-Dsigma=60 -Dg19s=0.005 -Dmotors=2 -Dinertia=2 -Dperpollen=0` for the
changes (`run.sh` now also compiles `web/`). Since 22 Dec: `-Dloop=0.025` is the robot's loop time with the drive, and `-Ddropx=0.6` is what one
pollen really takes in the logs (~300 rpm); the 0.95 above (~490 rpm) came from counts that missed pollen.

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

**Why no controller gets 4 of 4 here (19 Dec).** From pollen 1's touch to the end of the burst the
flywheel already gets full power (bang-bang: `u = 1.0`, never lower). Near 4450 rpm the motor is
close to its top speed and adds only ~70–125 rpm in a 70–100 ms gap, while each pollen takes
~200–290. The physics of the simulator (19 Dec flywheel, 1 motor) with the start speed forced:
pollen 1 → 4 spans 550–850 rpm for any start 4400–4950, against a ~320 rpm scoring window. The best
start gives 1.24 / 1.32 / 1.44 IN per burst at 12.5 / 12.9 / 13.4 V and under 1% all 4 (the robot
got 1.27, 0 of 26). Best start speed, nonstop, from the simulated contact speeds (`-Dmotors`,
`-Dinertia`):

| Flywheel | Pollen 1 → 4 | IN per burst | All 4 IN |
|---|---|---|---|
| Now (1 motor) | 773 rpm | 1.32 (start beyond reach) | 0% |
| 2 motors | 280 | 2.34 | 11% |
| 3× heavier flywheel | 314 | 2.25 | 9% |
| 2 motors + 2× / 3× heavier | 203 / 154 | 2.53 / 2.63 | 16 / 19% |
| No speed loss at all | 0 | 2.78 | 23% |

The last row is the ceiling for any method: ~27% of pollen land at random, and the scatter is ±117 rpm.
Per-pollen control got 2.67 and 22% on the robot (19 Dec test).

**Mechanical options, sized (19 Dec).** Each pollen takes ~1 J out of the ~10 J the flywheel stores
at 4450 rpm (≈5% of its speed). The model says the roller tops out at ~4730 rpm at 12 V, where a
bare 6000 rpm motor would not. At 4450 rpm, about 60% of what the motor can still add is lost to
drag in the drive and roller (the 10T:10T chain runs ~4700 rpm). Simple flywheel model, 12.9 V,
nonstop, best start speed:

| Change | Speed gained per second at 4450 | Pollen 1 → 4 | IN per burst | All 4 IN |
|---|---|---|---|---|
| Now | 1126 rpm/s | 676 | 1.33 | 0% |
| Roller / drive friction halved | 2354 | 502 | 1.68 | 2% |
| Roller geared up 1.5:1 (motor nearer its best power) | 1956 | 595 | 1.52 | 1% |
| Both | 3184 | 392 | 2.00 | 5% |
| 2× heavier flywheel | 563 | 398 | 2.00 | 5% |
| 2 motors | 4708 | 75 | 2.69 | 20% |
| 2 motors + 2× heavier | 2354 | 61 | 2.74 | 22% |

(The full simulator, where the robot plans with the 1-motor burst drop: 2 motors 2.34 / 11%.)
Per-pollen in the simulator: 1.5:1 gearing 2.59 / 18% in 0.62 s (now 0.86 s); 2 motors 0.56 s.

For 4 of 4 the landing matters more than the speed. With every pollen at the window's centre:

| Random landings | Scatter ±117 rpm (now) | ±80 | ±50 |
|---|---|---|---|
| 27% (now) | 2.78 IN, 23% all 4 | 3.15, 38% | 3.28, 45% |
| 15% | 3.02, 32% | 3.45, 55% | 3.60, 65% |
| 5% | 3.22, 42% | 3.69, 73% | 3.86, 87% |
3. **Flywheel:** held at the start speed until pollen 1 hits, then full power, never above the
   start speed (a late pollen doesn't leave faster than pollen 1).
4. **Start speed:** the scoring window's plan, the start with the most pollen expected IN
   (`ShotWindow.plan`, using the learned burst shape: how far below pollen 1 each pollen leaves).
   At most `BURST_START_HEADROOM_RPM` (150 rpm) below full power on this battery.
5. **Counting (then; since 23 Dec night such a burst teaches nothing):** a burst with fewer than 4 pollen counted teaches the window pollen 1 only. Pollen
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

## Drive, position and battery (20 Dec 2026)

**Backup before this:** git tag `robot-leads-before-odo` (6b65383, POLLEN_LEAD_S 0.095 / 0.037 /
0.11 installed) and `ftc33541-backups/20261220_leads_before_odo/` on the laptop (APK, settings,
working-tree diff); on the hub, the `*.before_leads` copies of the pidf and dec19b window
files are identical to the files in use (md5 checked 19 Dec, after the last install).

**Position.** Two goBILDA 4-bar odometry pods (32 mm, 2000 counts/rev; CAD part 3110-0001-0002)
plug into a **goBILDA Pinpoint** odometry computer (forward pod → X port, sideways pod → Y port),
and the Pinpoint into an I2C port (team, 20 Dec). A pod plugged straight into an I2C port can't be
read: the plug fits, but an I2C port talks a different signal. Add the Pinpoint to the
configuration on its I2C port as "goBILDA Pinpoint Odometry Computer" (any name: the code finds it
by type). The Pinpoint reads both pods and its own gyro ~1500 times a second and keeps the pose
itself. A thread reads it every 20 ms (`subsystems/PinpointReader`, `ODO_PERIOD_S`, ~10 ms per read, which
the loop doesn't wait for) and carries the pose on with the last speeds in between.

**Heading = the Pinpoint's own gyro.** No other gyro is used: the hub IMU was dropped on 19 Dec
and the navX2-Micro `gyro` was removed on 20 Dec (it never answered on any port or hub). If the
Pinpoint stops answering, the heading is lost with the position: driving falls back to
robot-centric and the heading hold and counter hit stop. Delete `gyro` from the configuration;
the code no longer asks for it.

**Configuration.** The Pinpoint is on Control Hub I2C bus 1 and answers (since 20 Dec, ~13:30
hub time). `color` (Control Hub bus 0) is still configured and has initialised without errors since
13:28. Each physical I2C port is its own
bus (port 0 = bus 0, port 1 = bus 1, ...): the configuration's bus must be the port the device is
plugged into. Bus 0 is shared with the hub's built-in IMU (BHI260AP, address 0x28), which is fine
for devices with other addresses.

**A silent I2C device can hang the hub.** On 19 Dec (13:22 hub time) the Pinpoint didn't answer
on its configured bus. The setup's start screen read it in a tight loop, and after a burst of
failed reads the Control Hub stopped answering, taking the Expansion Hub with it. Restarting the
robot app cleared it. Now the Pinpoint is checked once at init (device version). If it is
silent it is reported with its hub and bus, and TeleOp and Auto ask again once a second until START (since 26 Dec; before: never again in that run). The setup's loops are paced, and TeleOp drops to one read a second if the Pinpoint
stops answering.

**Before the first use, run "33541 Odometry Setup"** (or [Auto Calibrate](#auto-calibrate-24-dec-2026), which needs a wall and measures more)**:**
The drive motors do the moving and the gyro counts the turns; nobody turns or pushes the robot by hand
(since 22 Dec: by hand its middle wanders). Put it on the tiles with ~3 ft free all round, keep it still at
INIT, press START. Gamepad 1:
1. **Hold A**: it turns 3 times left, then 3 times right on the spot. How far each pod rolled per turn is how
   far it sits from the point the robot turns about. Did it turn left first? A = yes, X = no.
2. **Hold A**: it drives ~20 in forward and stops. Did it go forward (intake first)? A = yes, X = no. A turn
   alone can't tell "forward pod on the left, counting forwards" from "on the right, counting backwards";
   this drive settles it.
3. **Hold A**: it drives ~20 in left and stops. Did it go left? A = yes, X = no. The same for the sideways pod.
4. **Y saves.** Optional first: hold A for 2 more turns (its position must stay within 1 in), or drive around
   with the sticks and come back to the same place (the position must come back to 0).

- **Letting go of A stops the robot at once**, holding it again goes on. The sticks drive it slowly at any
  time to make room; in the middle of a movement that starts the movement over. B starts from the beginning.
- **The questions matter.** If a motor direction and a pod direction are both wrong, the numbers look right
  to the robot. X stops the setup and says what to change.
- **An uneven floor doesn't stop it** (22 Dec): pods that miss counts give a warning and it goes on. If a drive
  doesn't show which way a pod counts, hold A to try again, or press **Y = use it as it is**.
- Only wiring mistakes stop it, with the reason: pod plugs swapped, Pinpoint upside down, the robot doesn't
  turn, or you answer X. Those would make the robot run away.
- About 25 s of driving. In the drive simulator (13 robots) it measures both pods within 2.5 mm with four
  equal motors. With one or two weak motors it finds another turning point 8–23 mm beside the middle. The
  position is still right: it is then the position of that point. (`OdometryCalibrationTest` runs the real code on made-up robots.)

**21 Dec: the counter hit flew off towards a push.** Before 21 Dec there was no step 3: the
sideways pod's side came from the CAD (ahead of the middle when the forward pod is on the left).
If the robot is built the other way, that guess flips the pod's direction and its offset together.
Turning in place still reads right, so the spin check passes, but a push sideways reads the
other way: pushed left, the odometry says right, and the counter hit drives further left, at full
power, and keeps going. More PID gain can't fix that: it only pushes the wrong way harder.
- All 16 ways the pods can be mounted (each pod on either side, counting either way): the old
  setup reads 8 of them backwards sideways, the new one reads all 16 right.
- `tools/physim/drivesim2d.py backwards` (standing hits, counter hit on): with the right odometry
  every hit is back within 0.2 in. With the sideways pod backwards, every hit, even a small bump
  or a hit from the front, ends 85–128 in away at 43–57 in/s.
- **22 Dec: the other half of it was the strafe itself.** The logs only show that the strafe motors and the
  sideways pod disagreed. With left / right wired the wrong way round (see "Drive motors"), the setup pushed by
  hand on 21 Dec made them agree by having the pod backwards too, so the position was mirrored sideways. With
  the wiring right, that setup would run away again, so TeleOp doesn't trust the directions in it: see the next part.
  **Correction, 22 Dec 11:05:** the new setup, driven by the motors, found the same direction for the sideways pod as the
  one pushed by hand. So the 21 Dec directions were most likely right, and only the motors were wrong.
- Not added: a guard that stops the counter hit when it speeds away from its spot. Without
  encoders on the drive motors, a robot shoving ours looks the same, and in the sim it tripped
  in 79 of 396 runs of real hits, shoves and pins, even only beyond 20 in from the spot.

**Any setup works (22 Dec 2026).** With an old setup, or one saved "as it is", the first ~0.4 s of clear driving
forward and sideways show which way each pod counts (`subsystems/PodDirections`). A pod that counts backwards is
turned round for this run, with everything it counted so far. The counter hit waits for that; the Driver Station
line "Pods" says what is missing. Nothing is saved. With a checked setup, "the other way" means the motors are
wired wrong: the counter hit stays off.

**The position: pods + prediction + walls (22 Dec 2026).** Team: "our site is not perfect, it will always go slightly off and
exceptionally off". Two corrections are added to what the pods count. Not tried on the real robot yet.

- **Prediction (team idea, `subsystems/PositionBlend`).** From the drive powers and the battery it works out how fast the robot
  should be going. The weight isn't a fixed number: a pod that rolls is far more exact than any prediction, so it counts 100 %. The prediction
  takes over where a pod can't be right:
  - **A bump:** the pod stops and starts again faster than a robot can. It was off the floor, and the way it missed is put back.
  - **A blind pod:** it counts nothing one way (ours, backward, on the morning of 22 Dec) although the motors push and the robot shakes. After two such signs (five
    if it has rolled 24 in that way in this run: on 23 Dec two pushes against something put 17 in back that the robot never drove) the
    prediction counts 100 % that way, with what was missed before. Found once, one sign is enough until it rolls 24 in again. The Driver Station line "Predicted" names the way.
- **What was wrong with the first try** (22 Dec 10:55, commit `07906c6`, taken out as too inaccurate): it took the motor's data sheet, 93 in/s
  without friction, and went 35-92 % too far. The new numbers are fitted to our real drives: 71 in/s forward, 66 sideways, with lag and friction
  (`ODO_PREDICT_*`). Off by 6-7 % over 0.2 s, 9-10 % over 0.4 s, 14-22 % over 1 s. So good for a bump, only rough for a blind pod.
- **Walls (`subsystems/FieldWalls`).** The pods only add up, so every small error stays. A wall is where it is:
  - Push square against a wall for 0.3 s: the distance to that wall is corrected, if the position is off by no more than 2 in + 3 % of the way since the
    last wall, 8 in at most (1 % before 23 Dec: pushes 4-5 in off were not used; without the 8 in a robot 20 in from a wall was taken for it after a long drive).
  - Not where a flower may be in between: it stands 4 in into the field, right beside the far shooting place, and was taken for the wall.
  - **From wall to wall the pods count 144-149 in, not 141** (all 12 long logs of 22-23 Dec), so every crossing ended 4-6 in beyond the wall. Now the robot learns that in
    every run from its own crossings (at most 8 %, two crossings at least) and takes it off. The line "Walls" shows it.
  - A position beyond a wall is moved back onto it. If the robot drives on "through" it, there is no field here (or it didn't start with its back on
    the wall): the walls are off for that run, and the line "Walls" says so.
    That takes 24 in of corrections, up to 60 in after a long drive (in the replayed logs a limit of 36 in switched off the walls of a real field).
  - **Gamepad 2 left trigger and left stick held down 0.5 s, standing flat against a wall:** "I'm at the wall", for big errors. It rumbles when used.
  - **Measure with a tape:** the field wall to wall (`FIELD_SIZE_IN` 141) and the robot from its turning point to its front, left and right
    (`ROBOT_*_IN`). Until then those three sides may be 2 in wrong (`ROBOT_SIZE_UNSURE_IN`), and an error smaller than that is left alone. Then set it to 0.
- The heading is never changed, the counter hit still measures with the pods' own count, and nothing is saved.
  `ODO_PREDICT` / `WALL_FIX` = false: off.

Walls before and after 23 Dec, simulated: the real drives of 5 logs once more on a field with walls, with pods that count wrong (the true way of those drives is not known, it is
rebuilt from the logs). Position error in the later part of the run, in 90 % of the time smaller than (in):

| Pods | Before | Now |
|---|---|---|
| 4.5 % too far, shaky 2 % | 7.8 | 6.4 |
| 4.5 % too far, shaky 1 % | 5.4 | 3.8 |
| right, shaky 2 % | 8.0 | 7.3 |
| right, shaky 1 % | 5.4 | 4.4 |

The middle error hardly changes (2-4 in). Better only with a fixed point in the field: the Limelight on the hive's tags, or "I'm at the wall" now and then.

Real drives of 22 Dec (forward pod blind backward). Nobody measured where the robot really was, but it can't leave the field: its turning point
stays within ~128 x 128 in. Smallest square that holds the whole way (in, walls not used):

| Log | 11:06 | 11:08 | 11:09 | 11:10 | 11:13 | 11:16 (9 min) | 11:30 | 11:36 | 11:53 |
|---|---|---|---|---|---|---|---|---|---|
| Pods alone | 149 | 89 | 185 | 196 | 183 | 418 | 164 | 113 | 203 |
| With the prediction | 126 | 91 | 153 | 133 | 148 | 188 | 157 | 104 | 234 (pod rolled by hand in between) |

Simulated, 24 drives of 60 s for each kind of pod, 12 kg robot (`fieldsim.py`), how far off (in): average (worst)

| | Pods alone | Pods + prediction + walls |
|---|---|---|
| Good pods | 1.0 (6.2) | 0.9 (4.9) |
| Uneven tiles | 4.0 (16.1) | 2.1 (8.5) |
| Bumps that lift a pod | 18.1 (57.1) | 6.5 (36.6) |
| Forward pod blind backward | 90.6 (278) | 39.2 (216) |

- **A blind pod must be repaired.** 39 in off is better than 91, but useless for a shot from a distance.
- **Not proven:** that our robot shakes when it pushes on a wall (the prediction needs that to tell "blind" from "standing"). In the simulator
  it doesn't matter; a log of 3 s pushing against a wall forward, sideways and backward would show it.
- The log has what was added: `predict_x`, `predict_y`, `wall_x`, `wall_y`.
- **More would need parts.** Best first: a forward pod that counts both ways (ours does again since 22 Dec 12:46). Then the encoder cables of only RF and RB (our drive motors have encoders, both
  are on the Control Hub that is read anyway): with the gyro that is a second odometry. A Limelight sees the AprilTags and removes every error that added up.

**The counter hit measures with the pods' own count (22 Dec 2026, team idea).** From the moment it locks its spot it adds
up the raw counts of the two pods itself (`subsystems/PodCount`) and drives back by that, not by the position on the
field. The field position (with the Limelight's fixes, if there is one) has a share of 30 % (`HOLD_FIELD_WEIGHT`, 0 = pods
only), and none while it is impossible: it leaps faster than a robot can move, it is outside the field, or it is more than 4 in
from what the pods counted (`HOLD_FIELD_APART_IN`). Then the state line says "pods only". A leap never moves the spot
(`control/HoldSpot`).
- **A failed Pinpoint read is thrown away.** It comes back as all zeros, and the code took that for the position (0, 0): position and
  heading froze for 1-2 s each time (22 Dec logs). Now it reads again at once, and only after 5 failures in a row
  once a second.
- **A pod that is blind in one direction.** On 22 Dec the forward pod counted nothing going backward, so a hold that had to
  back up never saw itself arrive. The counter hit now stops pushing a way the pod has not counted in yet after 0.15 s of the
  pod standing still, until the driver has driven that way once and it counted. (`984ddfc`: 0.4 s, and it also took being
  shoved the other way for a blind pod, so it gave up in directions not driven yet.) The way it can't undo is left out, so the
  other way keeps its full power (`984ddfc`: 0.06-0.11 sideways where 0.8-0.9 was due). Driving shows it too (two tries with room behind). The line "Pods" says so. In the
  22 Dec logs only BACKWARD was ever flagged; in 200 simulated drives a pod on the floor never was.
- It can't make up for that pod: pushed forward, the robot stays there until the pod is repaired.

**22 Dec: tuned on a simulated robot that drives like ours.** `tools/physim/drivereplay.py` replays the drive powers of real
logs in the simulator. The simulated robots drove 1.35-1.5 times as far as ours: ours has about twice the gearbox friction and
its loop takes 26 ms, not 12-18. `TEAM` (now `WOOD`, see "Aluminium or wood" below) in `drivesim2d.py` are six robots around ours (sideways now 1.00 x, forward 1.17,
turning 1.21), `SWING` four that swing with the 20 Dec gains like ours did on 21 Dec.

| Simulated, robots like ours | `984ddfc` | now |
|---|---|---|
| Hit: back on its spot after (average) | 0.97 s | 0.83 s |
| Hit: past its spot (worst) | 0.10 in | 0.03 in |
| Hit: turns back past the heading (worst) | 0.5° | 2.0° |
| Auto aim / heading: ends this far off, average (worst) | 0.60° (1.72) | 0.08° (0.28) |
| Auto aim: within 1° for good after (average) | 1.26 s | 0.52 s |
| Standing still: swing (worst) | 0.77° | 0.81° |
| The same with a hub loop of 37 ms (worst, with `SWING`) | 16° | 2.4° |
| Broken forward pod: drives backward past its spot (worst, with `SWING`) | 9.2 in | 0.3 in |
| A robot stops close to our spot after a short hit: ours touches it for more than 3 s (15 robots) | 33 of 225 | 4 of 225 |
| Good pods, not driven yet: hits not undone (with `SWING`) | 15 of 130 | 0 of 130 |

- **Turning speed from the Pinpoint's gyro (team idea).** The gyro's turn rate was only the damping of the heading hold. Now the hold
  and the auto aim control that speed (`control/TurnLoop`): the further off, the faster, but slow enough to brake in time (8.5 rad/s per
  rad, 9 rad/s²); then the power for that speed plus 0.10 per rad/s the gyro says it is too slow (0.18 until 23 Dec, see "Fast swing"). If friction holds it (ours needs
  0.10-0.12 turn power to start), the push grows. It reacts less to an old reading than the damping before (0.24), so a slow
  loop makes it swing much less. Still swings fast on the real robot: lower `TURN_PER_RAD` (7).
  Light robots turn up to 4° past the target after a 100° turn (was 1.6).
- **The gyro can't tell forward and sideways speed,** so it can't stand in for a broken pod. Those speeds are what the pods counted
  since the last read, now without the 0.6 filter (~17 ms fresher), with the position hold at **0.26 / 0.036** (was 0.215 / 0.035).
  The Pinpoint also works out speeds from the pods itself. In the simulator they save another 2 %, but only if they are at most ~20 ms
  old and not noisy, and we found no figures for that. The log now has both to compare (`vx`, `vy`, `pp_vx`, `pp_vy`, and `turn_rate`).
- **Pin guard from 0.35 in** (`PIN_MIN_IN`, was 0.75). A robot that stopped 0.3-0.75 in from our spot was pressed on with ~0.2 power and never let
  go. Others pushing or pinning ours: still never lets go (0 of 120), and no check in 540 ordinary runs.
- The supply's speed is only read while it runs. The hub's loop went from ~20 to ~26 ms with the build of 22 Dec 09:53, most likely
  from reading it every loop for the log. The next log shows if that was it.
- `python drivesim2d.py hold` runs the last rows of the table again. Not tried on the real robot yet.
- **Aluminium or wood (22 Dec, team: the robot was a wooden prototype and is aluminium now, ~12 kg).** Six robots each: `ALU` (12 kg, the rest
  fitted to 65 real drives of 22 Dec: forward 1.08 x, left 0.99, turning 1.18) and `WOOD` (the 19 kg robots of the table above: a wide guess, no log is known to
  be from it). Last word `alu` or `wood`: `python drivesim2d.py hold alu`, `aim`, `pins`, `drivereplay.py`, `fieldsim.py out.txt alu 24`; without it, both.
  The gains above also hold on the light robot: auto aim within 2° after 0.15-1.1 s and no swinging, the pin guard never presses for more than
  0.8 s. A 150 N hit on a corner spins it 46° (worst 83°) and it takes 2.2-2.5 s to come back: it is light and has little grip.

**21 Dec: the heading swung back and forth standing still.** The 21 Dec hub logs show it
swinging ±1.5–3° about 6.5 times a second while holding the heading. It started mostly right
after driving, but sometimes on its own 10–40 s later; with the flywheel running it didn't.
Cause: the hub loop is slower than the sim had it. It's ~12 ms, plus ~6 ms on the loops that
read the Pinpoint (every ~30 ms), so the turn rate the damping (KD) acts on is ~30 ms old. At
KD 0.36 it overshoots, which starts the next swing. The sim now has the robot's loop
(`REAL` in `drivesim2d.py`, `python drivesim2d.py real`): the motor powers go out at the end of
the loop, and the Pinpoint reading is ~5 ms old. The builds that turn more easily than modelled
swing like the robot did. The heading gains were searched again with those 6 builds added to
the 11:

| | 20 Dec | 21 Dec |
|---|---|---|
| HEADING_KP / KD | 2.2 / 0.36 | 2.2 / 0.24 |
| HEADING_KS / DEADBAND | 0.035 / 0.27° | 0.017 / 0.09° |
| HEADING_BRAKE_KD / LOCK_RATE | 0.23 / 0.41 | 0.16 / 0.47 |
| standing still, robot loop (worst) | 15.4° swinging | 0.55° |
| back within 2° after a hit, robot loop | 1.56 s avg | 0.54 s avg |
| back within 2° after a hit, 11 sim robots | 0.66 s avg | 0.59 s avg |
| let-go full turn, robot loop | swings for 2 s | still after 0.5 s |
| heaviest sim robots: swing back past after a hard hit | 1.4° | 5.5° |

What it costs: on the heaviest sim robots (18–20 kg, slow loop), a hard hit swings the heading
further back past its target, and a small let-go turn is still 0.06 s later. A KD of 0.30
already swings on the lightest-turning build, so 0.24 keeps some margin. The position hold and
the pin guard are unchanged. Re-checked with the new gains:
- **Pin guard** (`pins`): lets go in 11 of 11 when ours presses on a robot that stays, 1.1–2.4 s
  after touching. It never lets go when others pin or push ours. 0 false let-gos in 396 ordinary
  runs, also with every gain ×1.5.
- **Counter hit** (`backwards`): with the right odometry, every hit is back within 0.2 in.
- **Backwards-heading guard:** no false trips. It catches an upside-down Pinpoint a little later
  (above).

Without any setup there is no position and no counter hit; with an old or rough one the counter hit waits until
the pods and the motors agree. So a pod that counts the wrong way can never push the robot off. Field-centric and the heading hold work without it (20 Dec): they
need only the Pinpoint's gyro, which zeroes itself at INIT (keep the robot still then).
Field-centric "forward" is the way the robot faces when START is pressed (or at gamepad 2 left trigger + back).

**Backwards-heading guard (only without the setup).** The setup checks which way the gyro
counts, so a set-up robot doesn't use the guard at all. Without it, nobody has checked that the
Pinpoint is the right way up; upside down its heading runs backwards, and the heading hold would
keep turning the robot the wrong way. If the hold pushes hard one way (≥ 0.4) while the gyro says
the robot turns fast (≥ 1.5 rad/s) the other way for 0.2 s, without slowing below 80% of the
fastest turn in that push, the heading may be backwards. First time: heading hold and field-centric
pause for 2 s (a long shove from another robot looks the same). Second time: off for the rest of
the run; telemetry says so and the hub log gets a line. Simulated (`tools/physim/drivesim2d.py`,
11 robots): no false trips on hard hits or fast turns; a 0.5 s shove only pauses it; an
upside-down Pinpoint is caught after 91–131° the wrong way (after a let-go full-speed turn,
175–196°). It was 75–111° before the 21 Dec heading gains, which turn less hard.

**Limelight: the hive's tags (23 Dec, optional).** With a Limelight 3A named `limelight` in the configuration the robot knows where it
stands on the field from the AprilTags under the hive's raised cell (`subsystems/HiveTags`, `FieldFix`): position, shot distance, aim, shot
light, maps and Auto all use it. Simulated and checked against 187 real pictures of our camera; **not driven with yet**.
- **The flip (24 Dec).** A flat tag fits two poses, and a camera sometimes takes the wrong one: FRC robots swing and aim wrong from that. Our real pictures have one such flip,
  and with a model of the camera (tag corners on 640 x 480 pixels) a third of the tags flips 30 in straight in front of the hive. What protects us:
  - Only the tags' **places** are used, never which way a tag seems to face, and the robot's heading is the gyro's. A flipped tag then only looks a little too near or too far.
  - **The tag that doesn't fit the others is left out** (`HiveTags.leaveOut`): the four lie on one line (`LL_TAG_LINE_IN` 0.45), and facing as the gyro says all have to put the robot
    on the same spot (`LL_TAG_OFF_IN` 1.5). Only a minority can be left out. Two against two, or two alone that disagree: the picture doesn't count.
  - **The camera alone needs 2 s** (`LL_ALONE` 100 pictures) before it overrules the start spot or the gyro's heading, because a flip can last. Before: 0.3 s.

  Simulated with one tag 2 to 12 in wrong for 1.5 s at a time, 200 matches (before -> now):

  | | no wrong tag | wrong half of the time | wrong 80 %, 30 % of the tags covered |
  |---|---|---|---|
  | Shots: direction wrong by (95 %) | 1.9 -> 1.9 deg | 3.2 -> 1.9 deg | 3.5 -> 2.1 deg |
  | Shots: distance wrong by (95 %) | 0.8 -> 0.8 in | 2.2 -> 0.8 in | 2.2 -> 1.0 in |
  | Standing at the hive: place, worst | 3.1 -> 3.1 in | 3.1 -> 3.3 in | **20 -> 3.0 in** |
  | Start off the wall: heading, worst | 5.9 -> 4.1 deg | **22 -> 4.3 deg** | **23 -> 4.0 deg** |

  All real pictures that counted still count. The Camera line says "4 tags (3 count)" when one is left out.
- **The tags move when the hive tips**, so FIRST calls them unsuitable for the field position, and a field map is wrong after a tip.
  But a cell only has two places. The code tells from the tags' height whether the cell is up (49.9 in) or down (35.6 in) and so knows where
  each tag is. It doesn't use the Limelight's own field position or map.
- **The camera is trusted for the starting point (24 Dec, simulated only).** The pods need one, the camera doesn't. At INIT 15 pictures (0.3 s) that agree with each other say
  where the robot stands, not the INIT spot. The Driver Station says so if that is 2 in or more from the spot. Facing a hive with the back on the wall, that hive is
  the alliance's (gamepad 2 right stick click: the other). With START right after INIT it is found out while driving (since 26 Dec).
- **Not sure = not used.** The pods go on alone from the last sure place (or from the start spot) when: it sees only one tag; more than one tag doesn't fit the pattern on the hive
  (0.8 in; real pictures 0.18 to 0.43); they look turned by more than 12 deg against the gyro; they are 1.5 in higher or lower than they were at the wall (the hive tips, or the camera
  moved in its mount); the first pictures don't agree; or it would put the robot outside the field. The Camera line says "NOT SURE, so not used" and why. `LL_SURE_*`.
- **The heading stays the gyro's.** The real camera's place was steady to 0.15 in, but its heading wandered from -7 to +3.6 deg within 15 s with the robot standing still, and
  averaging doesn't help. So the start spot's heading is kept unless the camera is more than 12 deg away from it for 2 s, and then a long average corrects it
  (`LL_HEADING_FIRST`, `LL_HEADING_GAIN`). Until 24 Dec the robot's heading followed that wandering within 2 s.
- **The camera's own error** is learned at INIT with the back flat on the wall and kept in `33541_camera_dec25.txt`. It starts at the measured 1.0 in, each INIT at the wall moves it by a fifth of what
  is left, at most 1.5 in in all ([why](#auto-shots-the-cameras-right-distance-25-dec-2026-1000)). Further off the wall it changes nothing: the robot isn't at the wall then.
  **Camera taken off, turned, or its page's numbers changed?** INIT flat on the wall, then hold the **left stick down 0.5 s** before START (Auto: gamepad 1; TeleOp: gamepad 2 with its left trigger held): it is set by the wall again.
- **While driving** each sure picture (~48 a second, below 30 in/s and 1 rad/s) takes 10 % of the difference (`LL_GAIN`). More than 8 in off is believed after 25 pictures in a row.
- **Auto** starts from where the camera sees the robot, up to 12 in and 15 deg from the auto's spot (`LL_AUTO_IN`, `LL_AUTO_DEG`), and drives to its path from there. Further off: wrong spot or
  wrong alliance, the screen says so and the camera isn't used. On the way sure pictures count as in TeleOp (before: nothing over 8 in); more than 18 in off the path it stops, as before.
  Simulated: all ready autos, red and blue, from 10 in and 14 deg beside their spot: all get there, all bursts aimed.
- **Walls** correct again 1 s after the last picture with tags.
- **It sees** the raised cell from about 30 to 54 in, facing it. From the low end of a hive no tags can be seen; then the pods go on alone.
- Simulated (`CameraSim`; since 24 Dec with the real camera's errors: 2.4 in too far, wandering heading; the pods', the gyro's and the bad pictures are assumed).
  300 robots, middle / 95 %:

  | | before | camera trusted |
  |---|---|---|
  | Put down 0 to 4 in off the wall: distance from the wall wrong by | 1.9 / 3.7 in | 0.4 / 1.3 in |
  | ... sideways (mostly the heading, up to 4 deg crooked), after 15 s at INIT | 1.9 / 5.2 in | 1.0 / 3.0 in |
  | Standing 19 s at the hive: heading wrong by (95 % / worst) | 3.6 / 6.3 deg | 1.6 / 3.2 deg |
  | 6 shots a match: distance wrong by (95 % / worst) | 0.8 / 2.8 in | 0.8 / 1.3 in |
  | ... direction (95 % / worst) | 1.9 / 3.2 deg | 1.9 / 3.3 deg |
  | pods alone, for comparison: distance, direction (95 %) | 4.1 in, 6.3 deg | |
- **It rests between OpModes** (`subsystems/CameraRest`, 23 Dec: it was over 80 C and its mount is PLA, soft from about 60 C). While no OpMode runs, also right
  after the robot is turned on, the Limelight skips 100 pictures after each one (`LL_REST_SKIP`, its own "throttle" setting; 0 = never rests). At INIT
  it works fully again; aiming is the same. It does NOT rest while INIT waits for START. The robot never waits for it. **Tested with a fake Limelight only:**
  its guide doesn't say whether the 3A knows the setting. If not, the Camera line says "it can't rest" and all goes on as before. With no OpMode running
  its page is slow through the hub: that is the rest.
- **Old pictures are left out.** The SDK gives a picture a new time stamp each time it asks, so the same one counted twice and one from a rest would look new.
  Now the camera's own time counts, and the first picture after a pause is skipped.
- **Its page** (`http://limelight.local:5801`), pipeline 0: AprilTags 36h11, tag size 82.55 mm, 3D on, Stream Orientation Normal; LL Forward 0.096,
  Right 0, Up 0.212, Roll 180, Pitch 57, Yaw 0. If every aimed shot goes to one side, LL Yaw is the number to turn.
- **`tools/limelight/33541_biobuzz.fmap`** is a map for the Limelight's own page (there is no official one), made by `make_fmap.py`, with all four cells
  up. The robot doesn't need it. Another team's map has the same places for its one cell (1.3 mm).
- Log: `cam_x`, `cam_y`, `cam_deg`, `cam_high`, `cam_tags` (below 0: seen, but not sure), `on_field`. With `on_field` 1, x and y are the place on the field, not from INIT.

**Driving (control/DriveAssist).**
- **Field-centric.** A full stick is still full speed. At 45° to its own axes a mecanum can only do
  1/√2 of it, which is the wheels, not the code.
- **Heading hold.** Right stick let go while the robot still turns: it first brakes the turn
  (0.23 power per rad/s) and locks the heading only once it turns slower than 0.41 rad/s (at most
  1 s), so it never swings back to where the stick was let go. Then it controls the turning
  speed the Pinpoint's gyro reports (`control/TurnLoop`, 22 Dec, see above); within 0.09° it only stops
  the turn.
- **Resting (23 Dec).** Standing within 0.7° the turn motors are off, until the robot is 1.2° off or something turns it
  (`TURN_REST_DEG`, `TURN_WAKE_DEG`; 0 = never rests). Before, it kept pushing for the last 0.1-0.3°: friction holds the robot, the push
  grows for 2-3 s, it breaks loose, jerks past, and starts again. Logs of 23 Dec: turn power on 32-75% of the standing time, a jerk every
  1.4-2.6 s of it, up to 4° of swing. It rests only with the sticks let go and back on its spot, so driving, undoing a hit and the pin
  guard are as before. Simulated on 24 robots that jerk like ours (`drivesim2d.py still`): 1.6-2.8 jerks in 8 s -> 0, off its heading
  0.34-0.56° on average (was 0.33-0.41°), worst 1.0°. Not tried on the robot yet.
- **Fast swing (23 Dec).** The log of 14:03, fresh battery (13.8 V), shows a second wobble: ±1-2°, about 5 times a second, in 20 of 96
  standing seconds; in all earlier logs of the day together 2 seconds. Fitted from the logs, the robot answers turn power with
  ~84 rad/s² per full power at 12 V, ~30 ms late; the simulated ones the gains were tuned on with ~25. So `TURN_KP` was too strong: 0.18 -> 0.10.
  On 34 simulated robots that swing the same way (12 of them are now in the simulator, `quick`) resting alone was not enough (64% of the
  runs still swung), 0.10 stops it (1%). They aim faster standing (20° off: 1.32 -> 0.21 s, 90°: 0.86 -> 0.49 s); the older, slower-turning
  ones aim about as fast (at most 0.05 s slower standing), driving past at half speed 0.2 s slower. Facing the hive again after a hard corner hit takes 0.1-0.3 s longer.
- **Counter hit (standing only).** Sticks let go and the robot slower than 2 in/s: the spot and
  the heading are locked. Hit from any side (front, back, either side, a corner, a ram, a long
  shove), the robot drives back to the spot (0.25 power/in, 0.042 per in/s, 0.05 to start; still
  within 0.25 in) and turns back to the heading. An off-centre hit also turns it: then the
  heading hold gets the power first and the position hold what is left, but at least half
  (`HOLD_MIN_SHARE` 0.5; 0 = heading strictly first, 1 = shared equally, see the table below).
  While a burst shoots, the position hold may use only 0.3 power, so a hit doesn't pull the
  flywheel's battery down; the heading hold is never limited (aim).
- **Pin guard (rule G421).** PINNING = keeping an opponent from moving by contact, also against a
  wall or a field element, for more than 3 s: a MAJOR FOUL, and another every 3 s. The counter hit
  drives back to its spot, so if a robot shoves ours and then stays in the way, braced on a wall,
  ours would press on it for as long as it stays: **our** pin. When others push or pin **ours**,
  it must fight on. So when the hold has pushed for 0.6 s without getting back (0.35 in or more off its
  spot, slower than 1.5 in/s), it checks who is pushing whom:
  1. **Push nothing for 0.25 s.** Pushed away 0.3 in → a robot is pushing ours: fight on.
  2. **Back off gently (0.25 power, away from the spot) for up to 0.3 s.** It gets away (0.4 in,
     still backing at 4 in/s, not turning) → it was pressing on something that doesn't push: **let
     go**, the spot is here now. It can't → something pins ours on a wall: fight on.

  After "fight on" it checks again only after 2 s. Telemetry (and the field view) say "pressing on
  something? check 1/2", then "LET GO ..." or why it fights on, for 3 s; the robot log has a line
  for each. Closer than 0.35 in the hold pushes at most ~0.14 power, so a braced robot can still drive
  away. `PIN_GUARD = false` turns it off.

  Simulated (`python drivesim2d.py pins`, all 11 robots). A robot shoves ours and then stays,
  braced (from the front, the left, a front corner, back-left, or after a short hit): **let go 55
  of 55**, 1.1–2.5 s after it touched; pressing on it at most 1.1 s (without the guard: 3.7–4.9 s,
  until the end of the run). Others pinning ours on a wall behind or at the side (120 and 200 N for
  4 s, off-centre too): **let go 0 of 55**. Pushed 4 s in the open (70 / 100 / 140 N): let go 0 of
  33. In ordinary turns, stops, idle and standing hits (396 runs, also with every gain ×1.5) no
  check ever started, so the table below is unchanged. What it costs:
  - Each check stops resisting for 0.25–0.55 s, every 2–2.6 s while a robot keeps pushing ours: 70
    N for 4 s pushed the stiffest robot 3.2 in instead of 2.5.
  - It can't tell "ours returning into a robot braced on a wall" from "a robot that stopped pushing
    exactly during a check while ours rests against a wall". The second never let go in the sim
    (the check needs ours to back off freely, without turning), but if it did, ours would stay
    there instead of going back to the spot. A stick takes over anyway.
  - One of the 11 robots (noisy sensors, slippery wheels) was spun round by a 200 N, 4 s pin on
    a wall at its left with the guard and not without; the same robot is spun round without the
    guard when pinned on a wall behind it. That is the counter hit losing to a 200 N push, not the
    guard deciding wrong (it never let go).
  - Whether a referee counts it as a pin is their call. The guard keeps ours from pressing more
    than ~1 s on a robot that isn't pushing back.

  **To watch it:** open `tools/physim/drivesim2d.html` in a browser. It runs the same physics and
  robot code in JavaScript (checked against the Python sim: standing hits within 0.2 in, 0.6°,
  0.01 s). Drive ours with W A S D + Q / E or a gamepad, push it with a red robot (drag it or use
  the arrow keys), and replay the scenarios in slow motion. The two robots touch as real squares
  here, so the red one can shove, brace and pin.

  **A whole match:** `tools/physim/gamesim2d.html` plays a full BioBuzz match (30 s Auto, 8 s
  transition, 2:00 TeleOp) on the Competition Manual field: hive frame, cells and tipping, the 4
  flowers, gardens, loading zones, the human player's nectar and all 40 pollen. All 4 robots
  drive on the same mecanum, motor and battery physics, so pushes are limited by real traction
  and voltage (max push into a wall: 33541 83 N, the others 69–94 N). Every pollen and nectar
  rolls, bounces and flies (drag and topspin lift). Scoring, ranking points and LEAVE/PARK follow
  the manual. G410 (nectar into a flower before 1:00) and G421 (pins) are called as MAJOR fouls,
  G403/G404 stop the robots, and hive rams (G417) and opponent nectar (G408) are flagged in the
  events. In Auto the computer drivers stay on their own side (G402). You drive 33541 with the real TeleOp
  buttons (keyboard or gamepad). The other 3 are driven by the computer, and Blue 1 can score,
  defend, or defend and pin. 33541's shots use the 19 Dec 18:22 flywheel model and the 21 Dec
  landing fit (no random landings, ±120 rpm per pollen, ±60 per burst): in 4 computer-driven
  matches 74% went in (the real 18:23–18:42 run: 2.94 of 4).
  A hive tips when its up cell holds 7 balls (the team's number; the 3 pre-staged nectar count, so
  one 4-pollen burst tips it the first time). Guesses: cell opening height 40 in, nectar 40 g, our
  exit height 18 in (sliders, with the tip count). **Known wrong (22 Dec):** the manual's raised
  opening is tilted, 53.5–65.6 in up, and the CAD's exit is 10.6 in up. The shot-light presets use
  those numbers. This game still has the old ones, so don't take shooting distances from it.
- **Driving is the driver's.** While a stick is used, no hold pulls the robot back to a spot or a
  line: any stick input takes over at once and is never scaled down. Only the heading hold keeps
  the way the robot points while the right stick is let go; its correction and the sticks share
  the motors (the busiest wheel gets |f|+|s|+|t| ≤ 1), and with no hit it is ~0, so the top speed
  is the same.

Simulated in 2-D (`tools/physim/drivesim2d.py`: 4 mecanum wheels with roller slip, motors,
battery, the Pinpoint read every 20 ms, the same hold code; gains searched over 5 robots and
checked on 6 more, 9–20 kg, grip 0.6–1.3, loop 5–25 ms, noisy sensors, and with every gain ×1.5).
Hits while standing still: 150 N for 0.15 s unless named (ram 500 N × 0.04 s; shove = a robot
driving into ours for 0.6 s, 150 N fading to 0 at 1.5 m/s; bump 80 N × 0.12 s). "Corner" and
"spin" hit off-centre, so they also turn the robot. Pushed / turned / back = the 14 kg robot;
"worst" = the worst of all 11 robots. Before (installed `ebedb32`) → now:

| Standing hit | Pushed | Turned | Back on its spot | Past its spot, worst | Heading past 0, worst | Swings, worst |
|---|---|---|---|---|---|---|
| front | 5.3 → 5.8 in | 0° → 0° | 0.72 → 0.81 s | 0.16 → 0.25 in | 0.0° → 0.2° | 3 → 1 |
| front corner | 11.1 → 15.0 in | 76° → 43° | 1.17 → 1.34 s | 0.47 → 0.25 in | 13.8° → 1.4° | 4 → 2 |
| back | 7.4 → 9.6 in | 35° → 15° | 0.93 → 1.06 s | 0.28 → 0.25 in | 8.6° → 0.5° | 3 → 2 |
| left | 10.3 → 13.9 in | 64° → 36° | 1.14 → 1.28 s | 0.42 → 0.25 in | 11.4° → 1.0° | 3 → 2 |
| right | 5.3 → 5.8 in | 0° → 0° | 0.72 → 0.81 s | 0.16 → 0.25 in | 0.0° → 0.2° | 3 → 1 |
| corner (45°, at the centre) | 8.2 → 8.6 in | 0° → 0° | 0.92 → 1.02 s | 1.18 → 0.23 in | 0.0° → 0.0° | 3 → 1 |
| back corner | 8.8 → 10.7 in | 40° → 15° | 0.98 → 1.13 s | 0.89 → 0.23 in | 4.4° → 0.3° | 4 → 1 |
| spin (sideways at a corner) | 10.8 → 14.6 in | 80° → 52° | 1.13 → 1.33 s | 0.47 → 0.25 in | 11.9° → 1.4° | 4 → 2 |
| ram | 7.3 → 8.1 in | 15° → 7° | 0.82 → 0.94 s | 0.32 → 0.20 in | 2.0° → 0.4° | 4 → 2 |
| shove 0.6 s | 20.8 → 19.8 in | 68° → 8° | 1.69 → 1.72 s | 2.08 → 1.04 in | 5.7° → 0.6° | 5 → 2 |
| bump | 1.4 → 1.7 in | 9° → 4° | 0.32 → 0.39 s | 0.26 → 0.25 in | 1.2° → 0.4° | 4 → 2 |
| front, while shooting | 9.5 → 10.2 in | 22° → 12° | 1.21 → 1.31 s | 0.16 → 0.25 in | 3.8° → 0.4° | 7 → 1 |
| left, while shooting | 14.0 → 14.7 in | 45° → 32° | 1.51 → 1.61 s | 0.15 → 0.25 in | 6.2° → 0.4° | 7 → 2 |

Also: a full-speed turn let go swings back up to 17° → 0.5°; top speed 75.4 → 75.2 in/s (a gyro
8× noisier than normal: −1.1%, the damping reacts to its noise). "Past its spot" 0.25 in is inside
"in place" (it stops there). What it costs:
- **Back on its spot 0.1–0.2 s later.** Stiffer position gains (0.26–0.35 power/in) got the time
  back but also the swings: up to 0.3–2.8 in past the spot, 3–6 swings, and standing-still buzz
  (~1 in) on a robot reacting 50% harder than modelled. The installed gains do the same (up to 12
  swings there).
- **Pushed further by off-centre hits, turned less** (the heading hold goes first). For the 14 kg
  robot hit on a front corner, `HOLD_MIN_SHARE` 1 / 0.5 / 0 gives turned 58° / 43° / 32°, pushed
  11.9 / 15.0 / 17.2 in, back in 1.27 / 1.34 / 1.39 s. With 1 (shared equally) the lightest robots
  were spun round 167–180°; 0.5 scored as well as 0 over all 11 robots and is pushed less.

Older 1-D numbers (`tools/physim/drivesim.py`, 14 kg, μ 1, with the previous counter-hit gains):

| Hit while standing still | Moved | Back within 1 cm | Flywheel |
|---|---|---|---|
| bump 100 N × 0.1 s, hold power 1.0 | 2.8 cm | 244 ms | −76 rpm |
| same, hold power 0.3 (shooting) | 4.1 cm | 348 ms | −11 rpm |
| shove 150 N × 0.3 s (more than the tiles hold) | 45 cm (slides) | 867 ms | −585 rpm |

**Battery.** The 19 Dec logs give the battery + switch + fuse + wiring resistance: **0.166 Ω**
(2481 readings vs the shooter's current: 12.58 V at 0–1 A, 11.99 V at 3–4 A, 11.09 V at 8–9 A).
That is about twice a healthy battery and wiring (~0.08 Ω): every 10 A costs 1.7 V. Three changes:

1. **Reading:** every 20 ms while the shooter is on (was every 0.25 s), every 0.25 s otherwise.
2. **Between readings:** the reading is moved by 0.166 Ω × the change in the current the robot can
   see (drive motors from the odometry, flywheel from its speed). A drive-caused sag reaches the
   shooter's PIDF, the burst's hold and the hit detector in the same loop.
3. **Reversal cap** (`DRIVE_REVERSAL_CAP`). Stick full forward → full back at full speed: each
   motor gets (battery + back-EMF) / 1.3 Ω, up to twice its stall current, and the battery falls to
   ~5 V. While a motor brakes, the cap holds it at 9.2 A (its 12 V stall current). It never touches
   a motor that is speeding its wheel up.
   - **Why it is not slower:** 4 motors at 9.2 A push 141 N, but mecanum on tiles slips above
     μ·m·g/√2 (97 N at 14 kg).
   - **Why the sag goes away:** a motor braking at a small duty draws little from the battery.

| Full forward 1 s, then full back (14 kg) | Lowest battery | Stopped | Full speed back | Flywheel at 4330 |
|---|---|---|---|---|
| before (cap off) | 5.17 V | 378 ms | 1068 ms | −673 rpm |
| reversal cap | 8.63 V | 378 ms | 1066 ms | −506 rpm |
| reversal cap, battery + wiring 0.08 Ω | 10.57 V | 399 ms* | 1034 ms | −61 rpm |

\* faster top speed on the better battery, so a longer stop.

At 11 kg / μ 0.8 and 18 kg / μ 1.2 the cap is never slower either (stop 487 vs 487 ms, 316 vs 319 ms).

**What can't be fixed without slowing the robot:** the dip of a full-power start from standing
(~8.6 V). It is the current a traction-limited start needs: about 25 A × 0.166 Ω. The real fix is
hardware. Use a fresh battery, then check the main switch, the fuse holder, the connectors (no warm
or loose ones) and short, thick power wires. That takes the full reversal from −506 to −61 rpm
on the flywheel.

New log columns in `33541_shooter_*.csv`: `vread` (last real reading; `volts` is now the corrected
value), `amps` (current the robot can see), `x`, `y`, `heading`, `drive` (drive state).

### Nose first: faster on a long way (26 Dec 2026, 07:25)

**Tuned on the computer; on the robot since 26 Dec 08:06, where it wins little** (59 instead of 57 in/s after 1 s). Asked for: "any way to make the chassis faster". Nothing in the code holds the motors back while driving (43 logs of 24-26 Dec:
at full power ~75 % of the driving time). What costs speed is the direction: at about 11.5 V while driving the robot does **72 in/s along its nose, forward or back, but only 55 at 45 deg to it** and 55 sideways.

- **What it does:** 0.45 s at full stick, 12-65 deg off its nose or its back: the nearest end turns the way the stick says, at 2 rad/s. The robot drives where the stick says all the time.
- **When not:** right stick (it stops until the left stick is let go), LT / RT / LB held, shooter on, auto aim, flowers down, field-centric off, nearly sideways. Let the left stick go and it stops turning there.
- **Off / on: gamepad 2 left trigger + left bumper.** On again at every INIT (`NOSE_FIRST`).
- **The robot arrives facing another way.** That is the price. Auto aim (the right trigger by itself) or the right stick turns it back.

**The idle wheels turn** (`DRIVE_IDLE_TURN`, `Drivetrain.mix`): at 45 deg two wheels do all the driving and two almost nothing. Until now a turn took power from all four. Now the two idle ones do it, so
**turning by hand on a diagonal costs less speed too, and turns faster.** Straight ahead, sideways, standing still, auto aim and Auto are as before (at full stick auto aim went further past the hive with it: 14.8 instead of 7.8 deg at worst).

| Simulated, 18-60 deg off the nose | 24 in | 48 in | 96 in | 144 in |
|---|---|---|---|---|
| Before | 0.72 s | 1.15 s | 1.98 s | 2.82 s |
| Nose first after 0.45 s | 0.72 s | 1.14 s | 1.84 s | 2.50 s |

- **How much it wins in a match: little.** Of 2484 real full-stick drives at such an angle half ended within 11 in, only 8 % went 48 in or more. On those drives it wins ~14 s and loses ~3 s of 1149 s, simulated.
- **Why 0.45 s:** turning at once wins more on long ways, but turns the robot ~30 deg on every short hop. At 0.45 s 1 hop in 15 turns more than 10 deg.
- **The simulator** (`python tools/physim/drivesim2d.py nose`) uses robots fitted to the real top speed and the first 0.6 s (`FAST`); the older ones stop at 57 in/s. Sideways ours is slower than all of them.
- **Not worth it, same simulator:** faster gears (x1.15-1.6: 2 % at most on 96 in, slower on short ways), 312 rpm motors (13 % slower), 2 kg less (1-2 %). Worth it: LT let go when no ball is near (69 instead of 64 in/s, measured),
  a full battery (12.7 instead of 12.0 V: 5 %), less friction (30 % less: 6 %; LB first).

### Full speed sideways (23 Dec 2026)

**Only simulated so far, not tried on the robot.** Asked for: full speed when strafing. The four
motors share `|forward| + |sideways| + |turn| <= 1`, so everything that is not along the way driven
costs speed. In 99 full-stick strafes of the 22 Dec logs only 75% of the power went sideways:

- **14% went into the other axis**: the stick or the robot was a few degrees off. Now, near full
  stick, up to 8 degrees off the robot's own axes are left out (`DRIVE_STRAIGHT_DEG`); further off
  it is stretched, so nothing jumps. Below 70% stick the robot goes exactly where the stick says.
- **11% went into turning back.** Driving right turns our robot clockwise, left counterclockwise (80%
  of the strafes). The drivetrain now counters it before the gyro sees it (`DRIVE_YAW_FF`), in TeleOp,
  autos and the counter hit.

Simulated (`python tools/physim/drivesim2d.py strafe`): 4% further in 1.2 s, 5% in 2 s. In the first
half second the grip of the wheels is the limit, no code changes that.

**Check the left back wheel (LB): it most likely pushes 12-20% less than the other three.** Every one
of the 47 clean drives of 22 Dec was replayed on simulated robots with 20 different faults: each
wheel weaker or dragging, the weight further forward or back. A weak LB fits best, in all four
directions at once: it is why the robot also needs a little turn power straight ahead. (98.8% of the
time better than four equal wheels when the drives are drawn at random again; the weight a little
in front of the middle, ~0.3 in, may add to it.) With LB as good as the others the robot gets **~9%
further sideways** in 1.2 s. To check, wheels off the floor: does LB turn as freely by hand as the
others, are its rollers clean, is the wheel tight on its shaft, does it spin as fast at the same
power (33541: Hardware Check)? Then swap its motor cable with RB's: if the robot now turns the other
way, it is the motor or the cable. Fixed: `DRIVE_YAW_FF = 0`.

### Tuning for the 12 kg robot (23 Dec 2026)

Everything was tuned again on a simulated robot that turns when it strafes, like ours, with the turn
feed-forward and the start cap in it. Only simulated so far.

| Gains | Result |
|---|---|
| Position hold | **0.25 / 0.042** (was 0.26 / 0.036): ~15% better over all hits, the aim times stay the same |
| Turning (`TurnLoop`: heading hold, auto aim) | unchanged. Gentler sets make the auto aim 2-5 times slower. **Changed later that day**: "Fast swing" |
| Paths (`PATH_*`) | unchanged. Three searches found 1% at most |
| Turn feed-forward `DRIVE_YAW_FF` | 0.07; 0.10 gives 0.3 in more in 1.2 s, but costs more once LB is repaired |

**Checked at the end, everything again in the simulators:**

| Check | Result |
|---|---|
| All unit tests | 147, 0 failed |
| Shooter, 7 conditions, 5 x 80 bursts each | 4 of 4: 69 -> 80% (with loose screws in it; without: 74 -> 86%), 0.84 -> 0.91 s |
| Autos: the 5 ready-made ones for red and blue and 8 others, each on 6 robots like ours (108 runs) | all arrive, all 132 bursts count 4; at most 1.9 in off the path, 0.6 in beside the end |
| Trouble on the way | position gone for 0.5 s: always arrives. A 120 N push for 0.3 s: 5 of 9 arrive, else it stops (more than 18 in off). A wall in the way: it stops |
| Auto aim, standing | 45 deg off: on it in 0.46 s. 179 deg: 0.95 s |
| Pin guard | never pressing longer than 3 s; 216 ordinary runs, no false let-go |
| Position, 96 drives of 60 s | good pods 1.1 in off, uneven tiles 2.1, bumps 5.5, a blind forward pod 40 |
| Our robot against 47 real drives | sideways 0.96-0.98 of the real way, forward 1.07, turning 1.17 (the real one turns a bit less far) |

**The robot is 11.35 kg (25 lb, weighed 24 Dec).** The simulators have that weight now. The hold, turn and path gains were searched
again on 9 robots around it: the ones above are still the best, so none changed. All autos still arrive.

### Battery use (23 Dec 2026)

Where the charge went in the logs of 22 Dec (35 min, estimated from the motor powers; intake and
supply are not in the estimate): 97% while driving, 4% with the flywheel standing still. Standing
costs almost nothing. So there is nothing to win by switching things off, only in how it drives:

- **Start cap** (`DRIVE_START_V`): at every start the wheels spun on the tiles at full power, and the
  battery fell from 11.7 to 8.9 V. A starting wheel now gets 8 V, and full power 0.1 s later.
  Simulated on our robot: the same distance after 0.3, 0.6 and 1.2 s, lowest voltage 9.7 instead of
  8.6 V, ~1% less energy.
- Motor powers are only sent when they change (see "Loop time"), the reversal cap stays.

**The big one is the wiring, not code.** Battery, switch, fuse and wires together have 0.166 ohm;
~0.08 is normal. Every 10 A cost 1.7 V instead of 0.8. Fixing that gives about 0.4 V more while
driving and 0.6 V more while shooting: a burst ~0.1 s shorter and ~3% more top speed. Check for warm
connectors, a worn switch, thin or long wires, and try another battery.

### Loop time (23 Dec 2026)

**On the robot** (TeleOp logs, median): 22 Dec 23-31 ms, 23 Dec 7-8 ms, **24 Dec 4.9 ms** (in a burst 5.7 on average, 27 at most).

What it went into on 21-22 Dec, and what changed:

| Cost per loop | | Now |
|---|---|---|
| Pinpoint read | ~10 ms, more while the color sensor is read | in its own thread (`PinpointReader`): the loop takes the newest reading and never waits. The position is carried on from when it was measured |
| Supply speed (nothing else is read from its hub) | ~5 ms | every 30 ms while loading (`SUPPLY_PERIOD_S`; every loop until 26 Dec, [why](#the-right-trigger-aims-too-the-walking-shot-pretrained-faster-loops-26-dec-2026-0805)), every 0.1 s in a burst |
| Battery | ~3-4 ms, every loop while shooting | every 50 ms while shooting (`VOLT_PERIOD_SHOOTING_S`; simulated: the same 4 of 4) |
| Drive and supply powers | ~0.7 ms per motor | only sent when they change by 0.01 or more (`MOTOR_STEP`); stop, start, full power and reversing always |

24 Dec: the words for the Driver Station (light, hold, auto) were put together in every loop, but read ten times a second. Now they are put together
only when they are read. The TeleOp's own computing is 40 % less for that (12.0 -> 7.2 µs in a loop on the PC; on the hub not measured yet).

In the simulator a faster loop alone does not make more bursts 4 of 4 ("Stop
ahead" does); it helps the holds and the driving.

## Live field view (20 Dec 2026)

Two views of where the robot thinks it is. Both are fed by `web/FieldView`: each loop, the TeleOp
and the Auto hand it the pose, the trail and what the holds hold (a few microseconds).

- **Driver Station map: allowed at events.** It is at the bottom of the TeleOp telemetry. The field
  is drawn as 24 × 12 characters: one character is 6 × 12 in, and a 2 ft tile is 4 × 2 characters,
  drawn as a checkerboard. The robot is `>` `^` `<` `v` (the way it faces). `o` marks where it was
  in the last `FIELD_MAP_TRAIL_S` (5 s), and `X` is the counter hit's spot. The Driver Station
  gets the telemetry about 4 times a second.
- **Web page: home and practice only.** Join the robot's Wi-Fi with a laptop or phone and open
  **http://192.168.43.1:8080/33541**. The Control Hub's own web server (the one with the Manage
  page) serves it, so nothing new is installed and no new port is opened. The page shows:
  - **Live:** the field, the robot in its real size (thick edge = front, the intake), its trail, the counter hit's spot (green, dashed),
    the shot light and where a burst scores from (green area), x, y, heading, speed, what the drive does, battery, balls, loop time;
  - **Auto:** the autos, see [Auto](#auto-23-dec-2026);
  - **Drive:** the computer drives the robot, see [Drive from a computer](#drive-from-a-computer-24-dec-2026);
  - **Setup:** where the robot stands at INIT, for a TeleOp without an auto before it.

  "Follow robot" zooms in on the robot, so a hit and the way back show inch by inch. Without a Limelight fix the robot counts from
  its INIT spot: the one the auto starts from, or where the auto ended, or the one from **Setup** (saved on the hub), or our usual start:
  back against the audience wall, facing our hive.
  The page asks for new data 20 times a second (about 1 KB each time);
  the robot sends nothing unless a page asks.

**What the rules allow (BioBuzz 2026–27 Competition Manual, R704).** R704.D lets software stream
over the robot's Wi-Fi only through the FTC Driver Station app. It bans other logging and streaming
tools and names FTC Dashboard; this page is one of those tools, so it is out at events, pits
included. R704.C: no laptop or phone on the robot's Wi-Fi during matches. R704.A: nothing on the
robot may talk wirelessly except through the official tools. So at an event the Driver Station is
the only screen that may show the robot's position: use its map. `FIELD_VIEW_WEB = false` turns
the page and its data off completely.

**Without the robot:** `gradlew.bat :TeamCode:fieldViewPreview`, then open http://127.0.0.1:8033/33541. It is the same page, answered by
the same Java code, and a simulated robot drives the auto you pick again and again. `--args="C:/logs/33541_path_....csv"` replays a log instead
(a path log, or a shooter log of TeleOp). Autos saved there stay on the PC (`TeamCode/build/preview/autos.txt`).

**The field drawing (23 Dec):** the hives' frame was drawn and checked a quarter turn wrong, across the hives. Now it is where the
manual has it: each hive with its 2 cells stands on its own line along the field (red y −12.75, blue y +12.75, cells at x ±15.76), and the frame's
two sides run the same way beyond them (y ±24.73). The alliance is decided by the side of that middle line (red: y below 0), not by x.

## Drive from a computer (24 Dec 2026)

**33541: Computer Drive** lets the web page's **Drive** tab drive the robot. Only the 4 wheels and the odometry: shooter, intake, supply, gate and
flower arms are not touched. **Tested on the computer only: the real OpMode and page with a simulated robot.**

**Never at an event** (manual TU14): signals to the robot may only come from the Driver Station device (R704.B), robot control data only through the
Driver Station app (R704.D), and there may be only that one device (R901, R904). So it is an OpMode of its own: "33541 TeleOp" and "33541 Auto" don't
know the page's commands (a test checks that), and at an event you simply don't pick it. `FIELD_VIEW_WEB = false` turns it off too.

1. Robot on the floor, nobody near. **One person stays at the robot with the Driver Station: its STOP always stops it.**
2. INIT and START "33541: Computer Drive". The Driver Station shows a **PIN**, new at every START.
3. Computer on the robot's Wi-Fi, http://192.168.43.1:8080/33541, tab **Drive**, type the PIN.

| Key | Does |
|---|---|
| W A S D (or arrow up / down) | drive |
| Q E (or arrow left / right) | turn |
| Shift | slow |
| **Space** | **STOP** (the PIN is needed again) |

With a mouse or a finger: drag the round pad to drive, the long one to turn. Speed 30 % (at the start), 50 % or 100 %. W is where the robot's front points,
or up in the picture (needs the Pinpoint).

**What stops the robot** (`web/WebDrive`): no fresh command for `WEB_DRIVE_TIMEOUT_MS` (0.4 s: bad Wi-Fi, page closed or in the background, computer
asleep), Space or STOP on any page, B on gamepad 1, STOP on the Driver Station. After a break let go of all keys once, then it drives again. A command that
hung in the Wi-Fi is known to be old and moves nothing. Gamepad 1's sticks always win over the computer. At 100 % the robot can still go ~2 ft before the
0.4 s are over: use 30 % until you know your Wi-Fi (the page says how fast the robot answers).

**Without the robot:** `gradlew.bat :TeamCode:fieldViewPreview --args="drive"`, then http://127.0.0.1:8033/33541. The PIN is printed in the terminal.

## Auto (23 Dec 2026)

**33541 Auto** is the only autonomous OpMode. It drives one auto from a list: seven ready-made ones, or your own from the web page. All are saved
on the hub, so the page isn't needed in a match. It replaces "Auto: Shoot Preload" and "Auto: Drive Path". "Tip + garden + park" ran on the robot on 24-25 Dec;
"2 tips + park" since 25 Dec 13:20. **"3 tips" ran only in the simulator so far.**

| Ready-made | Does | Points if all 4 go in | Time |
|---|---|---|---|
| Tip + park | shoots the preload (the 4 + the 3 nectar already in the cell tip the hive), parks in the loading zone | 28 | 6 s |
| Tip + garden + park | the same, but first loads the pollen in our garden corner and shoots them at the other cell | 28 (the 4 more start the next tip) | 13 s |
| Tip + leave | shoots, drives 3 ft away from the wall | 23 | 4 s |
| Side start: tip + park | starts at our own drivers' wall, for a partner that needs the other spot | 28 | 7 s |
| Only shoot | shoots | 20 | 3 s |
| 2 tips + park | tips the hive, loads the garden corner and then the flower at the rear wall, shoots both loads at the other cell, parks | 48 | 19–29 s (up to 8 s at the flower) |
| 3 tips | tips the hive, flower at the red wall, flower at the rear wall (2nd tip), 4 of the pollen that just fell out, garden (3rd tip) | 63 | all 30 s, [see below](#2-and-3-tips-25-dec-2026) |

They are drawn for red; blue gets them turned by half a turn, like the field.

**In a match:**

1. Flower arms **up** (with the arms down the robot is 20.8 in long, the start limit is 18). 4 pollen in, robot at its spot.
2. Pick **33541 Auto**, INIT. Gamepad 1 or 2: **dpad up / down** = which auto, **X / B** = blue / red, **dpad left / right** = start delay,
   **Y** = half speed (for a try at home). The choice is kept for the next time.
3. Read the screen: how the robot must stand ("Back flat against the audience wall, right side 5.7 in from the middle of that wall."),
   points, time, and every line that starts with **!!** (battery below `AUTO_BATTERY_V`, no position, the robot was moved after INIT,
   the path touches something, a start the rules don't allow). "OK" = nothing is wrong.
4. START. Afterwards the Driver Station has **33541 TeleOp** ready.

**TeleOp goes on from there.** The Pinpoint keeps counting between the two, so TeleOp knows where the robot stands: the shot light, auto aim and
speed by distance work at once, the alliance is right, and stick up = away from our drivers. The screen says so before START;
**gamepad 2 left trigger + B** forgets it. It only counts within a minute after Auto and if the robot was moved less than 12 in.

**What happens by itself** (`control/PathEvents`, `control/PathFollower`):

- **Which cell:** the one that opens to the half of the field the robot shoots from. On the side where the robot starts, that is the raised cell
  of the start; the other one is only up after the hive has tipped.
- **The flywheel** starts 1.5 s before the shooting point (`PATH_SPINUP_S`), but not while the intake is on (the shooter opens the ball gate).
- **It shoots** once it points at the hive and stands still, or after 2 s anyway (`PATH_AIM_MAX_S`), with the speed for the distance.
- **The burst is over** 0.5 s after the 4th pollen is counted (0.2 s if the color sensor counted 4 in), 1 s after the last but one if no more is seen (`PATH_LAST_GAP_S`),
  or after 3 s of feeding (`AUTO_FEED_TIME`). "The last" is what the color sensor counted in: 4, or fewer if it loaded fewer.
- **Loading** (25 Dec): with 4 balls in it drives on at once, however long the wait is. With fewer the intake runs on while it drives, until the flywheel must start.
  Without the color sensor it waits the whole time, as before.
- **Time runs out:** it leaves the burst or the wait early enough to still get to its last point. All motors are off 29.8 s after START (`AUTO_STOP_S`, G403).
- **Something is in the way:** motors off for 0.7 s, then it tries again, 5 times. More than 18 in off the path: it stops.
- **No position** (Pinpoint silent, no Odometry Setup) or a drive motor missing: it doesn't drive, but shoots the preload if the auto starts with that.
  A Pinpoint that is silent at INIT is asked again once a second until START (since 26 Dec).
  Position gone on the way: it stands until it is back.
- At a point it only drives through, the color sensor doesn't stop the intake: plan for 4 balls at most (G407).

It writes `33541_path_<time>.csv` (place, wanted place, power, what it was doing), and the shooter and pollen logs (stage `AUTO`).

### 2 and 3 tips (25 Dec 2026)

**"3 tips" is only simulated. "2 tips + park" ran on the robot on 25 Dec** (10 and 11 balls shot in 21 s at best). Our robot alone, main start, red or blue. A tip needs 7 in the raised cell (team's number, the manual gives none), then the other cell is up.
The first one is the preload with the 3 nectar that lie there. Every further one is 7 pollen = 2 loads, so one of 8 shots may miss. **The first tip has no spare: all 4 must go in.**
Of the 10 bursts reported on 25 Dec 3 did that. If a tip fails, everything after it is shot at a cell that is down, and the robot doesn't notice.

| Simulated, every shot in, 6 robots like ours | 2 tips + park | 3 tips |
|---|---|---|
| After START (0.3 s until the first loop counted in) | parked at 19–23 s, up to 29 s if the flower gives little | the last burst is over at 30–33 s, on the weak battery at 35 s |
| In time (the motors stop at 29.8 s) | 6 of 6 | 2 tips: 6 of 6. **3 tips: 1 of 6** (3 of 6 before the stops at the flowers) |
| A flower gives one pollen every 0.4 s instead of 0.6 s | | 3 of 6 |

- **Why so tight:** 3 tips alone are 5 bursts and 4 loads at 4 places. The page and the Driver Station say "needs longer than the 30 s of Auto" for it: that counts every wait in full.
- **2 tips** has ~7 s left, so it waits up to 2 s at the garden and 8 s at the flower (4 before 25 Dec 14:00) for a full load.
- **At a flower** (changed later on 25 Dec, team: "it need to have a distance because it gets down, and after gets down it should tuck inside and get balls out, and leave and lift it back up"):
  1. The robot turns to the flower **23 in** away (its middle from the flower's). The arms go down meanwhile.
  2. It stops there until it points at the flower, has stopped turning and the arms had **1 s** (`FLOWER_DOWN_S`).
  3. Intake on, straight in to 12 in: there the arms' tips are at the wall (CAD). It pushes (0.4) until they touch, and lets go for a moment when no pollen comes.
  4. It loads: until 4 are counted or the wait is over.
  5. Straight back out with the arms down. They go up 23 in away, while it drives on.
  - Why that far: coming down over the top the arms reach 15 in from the robot's middle (CAD, `ROBOT_FRONT_SWING_IN`), down only 13.5. In TeleOp the drivers stood about 22 in away for it.
  - Before, the arms went down while it was already driving in and turning: simulated up to 50 degrees crooked at the flower, and they went up while they still touched it. Now 6 degrees at most, 3 in of room going down, 2.5 in going up.
  - **The 1 s is not timed yet.** Arms slower than that: raise `FLOWER_DOWN_S`. Doesn't it reach the pollen: -57 -> -58 in the auto (the drivers' logs say about 10 in, but those positions can be 2 in off).
- **Never tried on the robot:** picking up what fell out of the hive.
- **The pollen that fell out** (3 tips): the robot stands still at x -45, y -15 with the intake on, outside the place where they land (G409: don't catch them before they touch the
  floor), and they have to roll to it. The simulator puts them there 2 s after the burst. That is a guess.
- How the loading is simulated, from the moment it touches: garden 4 within 0.9 s (real autos: 3 or 4 were in), a flower's first pollen after 0.5 s and one every 0.6 s (27 visits in TeleOp, 24-25 Dec).
- **Every auto gains about 0.5 s (estimated):** the shooter's tables are now read at INIT. Until now that happened after START: the logs of 24-25 Dec begin 0.8-0.9 s after it.
- **Try it like this:** first "2 tips + park" at half speed (Y) without balls, a hand on STOP: does it stand right at the garden and at the flower, do the arms fit?
  Then with pollen at full speed. "3 tips" only once most bursts are 4 of 4.

### Draw your own (web page, tab Auto)

Open http://192.168.43.1:8080/33541 (home / practice only). Pick an auto, **Edit** (a ready-made one gives you a copy), **New** or **Copy**.

- **S** is where the robot stands at INIT. Tap the field for the next point (20 at most). Drag a point to move it, its small circle to turn the robot there. Arrow
  keys move it by an inch, Ctrl+Z takes a change back.
- **On the way:** line, curve or S curve (drag the white squares); the robot turns evenly, or goes front or back first; **Intake on**; **Flower arms down**.
  At a flower: one point 22 in or more from its middle and pointing at it, the next one at the flower with "Flower arms down", "Intake on" and a wait, then straight back out.
  Loading at a wall: a point within 4 in of it, facing it, with "Intake on" and a wait. The robot pushes on until it touches.
  The robot adds the stop for the arms by itself, and keeps them down until there is room.
- **At the point:** **Stop and shoot** (it points at the hive by itself; the green area shows where a burst scores), **Wait** some seconds (before the burst).
- **Speed** 30, 50, 75 or 100 %: start low.
- **Play** or drag along the 30 s bar to see where the robot is when.

The page says in red when the robot would come within 1 in of the hive's frame or a flower, has no room to lower the arms, go into a wall or over the middle line (G402), shoot from where it can't
score, start where it may not (G304) or need more than 30 s. Every change is saved on the hub at once. The page never moves the robot.

Made after the example of [Pedro Pathing](https://pedropathing.com) (Bézier curves, a heading that follows the place on the path and not the clock, braking planned ahead),
but written for this robot; the library is not installed. It uses our position, our gyro turning loop and the drive model fitted to our own logs.
The forward pod must count both ways (it didn't on the morning of 22 Dec, it does since 12:46 that day): with a blind pod, driving backward runs on the prediction alone.

Simulated (`PathSim ready` and `PathSim autos`: 7 ready-made autos for red and blue, 8 others, 6 robots like ours, one battery for driving and shooting):
all arrive, every burst empties the robot, at most 2.5° off the hive and 1.2 in off the point. From rest (at S) feeding starts after 1.1–1.3 s, at a point on the way
after 0.2 s (typical) to 1.5 s (just after loading).

### The pollen counter (22 Dec 2026)

The robot counts pollen by the speed they take from the flywheel (`tuning/PollenDetector`). The counter was tuned on 18-19 Dec at 5-7 ms per loop. With driving
and position the loop takes ~25 ms, and it then missed pollen: it added up the last 20 ms only, which is a single reading at that speed. Now it works in times and not in loops:

- a hit is 140 rpm missing within the last 65 ms (`SHOT_ON_RPM`, `SHOT_LOOK_S`) and a real fall of 100 rpm;
- pollen right behind each other look like one long fall: one more is counted for every 310 rpm (`SHOT_POLLEN_RPM`), once 125 rpm of it are there (`SHOT_NEXT_RPM`);
- never two within 68 ms (`SHOT_MIN_GAP_S`). That made the old double-count filter useless; it is gone, and so is its line on the Driver Station.

Checked on real logs. The team loads 4 per burst; for the first two rows nobody wrote down whether all 4 went out, for the others the drivers' reports say so:

| Bursts | Counted 4: before | now |
|---|---|---|
| 21 Dec, recorded at ~25 ms, trigger held 1.2 s or more (32) | 8 | 29 (2 counted as 5, 1 as 3) |
| 19 Dec evening, the same (57) | 14 | 38 (none as 5) |
| 19 Dec early, all 4 reported by the drivers (66), slowed down to 25 ms | 35 % | 93 % |
| the same at 5-7 ms, as recorded | 65 % | 97 % |

The settings come from the third row's bursts (and 31 nonstop ones). Tuned on one half and tested on the other: 88 % and 98 %. The first two rows were not used for tuning.
Nonstop bursts (`BURST_PER_POLLEN` off) are harder: 74 % at 25 ms (before: 18 %).

One pollen takes ~300 rpm in the 25 ms logs, two in a row ~540. If a mech change makes one pollen take much more than 400 rpm, a single one would be counted twice:
then scale `SHOT_POLLEN_RPM` and `SHOT_NEXT_RPM`.

Simulated at 25 ms per loop (6 seeds x 80 TeleOp bursts, `-Dloop=0.025 -Ddropx=0.6`): 4 counted in 78 of 80 bursts (before: about 1 in 160), 3.10 IN of 4 per burst (before 2.94).
Path autos: 60 of 60 bursts counted as 4 (before 39), and an auto takes 0.3 s less on average. **Not on the robot yet.**

### Simulated driving

**Simulated** (`control/PathSim`, in the unit tests: 11 paths; 6 robots like ours, 10 like the wooden one; slipping wheels, battery,
loop times as in the logs): all arrive. Ours at 100 %: 0.5 in or less beside the end point; off the path 0 in on lines, up to 0.7 in in curves, 1.5 in in square
corners (it cuts them on purpose, `PATH_CUT_IN`), 2.7 in at worst on the longest path (202 in, curves and corners, 6.2–6.6 s; at 50 %: 0.5 in, 9.1–9.3 s). The settings are the `PATH_*` numbers in
`RobotConstants`, found by a search over all robots at once.

## The RGB light: a color per state (23 Dec 2026)

One goBILDA RGB Indicator Light, a **servo named `rgb`**. It shows what matters most right now, the first line that is true:

| Light | Means | Driver |
|---|---|---|
| **Red, flashing** | The opponent's nectar is in the robot (G408) | Left bumper: spit it out |
| **Orange** | The supply is at full power and doesn't turn for 0.4 s: stuck (or its encoder cable is out). Not while 4 of 4 wait at the closed gate | Left bumper, then again |
| **White**, a short blink | The color sensor counted a ball in | |
| **Purple** | **4 of 4 balls**, shooter off | Drive to where it turns green |
| **Purple / green in turn** | 4 of 4 balls, and a burst scores from here | Right trigger |
| **Blue** | Shooter on, right spot, the flywheel is not at its speed yet | Wait |
| **Purple / yellow in turn** | 4 of 4 balls, and only the math says that a burst scores from here | As yellow |
| **Green** | A burst scores from here: **the math and the camera agree** (shooter on: and the flywheel is ready) | Shoot |
| **Yellow** | Only the math says so. The camera doesn't confirm the place | Your decision. Let the camera see the hive's tags |
| **Red** | No burst scores from here (the Driver Station says why) | Drive |
| **Red / orange, 1 s every 4 s** | **The battery is nearly empty** (below 12.2 V at rest, `BATTERY_LOW_V`). Before START too; not while the shooter is on | Put in a full one |
| **Red / orange all the time** | **The battery is empty**: no burst scores from here, and not at the wall either (below ~11.4 V at rest) | Put in a full one |
| **Yellow, blinking** | It doesn't know: no position, or no good spot at this speed | See the Driver Station |

- **Green needs the camera since 24 Dec** (`SHOT_LIGHT_NEEDS_CAMERA`): it must have been sure where the robot is within the last 2 s (`LL_AGREE_S`), at most 4 in from
  where the robot thinks it is (`LL_AGREE_IN`). The Driver Station says what is missing. **Without `limelight` in the robot configuration it never gets green, only yellow.**
- Bursts, auto aim and "speed by distance" don't wait for the camera: only the light is stricter.
- **Red / orange (24 Dec, team: flash red-orange when the battery is empty)** comes before purple too: with an empty battery driving somewhere else doesn't help. Closer to
  the hive a burst needs less speed, so there it can still be green or yellow. Too far away for a battery that is fine stays red. `BurstController.isBatteryLow`. Replayed on
  the 20 logs of 24 Dec: only in the two with the lowest battery (2.5 s at 15:27, 31 s at 15:49, 11.3 V), and it didn't flicker.
- With fewer than 4 balls they show while loading too.
- The balls are counted by the color sensor, so pollen put in by hand (the preload) don't count: no purple for those until the intake has run and a ball stays at the sensor.
- The Driver Station line "Light" and the web page (Live) say the same in words. **33541: RGB Test** shows every sign for 3 s.
- It changes at most twice a second (`LIGHT_BLINK_S`). `subsystems/StatusLight` decides, `SHOT_LIGHT_ON = false` turns it off.
- Tested on the PC only, not on the robot yet.

## Shot light (21 Dec 2026)

**After INIT, until START, the light breathes through all its colors** (22 Dec): red to violet and back in 6 s
(`LIGHT_BREATH_S`, 0 = just yellow), in TeleOp, Auto and the shooter test. This light can only change color, not brightness.
From START on it is the shot light described here.

A goBILDA RGB Indicator Light (PWM) on a servo port, configured as a **servo named `rgb`**.
Without it in the configuration, TeleOp runs as before.

Run **33541: RGB Test** and press START to see every sign for 3 seconds.
Compare the light with the color and servo port on the Driver Station.
The standard hub outputs about 1,104 µs for red at 0.280, above the 1,100 µs cutoff.
[goBILDA indicator](https://www.gobilda.com/rgb-indicator-light-pwm-controlled/) · [PWM settings](https://crossbotics.com/ftc-helper/docs/reference/parts/lights/)

**The area is calculated** (23 Dec, team: "remove mark mode, use math calculated area"): spots can no longer be marked by hand, and
marks saved on the hub (`33541_shot_spots.txt`) are not read any more. TeleOp starts on the start-side cell. The light works while
driving with the shooter off. It previews A before the first spin-up and keeps the last
planned speed after B. On the field page the shot-light panel shows the commanded colour,
shooter status and aiming guidance. The field map labels the red and blue hives and outlines
the selected cell in white. The dashed line points to the cell, the dashed circle shows the
suggested range and the green area shows where to shoot from. Dots are the area's best spots. A
diamond marks the one nearest to the robot. Its short line shows which way to face. The panel
gives the point's X, Y and heading.

| Colour | Means |
|---|---|
| **Green** | Robot centre inside the green area, and the camera confirms the place. Check the separate turn cue before shooting. |
| **Yellow** | Inside the green area, but only the math says so: the camera isn't sure, or there is none. |
| **Red** | Robot centre outside the green area, or the battery can't give the speed needed here. In turn with orange: the battery is empty (at the wall: below ~11.4 V at rest). |
| **Yellow, blinking** | The robot doesn't know: no position (save the Odometry Setup first: the Pinpoint gives the heading without it, but not the position), or no good spot at this speed |

**Simulated shooting zones.** Presets use Pinpoint and a saved Odometry Setup. TeleOp chooses
the first available reference and shows its name on the Driver Station.

1. **Limelight.** Once the camera has placed the robot by the hive's tags, the light uses the
   localizer's corrected field position and heading. Pinpoint carries that pose between sightings.
2. **Web INIT.** On the field-view page, place the robot centre where it stood at INIT and set
   its heading. The hub uses that placement to rotate and translate the odometry onto the field.
3. **Sim INIT.** With neither reference, INIT in line with your alliance hive, the robot's back
   against the perimeter wall on the initially raised cell's side, front facing the hive.

In 33541 TeleOp, gamepad 2 left trigger + A or Y starts the shooter and updates the guidance speed.
Click the **gamepad 2 left stick** to change the cell. Select
the side that is currently up after each hive tip. “Start-side” denotes the initially raised
cell. The preset alliance starts red each run. Click the **gamepad 2 right stick** for blue.
The Driver Station shows range, approach angle, the turn needed to aim, the nearest best spot and
how many of 4 pollen the model expects to go in from it.
Viewed from the red wall, +X is right and +Y is toward blue.
[FTC field coordinates](https://ftc-docs.firstinspires.org/en/latest/game_specific_resources/field_coordinate_system/field-coordinate-system.html)
Positive turn is left. The separate aim cue reads aligned within 6° of the cell
(`SHOT_LIGHT_ANGLE_DEG`).

**Speed by distance (22 Dec).** The A speed is no longer one number: it follows how far the robot is
from the selected cell, and at what angle. **Each pollen's speed = the scoring window's best speed for that
pollen + the change for the distance** (+ its trim and the battery trim), so when wall reports move the window, the speed
moves by the same amount at every distance. With the back against the wall it is exactly the speed the
team tuned (0 change). Everywhere else each of the 4 pollen gets the same change:

| Distance to the opening (in) | 28 | 30 | 32 | 34 | 36 | 38 | 40 | 42 | 44 | 46 | 48 (wall) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| Speed change (rpm) | −151 | −201 | −217 | −217 | −208 | −189 | −162 | −126 | −89 | −50 | −6 |
| Window that goes in, straight on (rpm wide) | 530 | 527 | 515 | 505 | 491 | 474 | 458 | 440 | 418 | 400 | 385 |
| The same from 40° to the side | 409 | 451 | 464 | 466 | 467 | 458 | 445 | 433 | 421 | 407 | 396 |

(25 Dec: a launch of about 71° instead of 68°, with the hive's real shape and the bounces, `tools/physim/hive.cjs`. The burst uses the middle and the width.)


- **Distances** are from the robot centre to the middle of the raised opening, along the floor. The
  wall is the farthest straight-on spot. At an angle the robot can stand farther away, up to 69 in,
  and needs up to about 400 rpm more there.
- **Closer than 26 in (42 in from the hive's pivot) the light is red:** the pollen hit the lip while still climbing.
- **Beside the hive (70-80° and more), under it and beyond 66-74 in the change fades to 0:** nothing goes in from there.
- **The light** is green (without the camera's yes: yellow) wherever the right speed gets 2 of 4 or more in, and the Driver Station shows that
  speed. It turns red if the battery can't give it, and says how many rpm are missing.
- **It needs** a position (Odometry Setup), the right cell on gamepad 2, and the A speed. With Y,
  no position, or speed by distance off (gamepad 2 left trigger + START), the burst is the wall's burst, as before.
- **The speed follows the robot, also in a burst** (since 23 Dec night): pollen not yet shot get the speed for where the robot is by then. Standing still is
  still the most accurate, see [Shots from the side](#shots-from-the-side-away-from-the-wall-and-while-driving-23-dec-night).
- **Far and close bursts take longer.** A faster flywheel needs longer to recover: about 0.75 s from
  32–48 in, 1.1 s from 28 in or from 60 in at an angle (simulated, 12.9 V battery).

**Reports teach the place** (rewritten in the night of 23 Dec, `subsystems/DistanceSpeed`). Close in, the table is unsure (about ±190 rpm at 28 in,
±260 at 26 in), because nobody has measured the launch angle. So report bursts from there on gamepad 2. How it learns:
[Shots from the side](#shots-from-the-side-away-from-the-wall-and-while-driving-23-dec-night). A burst with fewer than 4 pollen counted or
reported, with no position, or from where nothing can go in teaches nothing: the Driver Station says "NOT learned" and why.
Submitting again replaces the report, share/back undoes it. Saved in `33541_shot_places_dec25b.txt`. A burst shot while driving teaches only `subsystems/DrivingSpeed`:
[the long run of 25 Dec](#the-long-run-of-25-dec-shots-while-driving-learn-for-themselves).

**The fixed-speed presets.** With speed by distance off, there are 496 best spots at 20 speeds
(3,700–4,175 rpm, every 25, for a wall speed of 4,130; moved by how much the robot's own is higher). Each speed and cell has its own green area. The light uses the planned
first pollen's speed, rounded to the nearest preset within 25 rpm. Outside that range the light says
in yellow that the speed has no good spot. Both kinds use:

- **The hive in the Competition Manual** (figures 9-8 to 9-11): pivot 43.95 in up, raised cell tilted
  30°, a 20 in wide house-shaped opening from 53.5 in (lip) to 65.6 in (peak), hives 25.5 in apart.
- **Our CAD:** the exit is 10.6 in above the floor, on the middle line and 2.5 in behind the point
  the odometry tracks; the flat back is 7.95 in behind that point and the intake 12.8 in ahead.
- **The team's 120 pollen reports** (19–21 Dec), all shot with the robot's back against the wall:
  launch angle, exit speed, scatter and how much lower pollen 2–4 land are fitted to them.

| Speed (rpm) | Straight on, best (in) | Green straight on (in) | Pollen in, of 4 |
|---|---|---|---|
| 4,200 | 39 | 35–44 | 2.7 |
| 4,300 | 40 | 34–46 | 3.0 |
| **4,400 (usual)** | **41** | **32–51** | **3.0** |
| 4,500 | 34 | 31–51 | 2.8 |
| 4,600 | 31 | 29–33 | 2.5 |
| 4,700 | 30 | 29–30 | 2.4 |

Green is where the model gets at least 90% of that speed's best and at least 2 of 4 in. It reaches
3 in past the wall, so a small position error doesn't turn the wall spot red. The opening faces outward, so
spots reach about 60° to either side and shots from beside or behind the cell are red.

Run `node tools/physim/shot_presets.cjs` to regenerate both tables (about 30 s; `--dry` only prints).
It fits the shot, flies pollen in 3-D at every inch and every 2.5° around the cell with ±4° of aim
error, drops spots where the robot would touch a wall, the hive frame or a flower, and writes
`SimShotDatabase.java`.

**Simulated, not yet checked on the field.** Only the wall spot is backed by real reports. The model
assumes a stationary robot and no other robots.

**Where it stays right.** Without web placement or a Limelight fix, positions count from where the robot stood at INIT: start at the usual
spot, or place it on the web page. **After the hive tips**, the up cell is on the other side: gamepad 2 left stick click.

**How much distance and aim matter at one fixed speed** (the same model, 4,400 rpm, straight on; pollen
in of 4):

| Distance (in) | 24 | 26 | 28 | 30 | 32 | 34 | 36 | 38 | 40 | 42 | 44 | 46 | 48 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| In | 0.5 | 1.0 | 1.7 | 2.3 | 2.7 | 2.8 | 2.9 | 2.9 | 2.9 | 2.9 | 2.9 | 2.9 | 2.9 |

| Aim off by (°, − = to the right) | −12 | −10 | −8 | −6 | −4 | −2 | 0 | +2 | +4 | +6 | +8 | +10 | +12 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| In | 0.2 | 1.7 | 2.0 | 2.3 | 2.6 | 2.8 | 3.0 | 3.1 | 2.9 | 2.6 | 2.4 | 2.1 | 1.8 |

Too close costs far more than too far: under 30 in the pollen are still climbing past the lip. Within
6° of aim the burst keeps 2.3 or more, so the cue is ±6° (it was ±10°).

## Auto aim (22 Dec 2026)

**Since 26 Dec the right trigger aims by itself,** see [above](#the-right-trigger-aims-too-the-walking-shot-pretrained-faster-loops-26-dec-2026-0805). **Gamepad 2 left trigger + right bumper** is only for aiming without shooting.

Press it and the robot turns to the hive cell selected on gamepad 2 (left stick
click = cell, right stick click = alliance). It stays on the cell while the left stick drives. Any
right-stick input gives the turn back to the driver and switches auto aim off, and so does a second tap.
The Driver Station shows "AIMED" within 2.5° (`AIM_DONE_DEG`), or how far it still has to turn.

- It uses the same position as the shot light: Limelight, then web INIT, then sim INIT. With a wrong
  starting place it aims at the wrong place. Without a position it says so and does nothing.
- The CAD has the shooter's exit on the middle line of the robot, so it aims straight at the cell. If every
  aimed shot lands to one side, `AIM_EXIT_RIGHT_IN` corrects it: 1 in is about 1° (+ = aim further left).
- It is the heading hold with the hive as its target, using the same gains. The turn rate needed to
  stay on the cell while driving is added directly, so it doesn't lag behind.
- Standing, the right trigger's burst waits for it (1.2 s at most). With the left trigger it doesn't: watch for "AIMED" first. While driving the burst waits,
  see [Shooting while driving](#shooting-while-driving-23-dec-night).
- While the robot drives **and the trigger is held** it aims beside the cell on purpose, against the drive: the pollen drifts along with the robot.
- **Smoother since 24 Dec:** without the trigger it looks straight at the hive. Until then it always aimed ahead, so every move of the stick turned the robot. The driver's real stick
  moves of 24 Dec, simulated on 8 robots: off the hive 7.2 -> 0.6° (worst 30 -> 2.9), turning 19 -> 7 °/s, shaking 60 % less, driving as fast as before. The price: pulling the
  trigger while driving starts the supply ~0.04 s later (0.16 instead of 0.12 s), because it turns to the side first. The gains stayed: gentler ones make standing aim slower (0.58 -> 0.75 s).

Simulated with `python tools/physim/drivesim2d.py aim` on 21 robot variants (9–20 kg, different grip and
loop times, 10 of them matched to the 21-22 Dec logs); median, worst in brackets:

| | On the cell within 2° after | Turns past it by | Error 1 s later |
|---|---|---|---|
| Standing, 20° off | 0.27 s (0.53) | 0.4° (4.0) | 0.4° (0.6) |
| Standing, 45° off | 0.41 s (0.71) | 0.3° (6.4) | 0.4° (0.9) |
| Standing, 90° off | 0.63 s (0.90) | 0.2° (7.7) | 0.4° (1.3) |
| Standing, 179° off | 0.90 s (1.21) | 0.3° (9.7) | 1.1° (9.7) |
| Driving past at full stick, 45 in away | 0.57 s (1.46) | 1.4° (10.0) | 1.7° (2.4) |

The worst cases in the big turns are the heaviest, most slippery robot. Not yet tried on the real robot.

## What the robot learns, and when

**By itself, while shooting** (since 23 Dec, `AUTO_ADJUST`): how much speed a pollen takes, how strong the flywheel is, and how
much longer a pollen that leaves too slow must wait. Saved after every full burst since 25 Dec, see "Consistent learning". Where the pollen land it can't see.

Everything else changes only when:

- **A gamepad 2 report is submitted** (all 4 in: only the right bumper). The reported pollen go into the scoring window
  (`tuning/ShotWindow`). The window picks each pollen's next aim (the start speed with
  `BURST_PER_POLLEN` off). The window is fitted on the 26 analyzed bursts of 19 Dec (a fixed base,
  never pushed out) plus your own reports since (the last 120 pollen). Nothing is learned from
  bursts you don't report. The fit and the files are done beside the drive loop (since 23 Dec), so a report
  doesn't hold up the driving; the Driver Station shows what it learned a moment later. `SHOT_WINDOW_BUILD` other than `"dec19"` (e.g. `"dec19b"`, used while
  the new cross-bar was on) starts a window in its own file, without the base. **Since 25 Dec it is `"dec25"`:** it starts from the
  120 reported pollen up to 24 Dec with their corrected speeds (`START_REPORTS`, in the code). Since 25 Dec, 10:00, `"dec25b"`: with the reports of 25 Dec too, at their right distances.
- **A burst shot away from the wall is reported.** It moves the speed for that place and what is near it
  (`33541_shot_places_dec25b.txt`). Close to the wall's spot it counts for the window too, the less the farther away.
- **Only full bursts count, for all of this and for the auto adjust:** 4 pollen counted, and all 4 reported. With 3 of 3 nothing changes.
- **You change a pollen's trim** (gamepad 2 dpad up / down). Saved at once. Submitting the same burst
  again replaces its report, and share/back undoes it.
- **The odometry setup is run** ("33541 Odometry Setup", Y to save): pod directions and positions,
  in `33541_odometry.txt`. Nothing else writes it. Directions from a file before 22 Dec are
  checked while driving, every run (see "Any setup works").
- **A calibration is run.** "Shooter Test + Log" or "Calibrate from latest log" refits the flywheel
  model (`control/FlywheelModel`, which sets the PIDF gains) and the burst gap. Run one after
  anything on the shooter changes (roller, chain, motor, friction). The test calibrates from its own log only, "latest log" from
  the newest on the hub: after `pull-logs.ps1` there is none until the next run.

The settings are saved on the hub in `/sdcard/FIRST/settings/`:

- `33541_shooter_pidf.txt`: model, gains, speeds, per-pollen trims (`pollenTrim1`–`4`)
- `33541_shooter_window_dec19.txt`: your reports on the 19 Dec build (the analyzed 19 Dec base is
  in the code, not in this file; `33541_shooter_window.txt` is the old file, no longer read)
- `33541_shooter_window_dec25b.txt`: your reports since the build of 25 Dec, 10:00 (`SHOT_WINDOW_BUILD = "dec25b"`)
- `33541_shooter_window_dec25.txt`: the reports of 25 Dec before that, at distances 2.5 in off; kept, no longer read (they are in the code, corrected)
- `33541_shooter_window_dec19b.txt`: the reports from 19 to 24 Dec, with speeds up to 40 rpm too high; kept, no longer read
- `33541_shot_places_dec25b.txt`: the reports from away from the wall, with the place and the speed (the old `33541_shot_places.txt` and `33541_shot_distance.txt` are no longer read)
- `33541_shot_driving.txt`: the reports of bursts shot while driving
- `33541_shooter_adjust.txt`: what the shooter corrects by itself, since 25 Dec
- `33541_odometry.txt`: the odometry setup
- `33541_camera_dec25.txt`: the camera's own error, learned at the wall at INIT (the old `33541_camera.txt` is no longer read)
- `33541_calibration.txt`, `33541_before_calibration.txt`: Auto Calibrate, and the numbers from before it

**A file is never half written** (25 Dec 2026, code review; `tuning/SafeFile`). Until then most of them were written straight over the old one: the
power switch at that moment, or a full storage, could leave an empty file. Tried on the PC: with an empty window file the robot had no
scoring window at all and aimed at the A speed. It was never seen on the robot. Now the new text goes into a file beside it (`....new`) and
takes its place only when all of it is on the storage. If that fails, the old file stays. An empty or broken window or places file counts
as none: the robot starts from the reports in the code.

**Auto Calibrate's own file could have stopped every OpMode** (found the same day, never happened: nobody has saved a calibration yet). It
was read with `java.nio.file`, which came with Android 8; the Control Hub has Android 7.1.2 (read from it, 25 Dec). So after the first SAVE every INIT would have ended
with an error. It is read the plain way now, and a unit test looks for such calls in our code. 355 tests. Not tried on the robot.

The learned state from 17 Dec is backed up in `backups/v17dec-learned/`.

## Pit Check (24 Dec 2026)

**33541: Pit Check** goes through the robot before a match, all on gamepad 1. Not tried on the robot yet, only on the computer.

**Robot on a cart, wheels free, no balls in it, hands away.** Only the two pods at the end need the floor (or a finger that rolls them).

| Button | |
|---|---|
| **Right trigger, held** | Runs the step on the screen. It stops by itself when it is measured, and at once when you let go |
| **A** | "Yes, it did that", or go on |
| **B** | "No, that is wrong": FAIL, with the likely reason |
| **Y** | Again. On the result: back to the first one that didn't pass |
| **dpad right / left** | Skip / back |

Nothing moves without the trigger, and holding on never starts the next step: let go first. The powers are low (wheels 0.2, intake 0.4, supply
0.6); **only the flywheel gets fast (3000 rpm).** A PASS goes on by itself after a second, a FAIL waits. A person decides only where the robot can't know.

| Step | Good is |
|---|---|
| Battery | 12.4 V or more, at rest |
| Configuration | all 13 names found (without the camera's) |
| Light | you see red, green, blue |
| Color sensor | it sees a pollen held in front of it, and that it is a pollen |
| Pinpoint | READY, the heading moves at most 0.3 deg in 3 s, the Odometry Setup is saved |
| Limelight | it answers, 10 pictures/s or more, its chip at most 75 C. Not in the configuration: skipped |
| Gate, flower arms | you see them move and come back |
| 4 wheels, intake | you see it turn forward (in), then back. The current is shown, and which wheel takes much more or less than the others |
| Supply | 250 rpm or more, both ways, and it counts the right way |
| Shooter | 3000 rpm in 1.5 s or less (normal 0.4 s), and it stays there |
| Battery under load | it drops 1.7 V or less while the shooter starts (normal 0.75 to 1.3 V) |
| Forward pod, sideways pod | it counts 4 in there **and back** |

At the end: green light = READY, red = something failed, yellow = not everything was done (also when you skipped a step). A part that isn't fitted, like the Limelight now, doesn't count. The result is also in `33541_pitcheck_<time>.csv`,
`pull-logs.ps1` copies it.

It says what the numbers fit: no current = motor cable or port; current but 0 rpm = jammed, or the encoder cable. The limits (`PIT_*`) for shooter
and battery come from the logs of 22 and 23 Dec. For the wheels' and the intake's current there are no logs, so they never fail by themselves.

Code: `pit/PitCheck` (the buttons and the rules), `pit/PitSteps` (each part), `opmodes/PitCheck33541` (the hardware). Tests: `PitCheckTest`.

## Auto Calibrate (24 Dec 2026)

**33541: Auto Calibrate** measures by itself what was set by hand before. **Not tried on the robot yet, only on the computer.**

**1. Place it:** its **back flat on a field wall**, 6 ft free in front, 3 ft to each side. No balls in it, flower arms up, a full battery, nobody near.
**It drives and turns by itself, and the flywheel runs at full power.**
**2. INIT, START, then hold gamepad 1's right trigger.** Let go = everything stops at once. Hold again = it goes on where it was.

| Button (gamepad 1) | |
|---|---|
| **Right trigger, held** | Goes on. Nothing moves without it |
| **X** | Leave this part out. In the result: leave this line out / take it again |
| **dpad** | Dial a number in (up / down big steps, right / left small ones). In the result: up / down = choose a line |
| **A** | "That's it", go on |
| **Y** | In the result: **SAVE** the lines with an X |
| **LB + B** | Put back the numbers from before the last SAVE, also days later. Again = the calibration's numbers |

The wall takes the place of the driver's eyes: the robot drives away from it and comes back to it, so it knows by itself which way is forward, which way
each pod counts and when it has turned a whole turn. **One question is left at the end: did it turn LEFT first?** If the motors and the Pinpoint were both
mirrored, everything would look right to the robot.

**Nothing changes before Y.** The result shows every number "before -> now". The old numbers are kept in `33541_before_calibration.txt`.

### What it measures

| Number | How | Who |
|---|---|---|
| Pod directions and places (`ODO_FORWARD_SIGN`, `ODO_SIDEWAYS_SIGN`, `ODO_FORWARD_LEFT_MM`, `ODO_SIDEWAYS_AHEAD_MM`) | out from the wall, 4 turns left, 4 right | robot |
| Gyro scale (`ODO_YAW_SCALAR`) and drift | whole turns between two times flat on the wall; 8 s standing | robot |
| Robot size (`ROBOT_FRONT_IN`, `_LEFT_IN`, `_RIGHT_IN`) | touches the wall with each side | robot, and its width from you |
| Flywheel model (`MODEL_A/B/C`), how it slows down (`SHOOTER_COAST_*`) | 8 power steps, ~20 s, as in the Shooter Test | robot |
| Supply timing (`POLLEN_TRAVEL_S`) | the last full bursts in the logs on the hub, 12 or more; changed only if off by more than 15 ms | robot |
| Pod counts per mm (`ODO_TICKS_PER_MM`) | drives 48 in out, **you measure with a tape** | both |
| Color sensor (`COLOR_BALL_IN`) | nothing in front, then a pollen | both |
| Gate and flower arms (`BALLIN_BRAKE`, `BALLIN_OPEN`, `FLOWER_*_DOWN`) | you move the servo in steps of 0.01 and look. Gate never above 0.25, arms never further down than the team had them (0.68 / 0.66) | you |
| Camera mount | nothing to do: INIT with the back flat on the wall learns it; after moving the camera hold gamepad 1's left stick down there (see "Limelight: the hive's tags") | robot |

### What stays by hand, and why

- **Speed for each distance, aim:** no sensor sees where the pollen lands. Gamepad 2 reports teach it.
- **Hold and turn gains:** tuned in the simulator (12 kg robot; searched again at 11.35 kg: the same).
- **`DRIVE_YAW_FF`:** it only shows at full speed. Measured slowly it came out as 0.02 to 0.05 where 0.07 is right.
- **Motor directions:** Pit Check, with your eyes. Wrong ones stop this calibration.
- **`FIELD_SIZE_IN`:** tape, wall to wall.

### What it finds wrong

The odometry part stops, says what it is, and offers no numbers (the other parts go on): motors backwards, left / right or front / back motors swapped, a motor without
power, pod plugs swapped, Pinpoint upside down or silent, a pod that counts at least 10 % less one way, not at the wall, something in the way. Our forward pod was one
of those on the morning of 22 Dec (backward), since 12:46 that day it counts both ways. If it happens again: fix the pod first, this can't measure around it.

### In the simulator

`DriveCalibrationTest`, 16 made-up robots with wheels that slip, a battery that sags and delays:

| | 6 aluminium robots | 10 wooden ones |
|---|---|---|
| Whole driving part | 77-79 s | 77-82 s |
| Pods, off by at most | 11 mm (LB pulls less there, so it turns about a point beside the middle: right for the odometry) | 0.7 mm |
| Gyro scale (made 0.4 % too big or 0.3 % too small) | found to 0.02 % | found to 0.02 % |
| Farthest from the wall (its middle) / sideways / fastest | 35 in / 5 in / 26 in/s | 35 in / 3 in / 26 in/s |

The whole OpMode also ran on the PC with simulated motors, servos and Pinpoint, from INIT to SAVE and undo (about 2.5 minutes with every part).

Letting go at random moments and being pushed meanwhile still gives the right numbers. All 16 faults tried (4 robots each) stop it, with the right reason.

**The real field is not in it:** gaps between tiles, wheels that slip differently on each tile. So the first time: a finger ready to let go, and compare the numbers with
the old ones before Y.

**Which one now, this or the Odometry Setup?** Either saves the same pod numbers. This one needs a wall and measures the gyro and the size too; the Odometry Setup needs no wall.

A number changed later in `RobotConstants.java` wins over the calibrated one (the start screen then says "changed in the code since"). That is not so for the odometry and the
flywheel model: they have always been in their own files.

**Undo** puts back only the numbers that calibration changed. What gamepad 2 reports taught the shooter since then stays. Two things to know: after undoing the gyro's scale
switch the robot off and on once (the Pinpoint keeps it until then; the screen says so), and AutoAdjust starts again with the flywheel's push at 100 %.

Files: `33541_calibration.txt` and `33541_before_calibration.txt` in `FIRST/settings`; each run's result in `33541_calibration_<time>.csv`, `pull-logs.ps1` copies it.
Code: `calib/Calibration` (the order, the result), `calib/DriveCalibration`, `FlywheelCalibration`, `SupplyTiming`, `HandParts` (the parts), `calib/CalibrationStore` (save, undo),
`opmodes/AutoCalibrate33541` (the hardware). Tests: `calib/*Test`, the simulated robot is `control/CalibSim`.

## Replay a match (24 Dec 2026)

Open [`tools/replay/replay33541.html`](tools/replay/replay33541.html) in a browser (double-click), then **Open folder**: `robot-logs\<day>`.
It works without internet and nothing leaves the computer.

- The field with the robot, its way, where it shot from and what it aims at; for an Auto also where the path wanted it (orange circle).
- Below it everything at that moment: light, what it does, flywheel, supply, gate, balls, battery, camera, loop time.
- Charts with one time: click or drag in them to go there. 0.25x to 16x, the whole run down to 3 s.
- **Looks wrong:** full power on the flywheel or the supply but it doesn't turn, a battery below 9.5 V, a loop that stood still, a position that leapt.
- **Bursts:** how many left, how fast each was and how far off its plan, how long it took, what was reported on gamepad 2.
- Keys: space, N / P next burst / the one before, arrows 1 s (with shift 0.05 s).

It reads the old logs too: all 441 of 16 to 23 Dec open. **TeleOp logs from before this build don't say where on the field the robot was.** For those it is
counted from the wall you pick, a guess that can end far outside the field after a long drive.

New in the shooter log for it: `gate`, `cell_x`, `cell_y`, `field_x`, `field_y`, `field_deg`, `light`. The line is written without `String.format`
now (`tuning/CsvLine`): on the PC 1.9 instead of 6.7 us, with 7 values more. Not measured on the robot.

Test: `node tools/replay/test_replay.cjs robot-logs\2026-12-23`.

## Code map

**Everything in one map:** [`CODE-MAP-33541.md`](CODE-MAP-33541.md) lists what the robot can do, every function and what calls it. To click through it, open
[`tools/codemap/code-map.html`](tools/codemap/code-map.html) in a browser. After a change: build, then `python tools/codemap/codemap.py`.

| Path | Contents |
|---|---|
| `RobotConstants.java` | Every name and number, with the reason behind it |
| `subsystems/` | Intake, Supply (full power), Shooter (PIDF + battery compensation), Drivetrain (+ reversal cap), Localizer (Pinpoint pods + gyro, Limelight), PinpointReader (its reads, in a thread), PodDirections (which way each pod counts, blind ones), PositionBlend (pods weighed against the prediction), FieldWalls (walls correct the position), PodCount (the pods' own count for the counter hit), Flowers (the mirrored servos), CarriedPose (from Auto to TeleOp), ShotLight (can a burst score from here), StatusLight (the RGB light) |
| `control/` | `FlywheelModel` (motor + flywheel physics), `PIDFController`, `DriveAssist` (field-centric, heading hold, counter hit), `Auto` (one auto, and the ready-made ones), `PathPlan` (its way: places, headings, speeds, times, points, what is in the way), `PathFollower` (drives it), `PathEvents` (loads, waits, shoots on it), `IntakePush` (the last pollen of a burst) |
| `tuning/` | `BurstController` (one burst: per-pollen aims, supply hold, spin-up, flywheel power, counting, reports, counters), `PollenDetector`, `AutoAdjust` (corrects itself while shooting), `ShotWindow`, `BallReport`, `ShooterCalibrator`, `ShooterGainStore`, `ShooterLog`, `PollenLog`, `PathLog`, `AutoStore` (the saved autos and the choice, `/sdcard/FIRST/settings/33541_autos.txt`) |
| `pit/` | `PitCheck` (steps, buttons, result), `PitSteps` (what is good for each part): no hardware in it, so it is tested on the computer |
| `calib/` | Auto Calibrate: `Calibration` (order, result), `DriveCalibration`, `FlywheelCalibration`, `SupplyTiming`, `HandParts` (what needs a person), `Item` (every number it can change, with its limits), `CalibrationStore` (save, undo) |
| `opmodes/` | The OpModes above; `FeedControl` = the trigger logic shared by TeleOp, the test and Auto |
| `web/` | `FieldView` (live pose, trail, the Driver Station map, the page's data), `WebDrive` (driving from the page: PIN, what stops it), `FieldViewWeb` (the page on the Control Hub's web server; the page itself is `TeamCode/src/main/assets/fieldview33541.html`) |

Every run logs each loop to `/sdcard/FIRST/data/33541_shooter_<time>.csv`, and one row per pollen
(aim, trim, speed, gap, supply hold, restart → hit, early stop) plus every report to
`/sdcard/FIRST/data/33541_pollen_<time>.csv`.

**Live watch:** `python tools/live_watch.py` follows the newest pollen log on the hub over adb while
you drive: each burst as it ends, each report, a running per-pollen counter (IN / LOW / HIGH and
the speeds that went IN) and the measured lead. `--file <pulled csv>` replays a file.
`python tools/burst_log.py <log>` prints one line per burst: when each pollen was seen, its speed,
the aims and the report (the supply-restart columns apply to logs from the aimed burst only).

**The math:** every equation the code, the simulator and the analysis use, with the numbers
plugged in, is in [`SHOOTER-MATH-33541.md`](SHOOTER-MATH-33541.md).

## Install and simulate

- `.\install-robot.ps1`: build and install over USB. It refuses while an OpMode is running.
- `.\pull-logs.ps1`: copies our logs (`33541_*.csv`) from the Control Hub to `robot-logs\<day>\` in this project and then deletes them on
  the hub to free its storage. A log is deleted only after its copy has the same MD5 checksum. What the robot learned (`settings/33541_*`)
  is copied too, to `robot-logs\settings\<time>\`, whenever something in it is new; on the hub the settings are only read, and the SDK's own
  files are never touched. It refuses while an OpMode is running. `-CopyOnly` deletes nothing. The logs are not in git: keep the folder if you need them.
  Both parts are in use on the real hub (settings since 25 Dec 2026, 16:21).
- `sh tools/physim/run.sh learn 120 1 12.9` runs a physics simulation of bursts on the 19 Dec build
  with the real robot code (Git Bash), fitted to the 19 Dec logs: driven push wheel, pollen gaps
  97 / 72 / 67 ms of supply running (`-Dg19`), speed loss `-Ddropx=0.65`, the 01:54 Shooter Test
  flywheel (`-Dplant=dec19`), landing window 4278–4598 true rpm (`-Dlo` / `-Dhi`, edges `-Dsigma=117`)
  with 27% random landings (`-Drandom=0.27`), robot starting from its seed window
  (`-Dwbuild=dec19b`: a fresh window). `-Dstack=rpm`
  adds a front-stack push that grows with the supply speed. A mode other than `learn` (e.g.
  `fixed`) learns nothing from the reports.
  `-Dperpollen=0` runs the 18 Dec nonstop burst, `-Dlead=s` / `-Dtol=rpm` / `-Dtrims=a,b,c,d` the
  robot's per-pollen settings, `-Dg19=s` the pollen spacing in supply-running time,
  `-Dmotors=n` puts n shooter motors on the roller, `-Dbattrim=0` turns off the high-battery trim, `-Dwbuild=dec19b` starts from a fresh window (no 19 Dec seed), `-Dwin=rpm` moves the true window, `-Dearly=0` stops the supply only on the sure hit, `-Dfcsame=0` one loop (`-Dfcdelay=0.010`) late
  (both = the code before the early stop), `-Dcoast=s` how long the stack still moves after a stop
  (0.005, fitted to the robot's 27%),
  `-Dbuild=dec17 -Dplant=today -Dcold=1 -Dlo=4320 -Dhi=4960 -Dsigma=200 -Dbias=0,0,0,-160
  -Dcollide=0.35 -Dtight=0.08` the 17 Dec build as calibrated on 18 Dec.
  `-Dwindow=backups/v17dec-learned/33541_shooter_window.txt` starts from a saved window,
  `-Dauto=burst` / `-Dauto=old` runs Auto with the TeleOp burst / the fixed times,
  `-Dinertia=k` a k× heavier flywheel, `-Dgear=g` the flywheel geared g:1 up, `-Dsigma=rpm` the
  landing scatter. See `tools/physim/PhySim2.java`.

Older history (all experiments, tags and stashes of 16–18 Dec 2026) is kept in the git tag
`archive/old-history-2026-12-18`.
