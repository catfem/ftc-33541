# Code map: FTC 33541

**Version Final 1, 26 Dec 2026.** What the robot can do (53 things), and how the code behind it is connected: 99 classes, 1279 functions, 2410 calls.
The calls are read from the compiled code, the descriptions from the comments in it. **Don't edit this file:** `python tools/codemap/codemap.py` writes it.

To click through it: open [`tools/codemap/code-map.html`](tools/codemap/code-map.html) in a browser (works without internet).

- [What the robot can do](#what-the-robot-can-do)
- [One loop of TeleOp](#one-loop-of-teleop)
- [How the parts are connected](#how-the-parts-are-connected)
- [Every class and function](#every-class-and-function)

## What the robot can do

### Drive

| Function | How to use it | What it does | Goes through |
|---|---|---|---|
| **Who drives** | GP2 START alone: it drives, again: back. GP1 START: takes it back | The two gamepads change their jobs. Every INIT begins with gamepad 1. | `Pads.update` → `Pads.driverPad` |
| **Field-centric driving** | GP1 left stick moves, right stick turns. GP2 with LT held: dpad left: on / off, back: forward is here | Up on the stick is away from the driver, whichever way the robot faces. | `DriveAssist.drive` → `Localizer.getDriverHeading` → `Drivetrain.driveRobotCentric` → `Drivetrain.send` |
| **Nose first** | By itself: 0.5 s at full stick. GP2 LT + LB: on / off | On a long way the robot turns its nearest end, front or back, the way it drives: that is its fastest way. | `NoseFirst.update` → `TurnLoop.power` → `DriveAssist.drive` → `Drivetrain.mix` |
| **Soft walls and leg help** | By itself, with a sure place on the field. GP2 LT + LB held 0.5 s: on / off | Brakes just before a wall and touches softly, slides past the end of the hive frame or a flower, and turns flat to the wall while loading. Only what the sticks ask for is changed. | `DriveAssist.help` → `DriverHelp.turn` → `DriverHelp.power` → `DriveAssist.drive` |
| **Heading hold** | By itself, with the right stick released | The robot keeps the heading it had. It steers its turning speed, so it does not wobble. | `DriveAssist.drive` → `Localizer.getOmega` → `TurnLoop.power` |
| **Counter hit** | By itself, with both sticks released. GP2 LT + dpad right: on / off | Pushed away while it stands, it drives back to its spot. | `DriveAssist.drive` → `HoldSpot.update` → `PodCount.getX` → `HoldSpot.power` → `Drivetrain.driveRobotCentric` |
| **Pin guard** | By itself | It lets go within about 1 s when it would press on a robot that stays there (rule G421). Pushed by others, it holds on. | `DriveAssist.drive` → `DriveAssist.pinGuard` → `DriveAssist.fightOn` |
| **Auto aim** | By itself while GP1 right trigger is held. GP2 LT + RB: on / off without shooting. The right stick takes over | It turns to the hive cell of its half while the flywheel spins up, and stays on it while the left stick drives. It aims ahead only while the trigger is held. | `WalkingShot.isAiming` → `ShotLight.followRobot` → `ShotLight.aim` → `ShotLight.presetAim` → `DriveAssist.drive` → `TurnLoop.power` |
| **Shooting while driving** | Hold GP1 right trigger while driving | It aims beside the hive for the drift, and each pollen waits until the aim is good. Reports of these bursts teach only the speed while driving. | `WalkingShot.update` → `ShotLight.driving` → `DrivingShot.DrivingShot` → `DrivingSpeed.rpm` → `DrivingSpeed.learn` → `WalkingShot.waits` → `BurstController.setWalking` |
| **Slow while shooting** | By itself, while a burst is wanted (GP1 right trigger, or left trigger with the shooter on) | The left stick drives slowly until the 4th pollen is out, slower still on a weak battery. | `WalkingShot.share` → `DriveAssist.drive` |
| **Battery care** | By itself | A sharp change of direction takes no more current than the battery gives. | `Drivetrain.reversalCap` → `Drivetrain.batteryAmps` → `Robot.getKnownAmps` |

### Know where it is

| Function | How to use it | What it does | Goes through |
|---|---|---|---|
| **Pods and gyro** | By itself, after 33541 Odometry Setup | Two pods and the Pinpoint's gyro. A thread reads them, so the loop never waits. If it is silent at INIT, it is asked again about once a second until START. | `Localizer.askAgain` → `PinpointReader.readOnce` → `Localizer.update` → `PodDirections.update` → `PodCount.update` |
| **A pod that slips** | By itself | The pods are weighed against what the motors should have done. | `Localizer.update` → `PositionBlend.update` → `PositionBlend.predict` |
| **Wall fix** | Push against a wall for 0.3 s. Or stand flat and hold GP2 LT and left stick down | The field's walls set the position right. | `Localizer.useWalls` → `FieldWalls.update` → `Localizer.sayAtWall` |
| **Camera** | Needs "limelight" in the robot configuration | The tags under the hive say where the robot stands, also at the start. When it is not sure, it is not used. | `Localizer.useCamera` → `HiveTags.solve` → `FieldFix.picture` → `FieldFix.first` → `Localizer.isCameraSure` |
| **Camera rest** | By itself, between programs | The camera gets hot and its mount is PLA, so it rests while nothing runs. | `CameraRest.onOpModePostStop` → `CameraRest.rest` → `CameraRest.wake` |
| **Start place** | By itself: stand in front of your hive at INIT, or set the spot on the web page. GP2 right stick click: the other alliance | Where the robot stands at START, and whose hive is ours. The camera may correct both, also after a quick START. | `FieldView.getStart` → `Localizer.setStart` → `FieldFix.setStart` → `Localizer.getFacing` → `ShotLight.setBlueAlliance` |
| **From auto to TeleOp** | By itself, within a minute. GP2 LT + B before START: forget it | TeleOp goes on from where Auto ended, with Auto's alliance. An empty read of the Pinpoint at INIT does not lose it. | `Localizer.keepForTeleOp` → `CarriedPose.save` → `Localizer.setUpPinpoint` → `CarriedPose.take` → `Localizer.getCarried` |

### Shoot

| Function | How to use it | What it does | Goes through |
|---|---|---|---|
| **Flywheel** | By itself with GP1 right trigger. GP2 with LT held: A or Y: on, B: off, dpad up / down: faster / slower. GP2 both triggers: motor model on / off | A motor model gives the power, the control loop corrects it, and the battery voltage counts. | `Shooter.setTargetRpm` → `Shooter.update` → `FlywheelModel.applyGains` → `PIDFController.calculate` |
| **Shooter on one button** | Hold GP1 right trigger | Spins up and turns to the hive at the same time, shoots the 1 to 4 balls that are in, goes off by itself. Let go earlier: it stops there. | `OneButtonShot.wants` → `WalkingShot.update` → `FeedControl.update` → `OneButtonShot.update` |
| **Burst of 4 pollen** | GP1 right trigger; or GP2 LT + A, then hold GP1 left trigger | Each pollen has its own speed. The supply stops when a pollen touches the wheel and goes on in time for the next. | `FeedControl.update` → `BurstController.update` → `PollenDetector.update` → `BurstController.pollenAim` → `BurstController.hold` → `Supply.feed` |
| **Speed for the place** | GP2 LT + START: on / off | How fast the flywheel turns follows the distance and the angle to the hive. | `ShotLight.spot` → `BurstController.setSpot` → `BurstController.followSpot` → `DistanceSpeed.rpm` → `DistanceSpeed.tableRpm` |
| **Self-correcting** | By itself, in full bursts | It notices a weaker flywheel, or pollen that take more speed, and adds what is missing. | `AutoAdjust.wheel` → `AutoAdjust.pollenTook` → `AutoAdjust.left` → `AutoAdjust.real` |
| **Learning from reports** | GP2 all 4 in: only right bumper; else A / X / Y / B = in / low / high / miss, right bumper = send; share = undo | Where pollen 1 to 4 landed teaches the speed for that place, or, shot while driving, only the speed while driving. Only full bursts count. | `BallReport.update` → `BurstController.applyReport` → `ShotWindow.learn` → `DistanceSpeed.learn` → `DrivingSpeed.learn` → `BurstController.undoReport` |

### Pollen in and out

| Function | How to use it | What it does | Goes through |
|---|---|---|---|
| **Loading** | Hold GP1 left trigger with the shooter off | Intake and supply run, the gate keeps pollen off the flywheel. | `FeedControl.update` → `Intake.in` → `Supply.intake` → `BallGate.update` |
| **Spitting out** | Hold GP1 left bumper | Intake and supply run backwards. | `FeedControl.update` → `Intake.out` → `Supply.reverse` |
| **Last pollen push** | By itself, in a burst | A short push of the intake brings the last pollen into the line. | `FeedControl.pushIntake` → `IntakePush.update` |
| **Keeping pollen in** | By itself, while driving with the shooter off | The intake turns slowly inwards while the last pollen could roll out: braking, backing up, turning, driving sideways. | `FeedControl.update` → `IntakeHold.update` → `IntakeHold.rollsOut` → `BallCounter.watchKept` |
| **Counting** | By itself | The color sensor counts pollen and nectar. Three blips at 4 balls, a long rumble for the opponent's nectar. | `BallSensor.update` → `BallSensor.read` → `BallCounter.update` → `BallCounter.closest` → `Robot.hasWrongNectar` |
| **Battery warning** | By itself | Below 12.2 V at rest the light flashes red and orange for a second now and then, before START too. | `BatteryWatch.load` → `BatteryWatch.reading` → `BatteryWatch.isLow` → `StatusLight.setBatteryLow` → `StatusLight.withBattery` |
| **End of the match** | By itself | Both gamepads rumble with 30 s left (two long ones) and with 10 s left (left and right in turn, quickly). Counted from START. | `MatchEnd.update` → `MatchEnd.say` → `MatchEnd.isSpeaking` → `MatchEnd.describe` |
| **Hive tips and hit rate** | By itself | The camera sees which cell is up. Counts the tips, and works out from the balls shot between them how many go in. Nothing learns from it. | `HiveTags.getUp` → `Localizer.getHiveUp` → `HiveTips.update` → `HiveTips.rate` → `HiveTips.describe` → `HiveTips.keep` |
| **Stuck supply** | By itself | The light turns orange when the supply gets power but does not turn. | `Supply.isStuck` → `Robot.showLight` → `StatusLight.choose` |
| **Flower arms** | GP2 LT + X: up / down | Two servos turn opposite ways. Down is held, up is let go. | `Flowers.toggle` → `Flowers.update` |

### Show

| Function | How to use it | What it does | Goes through |
|---|---|---|---|
| **Shot light** | GP2 left stick click: other cell. Right stick click: red / blue | Green only when the math and the camera agree that a burst scores from here. Yellow: only the math says so. | `ShotLight.update` → `ShotLight.updateAnySpeed` → `ShotZone.ShotZone` → `Localizer.isCameraSure` → `ShotLight.getSign` → `StatusLight.update` |
| **Light colors** | By itself. 33541: RGB Test shows them all | Purple: 4 balls in. With green or yellow in turn: and a burst scores from here. Blue: wait for the flywheel. White: a ball went in. Orange: the supply is stuck. Red flashing: spit a ball out. Red and orange: weak battery. All colors in turn: waiting for START. | `StatusLight.breatheUntilStart` → `Robot.showLight` → `StatusLight.update` → `StatusLight.choose` → `StatusLight.position` |
| **Driver Station screen** | GP2 LT + right stick click: short / with all details | Before START what is missing or not ready, then what the robot does, ten times a second. | `TeleOp33541.ready` → `TeleOp33541.screen` |
| **Driver Station map** | Always there | The field with the robot on it, allowed at events. | `Localizer.publishView` → `FieldView.publish` → `FieldView.mapText` |
| **Web page** | http://192.168.43.1:8080/33541, at home only (rule R704) | Live position, planned path, INIT spot, and the tab to draw an auto. | `FieldViewWeb.attachWebServer` → `FieldViewWeb.answer` → `FieldView.json` → `FieldViewWeb.saveStart` → `FieldView.planJson` |
| **Computer Drive** | Its own program, with the page's Drive tab, at home only | Keyboard or mouse drive the robot. A PIN, and it stops when the page is gone. | `ComputerDrive33541.runOpMode` → `WebDrive.open` → `WebDrive.read` → `DriveAssist.drive` |

### Drive by itself

| Function | How to use it | What it does | Goes through |
|---|---|---|---|
| **Auto** | Choose with GP1 at INIT, or on the web page | It drives the path and shoots, loads and waits at its stops. Seven are ready, with one, two or three hive tips. | `Auto33541.choose` → `Auto.plan` → `PathPlan.parse` → `PathFollower.update` → `PathEvents.update` → `FeedControl.update` |
| **Loading in Auto** | By itself, with the color sensor | At a wall or a flower it pushes on until it touches, in a corner to the side too. No new ball: it lets go and pushes again, at a flower sooner. With 4 balls in it drives on at once. It stops loading in time to shoot what is in. With fewer than 4, the intake runs on while it drives. | `BallCounter.update` → `BallSensor.isReading` → `PathEvents.update` → `PathEvents.isPressing` → `PathEvents.isLettingGo` → `PathPlan.toShoot` → `PathFollower.press` → `DriveAssist.press` → `FeedControl.update` |
| **Flower in Auto** | By itself, where a way has the flower arms down | It stops before the flower until the arms are down, drives in, loads, backs out straight, and then lifts them. | `PathPlan.armsStops` → `PathPlan.keepDown` → `PathFollower.update` → `PathEvents.update` → `PathEvents.isArmsDown` → `Flowers.setDown` |
| **Your own autos** | Web page, tab Auto | Drawn autos are kept on the robot. | `AutoStore.save` → `AutoStore.choose` → `AutoStore.getChosen` |
| **Something in the way** | By itself | Blocked or off its path, it tries again and then stops. | `PathFollower.update` → `PathFollower.stop` → `PathFollower.describe` |

### Check and calibrate

| Function | How to use it | What it does | Goes through |
|---|---|---|---|
| **Pit Check** | 33541: Pit Check | Every part once, before a match: pass or fail, with what was measured. | `PitCheck33541.runOpMode` → `PitCheck.update` → `PitCheck.getResult` → `PitCheck.toCsv` |
| **Auto Calibrate** | 33541: Auto Calibrate, back flat on a wall | It measures odometry, gyro, robot size, flywheel and supply timing by itself. | `AutoCalibrate33541.runOpMode` → `Calibration.update` → `DriveCalibration.run` → `FlywheelCalibration.run` → `SupplyTiming.fromLogs` → `CalibrationStore.save` |
| **Odometry Setup** | 33541 Odometry Setup | Which way the pods count and where they sit. | `OdometrySetup33541.runOpMode` → `OdometryCalibration.update` → `OdometryStore.save` |
| **Shooter Test** | 33541 Shooter Test + Log | Power steps for the motor model, then test bursts. | `ShooterTest33541.runOpMode` → `ShooterCalibrator.calibrate` → `ShooterGainStore.save` |
| **Calibrate from a log** | 33541 Calibrate from latest log | Nothing moves: it takes the shooter's numbers from the newest log, shows them at INIT and saves them at START. | `ShooterCalibrate33541.runOpMode` → `ShooterCalibrator.calibrate` → `ShooterGainStore.save` |
| **Single part tests** | Motor Test, Hardware Check, Color Sensor Test, RGB Test | One part at a time. | `MotorTest33541.runOpMode` → `HardwareCheck33541.runOpMode` → `ColorSensorTest33541.runOpMode` → `RgbTest33541.runOpMode` |

### Remember

| Function | How to use it | What it does | Goes through |
|---|---|---|---|
| **Logs** | By itself. Copy them with pull-logs.ps1, watch them with tools/live_watch.py, play them with tools/replay | Every loop, every pollen and every driven path. | `ShooterLog.log` → `PollenLog.pollen` → `PathLog.log` |
| **Saved numbers** | By itself | What was measured or learned is still there after a restart. A file is written beside the old one first, so a switched-off robot can't leave half of one. | `SafeFile.write` → `SafeFile.read` → `OdometryStore.load` → `ShooterGainStore.load` → `ShotWindow.load` → `DistanceSpeed.load` → `DrivingSpeed.load` → `CameraStore.load` |

## One loop of TeleOp

About 130 times a second on the robot: most loops take 5 to 6 ms, 7 to 8 ms on average (TeleOp logs of 26 Dec 2026, 08:08 to 08:29). In this order:

1. **Read**: `Robot.update`. All sensors once: hub data, pods, camera, color sensor, battery. The motors get what the last loop decided.
2. **Who**: `Pads.update`. Whose gamepad drives. Near the end of the match both rumble.
3. **Drive**: `DriveAssist.drive`. Sticks, auto aim, heading hold or counter hit become four wheel powers, softer next to a wall or the hive's frame.
4. **Place**: `ShotLight.spot`. Distance and angle to the hive cell, for the flywheel's speed.
5. **Feed**: `FeedControl.update`. Triggers become intake, supply and gate. With the shooter on, the burst decides.
6. **Learn**: `BallReport.update`. Gamepad 2 reports of the last burst.
7. **Count**: `HiveTips.update`. Balls in the robot, and how often our hive tipped.
8. **Light**: `ShotLight.update`. Can a burst score from here? Then Robot.showLight picks the color.
9. **Write**: `ShooterLog.log`. One line of the log.
10. **Tell**: `TeleOp33541.screen`. Ten times a second: the Driver Station and the web page.

## How the parts are connected

An arrow is "calls", the number is how many calls there are in the code (5 or more).

```mermaid
flowchart LR
  g0["Programs"]
  g1["Drive and aim"]
  g2["Position"]
  g3["Shooter"]
  g4["Pollen"]
  g5["Shot area and light"]
  g6["Paths"]
  g7["Web page"]
  g8["Checks and calibration"]
  g9["Logs and saved files"]
  g10["Shared by all"]
  g0 -->|124| g3
  g0 -->|98| g2
  g0 -->|68| g1
  g0 -->|67| g8
  g0 -->|60| g4
  g0 -->|56| g9
  g0 -->|48| g5
  g0 -->|44| g6
  g5 -->|39| g2
  g1 -->|34| g2
  g0 -->|28| g10
  g8 -->|26| g0
  g7 -->|23| g6
  g0 -->|22| g7
  g8 -->|18| g3
  g3 -->|18| g9
  g10 -->|17| g4
  g10 -->|14| g5
  g3 -->|14| g4
  g10 -->|11| g2
  g10 -->|10| g3
  g8 -->|10| g9
  g9 -->|9| g8
  g10 -->|7| g1
  g8 -->|5| g4
```

## Every class and function

### Programs

Chosen on the Driver Station.

#### TeleOp33541

**"33541 TeleOp"** on the Driver Station. FTC 33541 TeleOp - mecanum drive + intake / supply / shooter. [opmodes/TeleOp33541.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/TeleOp33541.java), 501 lines.

Uses: [`BallGate`](#ballgate), [`BallReport`](#ballreport), [`BallSensor`](#ballsensor), [`BurstController`](#burstcontroller), [`DriveAssist`](#driveassist), [`Drivetrain`](#drivetrain), [`FeedControl`](#feedcontrol), [`FieldView`](#fieldview), [`Flowers`](#flowers), [`FlywheelModel`](#flywheelmodel), [`HiveTips`](#hivetips), [`Intake`](#intake), [`Localizer`](#localizer), [`MatchEnd`](#matchend), [`OneButtonShot`](#onebuttonshot), [`Pads`](#pads), [`PollenLog`](#pollenlog), [`Robot`](#robot), [`Shooter`](#shooter), [`ShooterGainStore`](#shootergainstore), [`ShooterLog`](#shooterlog), [`ShotLight`](#shotlight), [`StatusLight`](#statuslight), [`Supply`](#supply), [`WalkingShot`](#walkingshot)  

| Function | What it does | Called from |
|---|---|---|
| [`ready(robot, burst, fromAuto, blueAuto)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/TeleOp33541.java#L428) | Before START. | itself |
| [`screen(robot, burst, feed, assist, report, pads, autoAim, walk, aim, wrongNectar, end, hive, loopMs)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/TeleOp33541.java#L465) | The short screen: what the drivers need in a match. | itself |

Also: `runOpMode`, `deadband`

#### Auto33541

**"33541 Auto"** on the Driver Station. The autonomous. [opmodes/Auto33541.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/Auto33541.java), 351 lines.

Uses: [`Auto`](#auto), [`AutoStore`](#autostore), [`BallGate`](#ballgate), [`BallSensor`](#ballsensor), [`BurstController`](#burstcontroller), [`DriveAssist`](#driveassist), [`Drivetrain`](#drivetrain), [`FeedControl`](#feedcontrol), [`FieldView`](#fieldview), [`Flowers`](#flowers), [`HiveTips`](#hivetips), [`Intake`](#intake), [`Localizer`](#localizer), [`PathEvents`](#pathevents), [`PathFollower`](#pathfollower), [`PathLog`](#pathlog), [`PathPlan`](#pathplan), [`PodDirections`](#poddirections), [`PollenLog`](#pollenlog), [`Robot`](#robot), [`Shooter`](#shooter), [`ShooterLog`](#shooterlog), [`ShotLight`](#shotlight), [`ShotZone`](#shotzone), [`StatusLight`](#statuslight), [`Supply`](#supply)  

| Function | What it does | Called from |
|---|---|---|
| [`choose(now, was)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/Auto33541.java#L126) | The buttons; true: the choice changed. | itself |
| [`problem(robot)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/Auto33541.java#L150) | Why it can't drive, null = it can. | itself |
| [`run(robot, auto, clock, burst)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/Auto33541.java#L211) | Drives it; returns how it went. | itself |
| [`tell(text)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/Auto33541.java#L343) | Keeps the result on the screen until Auto ends. | itself |

Also: `runOpMode`, `chosen`, `screen`, `warn`, `waitFor`

#### ComputerDrive33541

**"33541: Computer Drive"** on the Driver Station. Drives the robot from a computer: the web page's Drive tab (http://192.168.43.1:8080/33541), with the keyboard or the mouse. [opmodes/ComputerDrive33541.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/ComputerDrive33541.java), 142 lines.

Uses: [`CalibrationStore`](#calibrationstore), [`DriveAssist`](#driveassist), [`Drivetrain`](#drivetrain), [`FieldView`](#fieldview), [`Localizer`](#localizer), [`WebDrive`](#webdrive)  

Functions: `runOpMode`, `stick`

#### PitCheck33541

**"33541: Pit Check"** on the Driver Station. Before a match, in the pit: every part of the robot once, PASS or FAIL with what was measured. [opmodes/PitCheck33541.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/PitCheck33541.java), 301 lines.

Uses: [`BallGate`](#ballgate), [`BallSensor`](#ballsensor), [`CalibrationStore`](#calibrationstore), [`CameraRest`](#camerarest), [`Flowers`](#flowers), [`Localizer`](#localizer), [`OdometryStore`](#odometrystore), [`PitCheck`](#pitcheck), [`PitStep`](#pitstep), [`PitSteps`](#pitsteps), [`Shooter`](#shooter)  
Used by: [`PitStep`](#pitstep), [`PitSteps`](#pitsteps)

| Function | What it does | Called from |
|---|---|---|
| [`camera()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/PitCheck33541.java#L267) | The camera's own page is asked in a thread: an answer can take seconds. | PitSteps, itself |

Also: `runOpMode`, `tell`, `save`, `look`, `motor`, `find`, `getReadings`, `getReading`, `wheel`, `flywheel`, `spin`, `getRpm`, `getPower`, `odometry`, `reset`, `read`, `getStatus`, `getX`, `getY`, `getHeading`, `show`

#### AutoCalibrate33541

**"33541: Auto Calibrate"** on the Driver Station. The robot measures what was set by hand before: odometry, gyro, its size, flywheel, supply timing, and with a person's help the pods' scale, the color sensor's limit and the servos' places (calib/, README "Auto Calibrate"). [opmodes/AutoCalibrate33541.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/AutoCalibrate33541.java), 254 lines.

Uses: [`BallSensor`](#ballsensor), [`Calibration`](#calibration), [`CalibrationStore`](#calibrationstore), [`Drivetrain`](#drivetrain), [`Finding`](#finding), [`Localizer`](#localizer), [`OdometryStore`](#odometrystore), [`Part`](#part), [`Shooter`](#shooter)  
Used by: [`DriveCalibration`](#drivecalibration), [`FlywheelCalibration`](#flywheelcalibration), [`HandParts`](#handparts), [`Part`](#part)

| Function | What it does | Called from |
|---|---|---|
| [`read()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/AutoCalibrate33541.java#L187) | Silent for longer: asked twice a second only. | DriveCalibration |
| [`servo(name, reverse)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/AutoCalibrate33541.java#L244) | Moves only when its part asks for it. null: not in the configuration. | itself |

Also: `getReadings`, `getReading`, `runOpMode`, `tell`, `save`, `show`, `floor`, `ask`, `getForwardCount`, `getSidewaysCount`, `getHeading`, `getTurnRate`, `drive`, `flywheel`, `power`, `getRpm`, `getVolts`

#### OdometrySetup33541

**"33541 Odometry Setup"** on the Driver Station. 33541 ODOMETRY SETUP - run once (and again if a pod is re-plugged, moved, or the Pinpoint is re-mounted). [opmodes/OdometrySetup33541.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/OdometrySetup33541.java), 254 lines.

Uses: [`CalibrationStore`](#calibrationstore), [`Drivetrain`](#drivetrain), [`Localizer`](#localizer), [`OdometryCalibration`](#odometrycalibration), [`OdometryStore`](#odometrystore)  

| Function | What it does | Called from |
|---|---|---|
| [`restart()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/OdometrySetup33541.java#L237) | Directions +, CAD offsets, zero the counts and calibrate the gyro (robot still). | itself |

Also: `runOpMode`, `stick`, `faultText`

#### ShooterTest33541

**"33541 Shooter Test + Log"** on the Driver Station. SHOOTER TEST + LOG + CALIBRATE. [opmodes/ShooterTest33541.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/ShooterTest33541.java), 211 lines.

Uses: [`BallReport`](#ballreport), [`BurstController`](#burstcontroller), [`FeedControl`](#feedcontrol), [`FlywheelModel`](#flywheelmodel), [`PollenLog`](#pollenlog), [`Robot`](#robot), [`Shooter`](#shooter), [`ShooterCalibrator`](#shootercalibrator), [`ShooterLog`](#shooterlog), [`ShotLight`](#shotlight), [`StatusLight`](#statuslight)  

| Function | What it does | Called from |
|---|---|---|
| [`finish(log)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/ShooterTest33541.java#L190) | Closes this test's log and calibrates from it: never from an older one, whatever the robot's clock says. | itself |

Also: `runOpMode`, `stageText`

#### ShooterCalibrate33541

**"33541 Calibrate from latest log"** on the Driver Station. CALIBRATE FROM LATEST LOG - moves nothing. [opmodes/ShooterCalibrate33541.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/ShooterCalibrate33541.java), 58 lines.

Uses: [`ShooterCalibrator`](#shootercalibrator), [`ShooterGainStore`](#shootergainstore), [`ShooterLog`](#shooterlog)  

Functions: `runOpMode`

#### MotorTest33541

**"Motor Test"** on the Driver Station. MOTOR TEST: up to 8 motors, each with its own speed (default 6000 rpm). [opmodes/MotorTest33541.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/MotorTest33541.java), 143 lines.


Functions: `runOpMode`

#### HardwareCheck33541

**"33541: Hardware Check"** on the Driver Station. Check each wheel independently and count encoder ticks with no commanded shooter power. [HardwareCheck33541.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/HardwareCheck33541.java), 69 lines.

Uses: [`BotShooter`](#botshooter), [`DriverControls`](#drivercontrols), [`MecanumDrive`](#mecanumdrive)  

Functions: `runOpMode`

#### ColorSensorTest33541

**"33541: Color Sensor Test"** on the Driver Station. Team 33541 test for the REV Color Sensor V3 "color" at the intake: what it sees, and whether every ball is counted. [ColorSensorTest33541.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ColorSensorTest33541.java), 91 lines.

Uses: [`BallCounter`](#ballcounter), [`BallSensor`](#ballsensor), [`CalibrationStore`](#calibrationstore), [`Intake`](#intake), [`Supply`](#supply)  

Functions: `runOpMode`

#### RgbTest33541

**"33541: RGB Test"** on the Driver Station. Shows every sign of the RGB light for 3 s, with what it means. [opmodes/RgbTest33541.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/RgbTest33541.java), 46 lines.

Uses: [`StatusLight`](#statuslight)  

Functions: `runOpMode`

### Drive and aim

Sticks to wheels.

#### Pads

WHO DRIVES, AND WHICH BUTTONS COUNT (team, 26 Dec 2026 [control/Pads.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/Pads.java), 112 lines.

Used by: [`TeleOp33541`](#teleop33541)

| Function | What it does | Called from |
|---|---|---|
| [`update(gamepad1, gamepad2, mayExchange)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/Pads.java#L46) | Once per loop, before anything reads a button. mayExchange  false before START | TeleOp33541 |
| [`startLetGo(k, counts)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/Pads.java#L81) | START was pressed and let go, and nothing else with it. | itself |
| [`bothTriggers(alreadyDown)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/Pads.java#L99) | Both of the helper's triggers pressed firmly. | TeleOp33541 |
| [`isExchangedNow()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/Pads.java#L105) | This loop the two were exchanged. | TeleOp33541 |
| [`isExchanged()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/Pads.java#L107) | Gamepad 2 drives. | TeleOp33541 |
| [`driverPad()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/Pads.java#L109) | The real ones, to let them rumble. | TeleOp33541 |

Also: `anyButton`, `helperPad`

#### MatchEnd

THE END OF THE MATCH IS FELT (team, 26 Dec 2026 [control/MatchEnd.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/MatchEnd.java), 54 lines.

Used by: [`TeleOp33541`](#teleop33541)

| Function | What it does | Called from |
|---|---|---|
| [`update(t, pads)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/MatchEnd.java#L24) | Once per loop. t  seconds since START | TeleOp33541 |
| [`isSpeaking()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/MatchEnd.java#L45) | It rumbles now: anything else would cut it short. | TeleOp33541 |
| [`describe()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/MatchEnd.java#L48) | For the Driver Station, "" = not near the end (or practice, long after it). | TeleOp33541 |

Also: `say`

#### DriveAssist

Swerve-style driving on the mecanum: field-centric left stick, heading hold, position hold.  - Field-centric (FIELD_CENTRIC, Pinpoint gyro, no setup needed): the left stick moves the robot on the field, "forward" = away from the driver (the way the robot faced at the start, or at the helper's back). [control/DriveAssist.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/DriveAssist.java), 415 lines.

Uses: [`DriverHelp`](#driverhelp), [`Drivetrain`](#drivetrain), [`FieldView`](#fieldview), [`HoldSpot`](#holdspot), [`Localizer`](#localizer), [`NoseFirst`](#nosefirst), [`TurnLoop`](#turnloop)  
Used by: [`Auto33541`](#auto33541), [`ComputerDrive33541`](#computerdrive33541), [`OdometryCalibration`](#odometrycalibration), [`TeleOp33541`](#teleop33541)

| Function | What it does | Called from |
|---|---|---|
| [`allowNose(may)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/DriveAssist.java#L104) | Nose first: nothing else needs the robot's heading now (TeleOp, every loop; false until it is said). | TeleOp33541 |
| [`help(place, loads, armsDown)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/DriveAssist.java#L110) | Soft walls, leg help and wall help (DriverHelp) for the next drive() (TeleOp, every loop; off until it is said). place  {x, y, heading} on the field, null = not known: no help     loads  the driver loads | TeleOp33541 |
| [`press(power, aim, loc, drive)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/DriveAssist.java#L117) | Auto loads at a wall or a flower: pushes against it with this power {forward, left} and keeps its heading; aim as in drive(). | Auto33541 |
| [`drive(forward, strafe, turn, shooting, aim, loc, drive)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/DriveAssist.java#L130) | forward  driver's left stick, + = forward (away from the driver when field-centric) strafe   + = right turn     right stick, + = clockwise shooting a burst is running (position hold gentle) aim      auto aim: {turn left to do (rad, + = left), its rate (rad/s)} (ShotLight.aim), or null | Auto33541, ComputerDrive33541, TeleOp33541, itself |
| [`straighten(f, s, snap)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/DriveAssist.java#L307) | The stick within `snap` (rad) of the robot's own axes drives exactly along them; further off it is stretched, so nothing jumps, and 45 deg stays 45 deg. | itself |
| [`headingPower(err, omega, targetRate)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/DriveAssist.java#L319) | The Odometry Setup's steering (the holds | OdometryCalibration |
| [`isAimed()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/DriveAssist.java#L327) | Auto aim is on the hive (within AIM_DONE_DEG). | Auto33541, TeleOp33541, itself |
| [`pinGuard(dt, exr, eyr, dist, fwd, left, max, loc)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/DriveAssist.java#L335) | Pin guard. | itself |
| [`publishView(loc)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/DriveAssist.java#L392) | Hand what the holds hold to the live field views (FieldView), in the field frame. | ComputerDrive33541, TeleOp33541 |

Also: `reset`, `fightOn`, `note`, `getState`, `headingOk`, `addTelemetry`

#### DriverHelp

HELPS THE DRIVER, DRIVES NOTHING BY ITSELF (team, 26 Dec 2026 [control/DriverHelp.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/DriverHelp.java), 221 lines.

Uses: [`PathPlan`](#pathplan)  
Used by: [`DriveAssist`](#driveassist)

| Function | What it does | Called from |
|---|---|---|
| [`gap(i)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/DriverHelp.java#L54) | Inches from the robot to wall i: +x, -x, +y, -y (- = through it). | itself |
| [`turn(x, y, h, vx, vy, loading, turning)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/DriverHelp.java#L64) | Once per loop, before power(). vx, vy   the robot's speed on the field (in/s) loading  the driver loads      turning  the right stick turns what is left to turn (rad, + = left) to stand flat to the wall, NaN = nothing to do | DriveAssist |
| [`power(dt, x, y, h, vx, vy, w, forward, left, volts, armsDown)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/DriverHelp.java#L90) | x, y, h        the robot on the field       vx, vy  its speed there (in/s)      w  its turn rate (rad/s) forward, left  the power the driver asks for (robot frame)      volts  the battery armsDown       the flower arms are down: then it wants to be at a flower {forward, left}: the same, softer | DriveAssist |
| [`limit(i, dt, gap, nx, ny, v, p, most, volts)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/DriverHelp.java#L120) | Power p (field) goes into this thing, gap inches away in the direction nx, ny: at most what still lets the robot brake. | itself |
| [`room(way, speed)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/DriverHelp.java#L148) | The way left (in) once the wheels do what they are told. | itself |
| [`bend(p, vx, vy, things, armsDown)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/DriverHelp.java#L151) | The way p (field) would only just catch something: bent, so that it goes past. | itself |
| [`sweep(t, more, vx, vy)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/DriverHelp.java#L188) | The robot goes on like this (vx, vy) without turning: does it meet this box (more inches bigger all around)? {how long until then, gap (in) in the direction it meets it, that direction x, y}, null = it goes past | itself |
| [`describe()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/DriverHelp.java#L214) | For the Driver Station and the log, "" = the sticks alone. | DriveAssist |

Also: `place`, `into`, `sweepGap`, `isSoft`, `isBent`

#### NoseFirst

Nose first: on a long drive at full stick the robot turns its nearest end, front or back, the way it drives, because a mecanum robot is fastest that way (NOSE_FIRST in RobotConstants). [control/NoseFirst.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/NoseFirst.java), 52 lines.

Uses: [`Localizer`](#localizer)  
Used by: [`DriveAssist`](#driveassist)

| Function | What it does | Called from |
|---|---|---|
| [`update(now, forward, strafe, turning, heading, may)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/NoseFirst.java#L28) | Once per loop. forward  left stick, + = away from the driver     strafe  + = right turning  the right stick turns heading  the robot's heading from the driver's forward (rad, + = left) may      nothing else needs the robot's heading now what is left to turn (rad, + = left), NaN = nothing to do | DriveAssist |

#### TurnLoop

Turns the robot to a heading by controlling its turning SPEED, which the Pinpoint's gyro reports with every read (team idea, 22 Dec 2026). [control/TurnLoop.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/TurnLoop.java), 69 lines.

Used by: [`DriveAssist`](#driveassist), [`DriveCalibration`](#drivecalibration), [`PathFollower`](#pathfollower)

| Function | What it does | Called from |
|---|---|---|
| [`power(err, omega, targetRate, mayPush, mayRest, dt)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/TurnLoop.java#L36) | Once per loop. err        still to turn      omega  the gyro's turn rate      targetRate  how fast the target turns mayPush    false: no growing push (the counter hit is pushing: it would turn against a robot in the way) mayRest    the robot is not driven and on its spot: it may rest when it is close enough turn power, + = left | DriveAssist, DriveCalibration, PathFollower |

Also: `reset`

#### HoldSpot

The counter hit's spot: how far off it is the robot? [control/HoldSpot.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/HoldSpot.java), 81 lines.

Uses: [`PodDirections`](#poddirections)  
Used by: [`DriveAssist`](#driveassist), [`PathFollower`](#pathfollower)

| Function | What it does | Called from |
|---|---|---|
| [`set(pods)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/HoldSpot.java#L24) | The spot is here: {x, y, heading} counted by the pods. | DriveAssist |
| [`update(pods, field, fieldPossible)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/HoldSpot.java#L32) | pods, field  {x, y, heading} of the robot now    fieldPossible  the field position can be true | DriveAssist |
| [`reachable(pods)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/HoldSpot.java#L60) | The way back the robot can make: {forward, left}. | DriveAssist |
| [`power(way, vx, vy, max, pods)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/HoldSpot.java#L65) | Drive power {forward, left} back over way = {forward, left} (in), at vx, vy (in/s, robot frame), at most max. | DriveAssist, PathFollower |
| [`getForward()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/HoldSpot.java#L77) | To the spot, as the robot sees it: forward and left. | DriveAssist |

Also: `getLeft`, `isFieldUsed`

#### WalkingShot

AIMING BY ITSELF FOR A BURST. [control/WalkingShot.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/WalkingShot.java), 91 lines.

Used by: [`FeedControl`](#feedcontrol), [`TeleOp33541`](#teleop33541)

| Function | What it does | Called from |
|---|---|---|
| [`update(dt, burst, drives, turns, speed)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/WalkingShot.java#L34) | The left trigger, or Auto: standing it doesn't aim. | TeleOp33541 |
| [`share(push, volts, strength)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/WalkingShot.java#L62) | How much of the left stick counts while a burst is asked for and pollen are left: all of it up to SHOT_WALK_MAX_IPS (on a weak battery SHOT_WALK_MAX_WEAK_IPS). | TeleOp33541 |
| [`isOn()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/WalkingShot.java#L70) | A burst while driving runs, or is wanted. | FeedControl, TeleOp33541 |
| [`isAiming()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/WalkingShot.java#L72) | The robot turns to the hive by itself now. | TeleOp33541 |
| [`waits(runs, aim, possible)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/WalkingShot.java#L80) | The next pollen must wait. | TeleOp33541 |
| [`waitsFor()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/WalkingShot.java#L89) | What the burst waits for, "" when it doesn't. | TeleOp33541 |

#### Drivetrain

Mecanum drivetrain on LF / RF / LB / RB (robot-centric commands; field-centric and the holds are in control/DriveAssist). [subsystems/Drivetrain.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Drivetrain.java), 221 lines.

Used by: [`Auto33541`](#auto33541), [`AutoCalibrate33541`](#autocalibrate33541), [`ComputerDrive33541`](#computerdrive33541), [`DriveAssist`](#driveassist), [`FeedControl`](#feedcontrol), [`OdometrySetup33541`](#odometrysetup33541), [`Robot`](#robot), [`Supply`](#supply), [`TeleOp33541`](#teleop33541)

| Function | What it does | Called from |
|---|---|---|
| [`isAvailable()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Drivetrain.java#L77) | All 4 drive motors are in the configuration. | Auto33541, AutoCalibrate33541, ComputerDrive33541, OdometrySetup33541, TeleOp33541, itself |
| [`getMissing()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Drivetrain.java#L80) | Drive motors missing from the configuration, e.g. | Auto33541, ComputerDrive33541, OdometrySetup33541, TeleOp33541 |
| [`setGroundSpeed(vxIps, vyIps, omega, batteryVolts, known)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Drivetrain.java#L86) | Ground speed of the robot (robot frame: forward / left in in/s, turn rate rad/s CCW +) and the battery voltage, once per loop before driving. known = false: no odometry. | ComputerDrive33541, Robot |
| [`driveRobotCentric(forward, strafe, turn)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Drivetrain.java#L103) | forward  + is forward strafe   + is right turn     + is clockwise | Auto33541, AutoCalibrate33541, DriveAssist, OdometrySetup33541 |
| [`mix(forward, strafe, turn, idleTurn, u)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Drivetrain.java#L135) | The powers of fl, bl, fr, br, none above 1. fl and br push along one diagonal of the robot, bl and fr along the other. idleTurn = false: every wheel gets the same part of the turn, and what is too much is taken from driving and turning alike. true: a pair that is at full power leaves its part of the turn to the other pair, and only what neither has is taken away. | itself |
| [`startCap(u, since, volts)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Drivetrain.java#L156) | The power for a wheel that started `since` seconds ago (NaN: it doesn't drive): at most DRIVE_START_V, rising to all of it in DRIVE_START_S. | itself |
| [`send()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Drivetrain.java#L163) | Every command takes ~0.7 ms of the loop: only what the wheels would notice (MOTOR_STEP). | itself |
| [`isNews(power, sent)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Drivetrain.java#L172) | This power is worth a command | Supply, itself |
| [`reversalCap(u, e, volts)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Drivetrain.java#L182) | Keeps a BRAKING motor's current at or below DRIVE_BRAKE_CAP_V / DRIVE_MOTOR_OHMS. e = wheel speed / free speed at 12 V (back-EMF = 12 e volts). | itself |
| [`batteryAmps(batteryVolts)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Drivetrain.java#L194) | Battery current of the 4 drive motors (A), from the powers sent last and the ground speed: a motor at power u draws u x (u V - back-EMF) / R from the battery. 0 without odometry. | Robot |
| [`getPowerForward()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Drivetrain.java#L202) | Power of the last command, all 4 motors together: forward and to the left (-1 to 1). | Auto33541, ComputerDrive33541, FeedControl, Robot, TeleOp33541 |
| [`getVolts()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Drivetrain.java#L207) | The battery (V), as the loop measured it last. | DriveAssist |
| [`getCapped()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Drivetrain.java#L210) | Motors held by the reversal cap in the last command (0-4). | DriveAssist |
| [`stop()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Drivetrain.java#L213) | All 4 motors to 0 (brake), no cap. | Auto33541, AutoCalibrate33541, ComputerDrive33541, OdometrySetup33541, Robot |

Also: `find`, `getPowerLeft`, `getPowerTurn`

### Position

Where the robot is.

#### Localizer

Where the robot is: 2 goBILDA 4-bar pods on a goBILDA Pinpoint (I2C), corrected by an optional Limelight 3A. [subsystems/Localizer.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java), 606 lines.

Uses: [`CameraRest`](#camerarest), [`CameraStore`](#camerastore), [`CarriedPose`](#carriedpose), [`FieldFix`](#fieldfix), [`FieldStart`](#fieldstart), [`FieldView`](#fieldview), [`FieldWalls`](#fieldwalls), [`HiveTags`](#hivetags), [`OdometryStore`](#odometrystore), [`PinpointReader`](#pinpointreader), [`PodCount`](#podcount), [`PodDirections`](#poddirections), [`PositionBlend`](#positionblend)  
Used by: [`Auto33541`](#auto33541), [`AutoCalibrate33541`](#autocalibrate33541), [`ComputerDrive33541`](#computerdrive33541), [`DriveAssist`](#driveassist), [`FeedControl`](#feedcontrol), [`NoseFirst`](#nosefirst), [`OdometrySetup33541`](#odometrysetup33541), [`PitCheck33541`](#pitcheck33541), [`Robot`](#robot), [`ShotLight`](#shotlight), [`TeleOp33541`](#teleop33541)

| Function | What it does | Called from |
|---|---|---|
| [`askAgain()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L150) | Before START, every loop, while the robot stands still: a Pinpoint that didn't answer at INIT is asked again about once a second. | Auto33541, ComputerDrive33541, TeleOp33541 |
| [`setUpPinpoint()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L156) | Asks the Pinpoint once; if it answers, (0, 0, 0) is where the robot stands now. | itself |
| [`ask(pp, into)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L182) | One read of the Pinpoint, in the reader's thread. | itself |
| [`findPinpoint(hw)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L201) | The configuration's goBILDA Pinpoint, found by type (any name), or null. | AutoCalibrate33541, OdometrySetup33541, PitCheck33541, itself |
| [`pinpointAnswers(pp)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L207) | One read: does the Pinpoint answer? | AutoCalibrate33541, OdometrySetup33541, PitCheck33541, itself |
| [`configure(pp, fwdSign, sideSign, leftMm, aheadMm)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L221) | Pods: goBILDA 4-bar; X port = forward pod, Y port = sideways pod. | AutoCalibrate33541, OdometrySetup33541, PitCheck33541, itself |
| [`setDrivePower(forward, left, batteryVolts)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L233) | The drive's power since the last loop (forward, left) and the battery, before update(): which way the pods should count, and how far. | ComputerDrive33541, Robot |
| [`setArmsDown(down)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L240) | The flower arms are down in front of the robot (they reach a wall before its front does). | Robot |
| [`sayAtWall()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L243) | The driver says: the robot stands flat against a wall now (gamepad 2, left trigger and left stick held down). | TeleOp33541 |
| [`getWallsSaid()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L245) | ... and it was used this many times. | TeleOp33541 |
| [`setDriven(driven)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L248) | The driver's left stick moves the robot now (not a hold): only then the pods' directions are checked. | Auto33541, DriveAssist |
| [`update()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L254) | Call once per loop, after the bulk cache has been cleared. | ComputerDrive33541, Robot, TeleOp33541 |
| [`historyIndex(t)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L350) | Odometry pose at time t (closest stored loop), or the newest if t is older than the history. | itself |
| [`useCamera(now)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L361) | The newest picture, if it shows a hive's tags. | itself |
| [`setStart(start, onlyNear)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L396) | Where the robot stands at INIT (null: back on the wall, facing a hive); the hive's tags correct it. onlyNear: if they say something else altogether, they are not used (Auto). | Auto33541, ComputerDrive33541, TeleOp33541 |
| [`setWallButton(held)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L399) | Before START, every loop: this button held 0.5 s = "it stands flat with its back on the wall, the camera is wrong". | Auto33541, TeleOp33541 |
| [`describeMovedStart()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L410) | The camera moved the start enough to tell the driver ("" = it stands on its spot). | Auto33541, TeleOp33541 |
| [`getFacing()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L417) | The hive the robot faces from its INIT spot at the wall, as the camera sees it: -1 red, +1 blue, 0 not known. | TeleOp33541 |
| [`getElsewhere()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L419) | The camera sees the robot somewhere else than its start spot: {x, y, heading}, or null. | Auto33541 |
| [`getPictures()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L422) | Pictures with hive tags so far, and which cell of this hive is up in the newest one (HiveTags.getUp). | Auto33541, TeleOp33541 |
| [`isCameraSure()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L426) | The camera confirms where the robot is now: a sure picture just now, at the same place (LL_AGREE_*). | ShotLight |
| [`getCameraDoubt()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L433) | Why it doesn't, "" = it does. | ShotLight |
| [`getCamera()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L448) | For the log: {x, y, heading (deg) of the robot from the last picture alone, how much too high its tags look (in), how many (below 0: seen, but not sure), 1 = on the field}. | Auto33541, TeleOp33541 |
| [`fromStart(start)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L457) | Where the robot is on the field as counted from this INIT spot, or by the hive's tags: {x, y, heading}. | Auto33541 |
| [`keepForTeleOp(fieldPose, blue)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L463) | Auto, every loop: keep where the robot is for the TeleOp after it. | Auto33541 |
| [`getCarried()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L468) | Where the robot stands now because Auto ended here, or null. | TeleOp33541 |
| [`setDriverForward(fieldHeading, start)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L474) | Field-centric forward = this direction on the field (rad), for a robot that stood there at INIT. | TeleOp33541 |
| [`resetDriverForward()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L477) | "Forward here": field-centric forward = the way the robot faces now. | TeleOp33541 |
| [`hasHeading()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L486) | Heading known: the Pinpoint's gyro, Pinpoint answering and READY. | ComputerDrive33541, DriveAssist, itself |
| [`hasOdometry()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L488) | Position known | itself |
| [`getPodPose()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L490) | Counted by the pods alone, in a frame of its own: {x, y, heading} now (in, rad). | DriveAssist |
| [`getFieldPose()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L498) | The position on the field: {x, y, heading}, with the camera's fixes. | DriveAssist, itself |
| [`isFieldPosePossible()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L501) | ... and it can be true: it didn't leap just now, the hive's tags don't move it now, and it is inside the field (no fix yet: within its length from the start). | DriveAssist, TeleOp33541 |
| [`canSeeForward(power)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L507) | The pods count the way this power pushes (robot frame). | DriveAssist |
| [`hasPose()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L512) | Position AND heading known: the position hold needs this. | Auto33541, ComputerDrive33541, DriveAssist, Robot, ShotLight, TeleOp33541 |
| [`isDirectionOk()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L514) | The counter hit may drive on the position: the pods count the way the motors drive (PodDirections). | Auto33541, ComputerDrive33541, DriveAssist, Robot |
| [`getOdomX()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L519) | Odometry frame (smooth): x, y in inches, heading in radians (counter-clockwise +). | Auto33541, ShotLight |
| [`getX()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L523) | Field frame (once the hive's tags were seen; until then the odometry frame). | DriveAssist, ShotLight, TeleOp33541, itself |
| [`getDriverHeading()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L527) | Heading from the driver's "forward" (field-centric driving). | DriveAssist |
| [`getVx()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L529) | Robot-frame speeds of the turning centre: forward and left in in/s, turn rate rad/s (CCW +). | Auto33541, ComputerDrive33541, DriveAssist, FeedControl, Robot, ShotLight |
| [`getSpeeds()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L534) | For the log: {gyro's turn rate (rad/s), speed counted by the pods x, y, the Pinpoint's own speed x, y (in/s, its frame)}. | Auto33541, TeleOp33541 |
| [`getFixes()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L537) | For the log: {x, y the prediction added, x, y the walls added} (in, odometry frame). | Auto33541, TeleOp33541 |
| [`describeCamera()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L557) | What the camera sees and says, for the Driver Station. | Auto33541, TeleOp33541, itself |
| [`publishView(state)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L585) | Hand this loop's pose to the live field views (FieldView: the web page at home, the Driver Station map). | Auto33541, ComputerDrive33541, TeleOp33541 |
| [`toFieldHeading(odomHeading)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Localizer.java#L591) | An odometry-frame heading in the field frame (what getHeading uses). | DriveAssist |

Also: `nameOf`, `useReading`, `useWalls`, `remember`, `hasCamera`, `getHiveUp`, `confirms`, `cameraDoubt`, `isCarriedBlue`, `canSeeLeft`, `getPods`, `isOnField`, `isSetUp`, `getOdomY`, `getOdomHeading`, `getY`, `getHeading`, `getVy`, `getOmega`, `getSpeed`, `describe`, `addTelemetry`, `wrap`, `stop`

#### PinpointReader

Reads the Pinpoint in a thread of its own (23 Dec 2026), so the loop never waits for it. [subsystems/PinpointReader.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PinpointReader.java), 113 lines.

Used by: [`Localizer`](#localizer)

| Function | What it does | Called from |
|---|---|---|
| [`get()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PinpointReader.java#L57) | Every loop: the newest reading (null: none yet), and the thread goes on reading. | Localizer |
| [`getMisses()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PinpointReader.java#L69) | Misses in a row. | Localizer |
| [`stop()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PinpointReader.java#L73) | Nothing is read any more once this returns (a read takes ~10 ms), until the next get(). | Localizer |
| [`readOnce()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PinpointReader.java#L97) | One read, now. | itself |

Also: `read`, `getAllMisses`, `run`

#### PodDirections

Which way does each odometry pod count? [subsystems/PodDirections.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PodDirections.java), 191 lines.

Used by: [`Auto33541`](#auto33541), [`FieldWalls`](#fieldwalls), [`HoldSpot`](#holdspot), [`Localizer`](#localizer)

| Function | What it does | Called from |
|---|---|---|
| [`PodDirections(checkedSetup)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PodDirections.java#L100) | checkedSetup the Odometry Setup made sure which way the pods count | Localizer |
| [`update(dt, px, py, h, powerForward, powerLeft, driven)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PodDirections.java#L108) | Every Pinpoint read. dt            seconds since the last one    px, py, h  the Pinpoint's pose powerForward  the drive's power since then, forward and to the left (-1 to 1) driven        the driver's stick moves the robot (not a hold) | Localizer |
| [`getX()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PodDirections.java#L153) | The pods' position (odometry frame). | Localizer |
| [`getDx()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PodDirections.java#L156) | The pods' motion in the last read, for the speeds: turning a pod round is not a motion. | Localizer |
| [`isDirectionOk()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PodDirections.java#L160) | The counter hit may use the position: driving towards a point makes the pods count towards it. | Localizer, itself |
| [`getWayForward()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PodDirections.java#L165) | -1: this pod counts backwards in the saved setup and is turned round. | Localizer |
| [`canSeeForward(power)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PodDirections.java#L169) | The pods count this way (power: + = forward / left): a hold may push there. | FieldWalls, HoldSpot, Localizer, itself |
| [`describe()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PodDirections.java#L173) | For the Driver Station, "" = nothing to say. | Auto33541, Localizer |

Also: `checkBlind`, `check`, `getY`, `getDy`, `getWayLeft`, `canSeeLeft`

#### PodCount

How far the robot moved, from what the two pods counted and nothing else (team, 22 Dec 2026: the counter hit measures with this, not with the position on the field). [subsystems/PodCount.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PodCount.java), 115 lines.

Used by: [`Localizer`](#localizer)

| Function | What it does | Called from |
|---|---|---|
| [`rolled(raw, expected, learn, limit)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PodCount.java#L38) | inches rolled, or NaN: not known yet or impossible | itself |
| [`update(dt, rawForward, rawSideways, px, py, h, omega, wayForward, waySideways)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PodCount.java#L66) | Every good Pinpoint read. dt         seconds since the last one    rawForward, rawSideways  the pods' raw counts px, py, h  the Pinpoint's pose           omega  its gyro's turn rate wayForward, waySideways  -1 | Localizer |
| [`getX()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PodCount.java#L104) | Counted so far, in its own frame. | Localizer |
| [`getDx()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PodCount.java#L108) | Counted in the last read, in the Pinpoint's frame (for the speeds). | Localizer |
| [`isPositionPossible()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PodCount.java#L111) | The Pinpoint's last step was one a robot can make. | Localizer |
| [`isCaughtUp()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PodCount.java#L113) | It wasn't, but only because the Pinpoint had repeated an old answer: the way is real. | Localizer |

Also: `getY`, `getHeading`, `getDy`

#### PositionBlend

The pods weighed against where the robot should be (team idea, 22 Dec 2026 [subsystems/PositionBlend.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PositionBlend.java), 286 lines.

Used by: [`Localizer`](#localizer)

| Function | What it does | Called from |
|---|---|---|
| [`predict(from, power, dt, turned)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PositionBlend.java#L72) | Where the motors take this speed in dt, power = power x battery / 12 V. | itself |
| [`step(dt, pod, power, turned, moves, driven, heading, turnRate, ux, uy)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PositionBlend.java#L81) | pod     inches the pod counted     turned  speed that comes from the other direction by turning moves   something shakes: it isn't standing        heading, turnRate  from the gyro | itself |
| [`compare(dt, v, power, turned)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PositionBlend.java#L167) | While the pod rolls: how strong is the drive really? | itself |
| [`isBlind(d)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PositionBlend.java#L186) | It counts nothing that way: 0 = forward / left, 1 = backward / right. | itself |
| [`found(d, ux, uy, in)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PositionBlend.java#L189) | Up to this many inches in this direction (odometry frame) were found another way. how many of them were waiting here | itself |
| [`update(dt, dx, dy, h, dh, powerForward, powerLeft, volts, driven)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PositionBlend.java#L221) | Every good Pinpoint read, with the pods the right way round (PodDirections). dt   seconds since the last one       dx, dy  the pods' motion since then (odometry frame) h    heading now                      dh      turned since then powerForward, powerLeft  the drive's power since then (-1 to 1)      volts  the battery driven  the driver's stick moves it, not a hold | Localizer |
| [`corrected(dx, dy)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PositionBlend.java#L259) | Something else (a wall) moved the position by this much: what is still waiting to be put back is less by that. | Localizer |
| [`getDoubt()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PositionBlend.java#L266) | Inches that may still be missing: a pod looks blind, but it isn't sure yet. | Localizer |
| [`getAddX()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PositionBlend.java#L269) | What the pods missed so far, to add to their position (odometry frame, in). | Localizer |
| [`getStepX()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PositionBlend.java#L272) | The last read's motion with it, for the wall fix. | Localizer |
| [`getStillS()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PositionBlend.java#L275) | Neither pod nor the gyro has moved for this long (s). | Localizer |
| [`getPredicted()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PositionBlend.java#L277) | Inches the prediction added this run. | Localizer |
| [`blindWays()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PositionBlend.java#L279) | For the Driver Station: the ways a pod counts nothing, "" = none. | Localizer |
| [`getStrengthForward()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/PositionBlend.java#L284) | The drive's strength forward against the numbers in RobotConstants (1 = the same). |  |

Also: `Axis`, `done`, `doubt`, `turnedAway`, `lost`, `getAddY`, `getStepY`

#### FieldWalls

The field's four walls correct the position (22 Dec 2026). [subsystems/FieldWalls.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldWalls.java), 291 lines.

Uses: [`PathPlan`](#pathplan), [`PodDirections`](#poddirections)  
Used by: [`FieldFix`](#fieldfix), [`Localizer`](#localizer)

| Function | What it does | Called from |
|---|---|---|
| [`reaches(from, to)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldWalls.java#L69) | The robot reaches from here to there now (pods alone, in). a crossing was measured or grew | itself |
| [`stretch()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldWalls.java#L95) | The pods count this many times too far: where most of the crossings that are at least as long as the field lie. | itself |
| [`flowerNear(i, fieldX, fieldY, fieldH)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldWalls.java#L108) | A flower may be between the robot and wall i: it stands on the floor there, 5.5 in wide. | itself |
| [`setFrame(x, y, h, sees)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldWalls.java#L127) | The hive's tags say the odometry frame lies there on the field; sees = the camera sees them now. | Localizer |
| [`setFrontBusy(busy)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldWalls.java#L148) | The flower arms are down: what the front touches then is a flower or the arms' tips, not the front on a wall. | Localizer |
| [`reach(dir)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldWalls.java#L151) | How far the robot reaches from its turning point in this direction (rad, from its front, + = left). | FieldFix, itself |
| [`gap(i, fieldX, fieldY, fieldH)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldWalls.java#L160) | Distance from the robot's side to wall i (+x, -x, +y, -y of the field), - = through it. 0 if it is smaller than what the robot's size may be wrong (not for its back): only what is surely wrong is corrected. | itself |
| [`update(dt, x, y, h, stepX, stepY, predicted, doubt, powerForward, powerLeft, pods, quiet, driven, said)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldWalls.java#L177) | Every good Pinpoint read, after PositionBlend. x, y, h      the position without this class's corrections (odometry frame) stepX, stepY the last read's motion       predicted  inches of it that no pod counted doubt        inches that may be missing because a pod looks blind powerForward, powerLeft  the drive's power     pods  which way they count quiet        the other pod and the gyro stand still too (counts for a push where the pod is blind) driven       the driver's stick moves it    said  the driver says: against the wall NOW true: the driver said so and it was used | Localizer |
| [`move(i, in)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldWalls.java#L263) | Towards wall i (field) by this many inches. | itself |
| [`getAddX()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldWalls.java#L279) | To add to the position (odometry frame, in). | Localizer |
| [`getStretch()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldWalls.java#L284) | So many times too far do the pods count, from wall to wall (1 = right, or not known yet). |  |
| [`describe()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldWalls.java#L286) | For the Driver Station, "" = nothing yet. | Localizer |

Also: `note`, `fieldX`, `fieldY`, `getAddY`, `isOff`, `getFixes`

#### FieldFix

Puts the robot on the field with the hive's tags (HiveTags), and keeps it there (23 Dec 2026; the camera is trusted since 24 Dec). [subsystems/FieldFix.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldFix.java), 349 lines.

Uses: [`FieldStart`](#fieldstart), [`FieldWalls`](#fieldwalls), [`HiveTags`](#hivetags)  
Used by: [`CameraStore`](#camerastore), [`Localizer`](#localizer)

| Function | What it does | Called from |
|---|---|---|
| [`setStart(start, onlyNear)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldFix.java#L53) | Where the robot stands at INIT (null: back on the wall, facing a hive). onlyNear (Auto): the tags may move it by LL_AUTO_IN at most; if they say something else they are not used at all, the path starts where the robot was put. | Localizer |
| [`setByWall()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldFix.java#L63) | The driver says before START: it stands flat with its back on the wall. | Localizer |
| [`picture(tags, ox, oy, oh, atInit)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldFix.java#L93) | A picture with tags that can be used. ox, oy, oh  the odometry's pose when it was taken atInit      the robot hasn't been driven yet the robot's place on the field changed | Localizer |
| [`doubt(tags, ox, oy, oh, sag)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldFix.java#L141) | Why this picture can't be trusted, null = it can. | itself |
| [`collect(tags, ox, oy, oh, sag)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldFix.java#L162) | Pictures that must agree with each other before they put the robot somewhere. there are enough | itself |
| [`learn(tags, oh, near, seen, up, sag)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldFix.java#L246) | The robot stands at INIT where its back is on the wall: what is the camera's error? | itself |
| [`walls()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldFix.java#L266) | The four places with the back on the wall, facing a hive: {x, y, heading}. | itself |
| [`put(p, ox, oy)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldFix.java#L281) | The robot is at p on the field now. | itself |
| [`toX(ox, oy)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldFix.java#L288) | An odometry-frame point on the field. | Localizer, itself |
| [`getRot()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldFix.java#L291) | Where the odometry frame lies on the field. | Localizer |
| [`getOff()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldFix.java#L297) | The last sure picture was this far off (in). | Localizer |
| [`getFacing()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldFix.java#L299) | The hive the robot faces from its INIT spot at the wall: -1 red, +1 blue, 0 not known. | Localizer |
| [`getElsewhere()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldFix.java#L301) | The tags put it somewhere else than the start spot: {x, y, heading}, or null. | Localizer |
| [`getMoved()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldFix.java#L303) | The camera moved the start by this much from the start spot: {in, deg}. | Localizer |
| [`isApart()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldFix.java#L305) | The last pictures say it stands somewhere else altogether (not believed yet | Localizer |
| [`getDoubt()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldFix.java#L307) | Why the last picture didn't count, null = it did. | Localizer |
| [`getUnsure()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldFix.java#L309) | So many pictures didn't count. |  |
| [`describe()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldFix.java#L312) | For the Driver Station. | Localizer |
| [`takeLearned()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/FieldFix.java#L321) | {too far (in), turned (rad), too high (in)} if it was learned since the last call, else null. | CameraStore |

Also: `fromTheStart`, `again`, `outside`, `first`, `notUsed`, `onWall`, `turnTo`, `toY`, `getX`, `getY`, `isOnField`, `setLearned`, `describeError`, `forgetLearned`, `getTooFar`, `wrap`

#### HiveTags

The AprilTags under the hive cells, and where the robot is when it sees some of them (23 Dec 2026). [subsystems/HiveTags.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTags.java), 223 lines.

Used by: [`FieldFix`](#fieldfix), [`Localizer`](#localizer)

| Function | What it does | Called from |
|---|---|---|
| [`isAudience(id)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTags.java#L31) | At the audience's end of its hive (+x). | itself |
| [`place(id, raised)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTags.java#L34) | A tag's place on the field {x, y, up} with its cell up (raised) or down. | itself |
| [`clear()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTags.java#L54) | A new picture. | Localizer |
| [`add(id, forward, left, up)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTags.java#L57) | A tag, from the robot's turning point on the floor (in): ahead, left, up. | Localizer |
| [`solve()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTags.java#L66) | Which cells are up, and so where the tags are. how many can be used | Localizer |
| [`leaveOut(heading)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTags.java#L104) | ONE TAG THAT SAYS SOMETHING ELSE THAN THE OTHERS DOESN'T COUNT (24 Dec 2026). | FieldFix |
| [`keep(i, p)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTags.java#L143) | The tags that can be used move to the front of the lists. | itself |
| [`fit()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTags.java#L158) | The heading that lays the tags as seen onto the tags as they are, and how well they fit then. | itself |
| [`fitWithout(out)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTags.java#L167) | ... with one tag left out (-1: none): {heading (NaN: too few tags), how well they fit (in)}. | itself |
| [`getFit()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTags.java#L186) | How far the tags as seen are from the pattern they have on the hive (in, about its middle). | FieldFix |
| [`getHeading()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTags.java#L189) | The robot's heading on the field from this picture alone (rad), NaN = too few tags. | FieldFix, Localizer |
| [`robotAt(heading, tooFar)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTags.java#L192) | Where the robot is {x, y} if it faces this way; the camera reads distances this much (in) too far. | FieldFix, Localizer |
| [`middle()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTags.java#L203) | The middle of the tags used, on the field {x, y}. | FieldFix |
| [`getSeen()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTags.java#L211) | ... and how many it sees at all. | FieldFix, Localizer |
| [`getHeightOff()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTags.java#L213) | How much higher than they should be the tags look (in): the camera's pitch or height is not quite what its page says. | FieldFix, Localizer |
| [`getUp(blue)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTags.java#L218) | Which cell of this hive is up: 1 = the one at the audience, -1 = the one away from it, 0 = this picture doesn't show it. | Localizer |
| [`describe()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTags.java#L221) | Which cells it sees, and whether they are up. | Localizer |

Also: `isHive`, `drop`, `getUsed`

#### CameraRest

The camera rests while no OpMode runs (team, 23 Dec 2026: it was over 80 C, and its mount is PLA, soft from about 60 C). [subsystems/CameraRest.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/CameraRest.java), 213 lines.

Used by: [`Localizer`](#localizer), [`PitCheck33541`](#pitcheck33541)

| Function | What it does | Called from |
|---|---|---|
| [`CameraRest(address, retryMs)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/CameraRest.java#L48) | address "http://ip:port", null = not known: it never rests | itself |
| [`rest()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/CameraRest.java#L54) | Let it rest. | itself |
| [`wake(whenAwake)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/CameraRest.java#L60) | It is needed: full speed. | Localizer, PitCheck33541 |
| [`post(skip)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/CameraRest.java#L125) | the camera's answer (200 = done), or -1 if there is none | itself |
| [`isFresh(picture, now)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/CameraRest.java#L150) | Every loop of an OpMode, with the newest picture's own time (NaN = none yet). | Localizer |
| [`describe()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/CameraRest.java#L168) | For the Driver Station | Localizer |
| [`of(camera)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/CameraRest.java#L180) | The one for this camera, the same in every OpMode. | Localizer, PitCheck33541, itself |
| [`addressIn(connection)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/CameraRest.java#L187) | "EthernetOverUsb:eth0:172.29.0.27" -> "http://172.29.0.27:5807" | itself |

Also: `ask`, `start`, `work`, `attach`, `onOpModePreInit`, `onOpModePreStart`, `onOpModePostStop`

#### CarriedPose

Where the robot was at the end of Auto, for the TeleOp after it. [subsystems/CarriedPose.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/CarriedPose.java), 40 lines.

Uses: [`FieldStart`](#fieldstart)  
Used by: [`Localizer`](#localizer)

| Function | What it does | Called from |
|---|---|---|
| [`take(pinpoint, nowNs)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/CarriedPose.java#L28) | Where the robot is now, or null. | Localizer |

Also: `save`, `isBlue`

#### FieldStart

Where the robot stood at INIT (the Pinpoint's origin): field inches, degrees from +X. [web/FieldStart.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/FieldStart.java), 42 lines.

Used by: [`Auto`](#auto), [`AutoStore`](#autostore), [`CarriedPose`](#carriedpose), [`FieldFix`](#fieldfix), [`FieldView`](#fieldview), [`FieldViewWeb`](#fieldviewweb), [`Localizer`](#localizer), [`ShotLight`](#shotlight)

| Function | What it does | Called from |
|---|---|---|
| [`FieldStart(x, y, heading)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/FieldStart.java#L10) | heading in radians | CarriedPose, itself |
| [`text()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/FieldStart.java#L34) | "x,y,degrees" as parse reads it. | AutoStore, FieldView |
| [`turned()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/FieldStart.java#L37) | The same spot from the other alliance's side: half a turn around the field's middle. | Auto |

Also: `parse`, `fieldX`, `fieldY`

### Shooter

Flywheel, burst, learning.

#### FeedControl

Gamepad 1 triggers -> intake + supply, then the burst controller. [opmodes/FeedControl.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/FeedControl.java), 145 lines.

Uses: [`BallSensor`](#ballsensor), [`BurstController`](#burstcontroller), [`Drivetrain`](#drivetrain), [`Intake`](#intake), [`IntakeHold`](#intakehold), [`IntakePush`](#intakepush), [`Localizer`](#localizer), [`OneButtonShot`](#onebuttonshot), [`Robot`](#robot), [`Shooter`](#shooter), [`Supply`](#supply), [`WalkingShot`](#walkingshot)  
Used by: [`Auto33541`](#auto33541), [`ShooterTest33541`](#shootertest33541), [`TeleOp33541`](#teleop33541)

| Function | What it does | Called from |
|---|---|---|
| [`update(g, robot, burst)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/FeedControl.java#L60) | Call once per loop, after the shooter target is set. | Auto33541, ShooterTest33541, TeleOp33541 |
| [`sinceTrigger()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/FeedControl.java#L141) | Seconds since the burst was asked for (a trigger held with the shooter on). | Auto33541, ShooterTest33541, TeleOp33541 |

Also: `stopBoth`, `pushIntake`

#### BurstController

One burst of 4 pollen, and the gamepad 2 reports that teach it. [tuning/BurstController.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java), 1403 lines.

Uses: [`AutoAdjust`](#autoadjust), [`DistanceSpeed`](#distancespeed), [`DrivingSpeed`](#drivingspeed), [`FeedMotor`](#feedmotor), [`FlywheelModel`](#flywheelmodel), [`PollenDetector`](#pollendetector), [`PollenLog`](#pollenlog), [`Shooter`](#shooter), [`ShooterGainStore`](#shootergainstore), [`ShotWindow`](#shotwindow)  
Used by: [`Auto33541`](#auto33541), [`BallReport`](#ballreport), [`FeedControl`](#feedcontrol), [`ShooterTest33541`](#shootertest33541), [`TeleOp33541`](#teleop33541)

| Function | What it does | Called from |
|---|---|---|
| [`windowChanged(tag)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L280) | This window was loaded or taught: is there one for A, and pollen 1's best speed from it. | itself |
| [`inBackground(r)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L291) | Beside the drive loop; in the PC simulation, with its own time, at once. | itself |
| [`teach(tag, change)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L297) | The learners take this change, save it and work out a new window and places, which the loop then takes (takeLearned). | itself |
| [`takeLearned()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L319) | Every loop outside a burst: is a new window ready? | itself |
| [`isLearning()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L336) | A report is still being learned (a moment, beside the drive loop). | BallReport, itself |
| [`setSpot(range, bearing)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L342) | Where the robot stands: inches from its centre to the cell's opening, and degrees off the way the opening faces (NaN, NaN: unknown). | Auto33541, ShooterTest33541, TeleOp33541 |
| [`setWalking(walking, waits)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L364) | Shooting while driving (WalkingShot), every loop before update(): it is on, and the next pollen must wait for the aim. | FeedControl |
| [`followsDistance()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L372) | The aims follow the distance now. | Auto33541, TeleOp33541, itself |
| [`getDistanceRpm()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L378) | Rpm added to every pollen's aim for the distance (0: at the wall, or not following it). | itself |
| [`driverRpm(target)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L383) | Gamepad 2 left trigger + dpad up / down: how much the driver moved the target from the A / Y speed (rpm). | itself |
| [`getShortRpm()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L391) | How far pollen 1's best speed here is above what the flywheel reaches on this battery (rpm, 0: it does). | Auto33541, TeleOp33541, itself |
| [`isBatteryLow()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L394) | Not even a burst at the wall gets its speed from this battery: charge it (the light then flashes red / orange). | Auto33541, TeleOp33541 |
| [`shortRpm(more)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L399) | more rpm on top of the wall's speed | itself |
| [`rememberTop(now, model, voltage)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L412) | Every loop, shooter on or off: what this battery gives between the dips and the pushes of the motors. | itself |
| [`perPollen()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L426) | Per-pollen speed control on (RobotConstants.BURST_PER_POLLEN, needs MODEL_CONTROL). | TeleOp33541, itself |
| [`setPollenLog(log)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L431) | Writes one row per pollen per burst, and the reports (null = none). | Auto33541, ShooterTest33541, TeleOp33541 |
| [`holdSupply()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L438) | Per-pollen control: true while the supply must hold the next pollen (the flywheel is not at its aim yet), or the pollen being shot likely touches the roller (POLLEN_EARLY_STOP). | FeedControl, itself |
| [`adjustTrim(k, delta)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L444) | Gamepad 2 dpad up / down: pollen k's trim (saved). | BallReport |
| [`isStartReady()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L464) | Shooter on, trigger not held, flywheel holding pollen 1's start speed: a burst starts at once. | Auto33541, TeleOp33541, itself |
| [`startWaitInfo(shooterOn, held)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L469) | Driver's shooter line while waiting at the start speed ("" when not waiting there). | TeleOp33541 |
| [`startReady(sinceTrigger, target)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L479) | The same, for the shooter's target now: false while the target differs from the one the last update() measured readiness for (A / Y / dpad this loop), so a stale "ready" can't start it. | FeedControl |
| [`stuckBelow(aim)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L498) | True when the flywheel has stopped climbing at full power below `aim` (STUCK_S without moving one speed step): it can't get there now (roller rubbing, weak battery, flywheel model out of date), so waiting longer won't help. | itself |
| [`spinUpStatus(sinceTrigger)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L507) | Spin-up line for the driver: what the supply is waiting for. | Auto33541, ShooterTest33541, TeleOp33541 |
| [`getLastBurstS()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L514) | Last burst: trigger -> the last pollen seen (~0.05 s after it touched the flywheel), s. |  |
| [`getLastBurstInfo()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L517) | Last burst's time for the driver | TeleOp33541, itself |
| [`startBatteryTrim()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L522) | Start speed trim for a high battery: -BATTERY_START_RPM_PER_V per volt above the reference. | itself |
| [`rememberVolts(now, rpm, power, voltage)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L528) | What the battery gives while the flywheel holds its speed: the flywheel's own push is taken out, the drive's sag counts slowly. | itself |
| [`update(shooter, feeding, held)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L540) | Call once per loop after the shooter target and the supply are set. | FeedControl |
| [`movedAt(t)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L565) | How far the line had moved at that time. | itself |
| [`movedOn()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L575) | How far the line has moved since the last pollen touched (pollen 1: since the supply's start). | itself |
| [`speedOnArrival(now, rpm, voltage, model, k)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L581) | The flywheel's speed when the held pollen touches it, if the supply starts now. | itself |
| [`whenHolding(at, k)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L593) | Too fast on arrival? | itself |
| [`goal(k)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L596) | The flywheel goes this far for pollen k: what scores as well, and as far as its supply waits for (AutoAdjust, "extra"). | itself |
| [`smooth(now, read, model)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L602) | The flywheel's speed without the reading's jitter (SHOOTER_SMOOTH_S). | itself |
| [`uncount()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L901) | The last hit took no speed from the flywheel: the reading's jitter looked like a pollen, or one pollen like two (24 Dec 2026: in 10 of 73 real bursts). | itself |
| [`planFor(tag, maxStart, maxRest)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L932) | Every pollen's own speed for a burst with this battery (ShotWindow.planPerPollen), in the wall's rpm. | itself |
| [`giveUp()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L946) | How much of the chance the plan may give up for time: on a weak battery nearly nothing (BURST_GIVE_UP). | itself |
| [`strength()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L949) | The battery at rest: 0 = weak (BURST_WEAK_V or less), 1 = strong (BURST_STRONG_V or more). | TeleOp33541, itself |
| [`fed(far, push, model, voltage, top)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L952) | The supply starts and brings a pollen from this far: {how long that takes (s), how much lower the flywheel's top speed is}. | itself |
| [`startSag()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L959) | How much speed the flywheel loses between the supply's start and pollen 1 at full power (rpm), as far as it can wait faster. | itself |
| [`reachStart()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L969) | The most pollen 1 (the start speed) may aim for, BURST_START_HEADROOM_RPM below full power. | itself |
| [`reach()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L981) | Per-pollen: the most pollen 2-4 may aim for, POLLEN_HEADROOM_RPM below full power now. | itself |
| [`pollenAim(k, target)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L989) | Per-pollen aim of pollen k: the window's best speed for it (no window yet: the A / Y speed), plus its trim, the driver's change and the distance's, minus the high-battery trim; at most what the flywheel can reach. | itself |
| [`isDisturbed()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1000) | True while a pollen is (or just was) touching the flywheel (log column "dist"). | Auto33541, ShooterTest33541, TeleOp33541 |
| [`followSpot()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1009) | The robot drives during the burst: the pollen that haven't left yet get the speed for where it is now. | itself |
| [`notFull()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1028) | Not all 4 pollen: nothing is adjusted from it. | itself |
| [`applyReport(st)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1077) | A report of the last burst (IN / LOW / HIGH / MISS per pollen). | BallReport |
| [`keepAdjust()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1177) | What the shooter adjusted by itself is still there after the robot was switched off. | itself |
| [`goBack(step)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1184) | The learners as they were before this report. | itself |
| [`count(codes, d)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1194) | Per-pollen counter: adds (+1) or takes back (-1) one report's IN / LOW / HIGH per pollen. | itself |
| [`undoReport()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1206) | Back to how it was before the last learned report: the window, the places, and what AutoAdjust took from that burst and the ones after it. | BallReport |
| [`setPreset(far)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1229) | Gamepad 2 left trigger + A (far = false) or Y (far = true) was pressed: plan from and learn into that window. | Auto33541, FeedControl, TeleOp33541 |
| [`tagFor(target)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1234) | Window: the A / Y button pressed (setPreset); none pressed | itself |
| [`describeWindow(target)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1242) | One-line summary of the window and its plan, for the init screen. | TeleOp33541 |
| [`getAdjust()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1334) | What the shooter adjusted by itself (AutoAdjust). |  |
| [`getLiveCount()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1338) | Pollen that have left in the burst that still runs; 0 = none runs. | Auto33541, BallReport, FeedControl, TeleOp33541, itself |
| [`getShot()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1340) | Pollen shot in this run, those of a running burst too. | Auto33541, TeleOp33541 |
| [`getLastCounted()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1342) | Pollen counted in the last burst. | Auto33541, BallReport, TeleOp33541 |
| [`getLearnedReports()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1344) | How many of this run's bursts have taught something: reported, and not undone. | BallReport |
| [`getLogBurst()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1346) | Burst number for the log while its supply is still running, else 0. | Auto33541, ShooterTest33541, TeleOp33541 |
| [`getLastExit()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1348) | RPM right before the last pollen hit (its exit speed). | Auto33541, ShooterTest33541, TeleOp33541 |
| [`getLastExits()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1350) | The speeds of the last finished burst, and the last four the window has learned (tests). |  |
| [`getLastHitGapMs()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1353) | ms between the last detected pollen and the one before it (pollen 1: since the supply started). | Auto33541, ShooterTest33541, TeleOp33541 |
| [`getAims()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1355) | The last burst's planned speed per pollen (rpm, as the robot sees it; NaN without a window). |  |
| [`getLastWaitMs()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1357) | The last finished burst: ms the supply held each pollen (NaN: not held / pollen 1). |  |
| [`getCurrentAim()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1359) | Planned speed for the next pollen, NaN when not planning. | Auto33541, ShooterTest33541, TeleOp33541 |
| [`aheadOfTables()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1364) | How much higher this robot's window at the wall lies than the one of the preset tables (rpm; 0 while it knows none). | Auto33541, TeleOp33541 |
| [`getShotStartRpm(target)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1369) | Preview A before spin-up, then remember the last first-pollen aim through shooter stops. | Auto33541, TeleOp33541 |
| [`getNextBall()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1383) | 0-based index of the next pollen in the current burst. | Auto33541, FeedControl, ShooterTest33541, TeleOp33541 |
| [`getGone()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1385) | Pollen of this burst that have really left: one just seen counts once it is sure (60 ms). | FeedControl |
| [`getFalseHits()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1387) | Counts of this run that turned out to be no pollen. |  |
| [`getEarlyStops()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BurstController.java#L1392) | Early stops (POLLEN_EARLY_STOP): pollen 1-3 stopped early, chances, avg ms before the hit, false. |  |

Also: `now`, `Learned`, `Step`, `plan`, `startRpm`, `hold`, `finishBurst`, `addTelemetry`, `getStartTrimInfo`, `getBurstsDone`, `learnedSpeeds`, `getLastAction`, `ms`, `getEarlyChances`, `getAvgEarlyMs`, `getEarlyFalse`, `nan`

#### Shooter

Flywheel shooter [subsystems/Shooter.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Shooter.java), 166 lines.

Uses: [`FlywheelModel`](#flywheelmodel), [`PIDFController`](#pidfcontroller), [`ShooterGainStore`](#shootergainstore)  
Used by: [`Auto33541`](#auto33541), [`AutoCalibrate33541`](#autocalibrate33541), [`BurstController`](#burstcontroller), [`FeedControl`](#feedcontrol), [`PitCheck33541`](#pitcheck33541), [`Robot`](#robot), [`ShooterTest33541`](#shootertest33541), [`TeleOp33541`](#teleop33541)

| Function | What it does | Called from |
|---|---|---|
| [`setPlannedPower(p)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Shooter.java#L73) | Power planned by a burst (0..1) for this loop, or NaN for normal speed control. | AutoCalibrate33541, BurstController, ShooterTest33541 |
| [`update(batteryVoltage)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Shooter.java#L88) | Call once per loop, after the bulk cache has been cleared. | AutoCalibrate33541, PitCheck33541, Robot |
| [`isReady()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Shooter.java#L126) | True once the flywheel has been within tolerance for SHOOTER_SETTLE_TIME. | Auto33541, TeleOp33541, itself |
| [`getStatus()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Shooter.java#L131) | Plain-words shooter state, including WHY it is not ready yet. | Auto33541, ShooterTest33541, TeleOp33541 |
| [`batteryAmps(batteryVolts)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Shooter.java#L149) | Battery current of the shooter motor (A) at its last power: u x (u V - back-EMF) / R, goBILDA 6000 rpm datasheet (MOTOR_*). | BurstController, Robot |

Also: `setupMotor`, `setTargetRpm`, `adjustTargetRpm`, `stop`, `readRpm`, `isEnabled`, `getTargetRpm`, `getCurrentRpm`, `getPower`, `getVoltage`

#### FlywheelModel

Physics model of the shooter flywheel (DC motor + inertia), RPM units:  dw/dt = A * u * (V / 12)  -  B * w / 1000  -  C          (rpm per second)  u = motor power 0..1, V = battery volts, w = flywheel RPM. [control/FlywheelModel.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/FlywheelModel.java), 148 lines.

Used by: [`AutoAdjust`](#autoadjust), [`BurstController`](#burstcontroller), [`CalibrationStore`](#calibrationstore), [`FeedMotor`](#feedmotor), [`FlywheelCalibration`](#flywheelcalibration), [`PollenDetector`](#pollendetector), [`Shooter`](#shooter), [`ShooterCalibrator`](#shootercalibrator), [`ShooterTest33541`](#shootertest33541), [`TeleOp33541`](#teleop33541)

| Function | What it does | Called from |
|---|---|---|
| [`FlywheelModel()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/FlywheelModel.java#L26) | The saved model (RobotConstants MODEL_*), else the CAD prior. | CalibrationStore, FlywheelCalibration, Shooter, ShooterCalibrator, itself |
| [`withStrength(s)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/FlywheelModel.java#L39) | The same flywheel with a motor that pushes s times as hard (AutoAdjust). | AutoAdjust |
| [`push(power, voltage)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/FlywheelModel.java#L42) | Rpm per second the motor adds at this power, and what drag and friction take at this speed. | AutoAdjust |
| [`reload()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/FlywheelModel.java#L46) | Takes MODEL_* again (after a calibration changed them). | ShooterTest33541, itself |
| [`priorTau()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/FlywheelModel.java#L63) | Time constant (s) of the shooter from the CAD inertia and the motor datasheet. | ShooterCalibrator, itself |
| [`priorFreeRpm()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/FlywheelModel.java#L74) | Free speed (RPM at the flywheel, full power, 12 V) expected from the CAD. | ShooterCalibrator, itself |
| [`valid(a, b, c)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/FlywheelModel.java#L79) | True for a model a real flywheel can have (the calibrator rejects anything else). | ShooterCalibrator, itself |
| [`tau()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/FlywheelModel.java#L86) | Time constant (s). | BurstController, FlywheelCalibration, itself |
| [`freeRpm()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/FlywheelModel.java#L88) | RPM at full power, 12 V. | FlywheelCalibration, itself |
| [`frictionPower()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/FlywheelModel.java#L90) | Power needed just to overcome friction. | FlywheelCalibration, itself |
| [`holdPower(rpm)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/FlywheelModel.java#L93) | Power (at NOMINAL_VOLTAGE) that holds the flywheel at rpm. | BurstController |
| [`kF()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/FlywheelModel.java#L96) | kF = 1 / (RPM per unit power), kS = friction, kP from SHOOTER_RESPONSE_TAU. | itself |
| [`applyGains()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/FlywheelModel.java#L105) | Writes the model's gains into RobotConstants (the shooter PIDF reads them every loop). | CalibrationStore, Shooter, ShooterCalibrator |
| [`powerToReach(aimRpm, rpmNow, secondsLeft, voltage)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/FlywheelModel.java#L118) | The constant power that brings the flywheel from rpmNow to aimRpm in exactly secondsLeft seconds (clipped to 0..1): full power when the recovery needs it, less when it would overshoot. | BurstController |
| [`steadyRpm(power, voltage)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/FlywheelModel.java#L128) | Speed the flywheel settles at with this power. | AutoAdjust, BurstController, itself |
| [`predict(rpmNow, power, seconds, voltage)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/FlywheelModel.java#L133) | RPM the flywheel will have after holding power for seconds (prediction). | BurstController, FeedMotor, PollenDetector |

Also: `drag`, `kS`, `kP`, `describe`

#### PIDFController

General purpose PIDF controller (FTC 33541).  output = kP * error + kI * integral(error) + kD * d(error)/dt          (low-pass filtered) + kF * target               (velocity feedforward) + kS * sign(target)         (static friction feedforward)  Call #calculate(double, double) once per loop. [control/PIDFController.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PIDFController.java), 116 lines.

Used by: [`Shooter`](#shooter)

| Function | What it does | Called from |
|---|---|---|
| [`reset()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PIDFController.java#L69) | Clears the integral and derivative history (call when re-enabling). | Shooter |

Also: `setCoefficients`, `setIntegralLimit`, `setDerivativeFilter`, `setOutputRange`, `calculate`

#### PollenDetector

Finds pollen hitting the flywheel (hardware-free: used live by BurstController and offline by ShooterCalibrator on a log). [tuning/PollenDetector.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/PollenDetector.java), 231 lines.

Uses: [`FlywheelModel`](#flywheelmodel)  
Used by: [`BurstController`](#burstcontroller), [`ShooterCalibrator`](#shootercalibrator)

| Function | What it does | Called from |
|---|---|---|
| [`notAPollen()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/PollenDetector.java#L64) | The hit just reported can't be a pollen (the caller knows): the next one is looked for from here on, as if it hadn't been. | BurstController, itself |
| [`expect(takes, nextPossible)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/PollenDetector.java#L75) | What one pollen takes now against the normal (1 = SHOT_POLLEN_RPM), and whether the supply has run far enough since the last touch to bring another one (if not, more missing speed is one pollen that takes more, not two). | BurstController |
| [`update(now, rpm, power, voltage, model, recentlyFed)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/PollenDetector.java#L81) | One loop. | BurstController, ShooterCalibrator |
| [`at(t, column)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/PollenDetector.java#L155) | Missing speed (column 1) or rpm (2) at that time, between the readings. | itself |
| [`before(now)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/PollenDetector.java#L168) | The flywheel's speed when the pollen just seen touched it: the readings of 60 ms before, on average, carried on to the touch with the model. | itself |
| [`mean(a, b)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/PollenDetector.java#L174) | The missing speed on average between two times: one reading jitters by 34 rpm. | itself |
| [`isTouchLikely()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/PollenDetector.java#L194) | This loop: the speed has started to fall the way a pollen touching does (SHOT_TOUCH_*), before the hit is sure. | BurstController |
| [`isInContact()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/PollenDetector.java#L196) | True while a pollen is pulling the flywheel down. | BurstController |
| [`getLastImpactRpm()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/PollenDetector.java#L198) | Flywheel RPM right before the last pollen (= that pollen's speed). | BurstController, ShooterCalibrator |
| [`getTook()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/PollenDetector.java#L200) | The speed (rpm) a pollen took that came alone, in the one loop it is known; otherwise NaN. | BurstController |
| [`getLost()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/PollenDetector.java#L205) | TOOK_S after a hit: what that pollen really took, from averages before and after (less the ones right before it); otherwise NaN. | BurstController |
| [`isUnsure()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/PollenDetector.java#L207) | The last hit was seen less than TOOK_S ago: getLost() still has to say if it was a pollen. | BurstController |
| [`takeBack()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/PollenDetector.java#L209) | getLost() says the last hit was no pollen: the real one is looked for again. | BurstController |
| [`speedNow(now, read, model)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/PollenDetector.java#L217) | The flywheel's speed now: the reading shows it SHOT_SENSOR_LAG ago, the powers since then are added with the model. | BurstController |
| [`powerSeen(now)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/PollenDetector.java#L227) | Power and volts that the reading shows at that time (SHOT_SENSOR_LAG before it). | BurstController |
| [`getLastDrop()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/PollenDetector.java#L229) | RPM per pollen of the last finished hit (the calibrator's statistics). | ShooterCalibrator |

Also: `reset`, `powerAt`

#### FeedMotor

How fast the supply (or the intake, the same motor) really turns after its power changed, how far it has moved the line of pollen, and what it draws from the battery. [control/FeedMotor.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/FeedMotor.java), 60 lines.

Uses: [`FlywheelModel`](#flywheelmodel)  
Used by: [`BurstController`](#burstcontroller), [`Robot`](#robot), [`SupplyTiming`](#supplytiming)

| Function | What it does | Called from |
|---|---|---|
| [`update(now, power, volts)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/FeedMotor.java#L20) | Every loop. power: what the motor gets from now on (its size counts); volts: the battery since the last call. | BurstController, Robot, SupplyTiming |
| [`getMoved()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/FeedMotor.java#L34) | How far it has moved the line in all: seconds at full speed on 12 V. | BurstController, SupplyTiming |
| [`amps()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/FeedMotor.java#L37) | What it takes from the battery now (A): most while it starts. | Robot, itself |
| [`arrive(far, flywheel, rpm, most, volts, push)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/FeedMotor.java#L47) | If it starts now at full power: {seconds until the line has moved this far, the flywheel's speed then} with the flywheel at full power up to `most`. volts: the battery now; push: the intake's power meanwhile (it starts too). | BurstController |

Also: `step`

#### IntakePush

The short intake push in a burst (team, 23 Dec 2026): the last pollen sits between the intake and the supply, where neither moves it on, and sometimes stayed there (log of 14:03: only 3 shot in 6 of 14 bursts of 4).  - The intake runs along with the supply for the burst's first INTAKE_PUSH_S of supply running, at INTAKE_PUSH_POWER. [control/IntakePush.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/IntakePush.java), 48 lines.

Used by: [`FeedControl`](#feedcontrol)

| Function | What it does | Called from |
|---|---|---|
| [`reset()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/IntakePush.java#L25) | No burst: the next one starts from zero. | FeedControl |
| [`update(now, supplyRuns, hits)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/IntakePush.java#L32) | Every loop of a burst. now: s; supplyRuns: from now on; hits: pollen shot so far. | FeedControl |

#### OneButtonShot

THE SHOOTER ON ONE BUTTON (team, 26 Dec 2026 [control/OneButtonShot.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/OneButtonShot.java), 76 lines.

Used by: [`FeedControl`](#feedcontrol), [`TeleOp33541`](#teleop33541)

| Function | What it does | Called from |
|---|---|---|
| [`update(now, held, shooterOn, supplyRan, out, burstsDone)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/OneButtonShot.java#L31) | Once per loop, before the feed. now        s held       the button shooterOn  the shooter is on now supplyRan  in the last loop the supply was feeding out        balls that have left in the running burst (0 = none runs) burstsDone bursts finished in this run a burst is wanted now | FeedControl |
| [`wants(held)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/OneButtonShot.java#L64) | Held like this it asks for a burst, or will in this loop: the robot can aim from the very first moment. | TeleOp33541 |
| [`isBusy()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/OneButtonShot.java#L67) | From the press until the shooter is off again. | FeedControl |
| [`turnsOn()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/OneButtonShot.java#L69) | This loop: the shooter has to go on (A speed) / off. | FeedControl |
| [`isOverByItself()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/OneButtonShot.java#L72) | This loop: it is over while the button is still held, so the driver can let go. | TeleOp33541 |
| [`getEnded()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/OneButtonShot.java#L74) | How the last one ended, for the driver ("" = none yet). | TeleOp33541 |

Also: `stop`, `turnsOff`

#### AutoAdjust

The shooter adjusts itself while it shoots (team, 23 Dec 2026 [tuning/AutoAdjust.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoAdjust.java), 211 lines.

Uses: [`FlywheelModel`](#flywheelmodel), [`SafeFile`](#safefile)  
Used by: [`BurstController`](#burstcontroller), [`CalibrationStore`](#calibrationstore), [`ShooterCalibrator`](#shootercalibrator)

| Function | What it does | Called from |
|---|---|---|
| [`shared()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoAdjust.java#L45) | The one all OpModes share. | BurstController, CalibrationStore, ShooterCalibrator |
| [`forget()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoAdjust.java#L55) | Everything back to normal (tests, simulator). |  |
| [`switchedOff()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoAdjust.java#L57) | Tests: the robot's power switch. |  |
| [`getTakes()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoAdjust.java#L66) | What one pollen takes from the flywheel now (rpm). | BurstController |
| [`getStrength()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoAdjust.java#L68) | The motor's push as a share of the saved model (1 = as calibrated). | BurstController, itself |
| [`getExtra(k)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoAdjust.java#L70) | Pollen k (0-3) needs the flywheel this much further when the supply lets it go (rpm). | BurstController |
| [`real(saved)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoAdjust.java#L73) | The flywheel as it really is: the saved model with the learned push. | BurstController |
| [`wheel(now, free, rpm, power, volts, real)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoAdjust.java#L82) | Every loop. free = no pollen near the flywheel. power / volts = what the reading shows now (SHOT_SENSOR_LAG ago). | BurstController |
| [`pollenTook(rpm)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoAdjust.java#L103) | One hit is over and it was one pollen: it took this much speed. | BurstController |
| [`left(k, aim, exit)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoAdjust.java#L110) | Pollen k (0-3), let go by the supply when its speed was right, left at exit instead of aim. | BurstController |
| [`state()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoAdjust.java#L122) | What the pollen taught so far, to go back to (the motor's strength is measured between the bursts). | BurstController |
| [`text()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoAdjust.java#L148) | The file's text: all it knows now. | BurstController |
| [`save(text)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoAdjust.java#L156) | Beside the drive loop (BurstController). | BurstController |
| [`limit(text, min, max, was)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoAdjust.java#L189) | This number inside its limits; not a number: what it was. | itself |
| [`calibrated()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoAdjust.java#L199) | The model was just calibrated: the motor pushes as it says again. | CalibrationStore, ShooterCalibrator |
| [`describe()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoAdjust.java#L202) | One line for the Driver Station. | BurstController |
| [`isWeak()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoAdjust.java#L209) | The flywheel is clearly weaker than calibrated: something for the team to look at. | itself |

Also: `back`, `model`, `load`

#### ShotWindow

THE ONE LEARNER of the robot. [tuning/ShotWindow.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java), 734 lines.

Uses: [`SafeFile`](#safefile)  
Used by: [`BurstController`](#burstcontroller), [`DistanceSpeed`](#distancespeed), [`DrivingSpeed`](#drivingspeed)

| Function | What it does | Called from |
|---|---|---|
| [`Plan(speeds, lo, hi, w, tag, narrower)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L98) | speeds[k] = each pollen's planned speed (speeds[0] = the start speed). | itself |
| [`copy()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L134) | The same reports, burst shape and fit: a new report is learned and fitted on a copy, beside the drive loop. | BurstController |
| [`prepare(tag)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L151) | Does the slow part now (the first lo(), hi() or plan after a report does it otherwise). | BurstController |
| [`learn(tag, status, exits, counts)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L197) | Learns from ONE reported burst: status = IN / LOW / HIGH per pollen (Integer.MIN_VALUE = not reported), exits = detected speed of pollen 1-4 (NaN = not seen), counts = how much it says about the wall (1 = shot there). | BurstController |
| [`changed(tag, status, exits, narrower)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L214) | Did the shot itself change before this burst (a new grip layer, tightened screws)? | BurstController |
| [`fade(tag, share)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L230) | The reports so far were shot like today's only by this share: they count that much less from now on. | BurstController |
| [`learnShape(exits)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L249) | Learns the burst shape from one burst's detected speeds. | itself |
| [`known(tag)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L272) | True when there is at least one IN for this preset. | BurstController, itself |
| [`lo(tag)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L279) | Lower edge (pollen 2 speed; pollen k: minus shift(k)): 50% chance of LOW (vs IN). | BurstController, itself |
| [`hi(tag)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L282) | Upper edge (pollen 2 speed; pollen k: minus shift(k)): 50% chance of HIGH (vs IN). | BurstController, itself |
| [`chanceIn(tag, rpm, pos)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L290) | Chance that pollen `pos` (0-3; -1 = like pollen 2) leaving at this speed goes IN | itself |
| [`chance(tag, status, rpm, pos, narrower)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L301) | Chance that a pollen leaving at this speed is reported LOW / IN / HIGH, with the window's edges this much farther in. | DistanceSpeed, DrivingSpeed, itself |
| [`seen(p, stray)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L312) | What the reports see of a chance | itself |
| [`shift(tag, k)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L316) | rpm added to pollen k's speed before it is judged against the window (pollen 2 = 0). | BurstController |
| [`shortShare(tag, k)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L323) | Share of pollen k that falls short whatever its speed. |  |
| [`fit(tag)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L343) | The window from the reports: not the one that fits best (two dozen reports more or less move its edges by 100 rpm), but the average of all that could be true, each as likely as it makes the reports (Bayes). | itself |
| [`far(shift)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L434) | Prior of a shift (in U): pollen 2, the reference, has none. | itself |
| [`plan(tag, topRpm)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L442) | Start speed for pollen 1 with the MOST POLLEN EXPECTED IN (sum of each pollen's chance, each with its own shift), up to what the motor can reach now (topRpm, battery). | BurstController |
| [`planPerPollen(tag, maxStart, maxRest, topRpm, tau, feedTop, feedS, narrower)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L470) | PER-POLLEN plan (RobotConstants.BURST_PER_POLLEN): every pollen gets ITS OWN speed, at most maxStart for pollen 1 and maxRest for pollen 2-4 (what the flywheel can reach in time). | BurstController |
| [`seconds(v, topRpm, tau, feedTop, lost)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L531) | The time (s) the flywheel needs between the pollen of a burst with these speeds, as planPerPollen counts it. | itself |
| [`path(ln, start, end, weight)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L547) | The 4 speeds with the highest  ln(chance that all 4 go in) - weight x seconds. | itself |
| [`bestSpeed(tag, k, maxRpm)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L576) | Pollen k's best speed: the middle of the plateau of its highest chance IN, at most maxRpm. | itself |
| [`count(tag)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L595) | Reported pollen the window uses for this preset: the analyzed base + the team's own. |  |
| [`newest(n)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L602) | The speeds of the last n reported pollen. | BurstController |
| [`ownCount(tag)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L609) | The team's own reported pollen since this build's file started (without the base). | BurstController |
| [`fileName()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L630) | Each build's own window file: 33541_shooter_window_<RobotConstants.SHOT_WINDOW_BUILD>.txt (19 Dec build: 33541_shooter_window_dec19.txt; the old 33541_shooter_window.txt is not read). | itself |
| [`start()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L703) | This build has no file yet, or an empty one: the corrected reports are its first ones. | itself |
| [`read(t)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShotWindow.java#L711) | "4618I0*0.71": a pollen 1 that went in at 4618 rpm, and counts 0.71 (without a number: all of it). | itself |

Also: `Obs`, `seed`, `trim`, `shiftOf`, `sig`, `at`, `clip`, `offset`, `all`, `file`, `load`, `save`

#### DistanceSpeed

How much faster (+) or slower (-) the flywheel must turn from a spot than with the robot's back against the wall, straight at the hive. [subsystems/DistanceSpeed.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DistanceSpeed.java), 333 lines.

Uses: [`SafeFile`](#safefile), [`ShotWindow`](#shotwindow)  
Used by: [`BurstController`](#burstcontroller), [`DrivingSpeed`](#drivingspeed), [`ShotLight`](#shotlight)

| Function | What it does | Called from |
|---|---|---|
| [`like(range, bearing)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DistanceSpeed.java#L74) | How much a shot from here is like one from the wall (1), where the scoring window was learned. | itself |
| [`wallShare(range, bearing)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DistanceSpeed.java#L83) | How much a report from here counts for the scoring window: 1 at the wall, 0 where it is another shot (or an unknown place). | BurstController |
| [`canScore(range, bearing)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DistanceSpeed.java#L89) | Could a burst go in from here at all? | BurstController, DrivingSpeed, ShotLight |
| [`rpm(range, bearing)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DistanceSpeed.java#L97) | Rpm to add to the wall's speeds here: how far the middle of the window that scores has moved, plus what the reports taught. | BurstController, DrivingSpeed |
| [`added(range, bearing)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DistanceSpeed.java#L103) | What the table alone adds here. | itself |
| [`narrower(range, bearing)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DistanceSpeed.java#L114) | How much farther in than at the wall each edge of that window is (rpm). | BurstController, DrivingSpeed, itself |
| [`learned(range, bearing)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DistanceSpeed.java#L132) | The reports' part here. | itself |
| [`learn(range, bearing, codes, exits)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DistanceSpeed.java#L141) | One report of a burst shot from here | BurstController |
| [`fade(range, bearing, share, changed)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DistanceSpeed.java#L153) | The shot changed (ShotWindow.changed: this sure) before a burst from here: the older reports from around here count less, and as much of all the others as a shot from here is like one from the wall (share), where it changed for all. | BurstController |
| [`copy()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DistanceSpeed.java#L162) | The same reports and corrections, to learn on beside the drive loop. | BurstController |
| [`take(learner)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DistanceSpeed.java#L170) | The drive loop takes over what the learner worked out. | BurstController |
| [`fit(window)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DistanceSpeed.java#L173) | Works out every place's correction again, against this scoring window (A). | BurstController |
| [`ownMove(range, bearing, says)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DistanceSpeed.java#L201) | How far this place moves by its own reports, as far as those from around it agree. | itself |
| [`likely(range, bearing, says, closer)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DistanceSpeed.java#L207) | The most likely correction here (its mean), by all reports from around here; closer = 2: from half as far around. | itself |
| [`unsure(range, bearing)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DistanceSpeed.java#L228) | How far the table may be off here (rpm, one sigma): next to nothing where the scoring window was learned. | itself |
| [`read(line)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DistanceSpeed.java#L256) | One line of the file: a reported pollen. | itself |
| [`text()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DistanceSpeed.java#L272) | The file's text: every reported pollen with the speed it really left with. | itself |
| [`start()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DistanceSpeed.java#L298) | There is no file yet, or an empty one: the reports so far. | itself |
| [`save()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DistanceSpeed.java#L324) | Beside the drive loop: a slow write must not hold it up. | BurstController |

Also: `Shot`, `near`, `tableRpm`, `inFront`, `table`, `samePlace`, `clamp`, `addedBefore`, `file`, `load`

#### DrivingSpeed

What the reports of bursts shot WHILE DRIVING taught (team, 25 Dec 2026 [subsystems/DrivingSpeed.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DrivingSpeed.java), 216 lines.

Uses: [`DistanceSpeed`](#distancespeed), [`DrivingShot`](#drivingshot), [`SafeFile`](#safefile), [`ShotWindow`](#shotwindow)  
Used by: [`BurstController`](#burstcontroller)

| Function | What it does | Called from |
|---|---|---|
| [`drove(to, left)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DrivingSpeed.java#L63) | Did it drive when this pollen left? | BurstController, itself |
| [`drives(to, left)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DrivingSpeed.java#L66) | How much of ALWAYS counts: nothing standing, all of it from SHOT_LEAD_FROM_IPS x 2 on. | itself |
| [`rpm(range, to, left)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DrivingSpeed.java#L70) | Rpm to add from this far away at this speed (DrivingShot.to, left). | BurstController, itself |
| [`learn(spots, codes, exits)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DrivingSpeed.java#L79) | One report: per pollen where it left {range, bearing, to, left}, how it landed, its speed (NaN: not known). | BurstController |
| [`fade(changed)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DrivingSpeed.java#L93) | The shot itself changed (a new grip layer; ShotWindow.changed: this sure): the older reports count less. | BurstController |
| [`take(learner)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DrivingSpeed.java#L109) | The drive loop takes over what the learner worked out. | BurstController |
| [`fit(window, places)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DrivingSpeed.java#L114) | Works both numbers out again, on top of what is right standing (window A, places). | BurstController |
| [`likely(range, says, far, half)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DrivingSpeed.java#L130) | The mean of both over everything they may be. | itself |
| [`describe(range)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DrivingSpeed.java#L161) | For the Driver Station: what it adds from here, sideways and at the hive. | BurstController |
| [`read(line)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DrivingSpeed.java#L170) | One line of the file: a reported pollen. | itself |
| [`save()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DrivingSpeed.java#L207) | Beside the drive loop: a slow write must not hold it up. | BurstController |

Also: `Shot`, `along`, `copy`, `count`, `text`, `file`, `load`

#### BallReport

GAMEPAD 2: report how pollen 1-4 of the last burst landed. [tuning/BallReport.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BallReport.java), 174 lines.

Uses: [`BurstController`](#burstcontroller)  
Used by: [`ShooterTest33541`](#shootertest33541), [`TeleOp33541`](#teleop33541)

| Function | What it does | Called from |
|---|---|---|
| [`update(g, burst)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/BallReport.java#L66) | One loop of gamepad 2. the log stage of a report submitted this loop ("REPORT_burst3_IN/IN/LOW/---"), else null | ShooterTest33541, TeleOp33541 |

Also: `Status`, `clear`, `nothingMarked`, `mark`, `addTelemetry`

### Pollen

In, held, counted.

#### Intake

[subsystems/Intake.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Intake.java), 34 lines.

Used by: [`Auto33541`](#auto33541), [`ColorSensorTest33541`](#colorsensortest33541), [`FeedControl`](#feedcontrol), [`Robot`](#robot), [`TeleOp33541`](#teleop33541)

Functions: `in`, `out`, `stop`, `setPower`, `getPower`

#### IntakeHold

Keeps the last pollen in while the robot drives (team, 25 Dec 2026): nothing holds it between the intake and the supply, and when the robot drove off backwards with the intake stopped, the 4th one rolled out. [control/IntakeHold.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/IntakeHold.java), 42 lines.

Used by: [`FeedControl`](#feedcontrol)

| Function | What it does | Called from |
|---|---|---|
| [`update(now, allowed, balls, power, forward, left, turn)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/IntakeHold.java#L25) | Every loop. now: s; balls: inside (0 also when nobody counts them); allowed: nothing else runs and the shooter is off; power: the drive's power forward (-1 to 1); forward, left: the robot's speed (in/s); turn: rad/s. the intake's power | FeedControl |
| [`rollsOut(power, forward, left, turn)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/IntakeHold.java#L36) | Can a ball roll out of the front now? | itself |

#### Supply

Supply (transfer / feeder) - moves game pieces from the intake into the shooter.  intake()  loading (shooter off) [subsystems/Supply.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Supply.java), 120 lines.

Uses: [`Drivetrain`](#drivetrain)  
Used by: [`Auto33541`](#auto33541), [`ColorSensorTest33541`](#colorsensortest33541), [`FeedControl`](#feedcontrol), [`Robot`](#robot), [`TeleOp33541`](#teleop33541)

| Function | What it does | Called from |
|---|---|---|
| [`feed()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Supply.java#L41) | Feeds at full power (SUPPLY_FEED_POWER): never slowed, never stopped mid-burst. | FeedControl, itself |
| [`intake(volts)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Supply.java#L46) | Loading: holds SUPPLY_INTAKE_RPM. | ColorSensorTest33541, FeedControl, itself |
| [`isStuck()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Supply.java#L90) | Every loop: at full power for STUCK_S and not turning (jammed, or its encoder cable is out). | Robot |
| [`getRpm()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Supply.java#L101) | The motor's speed (rpm, + = towards the shooter). | Auto33541, TeleOp33541, itself |

Also: `reverse`, `stop`, `intakeAt`, `setPower`, `getPower`, `read`, `getStatus`

#### BallGate

Servo "ballin": a brake that stops pollen from overflowing into the shooter while intaking. [subsystems/BallGate.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallGate.java), 69 lines.

Uses: [`Flowers`](#flowers)  
Used by: [`Auto33541`](#auto33541), [`PitCheck33541`](#pitcheck33541), [`Robot`](#robot), [`TeleOp33541`](#teleop33541)

| Function | What it does | Called from |
|---|---|---|
| [`update(open, loading)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallGate.java#L38) | Every loop, also while waiting for START. open: the shooter is on; loading: the intake pulls balls in. | Auto33541, PitCheck33541, Robot, TeleOp33541, itself |
| [`getStatus()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallGate.java#L64) | Driver Station line. | TeleOp33541 |

Also: `brake`, `send`, `isAvailable`, `isOpen`

#### BallSensor

REV Color Sensor V3 "color" at the intake (team, 22 Dec 2026): tells BallCounter what rolls past it, so the robot knows how many balls it holds and which. [subsystems/BallSensor.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallSensor.java), 210 lines.

Uses: [`BallCounter`](#ballcounter)  
Used by: [`Auto33541`](#auto33541), [`AutoCalibrate33541`](#autocalibrate33541), [`ColorSensorTest33541`](#colorsensortest33541), [`FeedControl`](#feedcontrol), [`PitCheck33541`](#pitcheck33541), [`Robot`](#robot), [`TeleOp33541`](#teleop33541)

| Function | What it does | Called from |
|---|---|---|
| [`update(intakePower, shooterOn)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallSensor.java#L65) | Every loop: the intake's power, and whether the shooter is on. | AutoCalibrate33541, ColorSensorTest33541, PitCheck33541, Robot |
| [`setKeeping(keeping)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallSensor.java#L84) | The intake runs only to keep the balls in while the robot drives (IntakeHold): before update(). | FeedControl |
| [`readOn()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallSensor.java#L87) | The thread. | itself |
| [`values(d)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallSensor.java#L129) | {reflection, red, green, blue} from the registers MAIN_STATUS to LS_DATA_RED; null = all zeros, no answer. | itself |
| [`setUp()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallSensor.java#L139) | The SDK's settings, but measuring as fast as the sensor can. | itself |
| [`setFired(hits)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallSensor.java#L153) | How many pollen this burst has shot so far: they left the robot. | FeedControl |
| [`getReading()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallSensor.java#L160) | The last reading: reflection (0 to 2047), red, green, blue. | Auto33541, AutoCalibrate33541, ColorSensorTest33541, PitCheck33541, TeleOp33541 |
| [`getStatus()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallSensor.java#L165) | Driver Station line. | Auto33541, ColorSensorTest33541, TeleOp33541 |

Also: `read`, `color`, `size`, `has`, `isInFront`, `getLast`, `getReadings`, `isReading`, `startLog`, `write`, `stopLog`

#### BallCounter

Which balls are in the robot, from what the color sensor at the intake sees (BallSensor reads it). [subsystems/BallCounter.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallCounter.java), 288 lines.

Used by: [`BallSensor`](#ballsensor), [`ColorSensorTest33541`](#colorsensortest33541), [`HandParts`](#handparts), [`PitSteps`](#pitsteps)

| Function | What it does | Called from |
|---|---|---|
| [`update(t, near, r, g, b, direction)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallCounter.java#L56) | One reading: time (s), reflection (0 to 2047), red / green / blue, and which way the intake runs (+1 in, -1 out, 0 off). | BallSensor |
| [`watchFull(t, near, r, g, b, pulling)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallCounter.java#L141) | Is a ball standing at the sensor while the intake pulls? | itself |
| [`setKeeping(keeping)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallCounter.java#L180) | The intake only holds the balls while the robot drives (true), or it loads, spits out or stands (false). | BallSensor |
| [`watchKept(t, near, r, g, b)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallCounter.java#L186) | The robot was full: is the 4th one still at the sensor? | itself |
| [`atMostFour()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallCounter.java#L203) | One too many: the last one was seen twice, or else (another color) one before it. | itself |
| [`ballColor(r, g, b)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallCounter.java#L219) | {which of SHARES this light looks like, how far off}, as it is or without the room's light; null = no ball's color. | itself |
| [`kindOf(red, green, blue)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallCounter.java#L226) | The ball with this color; NONE = no ball's color, or too dark. | PitSteps |
| [`setFired(hits)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallCounter.java#L244) | How many pollen this burst has shot so far (0 to 4): they are not in the robot any more. | BallSensor |
| [`getLast()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallCounter.java#L260) | The last one that went in or out. | BallSensor |
| [`isFull()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallCounter.java#L263) | A ball stands at the sensor: the supply is full up to the gate. |  |
| [`list()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallCounter.java#L266) | "pollen pollen RED", the next one to be shot first. | BallSensor |
| [`inches(near)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallCounter.java#L276) | The SDK's formula for this sensor: reflection to inches (6 = nothing in range), measured with white card. | ColorSensorTest33541, HandParts, PitSteps |
| [`reflection(inches)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallCounter.java#L281) | ... and back. | HandParts |

Also: `crossed`, `notFull`, `forgetColor`, `closest`, `size`, `has`, `isInFront`, `rawAt`, `toString`

#### Flowers

Servos "flower1" and "flower2" (team, 22 Dec 2026): a mirrored pair, flower2 counts its position the other way round, so the two move in opposite directions.  - UP (FLOWER_UP, 0): they drive there, get FLOWER_RELEASE_S to arrive, and are then released: no holding power, so they can be moved by hand (or by their own weight). [subsystems/Flowers.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Flowers.java), 94 lines.

Used by: [`Auto33541`](#auto33541), [`BallGate`](#ballgate), [`PitCheck33541`](#pitcheck33541), [`Robot`](#robot), [`TeleOp33541`](#teleop33541)

| Function | What it does | Called from |
|---|---|---|
| [`update()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Flowers.java#L41) | Every loop after START. | PitCheck33541, Robot |
| [`setDown(wanted)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Flowers.java#L55) | For Auto: down or up, only sent when it changes. | Auto33541, PitCheck33541 |
| [`toggle()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Flowers.java#L58) | Up <-> down. | TeleOp33541, itself |
| [`move(servo, position)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Flowers.java#L74) | The position first, then the power: a released servo doesn't jump to the old one. | BallGate, itself |
| [`getStatus()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Flowers.java#L87) | Driver Station line. | TeleOp33541 |

Also: `send`, `release`, `isDown`

### Shot area and light

Can it score from here?.

#### ShotLight

Can a burst score from where the robot stands? [subsystems/ShotLight.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotLight.java), 339 lines.

Uses: [`DistanceSpeed`](#distancespeed), [`DrivingShot`](#drivingshot), [`FieldStart`](#fieldstart), [`FieldView`](#fieldview), [`Localizer`](#localizer), [`ShotZone`](#shotzone)  
Used by: [`Auto33541`](#auto33541), [`Robot`](#robot), [`ShooterTest33541`](#shootertest33541), [`TeleOp33541`](#teleop33541)

| Function | What it does | Called from |
|---|---|---|
| [`select(blue, far)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotLight.java#L56) | Auto: this hive cell, whatever gamepad 2 picked before (far | Auto33541 |
| [`followRobot(loc)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotLight.java#L62) | TeleOp, every loop before aim() and spot(): the cell that opens to the half the robot is in now. | TeleOp33541 |
| [`nextCell()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotLight.java#L77) | Gamepad 2 left stick click: the other cell of the hive, until the robot drives into the other half. | TeleOp33541 |
| [`isGreen()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotLight.java#L81) | The math and the camera agree: a burst scores from here. |  |
| [`spot(loc)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotLight.java#L91) | Where the robot stands from the selected cell: {inches from its opening, degrees off the way it faces, rpm more because it drives}, or null (no position). | Auto33541, ShooterTest33541, TeleOp33541, itself |
| [`presetSpot(pose, vx, vy)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotLight.java#L94) | The same from this field pose at this speed (forward, left, in/s). | itself |
| [`canGoIn(loc)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotLight.java#L101) | A shot from here at this speed can go in (WalkingShot waits until then). | TeleOp33541 |
| [`getFieldPose(loc)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotLight.java#L110) | {x, y, heading} on the field as the light and the aim use it, or null (no position). | TeleOp33541 |
| [`getCell()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotLight.java#L113) | The opening of the cell it aims at: x, y on the field (in). | Auto33541, TeleOp33541 |
| [`aim(loc, shoots)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotLight.java#L141) | Auto aim: {how far to turn so the shot goes at the cell's middle (rad, + = left), how fast that changes while the robot drives (rad/s)}, or null (no position). shoots  the trigger is held: while it drives it aims beside the cell then, ahead of the pollen's drift (DrivingShot). | Auto33541, TeleOp33541, itself |
| [`presetAim(pose, vx, vy, t, shoots)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotLight.java#L146) | The same from this field pose at time t (s). | itself |
| [`refAhead()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotLight.java#L188) | How far ahead / left of the point the odometry tracks the shot tables' point is (in). | itself |
| [`moved(mm)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotLight.java#L191) | More than 3 in is not another turning point but a pod that was moved: then take the turning point itself. | itself |
| [`fieldPose(x, y, heading, fieldFix, start)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotLight.java#L197) | {x, y, heading} on the field of the shot tables' point (SHOT_REF_*), from a Limelight pose, or from odometry and where INIT was. | itself |
| [`update(loc, startRpm, byDistance, shortRpm, batteryLow)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotLight.java#L214) | Every loop: the colour for where the robot is now. startRpm = pollen 1's planned speed; byDistance = it follows the distance; shortRpm = how much of it this battery can't give; batteryLow = too weak at the wall too. | Auto33541, TeleOp33541 |
| [`setBatteryLow(low)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotLight.java#L220) | After the place: where no burst scores anyway, a battery that is too weak is what the driver has to know. | itself |
| [`confirm(doubt)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotLight.java#L243) | doubt why the camera doesn't confirm the robot's place, null = it does | itself |
| [`setAhead(rpm)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotLight.java#L251) | The robot's window at the wall lies this much higher (rpm) than the one of the preset tables. | Auto33541, TeleOp33541 |
| [`updateAnySpeed(rpm, shortRpm, x, y, heading, fieldFix, start)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotLight.java#L281) | The speed follows the distance: green wherever some speed scores, and the battery gives it. | itself |
| [`describe()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotLight.java#L327) | One line for the Driver Station. | TeleOp33541 |

Also: `toggleAlliance`, `setBlueAlliance`, `isBlueAlliance`, `isFarSide`, `getSign`, `pose`, `driving`, `cellX`, `cellY`, `refLeft`, `look`, `updatePreset`, `presetName`, `presetZone`, `show`, `publishView`, `wrap`

#### ShotZone

One snapshot shared by the position light, Driver Station and field page. [subsystems/ShotZone.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotZone.java), 101 lines.

Used by: [`Auto33541`](#auto33541), [`PathPlan`](#pathplan), [`ShotLight`](#shotlight)

| Function | What it does | Called from |
|---|---|---|
| [`at(blue, x, y, heading)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotZone.java#L28) | Shooting from this place on the field with the speed for its distance, at the raised cell of this alliance's hive that opens to this half of the field (from the other half: the cell that is up after the hive tipped). | Auto33541, PathPlan |
| [`isFarCell(blue, x)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotZone.java#L36) | That cell is the far-side one (not up at the start of a match). | Auto33541, PathPlan, ShotLight, itself |
| [`band(arcs, degrees, distance)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShotZone.java#L75) | The unbroken run of green ranges on this bearing nearest to the distance, or null. | itself |

Also: `wrap`

#### DrivingShot

SHOOTING WHILE DRIVING: a pollen keeps the robot's speed, so in its 0.6-0.9 s of flight it drifts away from where it was aimed (30 in/s sideways: ~18 in, past the hive). [subsystems/DrivingShot.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DrivingShot.java), 105 lines.

Used by: [`DrivingSpeed`](#drivingspeed), [`ShotLight`](#shotlight)

| Function | What it does | Called from |
|---|---|---|
| [`DrivingShot(x, y, vx, vy, cellX, cellY)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DrivingShot.java#L59) | vx its speed on the field (in/s)    cellX the cell's place | ShotLight |
| [`rpm(from, to)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DrivingShot.java#L92) | RPM more than standing, from this far away when it drives this fast at the hive. | DrivingSpeed, itself |
| [`flightS(r)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/DrivingShot.java#L95) | How long a pollen flies that comes down this far away (s). | itself |

Also: `table`

#### SimShotDatabase

[subsystems/SimShotDatabase.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/SimShotDatabase.java), 352 lines.


Functions: `rows`

#### StatusLight

The goBILDA RGB Indicator Light: a servo named "rgb" (SHOT_LIGHT_NAME). [subsystems/StatusLight.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/StatusLight.java), 150 lines.

Used by: [`Auto33541`](#auto33541), [`RgbTest33541`](#rgbtest33541), [`Robot`](#robot), [`ShooterTest33541`](#shootertest33541), [`TeleOp33541`](#teleop33541)

| Function | What it does | Called from |
|---|---|---|
| [`describe()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/StatusLight.java#L41) | For the Driver Station | Auto33541, RgbTest33541, TeleOp33541 |
| [`update(shot, balls, wrong, shooterOn, atSpeed, stuck)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/StatusLight.java#L66) | Every loop. shot    SHOOT, MATH_ONLY, NO_SHOT, LOW_BATTERY, UNKNOWN or OFF: what the place and the battery say (ShotLight.getSign) wrong   the opponent's nectar is in the robot atSpeed the flywheel is ready, or a burst runs | Robot |
| [`setBatteryLow(low)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/StatusLight.java#L75) | The battery is nearly empty (BatteryWatch): the light says so now and then, from INIT on. | Robot |
| [`withBattery(sign, low, t)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/StatusLight.java#L78) | A nearly empty battery shows for LIGHT_BATTERY_S every LIGHT_BATTERY_EVERY_S; in between the driver sees the usual sign. | itself |
| [`position(sign, t)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/StatusLight.java#L97) | The servo position now: the second color every other LIGHT_BLINK_S. | RgbTest33541, itself |
| [`breatheUntilStart(opMode)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/StatusLight.java#L118) | Waits for START like waitForStart(), the light breathing through all its colors: red to violet and back in LIGHT_BREATH_S. | Auto33541, ShooterTest33541, TeleOp33541 |

Also: `Sign`, `batteryTurn`, `choose`, `breath`, `set`, `isAvailable`, `getSign`

#### BatteryWatch

Is the battery nearly empty? [subsystems/BatteryWatch.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BatteryWatch.java), 48 lines.

Used by: [`Robot`](#robot)

| Function | What it does | Called from |
|---|---|---|
| [`load(t, amps)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BatteryWatch.java#L25) | Every loop: the time (s) and what the motors take now (A). | Robot |
| [`reading(t, volts)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BatteryWatch.java#L33) | Every reading of the battery (V), after load(). | Robot |
| [`isLow()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BatteryWatch.java#L44) | Put in a full one. | Robot |
| [`getRest()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BatteryWatch.java#L46) | What it gave when nothing ran, the last time (V), NaN = not seen yet. | Robot |

#### HiveTips

COUNTS HOW OFTEN THE HIVES TIP, AND WORKS OUT HOW MANY OF OUR BALLS GO IN (team, 26 Dec 2026 [subsystems/HiveTips.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTips.java), 193 lines.

Used by: [`Auto33541`](#auto33541), [`TeleOp33541`](#teleop33541)

| Function | What it does | Called from |
|---|---|---|
| [`goOn(afterAuto, nowNs)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTips.java#L56) | For the TeleOp right after Auto: the same count goes on. | TeleOp33541 |
| [`keep(isBlue, nowNs)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTips.java#L68) | The run is over: for the screen before the next one, and Auto's for the TeleOp after it. | Auto33541, TeleOp33541 |
| [`update(t, picture, redUp, blueUp, shot, lastBurst)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTips.java#L83) | Once per loop. t         s, going on picture   number of the newest picture with hive tags (Localizer.getPictures): each one counts once redUp     which cell of the red hive is up in it (HiveTags.getUp), 0 = it doesn't show it     blueUp  the same for blue shot      balls shot in this run    lastBurst  how many of them in the last burst | Auto33541, TeleOp33541 |
| [`getUp(isBlue)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTips.java#L122) | The cell of this hive that is up, as last seen: 1 = at the audience, -1 = away from it, 0 = not seen yet. | Auto33541, TeleOp33541 |
| [`getTips(isBlue)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTips.java#L124) | How often this hive was seen to tip. | Auto33541, TeleOp33541 |
| [`getRate(isBlue)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTips.java#L127) | Share of our balls that go in, and how sure that is: {0 to 1, +- 0 to 1}, null = it hasn't tipped twice yet. | itself |
| [`rate(rounds)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTips.java#L138) | The mean of every hit rate from 20 to 100 %, each weighed with how likely these rounds are with it. | itself |
| [`enough(n, p)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTips.java#L157) | Chance that of n balls at least TIP_BALLS go in. | itself |
| [`describe(isBlue)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTips.java#L173) | For the Driver Station. | Auto33541, TeleOp33541 |
| [`describeBefore()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTips.java#L181) | Before START: the last run, and all since the robot was switched on. | TeleOp33541 |
| [`forget()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/HiveTips.java#L187) | Tests. |  |

Also: `look`, `of`, `rateText`

### Paths

Autonomous.

#### Auto

One auto: its name, where the robot stands at INIT, and what it does from there (PathPlan's text). [control/Auto.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/Auto.java), 118 lines.

Uses: [`FieldStart`](#fieldstart), [`PathPlan`](#pathplan)  
Used by: [`Auto33541`](#auto33541), [`AutoStore`](#autostore), [`FieldView`](#fieldview), [`FieldViewWeb`](#fieldviewweb)

| Function | What it does | Called from |
|---|---|---|
| [`read(name, start, path)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/Auto.java#L61) | From texts (the page, the saved file), null: that is not an auto. | AutoStore, FieldView, FieldViewWeb |
| [`forAlliance(blue)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/Auto.java#L70) | The same auto for this alliance. | Auto33541, AutoStore, FieldView |
| [`atSpeed(percent)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/Auto.java#L73) | The same auto at this speed (percent). | Auto33541 |
| [`onlyShoot()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/Auto.java#L76) | Only the burst at the start, if it begins with one (for a robot that can't drive or doesn't know where it is), else null. | Auto33541 |
| [`score(plan)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/Auto.java#L84) | What it scores if every pollen goes in. | Auto33541, FieldView |
| [`placement()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/Auto.java#L90) | How to put the robot on the field, in words a tape measure understands. | Auto33541, FieldView |

Also: `isBlue`, `plan`, `capital`

#### AutoStore

The team's own autos and the one that is chosen, on the Robot Controller (FIRST/settings/33541_autos.txt): auto|name|x,y,degrees|path          one line each (control/PathPlan) choice|name|red|0                   the auto "33541 Auto" drives, for which alliance, START delay (s) Changed on the field web page and with the gamepad in "33541 Auto" before START, by nothing else. [tuning/AutoStore.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoStore.java), 141 lines.

Uses: [`Auto`](#auto), [`FieldStart`](#fieldstart), [`SafeFile`](#safefile)  
Used by: [`Auto33541`](#auto33541), [`FieldView`](#fieldview), [`FieldViewWeb`](#fieldviewweb)

| Function | What it does | Called from |
|---|---|---|
| [`load(again)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoStore.java#L39) | Reads the file (once; again = also if it was read before). | Auto33541, itself |
| [`write()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoStore.java#L70) | false = it couldn't be written. | itself |
| [`all()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoStore.java#L84) | The team's own, then the ready-made ones. | Auto33541, FieldView |
| [`getChosen()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoStore.java#L98) | The auto to drive, for the alliance that is chosen. | Auto33541, FieldView |
| [`getRevision()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoStore.java#L105) | Changes with every change: the page then asks for the list again. | Auto33541, FieldView |
| [`save(auto, old)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/AutoStore.java#L120) | A new one, or a new version of one of the team's own; old = its name before (null: the same). | FieldViewWeb |

Also: `file`, `seconds`, `find`, `isBlue`, `getDelay`, `choose`, `delete`

#### PathPlan

The way of an auto (control/Auto), ready to be driven (team, 22 Dec 2026 [control/PathPlan.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java), 611 lines.

Uses: [`ShotZone`](#shotzone)  
Used by: [`Auto`](#auto), [`Auto33541`](#auto33541), [`DriverHelp`](#driverhelp), [`FieldView`](#fieldview), [`FieldWalls`](#fieldwalls), [`PathEvents`](#pathevents), [`PathFollower`](#pathfollower)

| Function | What it does | Called from |
|---|---|---|
| [`PathPlan(places, speed, halts, loads, flowers)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L82) | halts  {place, 1 = shoots there, waits (s), waits for the flower arms (s)} | itself |
| [`topSpeed(dir, turnPerIn)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L141) | The robot's top speed going this way (dir = field direction - heading), turning this much per inch, at full power. | itself |
| [`stopSeconds(k)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L204) | How long it stands at stop k: the wait, and the burst (with the flywheel from rest at the start and after loading). | itself |
| [`stands(k)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L209) | ... before the burst: the wait, and the flower arms get down meanwhile. | itself |
| [`toShoot(k)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L212) | What it needs from stop k on to shoot the next burst and then drive to the end (s), without waiting to load anywhere. 0 = no burst comes. | PathEvents |
| [`loadWaits()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L222) | Waits to load, all together (s): with 4 in, or late, they are shorter. | Auto33541 |
| [`bursts()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L230) | Bursts on the way. | Auto33541 |
| [`loadsBetween(from, to)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L237) | The intake runs somewhere between these two places. | PathEvents, itself |
| [`nextShot(stop)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L242) | The first stop from this one on where it shoots (0 = the first stop), or -1. | Auto33541, PathEvents |
| [`stopPlace(k)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L247) | Where stop k is: {x, y, heading}. | Auto33541 |
| [`tips()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L261) | How often the hive tips if every pollen goes in: a cell tips at 7 balls (team | itself |
| [`play()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L278) | What happens when, for the page: {seconds, x, y, heading, 1 = flower arms down} about every inch and at the stops. | FieldView |
| [`parts()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L293) | ... and as parts {what: 0 drive, 1 load, 2 wait, 3 shoot; from (s); to (s)}. | FieldView |
| [`things()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L323) | For the page's drawing. | DriverHelp, FieldView, FieldWalls |
| [`beside(flower, i)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L339) | The flower arms are down and touch this flower from the side: it belongs between them. | itself |
| [`flowerInSwing(i, gap)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L350) | On their way they would reach a flower from here, or miss it by less than this (in). | itself |
| [`keepDown()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L361) | The flower arms go up only where they have room: until then they stay down. | itself |
| [`armsStops()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L374) | Where it stops until the flower arms are down (FLOWER_DOWN_S), as halts: the last place before they would reach the flower. | itself |
| [`sideAt(k)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L401) | ... and in a corner to the side as well, + = left: the garden's last pollen lies right in it. | itself |
| [`front(i)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L414) | How far the robot reaches forward here (the flower arms stick out when they are down). | itself |
| [`corners(i)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L416) | The robot's corners here: {x, y} front left, front right, back left, back right. | itself |
| [`atWall(i, gap)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L430) | Nearer to a wall than this (in). | itself |
| [`over(i)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L436) | Inches the robot is over the middle line, on the other alliance's side. | itself |
| [`overlap(t, i, more, gap)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L460) | The robot here (more inches bigger except at its back) is closer than gap to a box that isn't turned. | itself |
| [`isPath(text)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L475) | The text is a path (whatever its start). | Auto |
| [`parse(text, startX, startY, startH)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L478) | The path from this start (inches, radians), or null: not a path. | Auto, itself |
| [`turned(text)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L546) | The same path from the other alliance's side: half a turn around the field's middle. | Auto |
| [`atSpeed(text, percent)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L558) | The same path at this speed (percent). | Auto |
| [`add(places, px, py, mode, heading, from)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathPlan.java#L567) | One Bezier curve, its first place is there already. | itself |

Also: `limits`, `time`, `driven`, `length`, `hasIntake`, `misses`, `touches`, `armsDown`, `canSwing`, `armsStart`, `noRoom`, `pressAt`, `otherSide`, `loadingZone`, `startNote`, `at`, `spans`, `inches`, `bezier`, `wrap`

#### PathFollower

Drives a PathPlan. [control/PathFollower.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathFollower.java), 256 lines.

Uses: [`HoldSpot`](#holdspot), [`PathPlan`](#pathplan), [`TurnLoop`](#turnloop)  
Used by: [`Auto33541`](#auto33541), [`PathEvents`](#pathevents)

| Function | What it does | Called from |
|---|---|---|
| [`goOn()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathFollower.java#L65) | The burst or the wait is over: on to the next point. | PathEvents |
| [`update(dt, x, y, h, vf, vl, w, volts, pods)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathFollower.java#L83) | Once per loop. x, y, h   the robot on the field       vf, vl, w  its speed: forward, left, turning volts     the battery                  pods  which ways they count (the last inches) power {forward, left, turning left}, together at most 1 | Auto33541 |
| [`press(x, y, h, letGo)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathFollower.java#L157) | It loads at this stop (PathEvents.isPressing): power {forward, left} against what is there, and no further than PATH_PRESS_IN past the point. letGo  not now (PathEvents.isLettingGo): off a wall a little, at a flower just nothing null: nothing to push against, stand still | Auto33541 |
| [`axis(want, change, has, free, lag, friction)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathFollower.java#L167) | Power for this speed (in/s) and its change (in/s2), from the speed it has. | itself |
| [`advance(x, y)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathFollower.java#L173) | On along the path to the nearest place. | itself |
| [`slope(i, d)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathFollower.java#L201) | Change of the fastest speed per inch (1/s), from here to where it is a moment later. | itself |
| [`bend(i)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathFollower.java#L210) | How much the path bends here (rad per inch, + = left), over the next inches and not around a corner. | itself |
| [`paused()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathFollower.java#L226) | No position for a moment: the motors were off, so it speeds up again from the speed it has. | Auto33541, itself |
| [`getDone()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathFollower.java#L234) | Share of the path that is done, 0-1. | Auto33541, itself |
| [`getAt()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathFollower.java#L237) | The place in the plan it has reached. | PathEvents |
| [`getStop()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathFollower.java#L239) | The next stop, or the one it is at (0 = the first). | Auto33541, PathEvents |
| [`getOff()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathFollower.java#L241) | Inches between the robot and where it should be on the path. | Auto33541 |
| [`getTarget()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathFollower.java#L244) | Where the robot should be now: {x, y, heading}. | Auto33541 |

Also: `nextEnd`, `speedAt`, `stop`, `getState`, `plan`, `getWantedIps`, `describe`

#### PathEvents

What the intake, the supply and the shooter do along a path (team, 22 Dec 2026 [control/PathEvents.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathEvents.java), 159 lines.

Uses: [`PathFollower`](#pathfollower), [`PathPlan`](#pathplan)  
Used by: [`Auto33541`](#auto33541)

| Function | What it does | Called from |
|---|---|---|
| [`update(dt, aimed, feeding, hits, left)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathEvents.java#L55) | Without a color sensor. | Auto33541 |
| [`armsComing(stop)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathEvents.java#L130) | At this stop it stands until the flower arms are down, and they aren't yet. | itself |
| [`isArmsDown()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathEvents.java#L133) | The flower arms. | Auto33541 |
| [`isCut()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathEvents.java#L135) | The time ran out: it left a stop early to get to the end. | Auto33541 |
| [`isWaiting()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathEvents.java#L137) | It stands and waits. | itself |
| [`isPressing()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathEvents.java#L142) | It loads at a wall or a flower: push against it (PathFollower.press). | Auto33541 |
| [`isLettingGo()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathEvents.java#L144) | ... but not at this moment: no new ball came, so it lets go and pushes again. | Auto33541 |
| [`isLoading()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathEvents.java#L146) | Intake and supply on, shooter off. | Auto33541 |
| [`isSpinning()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathEvents.java#L148) | The flywheel is on. | Auto33541 |
| [`isFiring()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathEvents.java#L150) | The burst: as if the right trigger were held. | Auto33541 |
| [`describe()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/PathEvents.java#L153) | For the Driver Station, the page and the log. | Auto33541 |

### Web page

Home only.

#### FieldView

The live position for the two field views: - the web page (FieldViewWeb: http://192.168.43.1:8080/33541), HOME / PRACTICE ONLY; - the Driver Station map (mapText, in the TeleOp telemetry), the one allowed at events. [web/FieldView.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/FieldView.java), 460 lines.

Uses: [`Auto`](#auto), [`AutoStore`](#autostore), [`FieldStart`](#fieldstart), [`PathPlan`](#pathplan)  
Used by: [`Auto33541`](#auto33541), [`ComputerDrive33541`](#computerdrive33541), [`DriveAssist`](#driveassist), [`FieldViewWeb`](#fieldviewweb), [`Localizer`](#localizer), [`ShotLight`](#shotlight), [`TeleOp33541`](#teleop33541)

| Function | What it does | Called from |
|---|---|---|
| [`getStart()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/FieldView.java#L39) | Where the robot stood at INIT, null = nobody said. | ComputerDrive33541, Localizer, ShotLight, TeleOp33541 |
| [`setStart(value)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/FieldView.java#L45) | Placed on the page. | FieldViewWeb |
| [`setRobot(batteryVolts, ballsIn, sign)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/FieldView.java#L51) | For the page: battery, balls in the robot (-1: no color sensor), what the RGB light says. | Auto33541, ComputerDrive33541, TeleOp33541 |
| [`begin(name)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/FieldView.java#L98) | An OpMode started: the trail starts empty. at = where the robot stood at INIT if this OpMode knows it, null = the page's spot. | Auto33541, ComputerDrive33541, TeleOp33541 |
| [`end()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/FieldView.java#L122) | The OpMode stopped (the page then says so instead of showing an old pose as live). | Auto33541, ComputerDrive33541, TeleOp33541 |
| [`publish(hasPos, hasHdg, isSetUp, isOnField, fx, fy, fh, spd, w, st)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/FieldView.java#L136) | This loop's pose, field frame. hasPos  position known (Pinpoint + setup) hasHdg  heading known (Pinpoint gyro) | Localizer |
| [`setHold(spot, sx, sy, heading, sh)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/FieldView.java#L163) | What the holds hold this loop (field frame): the counter hit's spot, the heading hold's heading. | DriveAssist |
| [`json(clientRun, since)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/FieldView.java#L177) | The page's data: the newest pose and the trail points it has not had yet. clientRun the run the page has (-1: none) since     the trail points it has (the next one it wants) | FieldViewWeb |
| [`mapText(trailS)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/FieldView.java#L292) | The Driver Station map (legal at events: it is Driver Station telemetry): the 144 x 144 in field as 24 x 12 characters (6 in x 12 in each; a 2 ft tile = 4 x 2, drawn as a checkerboard), the robot as an arrow the way it faces, its trail of the last trailS seconds, the counter hit's spot. | TeleOp33541 |
| [`autosJson()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/FieldView.java#L364) | The field and the robot as the code knows them, the list of autos (for the alliance that is chosen) and the choice. | FieldViewWeb |
| [`planJson(start, path)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/FieldView.java#L396) | What the robot makes of an auto (the page asks while it is drawn), null: not an auto. | FieldViewWeb |

Also: `setShot`, `col`, `row`, `inside`, `arrowFor`, `spot`, `finite`, `num`, `rows`, `str`

#### FieldViewWeb

The field web page, on the Control Hub's OWN web server (the one that serves its "Manage" page on port 8080: nothing new is installed, no new port is opened): http://192.168.43.1:8080/33541        the page (assets/fieldview33541.html) http://192.168.43.1:8080/33541/pose   its live data (FieldView.json), asked ~20 times a second .../33541/autos, /33541/plan          the list of autos, and what the robot makes of one while it is drawn .../33541/drive                       driving from the page (WebDrive) It saves on the hub: the autos and which one is chosen (tuning/AutoStore), and where the robot stands at INIT for TeleOp (/start). [web/FieldViewWeb.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/FieldViewWeb.java), 175 lines.

Uses: [`Auto`](#auto), [`AutoStore`](#autostore), [`FieldStart`](#fieldstart), [`FieldView`](#fieldview), [`WebDrive`](#webdrive)  

| Function | What it does | Called from |
|---|---|---|
| [`put(key, value)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/FieldViewWeb.java#L45) | null = remove; false = it couldn't be written. | itself |
| [`change(ask)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/FieldViewWeb.java#L105) | One change to the autos: op = save, delete or choose. | itself |
| [`forgetPage()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/FieldViewWeb.java#L143) | For the PC preview: read the page again. |  |
| [`param(q, name, def)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/FieldViewWeb.java#L160) | A whole-number query parameter ("run=3&since=120"), or def. | itself |

Also: `open`, `get`, `attachWebServer`, `begin`, `serve`, `answer`, `data`, `saveStart`, `servePage`

#### WebDrive

Driving from a computer: the mailbox between the page's Drive tab (the web server's threads, FieldViewWeb "/drive") and the OpMode "33541 [web/WebDrive.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/WebDrive.java), 199 lines.

Used by: [`ComputerDrive33541`](#computerdrive33541), [`FieldViewWeb`](#fieldviewweb)

| Function | What it does | Called from |
|---|---|---|
| [`toRobot(heading)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/WebDrive.java#L52) | {forward, right} as the robot sees it. | ComputerDrive33541 |
| [`open()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/WebDrive.java#L74) | At START. | ComputerDrive33541 |
| [`read(now)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/WebDrive.java#L90) | Every loop: what to drive, or null = nobody drives, no power on the wheels. | ComputerDrive33541 |
| [`padDrives(now)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/WebDrive.java#L97) | Gamepad 1 drives: the computer has to let go before its turn comes again. | ComputerDrive33541 |
| [`stop(by)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/WebDrive.java#L103) | Whoever drives from a computer is out until the PIN is given again. | ComputerDrive33541 |
| [`describe(now)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/WebDrive.java#L106) | For the Driver Station. | ComputerDrive33541 |
| [`ask(op, givenPin, givenKey, ask, now)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/WebDrive.java#L119) | One question from the page, answered in JSON: {"now": the robot's clock, "open": the OpMode runs, "key": yours (null: you don't drive), "state", "say"}. op: join (with the PIN), drive (with the key), stop (anybody). | FieldViewWeb |
| [`join(given, now)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/WebDrive.java#L145) | "" = this computer drives now, else why not. | itself |
| [`check(now)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/WebDrive.java#L174) | Too long without a command. | itself |
| [`number(ask, name)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/web/WebDrive.java#L188) | NaN: not there, or not a number. | itself |

Also: `Sticks`, `isStill`, `now`, `close`, `take`, `leave`

### Checks and calibration

Pit Check, Auto Calibrate, setup.

#### PitCheck

Goes through the steps of the Pit Check, one at a time (opmodes/PitCheck33541).  - Something moves only while `hold` is held, and only after it was let go since the step before: holding on never starts the next one. - A step the robot can judge by itself passes or fails by itself, and after a PASS the next one comes up. [pit/PitCheck.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitCheck.java), 171 lines.

Uses: [`PitStep`](#pitstep)  
Used by: [`PitCheck33541`](#pitcheck33541)

| Function | What it does | Called from |
|---|---|---|
| [`update(t, hold, yes, no, next, back, again)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitCheck.java#L31) | Every loop after START, with the buttons as they are now and the time (s). | PitCheck33541 |
| [`stop()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitCheck.java#L111) | Everything off: let go, another step, or the OpMode ends. | PitCheck33541, itself |
| [`getStep()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitCheck.java#L117) | The step on the screen, or null: all done, the result is up. | PitCheck33541, itself |
| [`isAsking()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitCheck.java#L124) | It waits for a person's yes or no. | itself |
| [`getPrompt()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitCheck.java#L130) | What to do now. | PitCheck33541 |
| [`getResult()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitCheck.java#L153) | The whole check in one line. | PitCheck33541 |
| [`toCsv()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitCheck.java#L163) | One line per step, for the file. | PitCheck33541 |

Also: `move`, `begin`, `go`, `getNumber`, `getSteps`, `isRunning`, `isDone`, `count`, `firstNotPassed`, `cell`

#### PitStep

One thing the Pit Check looks at. [pit/PitStep.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitStep.java), 71 lines.

Uses: [`PitCheck33541`](#pitcheck33541), [`PitSteps`](#pitsteps)  
Used by: [`PitCheck`](#pitcheck), [`PitCheck33541`](#pitcheck33541), [`PitSteps`](#pitsteps)

| Function | What it does | Called from |
|---|---|---|
| [`begin(t)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitStep.java#L38) | The button went down; or, for one that moves nothing, it came up on the screen. | PitCheck |
| [`run(t)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitStep.java#L44) | Every loop after begin(), for one that moves only while the button is held. it has measured enough: it stops, also when the button is still held | PitCheck |
| [`end()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitStep.java#L47) | Let go, done, or another step: everything off. | PitCheck |
| [`hint()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitStep.java#L50) | Why a person may have said no, from what was measured; "" = no idea. | PitCheck |
| [`show(measured)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitStep.java#L56) | What it reads right now. | PitSteps |
| [`toString()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitStep.java#L69) | For the list on the Driver Station and in the file. | PitCheck33541 |

Also: `Mark`, `pass`, `fail`, `skip`, `set`, `getMark`, `getMeasured`

#### PitSteps

The steps of the Pit Check, and what is good enough for each (PIT_* in RobotConstants). [pit/PitSteps.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitSteps.java), 353 lines.

Uses: [`BallCounter`](#ballcounter), [`PitCheck33541`](#pitcheck33541), [`PitStep`](#pitstep)  
Used by: [`PitCheck33541`](#pitcheck33541), [`PitStep`](#pitstep)

| Function | What it does | Called from |
|---|---|---|
| [`missing(name, config, optional)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitSteps.java#L22) | A step whose part is missing in the configuration, or that this robot doesn't have. | PitCheck33541 |
| [`names(missing, all)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitSteps.java#L50) | Are all names in the robot configuration that is active now? | PitCheck33541 |
| [`follow(now, value)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitSteps.java#L108) | The first value as it is, then smoothly: one bad reading doesn't decide. | itself |
| [`getAmps()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitSteps.java#L121) | Mean of both ways, NaN = not measured. | itself |
| [`compare(wheels)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitSteps.java#L127) | What stands out between the wheels, "" = nothing or not all measured. | PitCheck33541 |
| [`spin(rpm)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitSteps.java#L143) | Every loop: at this speed, or 0 = off. | itself |
| [`getDrop()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitSteps.java#L187) | NaN = it never started. | itself |
| [`batteryLoad(shooter)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitSteps.java#L191) | How far the battery dropped while the flywheel started: a tired battery or a loose plug drops further. | PitCheck33541 |
| [`servo(name, task, eyes, go)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitSteps.java#L204) | A servo that goes there while the button is held, and back. | PitCheck33541 |
| [`light(color)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitSteps.java#L216) | The light, a second for each color. | PitCheck33541 |
| [`getReadings()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitSteps.java#L232) | How many readings it has given so far. | itself |
| [`getReading()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitSteps.java#L234) | Reflection, red, green, blue. | itself |
| [`reset()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitSteps.java#L262) | Position to 0 and the gyro calibrates: the robot must stand still. | itself |
| [`read()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitSteps.java#L264) | Reads it once. it answered | itself |
| [`getStatus()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitSteps.java#L266) | "READY", or what is wrong. | itself |
| [`getX()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitSteps.java#L268) | Inches and radians since the reset. | itself |
| [`gyro(odo, setUp, checked)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitSteps.java#L274) | setUp the Odometry Setup is saved    checked ... and it knows which way the pods count | PitCheck33541 |
| [`pod(name, way, wayBack, sideways, odo)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitSteps.java#L301) | One pod: the robot is pushed there and back, or its wheel rolled with a finger. way "forward" or "left", what comes first | PitCheck33541 |
| [`camera(status)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pit/PitSteps.java#L336) | status {chip temperature (C), pictures per second, tags seen} from the camera itself, null = no answer (yet) | PitCheck33541 |

Also: `say`, `begin`, `run`, `battery`, `Turn`, `values`, `end`, `hint`, `getRpm`, `getPower`, `SpinUp`, `getRest`, `colorSensor`, `getY`, `getHeading`

#### Calibration

Goes through everything Auto Calibrate measures (opmodes/AutoCalibrate33541), then shows before and now.  - While the trigger is held it goes on by itself, also from one part to the next. [calib/Calibration.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/Calibration.java), 285 lines.

Uses: [`CalibrationStore`](#calibrationstore), [`DriveCalibration`](#drivecalibration), [`Finding`](#finding), [`FlywheelCalibration`](#flywheelcalibration), [`HandParts`](#handparts), [`Item`](#item), [`Part`](#part), [`SupplyTiming`](#supplytiming)  
Used by: [`AutoCalibrate33541`](#autocalibrate33541)

| Function | What it does | Called from |
|---|---|---|
| [`update(t, hold, ok, skip, up, right)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/Calibration.java#L89) | Every loop. hold = the trigger; the others only when they were just pressed. | AutoCalibrate33541 |
| [`stop(t)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/Calibration.java#L119) | Everything off, e.g. the OpMode ends. | AutoCalibrate33541 |
| [`getPart()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/Calibration.java#L122) | The part on now, or null: the result is up. | AutoCalibrate33541, itself |
| [`getFindings()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/Calibration.java#L131) | null = not measured yet. | AutoCalibrate33541 |
| [`isAsking()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/Calibration.java#L135) | A person must say if the first turn was to the left. | AutoCalibrate33541 |
| [`toggle()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/Calibration.java#L140) | Leaves this line out, or takes it again. | AutoCalibrate33541 |
| [`answer(left)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/Calibration.java#L147) | "Was the first turn to the left?" Motors and gyro mirrored would look right to the robot. | AutoCalibrate33541 |
| [`setScalarNow(scalar)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/Calibration.java#L249) | The scale the Pinpoint has now: every one has its own from goBILDA. | AutoCalibrate33541 |
| [`size()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/Calibration.java#L255) | The turning point (what the pods follow) is not exactly in the middle, so its distance to the back is not known; but the width is: both sides together. | itself |
| [`toCsv()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/Calibration.java#L276) | For the file: every part, every number before and now. | AutoCalibrate33541 |

Also: `jog`, `getParts`, `getNumber`, `isRunning`, `getMissing`, `getCursor`, `getMessage`, `moveCursor`, `hasOdometry`, `canSave`, `save`, `undo`, `find`, `cell`

#### Part

One thing Auto Calibrate measures. [calib/Part.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/Part.java), 60 lines.

Uses: [`AutoCalibrate33541`](#autocalibrate33541), [`DriveCalibration`](#drivecalibration), [`FlywheelCalibration`](#flywheelcalibration), [`HandParts`](#handparts), [`SupplyTiming`](#supplytiming)  
Used by: [`AutoCalibrate33541`](#autocalibrate33541), [`Calibration`](#calibration), [`DriveCalibration`](#drivecalibration), [`FlywheelCalibration`](#flywheelcalibration), [`HandParts`](#handparts), [`SupplyTiming`](#supplytiming)

| Function | What it does | Called from |
|---|---|---|
| [`run(t)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/Part.java#L32) | Every loop while the trigger is held. it is over (measured, or failed) | Calibration |
| [`rest(t)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/Part.java#L35) | Every loop while the trigger is not held: everything off. | Calibration |
| [`dial(up, right)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/Part.java#L38) | The dpad was pressed: up (+1) / down (-1), right (+1) / left (-1). | Calibration |
| [`accept()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/Part.java#L41) | A was pressed: what is on the screen is right. it is over | Calibration |
| [`show(says)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/Part.java#L46) | What it does or reads right now. | DriveCalibration, FlywheelCalibration, HandParts, SupplyTiming |

Also: `State`, `done`, `fail`, `set`, `isAlone`, `getState`, `getSays`, `say`

#### Item

A number that was set by hand and "33541 [calib/Item.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/Item.java), 82 lines.

Used by: [`Calibration`](#calibration), [`CalibrationStore`](#calibrationstore), [`Finding`](#finding), [`HandParts`](#handparts)

| Function | What it does | Called from |
|---|---|---|
| [`say(v)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/Item.java#L71) | "12.3 mm" | CalibrationStore, Finding |

Also: `get`, `set`, `isBelievable`, `of`

#### Finding

One line of the result: numbers that belong together, before and now. [calib/Finding.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/Finding.java), 50 lines.

Uses: [`Item`](#item)  
Used by: [`AutoCalibrate33541`](#autocalibrate33541), [`Calibration`](#calibration)

| Function | What it does | Called from |
|---|---|---|
| [`offer(different)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/Finding.java#L24) | Offered if it is really different, and all its numbers can be right. | Calibration |
| [`toString()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/Finding.java#L38) | "Pod scale | Calibration |

Also: `put`, `isTaken`

#### DriveCalibration

The robot measures its odometry by itself: it starts with its back flat on a wall of the field, and that wall is all it needs.  still                   how fast the gyro drifts out, turn left, back    CAL_TURNS whole turns, then flat on the wall again: it really turned exactly that many, so what the gyro says out, turn right, back   more or less is its scale (drift cancels between left and right). [calib/DriveCalibration.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/DriveCalibration.java), 429 lines.

Uses: [`AutoCalibrate33541`](#autocalibrate33541), [`Part`](#part), [`TurnLoop`](#turnloop)  
Used by: [`Calibration`](#calibration), [`HandParts`](#handparts), [`Part`](#part)

| Function | What it does | Called from |
|---|---|---|
| [`read()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/DriveCalibration.java#L30) | Reads the Pinpoint. it answered | itself |
| [`getForwardCount()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/DriveCalibration.java#L32) | The pods' raw counts. | itself |
| [`getHeading()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/DriveCalibration.java#L35) | The gyro: rad, + = left, not wrapped; and rad/s. | itself |
| [`drive(forward, right, clockwise)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/DriveCalibration.java#L38) | + = forward, right, clockwise. | itself |
| [`forTape(floor)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/DriveCalibration.java#L111) | Only out from the wall, in a straight line: for the tape measure. | HandParts |
| [`speed(sideways)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/DriveCalibration.java#L179) | How fast the pod in the driving direction rolls now (in/s), without what turning rolls it. | itself |
| [`moved(sideways)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/DriveCalibration.java#L188) | How far that pod rolled in this leg (in). | itself |
| [`addSpun()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/DriveCalibration.java#L239) | What was turned since mark(): without the time nobody held the trigger, the robot may be pushed then. | itself |
| [`move(ips, sideways, straight)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/DriveCalibration.java#L335) | Drives straight out from the wall (+) or to it (-), keeps the heading and stays on its line. | itself |
| [`whole(k)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/DriveCalibration.java#L394) | Flat on the wall again after whole turns: k = 1 after the left ones, 2 after the right ones. | itself |
| [`gap()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/DriveCalibration.java#L411) | Out from the wall, whole turns, and back to it: with both pods known now, how far off is that (in, one way out and back)? | itself |

Also: `getSidewaysCount`, `getTurnRate`, `Leg`, `getProgress`, `rest`, `run`, `away`, `along`, `leg`, `finish`, `begin`, `mark`, `next`, `stop`, `press`, `still`, `out`, `touch`, `turn`, `isSide`, `clip`, `finished`

#### FlywheelCalibration

The flywheel without pollen: steps of power, like the "Shooter Test". [calib/FlywheelCalibration.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/FlywheelCalibration.java), 123 lines.

Uses: [`AutoCalibrate33541`](#autocalibrate33541), [`FlywheelModel`](#flywheelmodel), [`Part`](#part), [`ShooterCalibrator`](#shootercalibrator), [`ShooterLog`](#shooterlog)  
Used by: [`Calibration`](#calibration), [`Part`](#part)

| Function | What it does | Called from |
|---|---|---|
| [`isNews()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/FlywheelCalibration.java#L118) | The robot's model now and the new one: worth changing? | Calibration |

Also: `power`, `getRpm`, `getVolts`, `rest`, `run`, `slowing`, `finish`

#### SupplyTiming

How far the supply must run up to each pollen (POLLEN_TRAVEL_S), from the shooter logs that are still on the robot: the last bursts with all 4 pollen. [calib/SupplyTiming.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/SupplyTiming.java), 144 lines.

Uses: [`FeedMotor`](#feedmotor), [`Part`](#part)  
Used by: [`Calibration`](#calibration), [`Part`](#part)

| Function | What it does | Called from |
|---|---|---|
| [`fromLogs(dir)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/SupplyTiming.java#L71) | The newest logs first, until there are enough bursts. | itself |
| [`fromLog(in)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/SupplyTiming.java#L88) | One log: for every burst with all 4 pollen, what the line moved up to each. | itself |

Also: `run`, `middle`, `at`

#### HandParts

What the robot can't measure alone: one number from a tape measure, a ball held in front of a sensor, a servo looked at. [calib/HandParts.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/HandParts.java), 163 lines.

Uses: [`AutoCalibrate33541`](#autocalibrate33541), [`BallCounter`](#ballcounter), [`DriveCalibration`](#drivecalibration), [`Item`](#item), [`Part`](#part)  
Used by: [`Calibration`](#calibration), [`Part`](#part)

| Function | What it does | Called from |
|---|---|---|
| [`Tape(floor, gyroOk)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/HandParts.java#L50) | gyroOk: the gyro counts the way the motors turn, so it may keep the heading. | Calibration |
| [`ticks()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/HandParts.java#L86) | Counts per mm. | Calibration |

Also: `Dial`, `dial`, `tell`, `run`, `rest`, `accept`, `Jog`, `getReadings`, `getReading`, `Ball`

#### OdometryCalibration

The measuring in "33541 Odometry Setup" (22 Dec 2026): the drive motors move the robot, the driver only holds a button. [tuning/OdometryCalibration.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/OdometryCalibration.java), 251 lines.

Uses: [`DriveAssist`](#driveassist)  
Used by: [`OdometrySetup33541`](#odometrysetup33541)

| Function | What it does | Called from |
|---|---|---|
| [`isUnclear()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/OdometryCalibration.java#L62) | The last drive didn't show which way the pod counts: again (hold A), or useAsIs(). | OdometrySetup33541 |
| [`useAsIs()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/OdometryCalibration.java#L65) | Take the unclear drive as it is. | OdometrySetup33541 |
| [`getProgress()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/OdometryCalibration.java#L74) | 0-1: how much of this movement is done. | OdometrySetup33541 |
| [`update(t, x, y, h, omega, hold, yes, no, stickF, stickS, stickT)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/OdometryCalibration.java#L82) | Once per loop. x, y      the pods' raw counts      h, omega  the Pinpoint's angle and turn rate (rad, + = left) hold      the go button is down     yes, no   pressed just now | OdometrySetup33541 |
| [`finish(x, y, h)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/OdometryCalibration.java#L185) | The robot stands after a movement: what did the pods count? | itself |
| [`confirmed()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/OdometryCalibration.java#L233) | The driver saw it go the way it was told. | itself |

Also: `getStep`, `mark`, `go`, `fail`

#### ShooterCalibrator

Calibrates the shooter from a ShooterLog CSV (normally the latest one). [tuning/ShooterCalibrator.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShooterCalibrator.java), 317 lines.

Uses: [`AutoAdjust`](#autoadjust), [`FlywheelModel`](#flywheelmodel), [`PollenDetector`](#pollendetector), [`ShooterGainStore`](#shootergainstore)  
Used by: [`FlywheelCalibration`](#flywheelcalibration), [`ShooterCalibrate33541`](#shootercalibrate33541), [`ShooterTest33541`](#shootertest33541)

| Function | What it does | Called from |
|---|---|---|
| [`solve3(a, b)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShooterCalibrator.java#L187) | Gaussian elimination with partial pivoting. | itself |
| [`burstStats(rows, r)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShooterCalibrator.java#L214) | Finds the pollen again with PollenDetector and the model just fitted, instead of trusting the hits written in the log (older code counted wrong ones). | itself |
| [`apply(r)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShooterCalibrator.java#L299) | Puts the calibration into RobotConstants and saves it. | ShooterCalibrate33541, ShooterTest33541 |

Also: `calibrate`, `fitModel`, `solveWith`, `dot`, `median`, `describe`

### Logs and saved files

On the Control Hub.

#### ShooterLog

CSV log of every shooter loop (and every gamepad 2 report), for the calibration (ShooterCalibrator) and to look at bursts on a PC. [tuning/ShooterLog.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShooterLog.java), 205 lines.

Uses: [`CsvLine`](#csvline)  
Used by: [`Auto33541`](#auto33541), [`FlywheelCalibration`](#flywheelcalibration), [`ShooterCalibrate33541`](#shootercalibrate33541), [`ShooterTest33541`](#shootertest33541), [`TeleOp33541`](#teleop33541)

| Function | What it does | Called from |
|---|---|---|
| [`setDrive(forward, right, turn)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShooterLog.java#L64) | Drive power sent (-1 to 1; + = forward, right, clockwise) (22 Dec 2026), before log(). | Auto33541, TeleOp33541 |
| [`setSpeeds(speeds)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShooterLog.java#L73) | Localizer.getSpeeds() (22 Dec 2026), before log(): are the Pinpoint's own speeds as good as the counted ones? | Auto33541, TeleOp33541 |
| [`setFixes(fixes)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShooterLog.java#L78) | Localizer.getFixes() (22 Dec 2026), before log(): how much of x and y the pods didn't count (in, odometry frame). | Auto33541, TeleOp33541 |
| [`setCamera(camera)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShooterLog.java#L83) | Localizer.getCamera() (23 Dec 2026), before log(). | Auto33541, TeleOp33541 |
| [`setMatch(gateOpen, cell, fieldPose, light)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShooterLog.java#L91) | The gate, the hive cell it aims at, the place on the field {x, y (in), heading (rad)} (null = not known) and the light (24 Dec 2026), before log(). | Auto33541, TeleOp33541 |
| [`setHive(up, tips)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShooterLog.java#L101) | Our hive (HiveTips, 26 Dec 2026), before log(): the cell that is up and how often it tipped. | Auto33541, TeleOp33541 |
| [`setBalls(reading, balls)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShooterLog.java#L110) | BallSensor.getReading() (null = not reading: 0s) and how many balls are in the robot (22 Dec 2026), before log(). | Auto33541, TeleOp33541 |
| [`setSupply(rpm, power, intakePower)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShooterLog.java#L116) | Supply motor speed and power (22 Dec 2026), and the intake's power (23 Dec), before log(). | Auto33541, TeleOp33541 |
| [`latest(dir)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShooterLog.java#L189) | Newest 33541_shooter_*.csv in dir, or null. | ShooterCalibrate33541 |

Also: `setExtra`, `log`, `close`, `isOk`, `getFile`, `getLines`

#### PollenLog

PER-POLLEN SPEED LOG: one row per pollen of every burst, and one row per pollen of every gamepad 2 report. [tuning/PollenLog.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/PollenLog.java), 100 lines.

Used by: [`Auto33541`](#auto33541), [`BurstController`](#burstcontroller), [`ShooterTest33541`](#shootertest33541), [`TeleOp33541`](#teleop33541)

Functions: `pollen`, `report`, `undo`, `write`, `close`, `getFile`

#### PathLog

CSV log of a driven path (33541 Auto), every loop: /sdcard/FIRST/data/33541_path_<time>.csv. [tuning/PathLog.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/PathLog.java), 59 lines.

Uses: [`CsvLine`](#csvline)  
Used by: [`Auto33541`](#auto33541)

Functions: `log`, `close`

#### CsvLine

Puts one line of a log together without String.format, which is slow on the Control Hub [tuning/CsvLine.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/CsvLine.java), 53 lines.

Used by: [`PathLog`](#pathlog), [`ShooterLog`](#shooterlog)

| Function | What it does | Called from |
|---|---|---|
| [`add(value, decimals)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/CsvLine.java#L21) | decimals 0 to 4 | PathLog, ShooterLog |

Also: `clear`, `comma`, `toString`

#### OdometryStore

Saved odometry setup on the Robot Controller (FIRST/settings/33541_odometry.txt): which way the two pods on the goBILDA Pinpoint count and where they sit, how many counts a mm is and the gyro's scale. [tuning/OdometryStore.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/OdometryStore.java), 100 lines.

Uses: [`SafeFile`](#safefile)  
Used by: [`AutoCalibrate33541`](#autocalibrate33541), [`CalibrationStore`](#calibrationstore), [`Localizer`](#localizer), [`OdometrySetup33541`](#odometrysetup33541), [`PitCheck33541`](#pitcheck33541)

| Function | What it does | Called from |
|---|---|---|
| [`load()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/OdometryStore.java#L43) | Loads the saved setup into RobotConstants. | AutoCalibrate33541, CalibrationStore, Localizer, OdometrySetup33541, PitCheck33541 |
| [`save()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/OdometryStore.java#L83) | The pods were measured. | CalibrationStore, OdometrySetup33541 |

Also: `file`

#### SafeFile

The robot's own settings files (FIRST/settings/33541_*.txt), never half written. [tuning/SafeFile.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/SafeFile.java), 59 lines.

Used by: [`AutoAdjust`](#autoadjust), [`AutoStore`](#autostore), [`CalibrationStore`](#calibrationstore), [`CameraStore`](#camerastore), [`DistanceSpeed`](#distancespeed), [`DrivingSpeed`](#drivingspeed), [`OdometryStore`](#odometrystore), [`ShooterGainStore`](#shootergainstore), [`ShotWindow`](#shotwindow)

| Function | What it does | Called from |
|---|---|---|
| [`settings(name)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/SafeFile.java#L29) | One of the settings files. | AutoAdjust, AutoStore, CalibrationStore, CameraStore, DistanceSpeed, DrivingSpeed … |
| [`write(file, text)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/SafeFile.java#L32) | The file is this text from now on, or, if that fails, what it was before. | AutoAdjust, AutoStore, CalibrationStore, CameraStore, DistanceSpeed, DrivingSpeed … |
| [`read(file)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/SafeFile.java#L50) | Its text. | AutoAdjust, CalibrationStore, CameraStore, DistanceSpeed, DrivingSpeed, OdometryStore … |

#### ShooterGainStore

Saved shooter settings on the Robot Controller (FIRST/settings/33541_shooter_pidf.txt): flywheel model, PIDF gains, A / Y speeds, start boost, burst gap and the per-pollen trims. [tuning/ShooterGainStore.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShooterGainStore.java), 91 lines.

Uses: [`SafeFile`](#safefile)  
Used by: [`BurstController`](#burstcontroller), [`CalibrationStore`](#calibrationstore), [`Shooter`](#shooter), [`ShooterCalibrate33541`](#shootercalibrate33541), [`ShooterCalibrator`](#shootercalibrator), [`TeleOp33541`](#teleop33541)

| Function | What it does | Called from |
|---|---|---|
| [`load()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/ShooterGainStore.java#L30) | Loads saved values into RobotConstants. | CalibrationStore, Shooter, ShooterCalibrate33541, TeleOp33541 |

Also: `file`, `save`

#### CameraStore

The camera's own error, as learned with the robot's back on the wall at INIT (FieldFix), on the Robot Controller [tuning/CameraStore.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/CameraStore.java), 69 lines.

Uses: [`FieldFix`](#fieldfix), [`SafeFile`](#safefile)  
Used by: [`Localizer`](#localizer)

| Function | What it does | Called from |
|---|---|---|
| [`saveLearned()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/CameraStore.java#L34) | Saves what was learned since the last call, if anything was. | Localizer |
| [`read(text)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tuning/CameraStore.java#L49) | All three numbers, and possible ones, or none of them. | itself |

Also: `file`, `load`, `text`

#### CalibrationStore

What "33541 [calib/CalibrationStore.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/CalibrationStore.java), 207 lines.

Uses: [`AutoAdjust`](#autoadjust), [`FlywheelModel`](#flywheelmodel), [`Item`](#item), [`OdometryStore`](#odometrystore), [`SafeFile`](#safefile), [`ShooterGainStore`](#shootergainstore)  
Used by: [`AutoCalibrate33541`](#autocalibrate33541), [`Calibration`](#calibration), [`ColorSensorTest33541`](#colorsensortest33541), [`ComputerDrive33541`](#computerdrive33541), [`OdometrySetup33541`](#odometrysetup33541), [`PitCheck33541`](#pitcheck33541), [`Robot`](#robot)

| Function | What it does | Called from |
|---|---|---|
| [`load()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/CalibrationStore.java#L43) | At INIT, before any part of the robot is made: the measured numbers, else those of RobotConstants.java. | AutoCalibrate33541, ColorSensorTest33541, ComputerDrive33541, OdometrySetup33541, PitCheck33541, Robot … |
| [`save(chosen, directionsSure)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/CalibrationStore.java#L74) | Uses these numbers from now on and saves them. what happened, for the Driver Station | Calibration |
| [`now(items)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/CalibrationStore.java#L99) | What these numbers are now, one a line. | itself |
| [`keep(items, setUp)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/CalibrationStore.java#L113) | Writes the files these numbers live in. | itself |
| [`undo()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/CalibrationStore.java#L140) | The numbers the last save() changed back to before it; a second time: the calibration's again. | Calibration |
| [`read(name)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/CalibrationStore.java#L193) | "" = there is none. | itself |
| [`describe()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/calib/CalibrationStore.java#L200) | For the Driver Station: numbers of RobotConstants.java that a calibration replaces, and those changed there since. | AutoCalibrate33541 |

Also: `file`, `has`, `canUndo`, `write`

### Shared by all

The robot and its numbers.

#### Robot

FTC 33541 robot: mecanum drive + intake + supply + PIDF flywheel shooter + localization. [Robot.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java), 181 lines.

Uses: [`BallGate`](#ballgate), [`BallSensor`](#ballsensor), [`BatteryWatch`](#batterywatch), [`CalibrationStore`](#calibrationstore), [`Drivetrain`](#drivetrain), [`FeedMotor`](#feedmotor), [`Flowers`](#flowers), [`Intake`](#intake), [`Localizer`](#localizer), [`Shooter`](#shooter), [`ShotLight`](#shotlight), [`StatusLight`](#statuslight), [`Supply`](#supply)  
Used by: [`Auto33541`](#auto33541), [`FeedControl`](#feedcontrol), [`ShooterTest33541`](#shootertest33541), [`TeleOp33541`](#teleop33541)

| Function | What it does | Called from |
|---|---|---|
| [`look()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java#L88) | Between INIT and START: reads the position and the battery (once a second), moves nothing. | Auto33541, TeleOp33541 |
| [`update()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java#L103) | Call exactly once at the top of every loop. | Auto33541, ShooterTest33541, TeleOp33541 |
| [`showLight(atSpeed)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java#L142) | Every loop, after shotLight.update(): the light's color for what matters most now. atSpeed: the flywheel is ready, or a burst runs. | Auto33541, TeleOp33541 |
| [`hasWrongNectar()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java#L148) | The opponent's nectar is in the robot (G408). | TeleOp33541, itself |
| [`getVoltage()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java#L163) | Battery volts this loop (last reading, corrected for current changes since). | Auto33541, FeedControl, ShooterTest33541, TeleOp33541 |
| [`isBatteryLow()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java#L168) | Nearly empty (BatteryWatch), and what it gives at rest (V, NaN = not seen yet). | TeleOp33541 |
| [`getVoltageRead()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java#L172) | The last real battery reading. | Auto33541, TeleOp33541 |
| [`getKnownAmps()`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java#L177) | Battery current the robot can see: drive (from odometry) + flywheel, A. | Auto33541, TeleOp33541 |

Also: `stopAll`, `getRestVoltage`

#### RobotConstants

FTC 33541 - every hardware name and tuning number lives here. [RobotConstants.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/RobotConstants.java), 1096 lines.


### Old Shooter Bot

Switched off since 23 Dec 2026: not on the Driver Station.

#### ShooterBot33541

Team 33541 shooter bot. [ShooterBot33541.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ShooterBot33541.java), 88 lines.

Uses: [`BallServos`](#ballservos), [`BotShooter`](#botshooter), [`DriverControls`](#drivercontrols), [`Feeder`](#feeder), [`MecanumDrive`](#mecanumdrive)  

Functions: `runOpMode`, `stopMotors`

#### DriverControls

Keep the button edges and motor commands for a loop on the same gamepad snapshot. [DriverControls.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/DriverControls.java), 59 lines.

Used by: [`HardwareCheck33541`](#hardwarecheck33541), [`ShooterBot33541`](#shooterbot33541)

Functions: `read`, `stick`, `forward`, `strafe`, `turn`, `feed`, `reverse`, `neutral`, `stopped`, `report`

#### MecanumDrive

Team 33541 mecanum drivetrain. [subsystems/MecanumDrive.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/MecanumDrive.java), 99 lines.

Used by: [`HardwareCheck33541`](#hardwarecheck33541), [`ShooterBot33541`](#shooterbot33541)

| Function | What it does | Called from |
|---|---|---|
| [`drive(forward, strafe, turn)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/MecanumDrive.java#L66) | Robot-centric mecanum drive.  forward +1 = full speed forward, -1 = full speed backward strafe  +1 = full speed right,   -1 = full speed left turn    +1 = turn clockwise,     -1 = turn counter-clockwise | ShooterBot33541 |

Also: `direction`, `setPowers`, `report`, `stop`

#### Feeder

The intake and supply always move together. [subsystems/Feeder.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Feeder.java), 50 lines.

Used by: [`ShooterBot33541`](#shooterbot33541)

Functions: `requestedPower`, `update`, `stop`, `report`

#### ShooterControl

Flywheel setpoint and readiness. [subsystems/ShooterControl.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShooterControl.java), 75 lines.

Used by: [`BotShooter`](#botshooter)

Functions: `toTicksPerSecond`, `toRpm`, `adjustTarget`, `toggle`, `stop`, `sample`, `resetReadiness`, `isEnabled`, `isReady`, `targetRpm`

#### BotShooter

Owns the Shooter Bot's velocity-controlled flywheel and its encoder. [subsystems/BotShooter.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BotShooter.java), 64 lines.

Uses: [`ShooterControl`](#shootercontrol)  
Used by: [`HardwareCheck33541`](#hardwarecheck33541), [`ShooterBot33541`](#shooterbot33541)

Functions: `adjustTarget`, `toggle`, `isReady`, `update`, `stop`, `encoderTicks`, `showProfile`, `report`

#### BallServos

Blocker and mirrored flower servos. [subsystems/BallServos.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallServos.java), 53 lines.

Used by: [`ShooterBot33541`](#shooterbot33541)

| Function | What it does | Called from |
|---|---|---|
| [`update(toggleBlocker, toggleFlowers)`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BallServos.java#L30) | First call after START sends the initial positions, then only write on a change. | ShooterBot33541 |

Also: `report`
