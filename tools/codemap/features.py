"""
What the robot can do, and through which functions it goes. Written by hand; codemap.py stops if a function is gone, or if the program
named first (default: TeleOp33541) doesn't get there any more.
(name, how to use it, what it does, [functions in order], program)
"""
TELEOP, AUTO = 'TeleOp33541', 'Auto33541'

FEATURES = [
    ('Drive', [
        ('Field-centric driving', 'GP1 left stick moves, right stick turns. Dpad left: on / off. Back: forward is here',
         'Up on the stick is away from the driver, whichever way the robot faces.',
         ['DriveAssist.drive', 'Localizer.getDriverHeading', 'Drivetrain.driveRobotCentric', 'Drivetrain.send'], TELEOP),
        ('Heading hold', 'By itself, with the right stick released', 'The robot keeps the heading it had. It steers its turning speed, so it does not wobble.',
         ['DriveAssist.drive', 'Localizer.getOmega', 'TurnLoop.power'], TELEOP),
        ('Counter hit', 'By itself, with both sticks released. GP1 dpad right: on / off', 'Pushed away while it stands, it drives back to its spot.',
         ['DriveAssist.drive', 'HoldSpot.update', 'PodCount.getX', 'HoldSpot.power', 'Drivetrain.driveRobotCentric'], TELEOP),
        ('Pin guard', 'By itself', 'It lets go within about 1 s when it would press on a robot that stays there (rule G421). Pushed by others, it holds on.',
         ['DriveAssist.drive', 'DriveAssist.pinGuard', 'DriveAssist.fightOn'], TELEOP),
        ('Auto aim', 'GP1 right bumper: on / off. The right stick takes over', 'It turns to the hive cell of its half and stays on it while the left stick drives. It aims ahead only while the trigger is held.',
         ['ShotLight.followRobot', 'ShotLight.aim', 'ShotLight.presetAim', 'DriveAssist.drive', 'TurnLoop.power'], TELEOP),
        ('Shooting while driving', 'Hold GP1 right trigger while driving', 'It aims beside the hive for the drift, and each pollen waits until the aim is good. Reports of these bursts teach only the speed while driving.',
         ['WalkingShot.update', 'ShotLight.driving', 'DrivingShot.DrivingShot', 'DrivingSpeed.rpm', 'DrivingSpeed.learn', 'WalkingShot.waits', 'BurstController.setWalking'], TELEOP),
        ('Slow while shooting', 'By itself, while a burst is wanted (GP1 right trigger, or left trigger with the shooter on)', 'The left stick drives slowly until the 4th pollen is out, slower still on a weak battery.',
         ['WalkingShot.share', 'DriveAssist.drive'], TELEOP),
        ('Battery care', 'By itself', 'A sharp change of direction takes no more current than the battery gives.', ['Drivetrain.reversalCap', 'Drivetrain.batteryAmps', 'Robot.getKnownAmps'], TELEOP),
    ]),
    ('Know where it is', [
        ('Pods and gyro', 'By itself, after 33541 Odometry Setup', 'Two pods and the Pinpoint\'s gyro. A thread reads them, so the loop never waits.',
         ['PinpointReader.readOnce', 'Localizer.update', 'PodDirections.update', 'PodCount.update'], TELEOP),
        ('A pod that slips', 'By itself', 'The pods are weighed against what the motors should have done.', ['Localizer.update', 'PositionBlend.update', 'PositionBlend.predict'], TELEOP),
        ('Wall fix', 'Push against a wall for 0.3 s. Or stand flat and hold GP1 left stick down', 'The field\'s walls set the position right.',
         ['Localizer.useWalls', 'FieldWalls.update', 'Localizer.sayAtWall'], TELEOP),
        ('Camera', 'Needs "limelight" in the robot configuration', 'The tags under the hive say where the robot stands, also at the start. When it is not sure, it is not used.',
         ['Localizer.useCamera', 'HiveTags.solve', 'FieldFix.picture', 'FieldFix.first', 'Localizer.isCameraSure'], TELEOP),
        ('Camera rest', 'By itself, between programs', 'The camera gets hot and its mount is PLA, so it rests while nothing runs.', ['CameraRest.onOpModePostStop', 'CameraRest.rest', 'CameraRest.wake'], None),
        ('From auto to TeleOp', 'By itself, within a minute. GP1 B before START: forget it', 'TeleOp goes on from where Auto ended.',
         ['Localizer.keepForTeleOp', 'CarriedPose.save', 'CarriedPose.take', 'Localizer.getCarried'], None),
    ]),
    ('Shoot', [
        ('Flywheel', 'GP1 A or Y: on. B: off. Dpad up / down: faster / slower', 'A motor model gives the power, the control loop corrects it, and the battery voltage counts.',
         ['Shooter.setTargetRpm', 'Shooter.update', 'FlywheelModel.applyGains', 'PIDFController.calculate'], TELEOP),
        ('Shooter on one button', 'Hold GP1 right trigger', 'Spins up, shoots the 1 to 4 balls that are in, goes off by itself. Let go earlier: it stops there.', ['FeedControl.update', 'OneButtonShot.update'], TELEOP),
        ('Burst of 4 pollen', 'GP1 right trigger; or A, then hold left trigger', 'Each pollen has its own speed. The supply stops when a pollen touches the wheel and goes on in time for the next.',
         ['FeedControl.update', 'BurstController.update', 'PollenDetector.update', 'BurstController.pollenAim', 'BurstController.hold', 'Supply.feed'], TELEOP),
        ('Speed for the place', 'GP1 START alone: on / off', 'How fast the flywheel turns follows the distance and the angle to the hive.',
         ['ShotLight.spot', 'BurstController.setSpot', 'BurstController.followSpot', 'DistanceSpeed.rpm', 'DistanceSpeed.tableRpm'], TELEOP),
        ('Self-correcting', 'By itself, in full bursts', 'It notices a weaker flywheel, or pollen that take more speed, and adds what is missing.',
         ['AutoAdjust.wheel', 'AutoAdjust.pollenTook', 'AutoAdjust.left', 'AutoAdjust.real'], TELEOP),
        ('Learning from reports', 'GP2 all 4 in: only right bumper; else A / X / Y / B = in / low / high / miss, right bumper = send; share = undo', 'Where pollen 1 to 4 landed teaches the speed for that place, or, shot while driving, only the speed while driving. Only full bursts count.',
         ['BallReport.update', 'BurstController.applyReport', 'ShotWindow.learn', 'DistanceSpeed.learn', 'DrivingSpeed.learn', 'BurstController.undoReport'], TELEOP),
    ]),
    ('Pollen in and out', [
        ('Loading', 'Hold GP1 left trigger with the shooter off', 'Intake and supply run, the gate keeps pollen off the flywheel.', ['FeedControl.update', 'Intake.in', 'Supply.intake', 'BallGate.update'], TELEOP),
        ('Spitting out', 'Hold GP1 left bumper', 'Intake and supply run backwards.', ['FeedControl.update', 'Intake.out', 'Supply.reverse'], TELEOP),
        ('Last pollen push', 'By itself, in a burst', 'A short push of the intake brings the last pollen into the line.', ['FeedControl.pushIntake', 'IntakePush.update'], TELEOP),
        ('Keeping pollen in', 'By itself, while driving with the shooter off', 'The intake turns slowly inwards while the last pollen could roll out: braking, backing up, turning, driving sideways.',
         ['FeedControl.update', 'IntakeHold.update', 'IntakeHold.rollsOut', 'BallCounter.watchKept'], TELEOP),
        ('Counting', 'By itself', 'The color sensor counts pollen and nectar. Three blips at 4 balls, a long rumble for the opponent\'s nectar.',
         ['BallSensor.update', 'BallSensor.read', 'BallCounter.update', 'BallCounter.closest', 'Robot.hasWrongNectar'], TELEOP),
        ('Battery warning', 'By itself', 'Below 12.2 V at rest the light flashes red and orange for a second now and then, before START too.', ['BatteryWatch.load', 'BatteryWatch.reading', 'BatteryWatch.isLow', 'StatusLight.setBatteryLow', 'StatusLight.withBattery'], TELEOP),
        ('Stuck supply', 'By itself', 'The light turns orange when the supply gets power but does not turn.', ['Supply.isStuck', 'Robot.showLight', 'StatusLight.choose'], TELEOP),
        ('Flower arms', 'GP1 X: up / down', 'Two servos turn opposite ways. Down is held, up is let go.', ['Flowers.toggle', 'Flowers.update'], TELEOP),
    ]),
    ('Show', [
        ('Shot light', 'GP2 left stick click: other cell. Right stick click: red / blue', 'Green only when the math and the camera agree that a burst scores from here. Yellow: only the math says so.',
         ['ShotLight.update', 'ShotLight.updateAnySpeed', 'ShotZone.ShotZone', 'Localizer.isCameraSure', 'ShotLight.getSign', 'StatusLight.update'], TELEOP),
        ('Driver Station map', 'Always there', 'The field with the robot on it, allowed at events.', ['Localizer.publishView', 'FieldView.publish', 'FieldView.mapText'], TELEOP),
        ('Web page', 'http://192.168.43.1:8080/33541, at home only (rule R704)', 'Live position, planned path, INIT spot, and the tab to draw an auto.',
         ['FieldViewWeb.attachWebServer', 'FieldViewWeb.answer', 'FieldView.json', 'FieldViewWeb.saveStart', 'FieldView.planJson'], None),
        ('Computer Drive', 'Its own program, with the page\'s Drive tab, at home only', 'Keyboard or mouse drive the robot. A PIN, and it stops when the page is gone.',
         ['ComputerDrive33541.runOpMode', 'WebDrive.open', 'WebDrive.read', 'DriveAssist.drive'], 'ComputerDrive33541'),
    ]),
    ('Drive by itself', [
        ('Auto', 'Choose with GP1 at INIT, or on the web page', 'It drives the path and shoots, loads and waits at its stops. Seven are ready, with one, two or three hive tips.',
         ['Auto33541.choose', 'Auto.plan', 'PathPlan.parse', 'PathFollower.update', 'PathEvents.update', 'FeedControl.update'], AUTO),
        ('Loading in Auto', 'By itself, with the color sensor', 'At a wall or a flower it pushes on until it touches, in a corner to the side too. No new ball: it lets go and pushes again, at a flower sooner. With 4 balls in it drives on at once. It stops loading in time to shoot what is in. With fewer than 4, the intake runs on while it drives.',
         ['BallCounter.update', 'BallSensor.isReading', 'PathEvents.update', 'PathEvents.isPressing', 'PathEvents.isLettingGo', 'PathPlan.toShoot', 'PathFollower.press', 'DriveAssist.press', 'FeedControl.update'], AUTO),
        ('Flower in Auto', 'By itself, where a way has the flower arms down', 'It stops before the flower until the arms are down, drives in, loads, backs out straight, and then lifts them.',
         ['PathPlan.armsStops', 'PathPlan.keepDown', 'PathFollower.update', 'PathEvents.update', 'PathEvents.isArmsDown', 'Flowers.setDown'], AUTO),
        ('Your own autos', 'Web page, tab Auto', 'Drawn autos are kept on the robot.', ['AutoStore.save', 'AutoStore.choose', 'AutoStore.getChosen'], None),
        ('Something in the way', 'By itself', 'Blocked or off its path, it tries again and then stops.', ['PathFollower.update', 'PathFollower.stop', 'PathFollower.describe'], AUTO),
    ]),
    ('Check and calibrate', [
        ('Pit Check', '33541: Pit Check', 'Every part once, before a match: pass or fail, with what was measured.', ['PitCheck33541.runOpMode', 'PitCheck.update', 'PitCheck.getResult', 'PitCheck.toCsv'], 'PitCheck33541'),
        ('Auto Calibrate', '33541: Auto Calibrate, back flat on a wall', 'It measures odometry, gyro, robot size, flywheel and supply timing by itself.',
         ['AutoCalibrate33541.runOpMode', 'Calibration.update', 'DriveCalibration.run', 'FlywheelCalibration.run', 'SupplyTiming.fromLogs', 'CalibrationStore.save'], 'AutoCalibrate33541'),
        ('Odometry Setup', '33541 Odometry Setup', 'Which way the pods count and where they sit.', ['OdometrySetup33541.runOpMode', 'OdometryCalibration.update', 'OdometryStore.save'], 'OdometrySetup33541'),
        ('Shooter Test', '33541 Shooter Test + Log', 'Power steps for the motor model, then test bursts.', ['ShooterTest33541.runOpMode', 'ShooterCalibrator.calibrate', 'ShooterGainStore.save'], 'ShooterTest33541'),
        ('Single part tests', 'Motor Test, Hardware Check, Color Sensor Test, RGB Test', 'One part at a time.', ['MotorTest33541.runOpMode', 'HardwareCheck33541.runOpMode', 'ColorSensorTest33541.runOpMode', 'RgbTest33541.runOpMode'], None),
    ]),
    ('Remember', [
        ('Logs', 'By itself. Copy them with pull-logs.ps1, watch them with tools/live_watch.py, play them with tools/replay', 'Every loop, every pollen and every driven path.',
         ['ShooterLog.log', 'PollenLog.pollen', 'PathLog.log'], None),
        ('Saved numbers', 'By itself', 'What was measured or learned is still there after a restart.', ['OdometryStore.load', 'ShooterGainStore.load', 'ShotWindow.load', 'DistanceSpeed.load', 'DrivingSpeed.load', 'CameraStore.load'], None),
    ]),
]

GROUPS = [
    ('Programs', 'Chosen on the Driver Station', 'TeleOp33541 Auto33541 ComputerDrive33541 PitCheck33541 AutoCalibrate33541 OdometrySetup33541 ShooterTest33541 ShooterCalibrate33541 MotorTest33541 HardwareCheck33541 ColorSensorTest33541 RgbTest33541'),
    ('Drive and aim', 'Sticks to wheels', 'DriveAssist TurnLoop HoldSpot WalkingShot Drivetrain'),
    ('Position', 'Where the robot is', 'Localizer PinpointReader PodDirections PodCount PositionBlend FieldWalls FieldFix HiveTags CameraRest CarriedPose FieldStart'),
    ('Shooter', 'Flywheel, burst, learning', 'FeedControl BurstController Shooter FlywheelModel PIDFController PollenDetector FeedMotor IntakePush OneButtonShot AutoAdjust ShotWindow DistanceSpeed DrivingSpeed BallReport'),
    ('Pollen', 'In, held, counted', 'Intake IntakeHold Supply BallGate BallSensor BallCounter Flowers'),
    ('Shot area and light', 'Can it score from here?', 'ShotLight ShotZone DrivingShot SimShotDatabase StatusLight BatteryWatch'),
    ('Paths', 'Autonomous', 'Auto AutoStore PathPlan PathFollower PathEvents'),
    ('Web page', 'Home only', 'FieldView FieldViewWeb WebDrive'),
    ('Checks and calibration', 'Pit Check, Auto Calibrate, setup', 'PitCheck PitStep PitSteps Calibration Part Item Finding DriveCalibration FlywheelCalibration SupplyTiming HandParts OdometryCalibration ShooterCalibrator'),
    ('Logs and saved files', 'On the Control Hub', 'ShooterLog PollenLog PathLog CsvLine OdometryStore SafeFile ShooterGainStore CameraStore CalibrationStore'),
    ('Shared by all', 'The robot and its numbers', 'Robot RobotConstants'),
    ('Old Shooter Bot', 'A program of its own', 'ShooterBot33541 DriverControls MecanumDrive Feeder ShooterControl BotShooter BallServos'),
]

# One loop of TeleOp, in order.
LOOP = [
    ('Read', 'Robot.update', 'All sensors once: hub data, pods, camera, color sensor, battery. The motors get what the last loop decided.'),
    ('Drive', 'DriveAssist.drive', 'Sticks, auto aim, heading hold or counter hit become four wheel powers.'),
    ('Place', 'ShotLight.spot', 'Distance and angle to the hive cell, for the flywheel\'s speed.'),
    ('Feed', 'FeedControl.update', 'Triggers become intake, supply and gate. With the shooter on, the burst decides.'),
    ('Learn', 'BallReport.update', 'Gamepad 2 reports of the last burst.'),
    ('Light', 'ShotLight.update', 'Can a burst score from here? Then Robot.showLight picks the color.'),
    ('Write', 'ShooterLog.log', 'One line of the log.'),
    ('Tell', 'TeleOp33541.screen', 'Ten times a second: the Driver Station and the web page.'),
]
