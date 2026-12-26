package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.control.DriveAssist;
import org.firstinspires.ftc.teamcode.control.MatchEnd;
import org.firstinspires.ftc.teamcode.control.Pads;
import org.firstinspires.ftc.teamcode.control.WalkingShot;
import org.firstinspires.ftc.teamcode.subsystems.HiveTips;
import org.firstinspires.ftc.teamcode.tuning.BallReport;
import org.firstinspires.ftc.teamcode.tuning.BurstController;
import org.firstinspires.ftc.teamcode.tuning.ShooterGainStore;
import org.firstinspires.ftc.teamcode.tuning.PollenLog;
import org.firstinspires.ftc.teamcode.tuning.ShooterLog;
import org.firstinspires.ftc.teamcode.web.FieldStart;
import org.firstinspires.ftc.teamcode.web.FieldView;
import org.firstinspires.ftc.teamcode.web.FieldViewWeb;

import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * FTC 33541 TeleOp - mecanum drive + intake / supply / shooter.
 *
 * GAMEPAD 1 drives, and has only this (team, 26 Dec 2026):
 *   left stick        move. FIELD-CENTRIC (Pinpoint gyro, no setup needed): up = away from the
 *                     driver, whichever way the robot faces ("forward" = how it faced at START)
 *   right stick X     turn; released, the robot holds its heading (Pinpoint gyro)
 *   right trigger     hold: THE SHOOTER ON ONE BUTTON: it spins up and turns to the hive at the same time, shoots the 1 to 4 balls that are
 *                     in and goes off by itself (a rumble: let go). Let go earlier: it stops there. With the shooter on before, it needn't spin
 *                     up first (~0.9 s). Standing, the first pollen waits until the robot is aimed (SHOT_AIM_DEG), SHOT_AIM_WAIT_S at most.
 *                     The right stick takes the turning back until the trigger is let go.
 *   left trigger      hold: shooter OFF -> intake + supply forward (loading; the supply at SUPPLY_INTAKE_RPM)
 *                     shooter ON (gamepad 2) -> a burst, the shooter stays on after it: the supply starts once the flywheel holds pollen
 *                     1's aim; per-pollen control (BURST_PER_POLLEN) then holds each next pollen until
 *                     the flywheel is at ITS aim (see BurstController), until released.
 *                     Shooter off in a burst stops the feed too; loading starts with the next press.
 *                     Standing, this one doesn't turn the robot.
 *                     WHILE THE LEFT STICK DRIVES (either trigger; speed by distance on, position known): the robot turns to the hive by
 *                     itself, aims beside it for the drift, and each pollen waits until it is aimed. The left stick drives
 *                     slowly (SHOT_WALK_MAX_IPS) until the 4th pollen is out or the trigger is let go; the right stick takes
 *                     the turning back until the trigger is let go (control/WalkingShot)
 *   left bumper       hold: intake + supply reverse (spit out / unjam)
 *
 * WHO DRIVES (control/Pads): START on GAMEPAD 2, pressed alone and let go: gamepad 2 drives with the buttons above and gamepad 1 gets gamepad
 * 2's. START there again, or START on gamepad 1: back. Both rumble. At INIT and at every START of the program gamepad 1 drives.
 *
 * GAMEPAD 2 - after each burst (it rumbles), report how pollen 1-4 landed (see BallReport):
 *   ALL 4 IN = only the right bumper; otherwise A / X / Y / B = IN / LOW / HIGH / MISS for each, then right bumper = submit,
 *   share / back = UNDO: all that was learned and adjusted back to before the last reported burst, again = one further back,
 *   left bumper = clear the marks,
 *   dpad left / right = pollen, dpad up / down = that pollen's trim (per-pollen control).
 *   The hive cell to shoot at follows the robot: the one that opens to the half of the field it is in.
 *   Left stick click = the other cell, until the robot drives over the middle.
 *   Right stick click = the hive: red (default) / blue.
 *   Both triggers together = model control ON (every START) / OFF (plain PIDF with the saved gains).
 *   This is the ONLY thing the robot learns from: a burst shot at the wall teaches the scoring
 *   window, one shot from anywhere else teaches the speed for that place. Only full bursts: with fewer than 4 pollen
 *   counted or reported nothing is learned or adjusted.
 *
 * GAMEPAD 2 WITH ITS LEFT TRIGGER HELD: what was on gamepad 1's other buttons, on the same buttons:
 *   X                 flowers (flower1 and flower2, opposite ways) UP (at START, not held) / DOWN (held)
 *   A / Y             shooter ON - A speed (SHOOTER_NEAR_RPM), to have it at speed before the right trigger / Y speed (SHOOTER_FAR_RPM)
 *   B                 shooter OFF. Before START: forget where Auto ended
 *   dpad up / down    all 4 pollen this much faster / slower (+/- step; A or Y again: back to 0)
 *   right bumper      auto aim ON / OFF, only to aim without shooting (the right trigger aims by itself): the robot turns to the hive cell of
 *                     the half it is in and stays on it, also while the left stick drives (trigger held: it aims ahead, the pollen
 *                     drifts along with it). The driver's right stick turns it off.
 *   share / back      "forward here": field-centric forward = the way the robot faces now
 *   dpad left         field-centric ON / OFF (OFF = robot-centric, as before)
 *   left bumper       nose first ON / OFF (ON at INIT): after ~0.5 s at full stick the robot turns its nearest end, front or back, the
 *                     way it drives: faster on a long way (control/NoseFirst). Only with field-centric; not while loading, reversing,
 *                     aiming, with the shooter on or the flowers down. The right stick stops it until the left stick is let go.
 *   left bumper held  for 0.5 s (rumble): the DRIVER'S HELP next to things ON / OFF (ON at INIT; control/DriverHelp). It only changes what the
 *                     sticks ask for: SOFT into walls, the hives' frame and flowers (it still touches and pushes), PAST the end of the frame or a
 *                     flower it would catch with a corner, and while loading FLAT to a wall it is nearly flat to. The right stick has the last word.
 *                     Needs a sure place on the field (the camera, or Auto before). Not with the stick below half: that goes where it says.
 *   dpad right        counter hit ON / OFF: sticks released and stopped, the robot locks its
 *                     spot and heading; hit from any side (front, back, sides, corners) it
 *                     drives and turns back (needs the pods: run "33541 Odometry Setup" once).
 *                     Gentle while a burst shoots. Driving is the driver's: no hold then.
 *                     Pin guard (rule G421): pressing on a robot that stays in the way, it lets
 *                     go within ~1 s (a new spot); pushed or pinned by others, it fights on.
 *   left stick held   down for 0.5 s, robot standing flat against a wall: the position is set to that wall (rumble). Before START too.
 *     down            Small errors are fixed without it, by pushing on a wall for 0.3 s (see subsystems/FieldWalls).
 *   START             speed by distance ON / OFF. ON: the A speed follows how far (and at what angle)
 *                     the robot is from the cell of the half it is in; with the back against the
 *                     wall it is the tuned speed. OFF, no position, or Y: it doesn't.
 *   right stick click the Driver Station screen: short / with all details
 *
 * Color sensor "color" at the intake: counts the balls going in and out (Driver Station line "Balls"). The driver's gamepad
 * blips 3 times at 4 balls, the most a robot may hold, and rumbles long for the opponent's nectar (the alliance is
 * the one of gamepad 2's right stick click). It doesn't stop or reverse anything.
 *
 * THE END OF THE MATCH (control/MatchEnd): both gamepads rumble END_LAST_ROUND_S before the 2 minutes are over (two long ones: the last round) and
 * END_PARK_S before (left and right in turn, quickly: shoot and park). Counted from START.
 *
 * HIVE TIPS (subsystems/HiveTips): the camera's tags say which cell of our hive is up, so the robot counts the tips, and from the balls shot between
 * them it works out how many go in. On the Driver Station (line "Hive"), before the next START, and in the log. Nothing learns from it.
 *
 * Light ("rgb", goBILDA RGB Indicator Light, subsystems/StatusLight), the most important first: RED FLASHING = spit a ball out
 * (the opponent's nectar), ORANGE = the supply is stuck, WHITE (short) = a ball counted in, PURPLE = 4 of 4 balls
 * (PURPLE / GREEN: and a burst scores from here), BLUE = wait for the flywheel, GREEN = a burst from here can go in: the math and
 * the camera agree, YELLOW = only the math says so, RED = it can't, YELLOW BLINKING = no position. After INIT all its colors in turn until START.
 *
 * With the Limelight ("limelight" in the configuration) the tags under the hive's raised cell say where the robot stands, already before START and
 * whenever it sees them: position, distance, aim and shot light follow them, and a robot that wasn't put on its INIT spot is found. At INIT in front of
 * a hive that hive is the alliance's (gamepad 2 right stick click: the other).
 *
 * After "33541 Auto" (within a minute, the robot not carried away) it knows where the robot stands: position, shot light, auto aim
 * and speed by distance work without a new INIT spot, the alliance is Auto's, and field-centric "forward" is away from that
 * alliance's drivers. Gamepad 2 left trigger + B before START: forget that, start as always.
 *
 * Live position: the Driver Station map at the bottom of the telemetry (allowed at events), and
 * at HOME / PRACTICE ONLY the web page http://192.168.43.1:8080/33541 (laptop or phone on the
 * robot's Wi-Fi; at events that is not allowed: RobotConstants.FIELD_VIEW_WEB).
 *
 * Every run writes /sdcard/FIRST/data/33541_shooter_<time>.csv (every loop + every report) and
 * 33541_pollen_<time>.csv (one row per pollen + every report; tools/live_watch.py follows it).
 */
@TeleOp(name = "33541 TeleOp", group = "33541")
public class TeleOp33541 extends LinearOpMode {

    /** Rumbles for this one are felt by nobody: the end of the match is said just now. */
    private static final Gamepad NOBODY = new Gamepad();
    private static final String EXCHANGED = "** GAMEPAD 2 DRIVES, gamepad 1 has its buttons. START: back **";

    /** How much of the left stick counts (WalkingShot.share): less than 1 while a burst has pollen left. */
    private double share = 1;

    @Override
    public void runOpMode() {
        // Statics survive between runs: switching it off in the last run must not leave model control OFF.
        MODEL_CONTROL = true;
        FIELD_CENTRIC = true;
        POSITION_HOLD = true;
        boolean autoAim = false;
        SHOT_SPEED_BY_DISTANCE = true;
        Robot robot = new Robot(hardwareMap);
        BurstController burst = new BurstController();
        FeedControl feed = new FeedControl();
        DriveAssist assist = new DriveAssist();
        WalkingShot walk = new WalkingShot();
        boolean noseFirst = NOSE_FIRST;
        boolean driverHelp = DRIVER_HELP, helpButtonUsed = true;
        double helpButtonT = 0;
        BallReport ballReport = new BallReport();
        Pads pads = new Pads();                                    // gamepad 1 drives, every time
        boolean wasReady = false;
        int wallsSaid = 0;
        double wallButtonT = 0;
        boolean wallSaid = false;
        boolean modelButtonDown = false;
        boolean cellButtonDown = false;
        boolean allianceButtonDown = false;
        int ballsBefore = 0;
        boolean wrongBefore = false;
        ElapsedTime loopTimer = new ElapsedTime();
        ElapsedTime runClock = new ElapsedTime();
        ElapsedTime walkClock = new ElapsedTime();

        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        FieldStart[] fromAuto = {robot.localizer.getCarried()};
        boolean blueAuto = robot.localizer.isCarriedBlue();
        if (fromAuto[0] != null) robot.shotLight.setBlueAlliance(blueAuto);
        ElapsedTime sinceTold = new ElapsedTime();
        robot.light.breatheUntilStart(this, () -> {               // waits for START
            if (opModeInInit() && robot.localizer.askAgain() && robot.localizer.getCarried() != null) {      // the Pinpoint answers only now
                fromAuto[0] = robot.localizer.getCarried();
                robot.shotLight.setBlueAlliance(blueAuto);
            }
            robot.look();
            robot.gate.update(false, false);
            pads.update(gamepad1, gamepad2, false);
            if (pads.extra.b && !pads.extra.start) fromAuto[0] = null;
            robot.localizer.setStart(fromAuto[0] != null ? fromAuto[0] : FieldView.getStart(), false);
            robot.localizer.setWallButton(pads.extra.left_stick_button);
            int facing = robot.localizer.getFacing();                    // the camera sees which hive is in front of the INIT spot: ours
            if (facing != 0 && fromAuto[0] == null) robot.shotLight.setBlueAlliance(facing > 0);
            if (sinceTold.seconds() < 0.25) return;
            sinceTold.reset();
            ready(robot, burst, fromAuto[0], blueAuto);
        });
        if (isStopRequested()) {                                  // STOP before START: no empty log files
            robot.stopAll();
            return;
        }
        robot.localizer.update();
        // field-centric "forward": away from the drivers (red: +y), else the way the robot faces NOW (it may have been turned since INIT)
        if (fromAuto[0] != null) robot.localizer.setDriverForward(blueAuto ? -Math.PI / 2 : Math.PI / 2, fromAuto[0]);
        else robot.localizer.resetDriverForward();
        boolean allianceKnown = fromAuto[0] != null || robot.localizer.getFacing() != 0;
        boolean details = false;
        double loopMs = 0;
        loopTimer.reset();
        runClock.reset();
        ShooterLog log = new ShooterLog(AppUtil.ROBOT_DATA_DIR);
        PollenLog pollenLog = new PollenLog(AppUtil.ROBOT_DATA_DIR);
        burst.setPollenLog(pollenLog);
        FieldView.begin("33541 TeleOp", fromAuto[0]);
        MatchEnd matchEnd = new MatchEnd();
        HiveTips tips = HiveTips.goOn(fromAuto[0] != null, System.nanoTime());

        while (opModeIsActive()) {
            robot.update();

            // ------------------------------------------------ who drives: the sticks, triggers and left bumper of "driver"; "extra": the other's, left trigger held
            pads.update(gamepad1, gamepad2, true);
            Gamepad driver = pads.driver, extra = pads.extra, extraWas = pads.extraWas;
            matchEnd.update(runClock.seconds(), gamepad1, gamepad2);
            Gamepad driverFeels = matchEnd.isSpeaking() ? NOBODY : pads.driverPad(), helperFeels = matchEnd.isSpeaking() ? NOBODY : pads.helperPad();
            if (pads.isExchangedNow()) {
                driverFeels.rumble(500);
                helperFeels.rumbleBlips(2);
            }

            // ------------------------------------------------ drive
            if ((extra.back || extra.share) && !(extraWas.back || extraWas.share)) {
                robot.localizer.resetDriverForward();
                assist.reset();
            }
            if (!extra.left_stick_button) {
                wallButtonT = runClock.seconds();
                wallSaid = false;
            } else if (!wallSaid && runClock.seconds() - wallButtonT >= 0.5) {
                wallSaid = true;
                robot.localizer.sayAtWall();
            }
            if (robot.localizer.getWallsSaid() != wallsSaid) {           // used: the driver feels it
                wallsSaid = robot.localizer.getWallsSaid();
                driverFeels.rumble(150);
            }
            if (extra.dpad_left && !extraWas.dpad_left) FIELD_CENTRIC = !FIELD_CENTRIC;
            if (extra.left_bumper && !extraWas.left_bumper) {
                helpButtonT = runClock.seconds();
                helpButtonUsed = false;
            } else if (!helpButtonUsed && extra.left_bumper && runClock.seconds() - helpButtonT >= 0.5) {      // held: the help next to walls and legs
                helpButtonUsed = true;
                driverHelp = !driverHelp;
                driverFeels.rumble(150);
                helperFeels.rumble(150);
            } else if (!helpButtonUsed && !extra.left_bumper) {                                               // let go before that: nose first
                helpButtonUsed = true;
                noseFirst = !noseFirst;
            }
            if (extra.dpad_right && !extraWas.dpad_right) POSITION_HOLD = !POSITION_HOLD;
            // Auto aim: by itself for a burst (the right trigger: always, the left one: while driving); the right stick takes the turn back.
            // The helper's left trigger + right bumper: also without one, on / off.
            robot.shotLight.followRobot(robot.localizer);
            double turn = deadband(driver.right_stick_x);
            if (extra.right_bumper && !extraWas.right_bumper) autoAim = !autoAim;
            if (turn != 0) autoAim = false;
            double forward = deadband(-driver.left_stick_y), sideways = deadband(driver.left_stick_x);
            share = 1;
            if (feed.shooting && !(feed.feeding && burst.getNextBall() >= BALLS_PER_BURST)) {      // pollen left: slowly
                share = WalkingShot.share(Math.hypot(forward, sideways), robot.getVoltage(), burst.strength());
                forward *= share;
                sideways *= share;
            }
            walk.update(walkClock.seconds(), feed.shooting && burst.followsDistance(), feed.oneButton.wants(driver.right_trigger > 0.2), forward != 0 || sideways != 0, turn != 0, robot.localizer.getSpeed());
            walkClock.reset();
            double[] aim = autoAim || walk.isAiming() ? robot.shotLight.aim(robot.localizer, feed.shooting) : null;
            assist.allowNose(noseFirst && !feed.shooting && !robot.shooter.isEnabled() && !robot.flowers.isDown()
                    && driver.left_trigger <= 0.2 && driver.right_trigger <= 0.2 && !driver.left_bumper);
            // soft walls, past the hive's legs, flat to the wall while loading: only with a sure place on the field
            boolean placed = driverHelp && (robot.localizer.isOnField() || fromAuto[0] != null) && robot.localizer.isFieldPosePossible();
            assist.help(placed ? robot.shotLight.getFieldPose(robot.localizer) : null, driver.left_trigger > 0.2 && !robot.shooter.isEnabled(), robot.flowers.isDown());
            assist.drive(
                    forward,
                    sideways,
                    turn,
                    feed.shooting, aim, robot.localizer, robot.drive);
            assist.publishView(robot.localizer);

            // ------------------------------------------------ shooter
            // A / Y also pick the scoring window, which stays through dpad +/- (PR #1 review)
            // not with START held: START + A / B is how the Driver Station assigns gamepads
            if (extra.a && !extraWas.a && !extra.start) { robot.shooter.setTargetRpm(SHOOTER_NEAR_RPM); burst.setPreset(false); }
            if (extra.y && !extraWas.y) { robot.shooter.setTargetRpm(SHOOTER_FAR_RPM); burst.setPreset(true); }
            if (extra.b && !extraWas.b && !extra.start) robot.shooter.stop();
            if (extra.dpad_up && !extraWas.dpad_up && robot.shooter.isEnabled())
                robot.shooter.adjustTargetRpm(SHOOTER_RPM_STEP);
            if (extra.dpad_down && !extraWas.dpad_down && robot.shooter.isEnabled())
                robot.shooter.adjustTargetRpm(-SHOOTER_RPM_STEP);
            boolean modelButton = pads.bothTriggers(modelButtonDown);
            if (modelButton && !modelButtonDown) {
                MODEL_CONTROL = !MODEL_CONTROL;
                if (!MODEL_CONTROL) ShooterGainStore.load();   // back to the saved fixed gains
            }
            modelButtonDown = modelButton;

            if (extra.start && !extraWas.start) SHOT_SPEED_BY_DISTANCE = !SHOT_SPEED_BY_DISTANCE;
            double[] standing = robot.shotLight.spot(robot.localizer);
            burst.setSpot(standing);

            // ------------------------------------------------ intake + supply + burst, report
            feed.update(driver, robot, burst, walk, walk.waits(feed.feeding, aim, robot.shotLight.canGoIn(robot.localizer)));
            String report = ballReport.update(pads.report, helperFeels, burst);

            if (feed.oneButton.isOverByItself()) driverFeels.rumble(400);   // everything is out: let go

            // ------------------------------------------------ balls the color sensor counted in
            int balls = robot.balls.size();
            boolean wrongNectar = robot.hasWrongNectar();
            if (wrongNectar && !wrongBefore) driverFeels.rumble(700);
            else if (balls >= MAX_BALLS && ballsBefore < MAX_BALLS) driverFeels.rumbleBlips(3);
            ballsBefore = balls;
            wrongBefore = wrongNectar;

            // ------------------------------------------------ hive tips
            boolean blue = robot.shotLight.isBlueAlliance();
            tips.update(runClock.seconds(), robot.localizer.getPictures(), robot.localizer.getHiveUp(false), robot.localizer.getHiveUp(true),
                    burst.getShot(), burst.getLiveCount() > 0 ? burst.getLiveCount() : burst.getLastCounted());

            // ------------------------------------------------ flowers
            if (extra.x && !extraWas.x) robot.flowers.toggle();

            // ------------------------------------------------ shot light
            if (pads.report.left_stick_button && !cellButtonDown) robot.shotLight.nextCell();
            cellButtonDown = pads.report.left_stick_button;
            if (pads.report.right_stick_button && !allianceButtonDown) {
                robot.shotLight.toggleAlliance();
                allianceKnown = true;
            } else if (!allianceKnown && robot.localizer.getFacing() != 0) {     // START came before the camera saw which hive is ours
                robot.shotLight.setBlueAlliance(robot.localizer.getFacing() > 0);
                allianceKnown = true;
            }
            allianceButtonDown = pads.report.right_stick_button;
            robot.shotLight.setAhead(burst.aheadOfTables());
            robot.shotLight.update(robot.localizer, burst.getShotStartRpm(robot.shooter.getTargetRpm()),
                    burst.followsDistance(), burst.getShortRpm(), burst.isBatteryLow());
            boolean ready = robot.shooter.isReady() || burst.isStartReady();
            robot.showLight(ready || feed.feeding);
            robot.localizer.publishView(assist.getState());
            FieldView.setRobot(robot.getVoltage(), robot.balls.size(), robot.light.getSign());

            log.setExtra(robot.getVoltageRead(), robot.getKnownAmps(), robot.localizer.getX(),
                    robot.localizer.getY(), Math.toDegrees(robot.localizer.getHeading()), assist.getState());
            // off = not read: it is all the loop would ask the Expansion Hub for. The loop takes 26 ms instead of 20
            // since this line came in (22 Dec logs); most likely that read
            log.setSupply(robot.supply.getPower() == 0 ? 0 : robot.supply.getRpm(), robot.supply.getPower(), robot.intake.getPower());
            log.setDrive(robot.drive.getPowerForward(), -robot.drive.getPowerLeft(), robot.drive.getPowerTurn());
            log.setSpeeds(robot.localizer.getSpeeds());
            log.setFixes(robot.localizer.getFixes());
            log.setCamera(robot.localizer.getCamera());
            log.setMatch(robot.gate.isOpen(), robot.shotLight.getCell(), robot.shotLight.getFieldPose(robot.localizer), robot.light.getSign().name());
            log.setHive(tips.getUp(blue), tips.getTips(blue));
            log.setBalls(robot.balls.isReading() ? robot.balls.getReading() : null, balls);
            log.log(runClock.seconds(), report != null ? report : "TELEOP",
                    robot.shooter.getPower(), robot.getVoltage(),
                    robot.shooter.getCurrentRpm(), robot.shooter.isEnabled() ? robot.shooter.getTargetRpm() : 0,
                    feed.feeding, burst.getLogBurst(), burst.getNextBall(), burst.getLastExit(),
                    burst.getCurrentAim(), burst.isDisturbed(), burst.getLastHitGapMs(), feed.supply);

            // Rumble once when the flywheel reaches speed.
            if (ready && !wasReady) driverFeels.rumble(200);
            wasReady = ready;
            if (extra.right_stick_button && !extraWas.right_stick_button) details = !details;

            // ------------------------------------------------ telemetry
            loopMs += 0.05 * (loopTimer.milliseconds() - loopMs);
            loopTimer.reset();
            if (sinceTold.seconds() < 0.1) continue;                 // writing all this takes longer than driving: ten times a second
            sinceTold.reset();
            robot.shotLight.publishView(robot.shooter.isEnabled());
            if (!details) {
                screen(robot, burst, feed, assist, ballReport, pads, autoAim, walk, aim, wrongNectar, matchEnd.describe(), tips.describe(blue), loopMs);
                continue;
            }
            if (!matchEnd.describe().isEmpty()) telemetry.addLine("** " + matchEnd.describe() + " **");
            if (pads.isExchanged()) telemetry.addLine(EXCHANGED);
            if (!MODEL_CONTROL) telemetry.addLine("!! MODEL CONTROL OFF (gamepad 2 both triggers): plain PIDF, no start-speed plan !!");
            telemetry.addData("Drive", robot.drive.isAvailable()
                    ? (share < 1 ? "SLOW until the balls are out" : "full speed") + " | nose first " + (noseFirst ? "ON" : "OFF") + " (GP2 LT + LB) | soft walls " + (driverHelp ? placed ? "ON" : "wait for a sure position" : "OFF") + " (held)"
                    : "OFF - " + robot.drive.getMissing() + " not in the configuration");
            telemetry.addData("Auto aim", !autoAim && !walk.isAiming() ? "by itself while RT is held (GP2 LT + RB: always)" : aim == null
                    ? "CAN'T AIM: no position (check Pinpoint and Odometry Setup)"
                    : String.format(Locale.US, "%s | %+.1f deg left to turn", assist.isAimed() ? "AIMED" : "turning", Math.toDegrees(aim[0])));
            assist.addTelemetry(telemetry, robot.localizer, robot.drive);
            robot.localizer.addTelemetry(telemetry);
            telemetry.addData("Light", robot.light.describe());
            telemetry.addData("Shot", robot.shotLight.describe());
            telemetry.addData("Hive", tips.describe(blue));
            String waitInfo = burst.startWaitInfo(robot.shooter.isEnabled(), feed.shooting);
            telemetry.addData("Shooter", waitInfo.isEmpty() ? robot.shooter.getStatus() : waitInfo);
            telemetry.addData("  target / actual", "%.0f / %.0f rpm",
                    robot.shooter.getTargetRpm(), robot.shooter.getCurrentRpm());
            if (feed.shooting) telemetry.addData("  next pollen", "%d", burst.getNextBall() + 1);
            telemetry.addData("  power", "%.2f", robot.shooter.getPower());
            telemetry.addData("Intake", "%.2f", robot.intake.getPower());
            telemetry.addData("Balls", robot.balls.getStatus()
                    + (wrongNectar ? "  !! THE OPPONENT'S NECTAR (G408): spit it out" : ""));
            telemetry.addData("Ball gate", robot.gate.getStatus());
            telemetry.addData("Flowers", robot.flowers.getStatus());
            telemetry.addData("Supply", feed.spinWait
                    ? burst.spinUpStatus(feed.sinceTrigger())
                    : (feed.feeding ? "FEEDING" : robot.supply.getStatus()));
            telemetry.addData("Battery", "%.2f V (read %.2f, motors %.1f A)", robot.getVoltage(),
                    robot.getVoltageRead(), robot.getKnownAmps());
            telemetry.addData("Start trim", burst.getStartTrimInfo());
            telemetry.addData("Last burst", burst.getLastBurstInfo());
            telemetry.addData("Loop", "%.1f ms", loopMs);
            telemetry.addLine();
            burst.addTelemetry(telemetry, robot.shooter.model);
            telemetry.addLine();
            ballReport.addTelemetry(telemetry);
            telemetry.addLine();
            String map = FieldView.mapText(FIELD_MAP_TRAIL_S);
            if (map != null) telemetry.addLine(map);
            telemetry.update();
        }

        FieldView.end();
        robot.stopAll();
        tips.keep(robot.shotLight.isBlueAlliance(), System.nanoTime());
        log.close();
        pollenLog.close();
    }

    /** Before START. */
    private void ready(Robot robot, BurstController burst, FieldStart fromAuto, boolean blueAuto) {
        telemetry.addLine("33541 TELEOP");
        if (fromAuto != null) {
            telemetry.addLine(String.format(Locale.US, "Goes on where Auto ended: x %.0f, y %.0f, facing %d deg, %s", fromAuto.x, fromAuto.y, fromAuto.degrees, blueAuto ? "BLUE" : "RED"));
            telemetry.addLine("  Stick up = away from the " + (blueAuto ? "blue" : "red") + " drivers. Not right? GP2 LT + B");
        } else {
            FieldStart start = FieldView.getStart();
            telemetry.addLine(start != null ? "INIT spot from the web page: x " + Math.round(start.x) + ", y " + Math.round(start.y) + ", facing " + start.degrees + " deg"
                    : "INIT spot: back against the audience wall, facing our hive");
            telemetry.addLine("  Stick up = the way the robot faces at START");
        }
        telemetry.addLine();
        telemetry.addLine("GP1 drives: sticks, RT shoots, LT loads, LB reverses");
        telemetry.addLine(gamepad2.getGamepadId() == Gamepad.ID_UNASSOCIATED ? "!! NO GAMEPAD 2 (START + B on it): no flowers, no reports"
                : "GP2 START: it drives, again: back | GP2 LT + X: flowers");
        if (!robot.drive.isAvailable()) telemetry.addLine("!! NO DRIVING: " + robot.drive.getMissing() + " not in the robot configuration");
        telemetry.addLine((robot.localizer.hasPose() ? "OK  " : "!! ") + robot.localizer.describe());
        if (robot.localizer.hasCamera()) {
            telemetry.addLine((robot.localizer.isOnField() ? "OK  " : "    ") + "Camera: " + robot.localizer.describeCamera());
            if (robot.localizer.isOnField()) telemetry.addLine(String.format(Locale.US, "    It stands at x %.0f, y %.0f, %.0f deg%s", robot.localizer.getX(), robot.localizer.getY(),
                    Math.toDegrees(robot.localizer.getHeading()), robot.localizer.getFacing() == 0 ? "" : ": " + (robot.shotLight.isBlueAlliance() ? "BLUE" : "RED") + " alliance (GP2 right stick: the other)"));
            if (!robot.localizer.describeMovedStart().isEmpty()) telemetry.addLine("    " + robot.localizer.describeMovedStart() + ". Flat on the wall and right there? GP2: hold LT and the left stick down");
        }
        telemetry.addLine(String.format(Locale.US, "%s battery %.1f V", robot.getVoltage() < AUTO_BATTERY_V ? "!!" : "OK ", robot.getVoltage()));
        telemetry.addLine("    " + robot.balls.getStatus());
        if (!HiveTips.describeBefore().isEmpty()) telemetry.addLine("    " + HiveTips.describeBefore());
        telemetry.addLine();
        telemetry.addLine(String.format(Locale.US, "A %.0f rpm (follows the distance) | Y %.0f rpm", SHOOTER_NEAR_RPM, SHOOTER_FAR_RPM));
        if (BurstController.perPollen()) telemetry.addLine(String.format(Locale.US, "Pollen trims %+.0f %+.0f %+.0f %+.0f",
                POLLEN_TRIM_RPM[0], POLLEN_TRIM_RPM[1], POLLEN_TRIM_RPM[2], POLLEN_TRIM_RPM[3]));
        telemetry.addLine(burst.describeWindow(SHOOTER_NEAR_RPM));
        telemetry.addLine(robot.shooter.model.describe());
        if (FIELD_VIEW_WEB) telemetry.addLine("Web page (home / practice only): http://192.168.43.1:8080" + FieldViewWeb.PAGE);
        telemetry.update();
    }

    /** The short screen: what the drivers need in a match. */
    private void screen(Robot robot, BurstController burst, FeedControl feed, DriveAssist assist, BallReport report, Pads pads, boolean autoAim, WalkingShot walk, double[] aim,
                        boolean wrongNectar, String end, String hive, double loopMs) {
        if (!end.isEmpty()) telemetry.addLine("** " + end + " **");
        if (pads.isExchanged()) telemetry.addLine(EXCHANGED);
        if (!MODEL_CONTROL) telemetry.addLine("!! MODEL CONTROL OFF (GP2 both triggers)");
        if (!robot.drive.isAvailable()) telemetry.addLine("!! NO DRIVING: " + robot.drive.getMissing() + " not in the configuration");
        if (!robot.localizer.hasPose()) telemetry.addLine("!! NO POSITION: check the Pinpoint and the Odometry Setup");
        if (wrongNectar) telemetry.addLine("!! THE OPPONENT'S NECTAR (G408): spit it out");
        if (robot.isBatteryLow()) telemetry.addLine(String.format(Locale.US, "!! BATTERY NEARLY EMPTY (%.1f V at rest): put in a full one", robot.getRestVoltage()));
        telemetry.addData("Light", robot.light.describe());
        telemetry.addData("Shot", robot.shotLight.describe());
        telemetry.addData("Hive", hive);
        String wait = burst.startWaitInfo(robot.shooter.isEnabled(), feed.shooting);
        telemetry.addData("Shooter", !robot.shooter.isEnabled() ? "off (RT shoots)" + (feed.oneButton.getEnded().isEmpty() ? "" : " | last: " + feed.oneButton.getEnded()) : String.format(Locale.US, "%s | %.0f of %.0f rpm",
                feed.spinWait ? burst.spinUpStatus(feed.sinceTrigger()) : feed.feeding ? "pollen " + Math.min(4, burst.getNextBall() + 1)
                        : wait.isEmpty() ? robot.shooter.getStatus() : wait, robot.shooter.getCurrentRpm(), robot.shooter.getTargetRpm()));
        telemetry.addData("Aim", !autoAim && !walk.isAiming() ? "by hand (RT aims by itself)" : aim == null ? "CAN'T AIM: no position"
                : String.format(Locale.US, "%s %+.1f deg%s", assist.isAimed() ? "AIMED" : "turning", Math.toDegrees(aim[0]),
                        walk.waitsFor().isEmpty() ? walk.isOn() ? " | shooting while driving" : "" : " | WAITS: " + walk.waitsFor()));
        if (robot.localizer.hasCamera()) telemetry.addData("Camera", robot.localizer.describeCamera());
        telemetry.addData("Balls", robot.balls.getStatus());
        telemetry.addData("Drive", "%s%s", share < 1 ? "SLOW until the pollen are out, " : "", assist.getState());
        telemetry.addData("Flowers", robot.flowers.isDown() ? "DOWN" : "up");
        telemetry.addData("Battery", "%.1f V | loop %.0f ms", robot.getVoltage(), loopMs);
        telemetry.addData("Last burst", burst.getLastBurstInfo());
        report.addTelemetry(telemetry);
        String map = FieldView.mapText(FIELD_MAP_TRAIL_S);
        if (map != null) telemetry.addLine(map);
        telemetry.addLine("(GP2 LT + right stick click: all details)");
        telemetry.update();
    }

    private static double deadband(double v) {
        return Math.abs(v) < STICK_DEADBAND ? 0 : v;
    }
}
