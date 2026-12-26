package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.control.Auto;
import org.firstinspires.ftc.teamcode.control.DriveAssist;
import org.firstinspires.ftc.teamcode.control.PathEvents;
import org.firstinspires.ftc.teamcode.control.PathFollower;
import org.firstinspires.ftc.teamcode.control.PathPlan;
import org.firstinspires.ftc.teamcode.subsystems.HiveTips;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;
import org.firstinspires.ftc.teamcode.subsystems.ShotZone;
import org.firstinspires.ftc.teamcode.tuning.AutoStore;
import org.firstinspires.ftc.teamcode.tuning.BurstController;
import org.firstinspires.ftc.teamcode.tuning.OdometryStore;
import org.firstinspires.ftc.teamcode.tuning.PathLog;
import org.firstinspires.ftc.teamcode.tuning.PollenLog;
import org.firstinspires.ftc.teamcode.tuning.ShooterLog;
import org.firstinspires.ftc.teamcode.web.FieldView;

import java.util.List;
import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * The autonomous. It drives one auto (control/Auto): one that comes with the code, or one drawn on the field web page. All of them are
 * saved on the hub, the page isn't needed in a match. Afterwards the Driver Station has "33541 TeleOp" ready, and TeleOp knows
 * where the robot stands.
 *
 * After INIT, before START, with gamepad 1 or 2 (the choice is kept for the next time):
 *   dpad up / down      another auto                 X / B    for the blue / the red alliance
 *   dpad left / right   start delay -1 / +1 s        Y        this time at half speed, to try it out
 * The screen shows how the robot must stand, what the auto scores and takes, and what is wrong ("!!").
 *
 * On the way it does what the auto says (control/PathEvents): intake and supply on the way to a point, flower arms, waits, and bursts: it stops,
 * turns to the hive cell like the auto aim and shoots like gamepad 1's right trigger after A, with the speed for the distance.
 *  - Something in the way: motors off for a moment, then it tries again.
 *  - Time runs out: it leaves the burst or the wait so that it still gets to its last point. All motors are off
 *    AUTO_STOP_S after START.
 *  - No position (Pinpoint silent, no Odometry Setup) or no drive: it doesn't move, but shoots the burst at the start.
 *  - The position is gone on the way: it stands until it is back.
 *
 * Writes /sdcard/FIRST/data/33541_path_<time>.csv; with bursts also the shooter and pollen logs, like TeleOp.
 */
@Autonomous(name = "33541 Auto", group = "33541", preselectTeleOp = "33541 TeleOp")
public class Auto33541 extends LinearOpMode {

    // the choice, before START
    private String name;
    private boolean blue, halfSpeed = false;
    private int delay;
    private final Gamepad[] before = {new Gamepad(), new Gamepad()};

    @Override
    public void runOpMode() {
        // Statics survive between runs: switching them off in TeleOp must not leave them off here.
        MODEL_CONTROL = true;
        POSITION_HOLD = true;
        SHOT_SPEED_BY_DISTANCE = true;
        Robot robot = new Robot(hardwareMap);
        AutoStore.load(true);
        BurstController burst = new BurstController();                      // now: it takes ~0.5 s on the hub, that was lost after START until 25 Dec
        name = AutoStore.getChosen().name;
        blue = AutoStore.isBlue();
        delay = AutoStore.getDelay();
        int[] revision = {AutoStore.getRevision()};
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        ElapsedTime sinceTold = new ElapsedTime();
        robot.light.breatheUntilStart(this, () -> {
            robot.localizer.askAgain();                                    // (also with START pressed: it stands until the gyro is ready)
            robot.look();
            robot.gate.update(false, false);
            robot.localizer.setStart(chosen().start, true);
            robot.localizer.setWallButton(gamepad1.left_stick_button);
            if (AutoStore.getRevision() != revision[0]) {                  // changed on the page
                revision[0] = AutoStore.getRevision();
                name = AutoStore.getChosen().name;
                blue = AutoStore.isBlue();
                delay = AutoStore.getDelay();
            }
            if (choose(gamepad1, before[0]) | choose(gamepad2, before[1])) {
                AutoStore.choose(name, blue, delay);
                revision[0] = AutoStore.getRevision();
            } else if (sinceTold.seconds() < 0.2) return;
            sinceTold.reset();
            screen(robot);
        });
        if (isStopRequested()) {
            robot.stopAll();
            return;
        }
        ElapsedTime clock = new ElapsedTime();                              // since START
        String problem = problem(robot);
        Auto auto = chosen(), can = problem == null ? auto : auto.onlyShoot();
        if (can == null) {
            robot.stopAll();
            tell("IT STANDS: " + problem);
            return;
        }
        FieldView.begin("33541 Auto: " + auto.name + (blue ? " (blue)" : " (red)"), auto.start);
        String result;
        if (delay > 0 && !waitFor(robot, clock, delay)) result = "stopped";
        else result = run(robot, can, clock, burst);
        robot.stopAll();
        FieldView.end();
        tell((problem == null ? "" : "ONLY SHOT: " + problem + "\n") + result);
    }

    // ------------------------------------------------------------------ before START

    private Auto chosen() {
        Auto auto = AutoStore.find(name);
        if (auto == null) auto = AutoStore.getChosen();
        auto = auto.forAlliance(blue);
        return halfSpeed ? auto.atSpeed(50) : auto;
    }

    /** The buttons; true: the choice changed. */
    private boolean choose(Gamepad now, Gamepad was) {
        boolean changed = false;
        int step = (now.dpad_down && !was.dpad_down ? 1 : 0) - (now.dpad_up && !was.dpad_up ? 1 : 0);
        if (step != 0) {
            List<Auto> all = AutoStore.all();
            int at = 0;
            for (int i = 0; i < all.size(); i++) if (all.get(i).name.equals(name)) at = i;
            name = all.get((at + step + all.size()) % all.size()).name;
            changed = true;
        }
        int more = (now.dpad_right && !was.dpad_right ? 1 : 0) - (now.dpad_left && !was.dpad_left ? 1 : 0);
        if (more != 0) {
            delay = Math.max(0, Math.min(AutoStore.MAX_DELAY_S, delay + more));
            changed = true;
        }
        if (now.x && !was.x) { blue = true; changed = true; }
        // START + B is how the Driver Station gives gamepad 2 its number
        if (now.b && !was.b && !now.start) { blue = false; changed = true; }
        if (now.y && !was.y) halfSpeed = !halfSpeed;
        was.copy(now);
        return changed;
    }

    /** Why it can't drive, null = it can. */
    private static String problem(Robot robot) {
        if (!robot.drive.isAvailable()) return robot.drive.getMissing() + " not in the robot configuration";
        if (!robot.localizer.isSetUp() || !OdometryStore.checked) return "run '33541 Odometry Setup' first (it checks which way the pods count)";
        return null;
    }

    private void screen(Robot robot) {
        Auto auto = chosen();
        PathPlan plan = auto.plan();
        List<Auto> all = AutoStore.all();
        int at = 0;
        for (int i = 0; i < all.size(); i++) if (all.get(i).name.equals(auto.name)) at = i;
        telemetry.addLine(String.format(Locale.US, "33541 AUTO  %s", blue ? "BLUE" : "RED"));
        telemetry.addLine(String.format(Locale.US, "> %s   (%d of %d)", auto.name, at + 1, all.size()));
        telemetry.addLine(String.format(Locale.US, "  %s | %.1f of 30 s | start delay %d s%s", Auto.score(plan), delay + plan.seconds, delay, halfSpeed ? " | HALF SPEED" : ""));
        telemetry.addLine("  " + auto.placement());
        telemetry.addLine();

        String problem = problem(robot);
        boolean fine = true;
        if (problem != null) fine = warn((auto.onlyShoot() != null ? "IT ONLY SHOOTS, NO DRIVING: " : "IT WILL STAND STILL: ") + problem);
        else if (!robot.localizer.hasPose()) fine = warn("No position yet: Pinpoint " + robot.localizer.describe());
        else if (Math.hypot(robot.localizer.getOdomX(), robot.localizer.getOdomY()) > 2 || Math.abs(robot.localizer.getOdomHeading()) > Math.toRadians(4))
            fine = warn("MOVED since INIT. If it stands on its spot only now: STOP, then INIT again");
        double[] sees = robot.localizer.getElsewhere();
        if (sees != null) fine = warn(String.format(Locale.US, "THE CAMERA sees it at x %.0f, y %.0f, %.0f deg, not where this auto starts: right spot? right alliance?", sees[0], sees[1], Math.toDegrees(sees[2])));
        if (robot.getVoltage() < AUTO_BATTERY_V) fine = warn(String.format(Locale.US, "BATTERY %.1f V: put in a full one", robot.getVoltage()));
        if (!plan.warning.isEmpty()) fine = warn("This auto " + plan.warning);
        if (!plan.startNote.isEmpty()) fine = warn("Not allowed in a match: " + plan.startNote + " (G304)");
        if (delay + plan.seconds > PathPlan.AUTO_S && plan.seconds <= PathPlan.AUTO_S)
            fine = warn(delay + plan.seconds - plan.loadWaits() > PathPlan.AUTO_S ? "The start delay is too long: it won't finish" : "The start delay leaves less time to load");
        if (fine) telemetry.addLine(String.format(Locale.US, "OK  position%s, path, battery %.1f V", robot.localizer.isOnField() ? " (by the camera)" : robot.localizer.hasCamera() ? " (its spot, not the camera)" : "", robot.getVoltage()));
        if (robot.localizer.hasCamera() && !robot.localizer.isOnField() && sees == null) telemetry.addLine("    Camera: " + robot.localizer.describeCamera());
        if (!robot.localizer.describeMovedStart().isEmpty()) {
            telemetry.addLine(robot.localizer.describeMovedStart() + ": it drives to its path from there");
            telemetry.addLine("  Flat on the wall and right there? Hold GP1 left stick down");
        }
        telemetry.addLine();
        telemetry.addLine("dpad up/down: auto   left/right: delay");
        telemetry.addLine("X: blue   B: red   Y: half speed");
        telemetry.update();
    }

    private boolean warn(String text) {
        telemetry.addLine("!! " + text);
        return false;
    }

    // ------------------------------------------------------------------ after START

    private boolean waitFor(Robot robot, ElapsedTime clock, double seconds) {
        while (opModeIsActive() && clock.seconds() < seconds) {
            robot.update();
            robot.localizer.publishView("start delay");
            telemetry.addLine(String.format(Locale.US, "Starts in %.1f s", seconds - clock.seconds()));
            telemetry.update();
        }
        return opModeIsActive();
    }

    /** Drives it; returns how it went. */
    private String run(Robot robot, Auto auto, ElapsedTime clock, BurstController burst) {
        Localizer loc = robot.localizer;
        PathPlan plan = auto.plan();
        PathFollower follower = new PathFollower(plan);
        PathEvents events = new PathEvents(plan, follower);
        DriveAssist assist = new DriveAssist();
        FeedControl feed = new FeedControl();
        PathLog log = new PathLog(AppUtil.ROBOT_DATA_DIR);
        ShooterLog shooterLog = plan.bursts() > 0 ? new ShooterLog(AppUtil.ROBOT_DATA_DIR) : null;
        PollenLog pollenLog = plan.bursts() > 0 ? new PollenLog(AppUtil.ROBOT_DATA_DIR) : null;
        burst.setPollenLog(pollenLog);
        ElapsedTime sinceTold = new ElapsedTime();
        HiveTips tips = new HiveTips();
        double last = clock.seconds(), blindS = 0;
        int stop = -1;                                                     // the stop the next numbers are for
        double[] planned = {Double.NaN, Double.NaN};
        StringBuilder shots = new StringBuilder();
        String words = "";
        boolean wrongWay = false;
        while (opModeIsActive() && clock.seconds() < AUTO_STOP_S && !wrongWay
                && (follower.getState() == PathFollower.State.DRIVING || follower.getState() == PathFollower.State.AT_STOP)) {
            robot.update();
            double t = clock.seconds(), dt = Math.min(t - last, 0.1);
            last = t;
            if (stop != follower.getStop()) {                              // the next burst: which cell, and how far it will be
                stop = follower.getStop();
                assist.reset();
                int next = plan.nextShot(stop);
                if (next >= 0) {
                    double[] place = plan.stopPlace(next);
                    ShotZone zone = ShotZone.at(plan.blue, place[0], place[1], place[2]);
                    planned = new double[]{zone.distance, Math.toDegrees(zone.approach)};
                    robot.shotLight.select(plan.blue, ShotZone.isFarCell(plan.blue, place[0]));
                }
            }

            // ------------------------------------------------ drive, or stand and aim
            double[] power = {0, 0, 0}, pose = loc.fromStart(auto.start);
            boolean atStop = follower.getState() == PathFollower.State.AT_STOP;
            wrongWay = !loc.isDirectionOk() && !atStop;
            if (atStop) {
                // to the hive where it shoots; else as it was drawn (the hold alone would keep a turn that isn't over yet)
                double[] turn = plan.nextShot(stop) == stop ? robot.shotLight.aim(loc, feed.shooting)
                        : loc.hasPose() ? new double[]{Localizer.wrap(plan.stopPlace(stop)[2] - pose[2]), 0} : null;
                double[] push = events.isPressing() && loc.hasPose() ? follower.press(pose[0], pose[1], pose[2], events.isLettingGo()) : null;
                if (push != null) assist.press(push, turn, loc, robot.drive);
                else assist.drive(0, 0, 0, feed.shooting, turn, loc, robot.drive);
                power = new double[]{robot.drive.getPowerForward(), robot.drive.getPowerLeft(), -robot.drive.getPowerTurn()};
            } else if (wrongWay || !loc.hasPose()) {
                robot.drive.stop();
                follower.paused();
                blindS += dt;
            } else {
                power = follower.update(dt, pose[0], pose[1], pose[2], loc.getVx(), loc.getVy(), loc.getOmega(), robot.getVoltage(), loc.getPods());
                if (follower.getState() == PathFollower.State.DRIVING) robot.drive.driveRobotCentric(power[0], -power[1], -power[2]);
                else robot.drive.stop();
            }
            if (!atStop) loc.setDriven(power[0] != 0 || power[1] != 0);
            if (loc.hasPose()) loc.keepForTeleOp(pose, plan.blue);

            // ------------------------------------------------ intake + supply + shooter + flower arms
            boolean aimed = atStop && (assist.isAimed() && Math.abs(loc.getOmega()) < HEADING_LOCK_RATE && loc.getSpeed() < HOLD_ENGAGE_SPEED_IPS
                    || plan.length() == 0 && !loc.hasPose());                                    // it can't aim: as it was put there
            int counted = events.update(dt, aimed, feed.feeding, burst.getNextBall(), AUTO_STOP_S - t,
                    robot.balls.isReading() ? robot.balls.size() : -1);
            if (counted >= 0) shots.append(shots.length() == 0 ? "" : " + ").append(counted);
            if (!events.isSpinning()) {
                if (robot.shooter.isEnabled()) robot.shooter.stop();
            } else if (!robot.shooter.isEnabled()) {
                robot.shooter.setTargetRpm(SHOOTER_NEAR_RPM);
                burst.setPreset(false);
            }
            robot.flowers.setDown(events.isArmsDown());
            double[] standing = atStop ? robot.shotLight.spot(loc) : null, spot = standing != null ? standing : planned;
            burst.setSpot(spot[0], spot[1]);
            feed.update(events.isLoading() || events.isFiring(), false, robot, burst);
            robot.shotLight.setAhead(burst.aheadOfTables());
            robot.shotLight.update(loc, burst.getShotStartRpm(robot.shooter.getTargetRpm()), burst.followsDistance(), burst.getShortRpm(), burst.isBatteryLow());
            robot.showLight(feed.feeding || robot.shooter.isReady() || burst.isStartReady());

            tips.update(t, loc.getPictures(), loc.getHiveUp(false), loc.getHiveUp(true), burst.getShot(), burst.getLiveCount() > 0 ? burst.getLiveCount() : burst.getLastCounted());

            // ------------------------------------------------ logs, page, Driver Station
            int balls = robot.balls.size();
            if (shooterLog != null) {
                shooterLog.setExtra(robot.getVoltageRead(), robot.getKnownAmps(), pose[0], pose[1], Math.toDegrees(pose[2]), atStop ? assist.getState() : "path");
                shooterLog.setSupply(robot.supply.getPower() == 0 ? 0 : robot.supply.getRpm(), robot.supply.getPower(), robot.intake.getPower());   // off = not read, as in TeleOp
                shooterLog.setDrive(robot.drive.getPowerForward(), -robot.drive.getPowerLeft(), robot.drive.getPowerTurn());
                shooterLog.setSpeeds(loc.getSpeeds());
                shooterLog.setFixes(loc.getFixes());
                shooterLog.setCamera(loc.getCamera());
                shooterLog.setMatch(robot.gate.isOpen(), robot.shotLight.getCell(), loc.hasPose() ? pose : null, robot.light.getSign().name());
                shooterLog.setHive(tips.getUp(plan.blue), tips.getTips(plan.blue));
                shooterLog.setBalls(robot.balls.isReading() ? robot.balls.getReading() : null, balls);
                shooterLog.log(t, "AUTO", robot.shooter.getPower(), robot.getVoltage(), robot.shooter.getCurrentRpm(),
                        robot.shooter.isEnabled() ? robot.shooter.getTargetRpm() : 0, feed.feeding, burst.getLogBurst(), burst.getNextBall(), burst.getLastExit(),
                        burst.getCurrentAim(), burst.isDisturbed(), burst.getLastHitGapMs(), feed.supply);
            }
            log.log(t, wrongWay ? "WRONG_WAY" : loc.hasPose() ? follower.getState().name() : "NO_POSITION", follower.getDone(), follower.getOff(), pose,
                    follower.getTarget(), follower.getWantedIps(), loc.getVx(), loc.getVy(), loc.getOmega(), power, robot.getVoltage(), loc.getFixes(),
                    events.describe(), robot.shooter.getCurrentRpm(), burst.getCurrentAim(), burst.getNextBall(), balls);
            boolean tell = sinceTold.seconds() >= 0.1;                     // the words cost time: ten times a second is enough
            if (tell) words = (wrongWay ? "stopped: " + loc.getPods().describe() : loc.hasPose() || atStop ? follower.describe() : "waiting: no position (Pinpoint)")
                    + " | " + events.describe();
            loc.publishView(words);
            FieldView.setRobot(robot.getVoltage(), balls, robot.light.getSign());
            if (!tell) continue;
            sinceTold.reset();
            robot.shotLight.publishView(robot.shooter.isEnabled());
            telemetry.addData(auto.name, "%.1f of 30 s", t);
            telemetry.addData("Path", words);
            telemetry.addData("On the field", "x %.1f  y %.1f in  %.0f deg", pose[0], pose[1], Math.toDegrees(Localizer.wrap(pose[2])));
            if (plan.bursts() > 0) telemetry.addData("Shooter", feed.spinWait ? burst.spinUpStatus(feed.sinceTrigger()) : robot.shooter.getStatus());
            telemetry.addData("Balls", robot.balls.getStatus());
            telemetry.addData("Hive", tips.describe(plan.blue));
            telemetry.addData("Light", robot.light.describe());
            telemetry.addData("Battery", "%.2f V", robot.getVoltage());
            telemetry.update();
        }
        double t = clock.seconds();
        robot.stopAll();
        tips.keep(plan.blue, System.nanoTime());                           // TeleOp goes on counting
        log.close();
        if (shooterLog != null) shooterLog.close();
        if (pollenLog != null) pollenLog.close();
        return String.format(Locale.US, "%s | %.1f s (planned %.1f)%s%s%s", wrongWay ? loc.getPods().describe() : follower.describe(), t, delay + plan.seconds,
                shots.length() > 0 ? " | pollen counted: " + shots : "",
                events.isCut() ? " | a stop was cut short, the time ran out" : "",
                blindS > 0 ? String.format(Locale.US, " | %.1f s without a position", blindS) : "");
    }

    /** Keeps the result on the screen until Auto ends. */
    private void tell(String text) {
        while (opModeIsActive()) {
            telemetry.addLine(text);
            telemetry.update();
            sleep(100);
        }
    }
}
