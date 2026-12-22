package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.control.DriveAssist;
import org.firstinspires.ftc.teamcode.control.PathEvents;
import org.firstinspires.ftc.teamcode.control.PathFollower;
import org.firstinspires.ftc.teamcode.control.PathPlan;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;
import org.firstinspires.ftc.teamcode.subsystems.ShotZone;
import org.firstinspires.ftc.teamcode.tuning.BurstController;
import org.firstinspires.ftc.teamcode.tuning.OdometryStore;
import org.firstinspires.ftc.teamcode.tuning.PathLog;
import org.firstinspires.ftc.teamcode.tuning.PollenLog;
import org.firstinspires.ftc.teamcode.tuning.ShooterLog;
import org.firstinspires.ftc.teamcode.web.FieldStart;
import org.firstinspires.ftc.teamcode.web.FieldView;

import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Drives the path drawn on the field web page (http://192.168.43.1:8080/33541, "Edit path"), once. The path is saved on
 * the hub, so the page isn't needed to drive it. Put the robot on the page's INIT spot, facing the way it shows, press INIT, then START.
 *
 * On the way it does what the path says (control/PathEvents): intake and supply on the way to a point, and a burst at a
 * point: it stops, turns to the hive cell like the auto aim and shoots like gamepad 1's right trigger after A, with the speed for
 * the distance. Red or blue hive: the side of the field the INIT spot is on. The cell: the one that opens to where the robot stands.
 *
 * The motors stop at the end, when something is in the way for a second, when the robot is far
 * off the path, and while the position is unknown (it goes on when it is back).
 *
 * Writes /sdcard/FIRST/data/33541_path_<time>.csv; with bursts also the shooter and pollen logs, like TeleOp.
 */
@Autonomous(name = "33541 Auto: Drive Path", group = "33541")
public class Auto33541DrivePath extends LinearOpMode {

    @Override
    public void runOpMode() {
        // Statics survive between runs: switching them off in TeleOp must not leave them off here.
        MODEL_CONTROL = true;
        POSITION_HOLD = true;
        SHOT_SPEED_BY_DISTANCE = true;
        Robot robot = new Robot(hardwareMap);
        Localizer loc = robot.localizer;
        ElapsedTime sinceTold = new ElapsedTime();
        robot.shotLight.breatheUntilStart(this, () -> {              // waits for START; the page may still change the path
            if (sinceTold.seconds() < 0.25) return;
            sinceTold.reset();
            String problem = problem(robot);
            telemetry.addLine(problem != null ? "CAN'T DRIVE THE PATH: " + problem : describe(FieldView.getPath()));
            telemetry.addLine("  " + loc.describe());
            telemetry.update();
        });

        PathPlan plan = FieldView.getPath();
        FieldStart start = FieldView.getStart();
        String problem = problem(robot);
        if (isStopRequested() || problem != null) {
            robot.stopAll();
            tell(problem);
            return;
        }
        PathFollower follower = new PathFollower(plan);
        PathEvents events = new PathEvents(plan, follower);
        DriveAssist assist = new DriveAssist();
        BurstController burst = new BurstController();
        FeedControl feed = new FeedControl();
        PathLog log = new PathLog(AppUtil.ROBOT_DATA_DIR);
        ShooterLog shooterLog = plan.bursts() > 0 ? new ShooterLog(AppUtil.ROBOT_DATA_DIR) : null;
        PollenLog pollenLog = plan.bursts() > 0 ? new PollenLog(AppUtil.ROBOT_DATA_DIR) : null;
        burst.setPollenLog(pollenLog);
        ElapsedTime clock = new ElapsedTime();
        double last = 0, blindS = 0;
        int shot = -1;                                                     // the burst the next numbers are for
        double[] planned = {Double.NaN, Double.NaN};
        StringBuilder shots = new StringBuilder();
        FieldView.begin("33541 Auto: Drive Path");
        while (opModeIsActive() && (follower.getState() == PathFollower.State.DRIVING || follower.getState() == PathFollower.State.AT_SHOT)) {
            robot.update();
            double t = clock.seconds(), dt = Math.min(t - last, 0.1);
            last = t;
            if (shot != follower.getShot()) {                              // the next burst: which cell, and how far it will be
                shot = follower.getShot();
                assist.reset();
                if (shot < plan.bursts()) {
                    double[] place = plan.shotPlace(shot);
                    ShotZone zone = ShotZone.at(plan.blue, place[0], place[1], place[2]);
                    planned = new double[]{zone.distance, Math.toDegrees(zone.approach)};
                    robot.shotLight.select(plan.blue, ShotZone.isFarCell(plan.blue, place[0]));
                }
            }

            // ------------------------------------------------ drive, or stand and aim
            double[] power = {0, 0, 0}, pose = pose(loc, start);
            boolean atShot = follower.getState() == PathFollower.State.AT_SHOT, wrongWay = !loc.isDirectionOk() && !atShot;
            if (atShot) {
                assist.drive(0, 0, 0, feed.shooting, robot.shotLight.aim(loc), loc, robot.drive);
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
            if (!atShot) loc.setDriven(power[0] != 0 || power[1] != 0);

            // ------------------------------------------------ intake + supply + shooter
            boolean aimed = atShot && assist.isAimed() && Math.abs(loc.getOmega()) < HEADING_LOCK_RATE && loc.getSpeed() < HOLD_ENGAGE_SPEED_IPS;
            int counted = events.update(dt, aimed, feed.feeding, burst.getNextBall());
            if (counted >= 0) shots.append(shots.length() == 0 ? "" : " + ").append(counted);
            if (!events.isSpinning()) {
                if (robot.shooter.isEnabled()) robot.shooter.stop();
            } else if (!robot.shooter.isEnabled()) {
                robot.shooter.setTargetRpm(SHOOTER_NEAR_RPM);
                burst.setPreset(false);
            }
            double[] standing = atShot ? robot.shotLight.spot(loc) : null, spot = standing != null ? standing : planned;
            burst.setSpot(spot[0], spot[1]);
            feed.update(events.isLoading() || events.isFiring(), false, robot, burst);
            robot.shotLight.update(loc, burst.getShotStartRpm(robot.shooter.getTargetRpm()), burst.followsDistance(), burst.getShortRpm());
            robot.shotLight.publishView(robot.shooter.isEnabled());

            String state = wrongWay ? "stopped: " + loc.getPods().describe() : loc.hasPose() || atShot ? follower.describe() : "waiting: no position (Pinpoint)";
            if (events.isLoading() || events.isSpinning()) state += " | " + events.describe();
            int balls = robot.balls.size();
            if (shooterLog != null) {
                shooterLog.setExtra(robot.getVoltageRead(), robot.getKnownAmps(), pose[0], pose[1], Math.toDegrees(pose[2]), atShot ? assist.getState() : "path");
                shooterLog.setSupply(robot.supply.getPower() == 0 ? 0 : robot.supply.getRpm(), robot.supply.getPower());   // off = not read, as in TeleOp
                shooterLog.setDrive(robot.drive.getPowerForward(), -robot.drive.getPowerLeft(), robot.drive.getPowerTurn());
                shooterLog.setSpeeds(loc.getSpeeds());
                shooterLog.setFixes(loc.getFixes());
                shooterLog.setBalls(robot.balls.isReading() ? robot.balls.getReading() : null, balls);
                shooterLog.log(t, "AUTO", robot.shooter.getPower(), robot.getVoltage(), robot.shooter.getCurrentRpm(),
                        robot.shooter.isEnabled() ? robot.shooter.getTargetRpm() : 0, feed.feeding, burst.getLogBurst(), burst.getNextBall(), burst.getLastExit(),
                        burst.getCurrentAim(), burst.isDisturbed(), burst.getLastHitGapMs(), feed.supply);
            }
            log.log(t, wrongWay ? "WRONG_WAY" : loc.hasPose() ? follower.getState().name() : "NO_POSITION", follower.getDone(), follower.getOff(), pose,
                    follower.getTarget(), follower.getWantedIps(), loc.getVx(), loc.getVy(), loc.getOmega(), power, robot.getVoltage(), loc.getFixes(),
                    events.describe(), robot.shooter.getCurrentRpm(), burst.getCurrentAim(), burst.getNextBall(), balls);
            loc.publishView(state);
            telemetry.addData("Path", state);
            telemetry.addData("On the field", "x %.1f  y %.1f in  %.0f deg", pose[0], pose[1], Math.toDegrees(Localizer.wrap(pose[2])));
            if (plan.bursts() > 0) {
                telemetry.addData("Shooter", feed.spinWait ? burst.spinUpStatus(feed.sinceTrigger()) : robot.shooter.getStatus());
                telemetry.addData("Shot light", robot.shotLight.describe());
            }
            telemetry.addData("Supply", robot.supply.getStatus());
            telemetry.addData("Balls", robot.balls.getStatus());
            telemetry.addData("Battery", "%.2f V", robot.getVoltage());
            telemetry.update();
            if (wrongWay) break;
        }
        double t = clock.seconds();
        robot.stopAll();
        log.close();
        if (shooterLog != null) shooterLog.close();
        if (pollenLog != null) pollenLog.close();
        FieldView.end();
        tell(String.format(Locale.US, "%s | %.1f s (planned %.1f)%s%s", !loc.isDirectionOk() ? loc.getPods().describe() : follower.describe(), t, plan.seconds,
                shots.length() > 0 ? " | pollen counted: " + shots : "",
                blindS > 0 ? String.format(Locale.US, " | %.1f s without a position", blindS) : ""));
    }

    /** The robot on the field: the Limelight's, else counted from the INIT spot. */
    private static double[] pose(Localizer loc, FieldStart start) {
        if (loc.isOnField()) return loc.getFieldPose();
        double x = loc.getOdomX(), y = loc.getOdomY();
        return new double[]{start.fieldX(x, y), start.fieldY(x, y), start.heading + loc.getOdomHeading()};
    }

    /** Why it can't drive, null = it can. */
    private static String problem(Robot robot) {
        if (FieldView.getPath() == null) return "no path. Draw one on the field web page (Edit path)";
        if (!robot.drive.isAvailable()) return robot.drive.getMissing() + " not in the robot configuration";
        if (!robot.localizer.isSetUp() || !OdometryStore.checked) return "run '33541 Odometry Setup' first (it checks which way the pods count)";
        return null;
    }

    private static String describe(PathPlan plan) {
        FieldStart start = FieldView.getStart();
        if (plan == null || start == null) return "";
        String events = plan.bursts() == 0 ? "" : String.format(Locale.US, ", %d burst%s at the %s hive", plan.bursts(), plan.bursts() == 1 ? "" : "s", plan.blue ? "BLUE" : "RED");
        if (plan.hasIntake()) events += ", intake on the way";
        return String.format(Locale.US, "READY: %.0f in, about %.1f s%s%s\nThe robot must stand at x %d, y %d, facing %d deg (the page's INIT spot).",
                plan.length(), plan.seconds, events, plan.warning.isEmpty() ? "" : "\n!! IT " + plan.warning.toUpperCase(Locale.US), start.x, start.y, start.degrees);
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
