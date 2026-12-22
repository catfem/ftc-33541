package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.control.PathFollower;
import org.firstinspires.ftc.teamcode.control.PathPlan;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;
import org.firstinspires.ftc.teamcode.tuning.OdometryStore;
import org.firstinspires.ftc.teamcode.tuning.PathLog;
import org.firstinspires.ftc.teamcode.web.FieldStart;
import org.firstinspires.ftc.teamcode.web.FieldView;

import java.util.Locale;

/**
 * Drives the path drawn on the field web page (http://192.168.43.1:8080/33541, "Edit path"), once. The path is saved on
 * the hub, so the page isn't needed to drive it. Put the robot on the page's INIT spot, facing the way it shows, press INIT, then START.
 *
 * It only drives: no intake, no shooter. The motors stop at the end, when something is in the way for a second, when the robot is far
 * off the path, and while the position is unknown (it goes on when it is back).
 *
 * Writes /sdcard/FIRST/data/33541_path_<time>.csv.
 */
@Autonomous(name = "33541 Auto: Drive Path", group = "33541")
public class Auto33541DrivePath extends LinearOpMode {

    @Override
    public void runOpMode() {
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
        PathLog log = new PathLog(AppUtil.ROBOT_DATA_DIR);
        ElapsedTime clock = new ElapsedTime();
        double last = 0, blindS = 0;
        FieldView.begin("33541 Auto: Drive Path");
        while (opModeIsActive() && follower.getState() == PathFollower.State.DRIVING) {
            robot.update();
            double t = clock.seconds(), dt = Math.min(t - last, 0.1);
            last = t;
            double[] power = {0, 0, 0}, pose = pose(loc, start);
            boolean wrongWay = !loc.isDirectionOk();
            if (wrongWay || !loc.hasPose()) {
                robot.drive.stop();
                follower.paused();
                blindS += dt;
            } else {
                power = follower.update(dt, pose[0], pose[1], pose[2], loc.getVx(), loc.getVy(), loc.getOmega(), robot.getVoltage(), loc.getPods());
                if (follower.getState() == PathFollower.State.DRIVING) robot.drive.driveRobotCentric(power[0], -power[1], -power[2]);
                else robot.drive.stop();
            }
            loc.setDriven(power[0] != 0 || power[1] != 0);

            String state = wrongWay ? "stopped: " + loc.getPods().describe() : loc.hasPose() ? follower.describe() : "waiting: no position (Pinpoint)";
            log.log(t, wrongWay ? "WRONG_WAY" : loc.hasPose() ? follower.getState().name() : "NO_POSITION", follower.getDone(), follower.getOff(), pose,
                    follower.getTarget(), follower.getWantedIps(), loc.getVx(), loc.getVy(), loc.getOmega(), power, robot.getVoltage(), loc.getFixes());
            loc.publishView(state);
            telemetry.addData("Path", state);
            telemetry.addData("On the field", "x %.1f  y %.1f in  %.0f deg", pose[0], pose[1], Math.toDegrees(Localizer.wrap(pose[2])));
            telemetry.addData("Battery", "%.2f V", robot.getVoltage());
            telemetry.update();
            if (wrongWay) break;
        }
        double t = clock.seconds();
        log.close();
        robot.stopAll();
        FieldView.end();
        tell(String.format(Locale.US, "%s | %.1f s (planned %.1f)%s", !loc.isDirectionOk() ? loc.getPods().describe() : follower.describe(), t, plan.seconds,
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
        return String.format(Locale.US, "READY: %.0f in, about %.1f s%s\nThe robot must stand at x %d, y %d, facing %d deg (the page's INIT spot).",
                plan.length(), plan.seconds, plan.warning.isEmpty() ? "" : "\n!! IT " + plan.warning.toUpperCase(Locale.US), start.x, start.y, start.degrees);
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
