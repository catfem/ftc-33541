package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.tuning.BurstController;
import org.firstinspires.ftc.teamcode.tuning.PollenLog;
import org.firstinspires.ftc.teamcode.tuning.ShooterLog;
import org.firstinspires.ftc.teamcode.web.FieldView;

import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Starter auto (no drivetrain): spin up from rest, then shoot the preloaded pollen.
 *
 * AUTO_BURST true (default): the TeleOp burst, its right trigger held from the start
 * (FeedControl + BurstController): start speed from the scoring window for SHOOTER_AUTO_RPM's
 * preset, then the supply at full power with no stops. Done AFTER_LAST_S after the 4th pollen is counted, or
 * AUTO_FEED_TIME after the supply started (fewer preloaded, or one not counted).
 * AUTO_BURST false: fixed times, AUTO_SPINUP_TIME of spin-up, then AUTO_FEED_TIME of feeding.
 *
 * Nothing learns here (no gamepad 2 reports in Auto). Writes a shooter log like TeleOp (stage AUTO).
 */
@Autonomous(name = "33541 Auto: Shoot Preload", group = "33541")
public class Auto33541ShootPreload extends LinearOpMode {

    /** After the 4th pollen is counted, feed on this long: a pollen counted twice still goes out. */
    private static final double AFTER_LAST_S = 0.5;

    @Override
    public void runOpMode() {
        // Statics survive between runs: switching it off in TeleOp must not leave model control OFF.
        MODEL_CONTROL = true;
        Robot robot = new Robot(hardwareMap);
        BurstController burst = new BurstController();
        FeedControl feed = new FeedControl();

        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        telemetry.addLine("33541 Auto ready: Shoot Preload, " + (AUTO_BURST ? "TeleOp burst" : "fixed times"));
        telemetry.addLine("  " + robot.shooter.model.describe());
        if (AUTO_BURST) telemetry.addLine("  " + burst.describeWindow(SHOOTER_AUTO_RPM));
        telemetry.update();
        robot.shotLight.breatheUntilStart(this);      // waits for START

        ElapsedTime clock = new ElapsedTime();
        ShooterLog log = new ShooterLog(AppUtil.ROBOT_DATA_DIR);
        PollenLog pollenLog = new PollenLog(AppUtil.ROBOT_DATA_DIR);
        burst.setPollenLog(pollenLog);
        FieldView.begin("33541 Auto: Shoot Preload");
        robot.shooter.setTargetRpm(SHOOTER_AUTO_RPM);
        double feedStart = -1, allCounted = -1, t = 0;
        boolean done = false;

        while (opModeIsActive() && !done) {
            robot.update();
            t = clock.seconds();
            boolean feeding;
            int supply;
            String state;
            if (AUTO_BURST) {
                feed.update(true, false, robot, burst);          // right trigger held
                feeding = feed.feeding;
                supply = feed.supply;
                if (feeding && feedStart < 0) feedStart = t;
                if (burst.getNextBall() >= 4 && allCounted < 0) allCounted = t;
                done = (allCounted >= 0 && t - allCounted >= AFTER_LAST_S)
                        || (feedStart >= 0 && t - feedStart >= AUTO_FEED_TIME);
                state = feed.spinWait ? burst.spinUpStatus(feed.sinceTrigger())
                        : String.format(Locale.US, "FEEDING, %d pollen counted", burst.getNextBall());
            } else {
                feeding = t >= AUTO_SPINUP_TIME;
                robot.intake.stop();          // intake off while shooting: power for supply + shooter
                if (feeding) robot.supply.feed(); else robot.supply.stop();
                supply = feeding ? 1 : 0;
                done = t >= AUTO_SPINUP_TIME + AUTO_FEED_TIME;
                state = feeding ? "FEEDING" : "spin-up";
            }

            log.log(t, "AUTO", robot.shooter.getPower(), robot.getVoltage(),
                    robot.shooter.getCurrentRpm(), robot.shooter.getTargetRpm(), feeding,
                    burst.getLogBurst(), burst.getNextBall(), burst.getLastExit(),
                    burst.getCurrentAim(), burst.isDisturbed(), burst.getLastHitGapMs(), supply);

            robot.localizer.publishView("auto: " + state);
            telemetry.addData("Auto", state);
            telemetry.addData("Shooter", "%.0f rpm, target %.0f, power %.2f",
                    robot.shooter.getCurrentRpm(), robot.shooter.getTargetRpm(), robot.shooter.getPower());
            telemetry.addData("Battery", "%.2f V", robot.getVoltage());
            if (AUTO_BURST) burst.addTelemetry(telemetry, robot.shooter.model);
            telemetry.update();
        }

        FieldView.end();
        robot.stopAll();
        log.close();
        pollenLog.close();
        if (!done) return;                     // stopped from the Driver Station
        // Keep the result on the screen until Auto ends.
        String result = AUTO_BURST
                ? (allCounted >= 0
                    ? String.format(Locale.US, "Done: 4 pollen counted, the last %.1f s after start", allCounted)
                    : String.format(Locale.US, "Done: %d pollen counted in %.1f s of feeding", burst.getNextBall(), AUTO_FEED_TIME))
                : String.format(Locale.US, "Done: fed %.1f s", AUTO_FEED_TIME);
        while (opModeIsActive()) {
            telemetry.addLine(result);
            telemetry.update();
            sleep(100);
        }
    }
}
