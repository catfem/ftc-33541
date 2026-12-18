package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.tuning.BallReport;
import org.firstinspires.ftc.teamcode.tuning.BurstController;
import org.firstinspires.ftc.teamcode.tuning.ShooterCalibrator;
import org.firstinspires.ftc.teamcode.tuning.ShooterLog;

import java.io.File;
import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * SHOOTER TEST + LOG + CALIBRATE. Every loop is written to
 * /sdcard/FIRST/data/33541_shooter_<date>_<time>.csv, and at the end the flywheel model and the
 * burst gap are calibrated from that log and saved. Run it after anything on the shooter changed
 * (roller, motor, chain, friction): the robot never re-learns the flywheel by itself.
 *
 *   1. STEP   (press A)  flywheel only, no pollen needed: open-loop power steps + coasting.
 *                        This is what measures the motor + flywheel physics.
 *   2. HOLD              normal speed control at the A speed, 2.5 s.
 *   3. BURSTS            load pollen, hold RIGHT TRIGGER for a burst (exactly like TeleOp).
 *                        X = shooter off / on (to load), left trigger = reverse,
 *                        dpad up/down = target RPM, dpad right = nonstop feed (FTC 16010's
 *                        way) on / off. Shoot as many bursts as you like.
 *                        GAMEPAD 2 after each burst: report every pollen IN / LOW / HIGH
 *                        (same as TeleOp, it is learned the same way).
 *   4. B = DONE          log closed, calibrated from it, saved. Results on screen.
 * Stopping the OpMode early still closes the log and calibrates.
 */
@TeleOp(name = "33541 Shooter Test + Log", group = "33541")
public class ShooterTest33541 extends LinearOpMode {

    private enum Stage { WAIT, STEP, HOLD, BURST, DONE }

    // Open-loop power steps {power, seconds}: rises, full power, coast, re-spin, mid power.
    private static final double[][] STEPS = {
            {0.35, 1.5}, {0.60, 1.5}, {0.85, 1.5}, {1.00, 2.0},
            {0.00, 1.5}, {1.00, 1.5}, {0.50, 1.5}, {0.75, 1.5}, {0.00, 1.0}};

    @Override
    public void runOpMode() {
        // Statics survive between runs: the test burst is the burst as built (not TeleOp's dpad left).
        MODEL_CONTROL = true;
        BURST_AIMED = BURST_AIMED_AS_BUILT;
        BURST_NONSTOP = false;
        BURST_FAST = false;                    // as TeleOp: every run starts with the aimed burst
        Robot robot = new Robot(hardwareMap);
        BurstController burst = new BurstController();
        FeedControl feed = new FeedControl();
        BallReport ballReport = new BallReport();
        Gamepad prev = new Gamepad();
        ElapsedTime clock = new ElapsedTime();
        ElapsedTime stageTimer = new ElapsedTime();
        Stage stage = Stage.WAIT;
        int step = 0;
        ShooterLog log = null;
        ShooterCalibrator.Result result = null;
        String applied = "";

        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        telemetry.addLine("SHOOTER TEST + LOG");
        telemetry.addLine("Press START, then A for the step test.");
        telemetry.addLine("The flywheel will run up to FULL power. Keep hands clear.");
        telemetry.addLine(robot.shooter.model.describe());
        telemetry.update();
        waitForStart();
        clock.reset();

        while (opModeIsActive()) {
            robot.update();
            String report = null;

            switch (stage) {
                case WAIT:
                    if (gamepad1.a && !prev.a) {
                        log = new ShooterLog(AppUtil.ROBOT_DATA_DIR);
                        robot.shooter.setTargetRpm(SHOOTER_NEAR_RPM);
                        stage = Stage.STEP;
                        step = 0;
                        stageTimer.reset();
                    }
                    break;

                case STEP:
                    robot.shooter.setPlannedPower(STEPS[step][0]);   // open loop
                    if (stageTimer.seconds() > STEPS[step][1]) {
                        step++;
                        stageTimer.reset();
                        if (step >= STEPS.length) {
                            robot.shooter.setPlannedPower(Double.NaN);
                            stage = Stage.HOLD;
                        }
                    }
                    break;

                case HOLD:
                    if (stageTimer.seconds() > 2.5) {
                        stage = Stage.BURST;
                        gamepad1.rumble(300);
                    }
                    break;

                case BURST: {
                    if (gamepad1.x && !prev.x) {
                        if (robot.shooter.isEnabled()) robot.shooter.stop();
                        else robot.shooter.setTargetRpm(SHOOTER_NEAR_RPM);
                    }
                    if (gamepad1.dpad_up && !prev.dpad_up && robot.shooter.isEnabled())
                        robot.shooter.adjustTargetRpm(SHOOTER_RPM_STEP);
                    if (gamepad1.dpad_down && !prev.dpad_down && robot.shooter.isEnabled())
                        robot.shooter.adjustTargetRpm(-SHOOTER_RPM_STEP);
                    if (gamepad1.dpad_right && !prev.dpad_right && !feed.shooting) BurstController.cycleBurstMode();

                    feed.update(gamepad1, robot, burst);
                    report = ballReport.update(gamepad2, burst);

                    if (gamepad1.b && !prev.b) {
                        robot.stopAll();
                        if (log != null) log.close();
                        result = finish(log);
                        applied = result != null && result.error == null ? ShooterCalibrator.apply(result) : "";
                        robot.shooter.model.reload();
                        stage = Stage.DONE;
                        gamepad1.rumbleBlips(3);
                    }
                    break;
                }

                case DONE:
                default:
                    break;
            }

            if (log != null && stage != Stage.DONE) {
                log.log(clock.seconds(), report != null ? report : stage.name(), robot.shooter.getPower(), robot.getVoltage(),
                        robot.shooter.getCurrentRpm(), robot.shooter.getTargetRpm(), feed.feeding,
                        burst.getLogBurst(), burst.getNextBall(), burst.getLastExit(),
                        burst.getCurrentAim(), stage == Stage.BURST && burst.isDisturbed(), burst.getLastHitGapMs(), feed.supply);
            }
            prev.copy(gamepad1);

            // ------------------------------------------------ screen
            telemetry.addData("Stage", stageText(stage, step));
            telemetry.addData("Shooter", "%s  %.0f / %.0f rpm  power %.2f",
                    robot.shooter.getStatus(), robot.shooter.getTargetRpm(),
                    robot.shooter.getCurrentRpm(), robot.shooter.getPower());
            telemetry.addData("Battery", "%.2f V", robot.getVoltage());
            if (log != null) {
                telemetry.addData("Log", "%s  %d lines%s", log.getFile().getName(), log.getLines(),
                        log.isOk() || stage == Stage.DONE ? "" : "  (WRITE FAILED)");
            }
            if (stage == Stage.BURST) {
                telemetry.addData("Supply", feed.spinWait ? burst.spinUpStatus(feed.sinceTrigger())
                        : feed.feeding ? (feed.supply == 2 ? "FEEDING slow (nonstop)" : "FEEDING") : "-");
                if (BURST_NONSTOP) telemetry.addLine("NONSTOP FEED ON (dpad right = fast burst): reports are scored, not learned");
                if (BURST_FAST) telemetry.addLine(String.format(Locale.US, "FAST BURST (dpad right = aimed): last burst %s"
                        + " (trigger -> pollen 4); reports are scored, not learned",
                        burst.getLastBurstInfo()));
                telemetry.addLine();
                burst.addTelemetry(telemetry, robot.shooter.model);
                ballReport.addTelemetry(telemetry);
            }
            if (stage == Stage.DONE && result != null) {
                if (result.error != null) {
                    telemetry.addLine("CALIBRATION FAILED: " + result.error);
                } else {
                    for (String line : result.lines) telemetry.addLine(line);
                    telemetry.addLine(applied);
                }
            }
            telemetry.update();
        }

        // Stopped early: keep the data anyway.
        robot.stopAll();
        if (log != null && stage != Stage.DONE) {
            log.close();
            ShooterCalibrator.Result r = finish(log);
            if (r != null && r.error == null) ShooterCalibrator.apply(r);
        }
    }

    /** Calibrate from the latest log (the one just written). */
    private static ShooterCalibrator.Result finish(ShooterLog log) {
        File latest = ShooterLog.latest(AppUtil.ROBOT_DATA_DIR);
        if (latest == null && log != null) latest = log.getFile();
        return latest == null ? null : ShooterCalibrator.calibrate(latest);
    }

    private static String stageText(Stage s, int step) {
        switch (s) {
            case WAIT:  return "press A: step test (no pollen needed)";
            case STEP:  return String.format(Locale.US, "STEP %d/%d  power %.2f", step + 1, STEPS.length,
                    STEPS[Math.min(step, STEPS.length - 1)][0]);
            case HOLD:  return "HOLD at the A speed";
            case BURST: return "BURSTS: load, hold RT to shoot.  X shooter on/off.  B = DONE";
            default:    return "DONE - calibrated from the latest log";
        }
    }
}
