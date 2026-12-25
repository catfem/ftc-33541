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
import org.firstinspires.ftc.teamcode.tuning.PollenLog;
import org.firstinspires.ftc.teamcode.tuning.ShooterLog;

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
 *                        It turns the shooter off after it; the next one turns it on again.
 *                        X = shooter off / on, LEFT TRIGGER = load (shooter on: a burst), left bumper = reverse,
 *                        dpad up/down = target RPM. Shoot as many bursts as you like.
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
        // Statics survive between runs: switching it off in TeleOp must not leave model control OFF.
        MODEL_CONTROL = true;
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
        PollenLog pollenLog = null;
        ShooterCalibrator.Result result = null;
        String applied = "";

        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        telemetry.addLine("SHOOTER TEST + LOG");
        telemetry.addLine("Press START, then A for the step test.");
        telemetry.addLine("The flywheel will run up to FULL power. Keep hands clear.");
        telemetry.addLine(robot.shooter.model.describe());
        telemetry.update();
        robot.light.breatheUntilStart(this);      // waits for START
        clock.reset();

        while (opModeIsActive()) {
            robot.update();
            String report = null;

            switch (stage) {
                case WAIT:
                    if (gamepad1.a && !prev.a && !gamepad1.start) {      // START + A assigns the gamepad
                        log = new ShooterLog(AppUtil.ROBOT_DATA_DIR);
                        pollenLog = new PollenLog(AppUtil.ROBOT_DATA_DIR);
                        burst.setPollenLog(pollenLog);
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

                    double[] standing = robot.shotLight.spot(robot.localizer);      // as in TeleOp: speeds, and what a report teaches
                    burst.setSpot(standing == null ? Double.NaN : standing[0], standing == null ? Double.NaN : standing[1]);
                    feed.update(gamepad1, robot, burst);
                    report = ballReport.update(gamepad2, burst);

                    if (gamepad1.b && !prev.b && !gamepad1.start) {
                        robot.stopAll();
                        if (pollenLog != null) pollenLog.close();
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
                        : feed.feeding ? "FEEDING" : "-");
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
        if (pollenLog != null) pollenLog.close();
        if (log != null && stage != Stage.DONE) {
            ShooterCalibrator.Result r = finish(log);
            if (r != null && r.error == null) ShooterCalibrator.apply(r);
        }
    }

    /** Closes this test's log and calibrates from it: never from an older one, whatever the robot's clock says. */
    private static ShooterCalibrator.Result finish(ShooterLog log) {
        if (log == null) return null;
        boolean written = log.isOk();
        log.close();
        if (written) return ShooterCalibrator.calibrate(log.getFile());
        ShooterCalibrator.Result r = new ShooterCalibrator.Result();
        r.error = "this test's log could not be written (storage full?)";
        return r;
    }

    private static String stageText(Stage s, int step) {
        switch (s) {
            case WAIT:  return "press A: step test (no pollen needed)";
            case STEP:  return String.format(Locale.US, "STEP %d/%d  power %.2f", step + 1, STEPS.length,
                    STEPS[Math.min(step, STEPS.length - 1)][0]);
            case HOLD:  return "HOLD at the A speed";
            case BURST: return "BURSTS: LT loads, hold RT to shoot, LB reverse.  X shooter on/off.  B = DONE";
            default:    return "DONE - calibrated from this test's log";
        }
    }
}
