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
import org.firstinspires.ftc.teamcode.tuning.ShooterGainStore;
import org.firstinspires.ftc.teamcode.tuning.ShooterLog;

import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * FTC 33541 TeleOp - intake / supply / shooter (no drivetrain).
 *
 * GAMEPAD 1
 *   A                 shooter ON - A speed (SHOOTER_NEAR_RPM)
 *   Y                 shooter ON - Y speed (SHOOTER_FAR_RPM)
 *   B                 shooter OFF
 *   dpad up / down    target RPM +/- step
 *   right trigger     hold: shooter OFF -> intake + supply forward (loading)
 *                     shooter ON  -> a burst. Aimed burst (default): the supply starts once the
 *                     flywheel holds the start speed and stops before pollen 3 and 4 (~1.5 s, the
 *                     most pollen IN; see BurstController). FAST burst: spin up with A / Y first
 *                     (it rumbles when ready), then the 4 pollen go in ~0.35 s, supply never stopping
 *   left trigger      hold: intake + supply reverse (spit out / unjam)
 *   X                 model control ON / OFF (OFF = plain PIDF with the saved gains)
 *   dpad left         aimed burst <-> the 17 Dec burst (fixed stops); not while shooting
 *   dpad right        aimed burst -> nonstop feed (FTC 16010's way: one speed, the supply never
 *                     stops, slow after pollen 1) -> FAST burst -> aimed; not while shooting.
 *                     Every run starts aimed. Nonstop / fast reports: scored, not learned
 *
 * GAMEPAD 2 - after each burst (it rumbles), report how pollen 1-4 landed (see BallReport):
 *   A / X / Y / B = IN / LOW / HIGH / MISS, right bumper = submit, share / back = undo.
 *   This is the ONLY thing the robot learns from: the scoring window, which plans the next
 *   burst's start speed. Nothing else changes while you drive.
 *
 * Every run writes /sdcard/FIRST/data/33541_shooter_<time>.csv (every loop + every report).
 */
@TeleOp(name = "33541 TeleOp", group = "33541")
public class TeleOp33541 extends LinearOpMode {

    @Override
    public void runOpMode() {
        // Statics survive between runs: an X press in the last run must not leave model control OFF.
        MODEL_CONTROL = true;
        BURST_AIMED = BURST_AIMED_AS_BUILT;
        BURST_NONSTOP = false;
        BURST_FAST = false;
        Robot robot = new Robot(hardwareMap);
        BurstController burst = new BurstController();
        FeedControl feed = new FeedControl();
        BallReport ballReport = new BallReport();
        Gamepad prev = new Gamepad();
        boolean wasReady = false;
        ElapsedTime loopTimer = new ElapsedTime();
        ElapsedTime runClock = new ElapsedTime();

        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        telemetry.addLine("33541 ready (intake / supply / shooter).");
        telemetry.addLine("  " + robot.shooter.model.describe());
        telemetry.addLine("  " + burst.describeWindow(SHOOTER_NEAR_RPM));
        telemetry.addLine(String.format(Locale.US, "  A speed %.0f | Y speed %.0f | waits %.0f/%.0f ms",
                SHOOTER_NEAR_RPM, SHOOTER_FAR_RPM, 1000 * BURST_EACH_PAUSE_S, 1000 * BURST_LAST_PAUSE_S));
        telemetry.update();
        waitForStart();
        loopTimer.reset();
        runClock.reset();
        ShooterLog log = new ShooterLog(AppUtil.ROBOT_DATA_DIR);

        while (opModeIsActive()) {
            robot.update();

            // ------------------------------------------------ shooter
            if (gamepad1.a && !prev.a) robot.shooter.setTargetRpm(SHOOTER_NEAR_RPM);
            if (gamepad1.y && !prev.y) robot.shooter.setTargetRpm(SHOOTER_FAR_RPM);
            if (gamepad1.b && !prev.b) robot.shooter.stop();
            if (gamepad1.dpad_up && !prev.dpad_up && robot.shooter.isEnabled())
                robot.shooter.adjustTargetRpm(SHOOTER_RPM_STEP);
            if (gamepad1.dpad_down && !prev.dpad_down && robot.shooter.isEnabled())
                robot.shooter.adjustTargetRpm(-SHOOTER_RPM_STEP);
            if (gamepad1.x && !prev.x) {
                MODEL_CONTROL = !MODEL_CONTROL;
                if (!MODEL_CONTROL) ShooterGainStore.load();   // back to the saved fixed gains
            }
            // Aimed burst <-> the 17 Dec burst (fixed stops), to compare them on the field.
            if (gamepad1.dpad_left && !prev.dpad_left && !feed.shooting) BURST_AIMED = !BURST_AIMED;
            // Aimed burst -> FTC 16010's nonstop feed -> fast burst (0.4 s) -> aimed burst.
            if (gamepad1.dpad_right && !prev.dpad_right && !feed.shooting) BurstController.cycleBurstMode();

            // ------------------------------------------------ intake + supply + burst, report
            feed.update(gamepad1, robot, burst);
            String report = ballReport.update(gamepad2, burst);

            log.log(runClock.seconds(), report != null ? report : "TELEOP",
                    robot.shooter.getPower(), robot.getVoltage(),
                    robot.shooter.getCurrentRpm(), robot.shooter.isEnabled() ? robot.shooter.getTargetRpm() : 0,
                    feed.feeding, burst.getLogBurst(), burst.getNextBall(), burst.getLastExit(),
                    burst.getCurrentAim(), burst.isDisturbed(), burst.getLastHitGapMs(), feed.supply);

            // Rumble once when the flywheel reaches speed (fast burst: close enough to fire).
            boolean ready = robot.shooter.isReady() || burst.fastReady();
            if (ready && !wasReady) gamepad1.rumble(200);
            wasReady = ready;
            prev.copy(gamepad1);

            // ------------------------------------------------ telemetry
            double loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            if (!MODEL_CONTROL) telemetry.addLine("!! MODEL CONTROL OFF (gamepad 1 X): plain PIDF, no start-speed plan !!");
            if (MODEL_CONTROL && BURST_FAST) {
                telemetry.addLine(String.format(Locale.US, "!! FAST BURST (gamepad 1 dpad right = aimed): spin up, then the trigger."
                        + " Last burst %s (trigger -> pollen 4); reports scored, not learned",
                        burst.getLastBurstInfo()));
            } else if (MODEL_CONTROL && BURST_NONSTOP) {
                telemetry.addLine(String.format(Locale.US, "!! NONSTOP FEED (16010, gamepad 1 dpad right): supply %.0f%% after pollen 1,"
                        + " no stops; dpad right = fast burst; reports scored, not learned !!", 100 * SUPPLY_NONSTOP_SLOW));
            } else if (MODEL_CONTROL && !BURST_AIMED) {
                telemetry.addLine("!! OLD BURST (gamepad 1 dpad left): fixed 50/40 ms stops !!");
            }
            telemetry.addData("Shooter", robot.shooter.getStatus());
            telemetry.addData("  target / actual", "%.0f / %.0f rpm",
                    robot.shooter.getTargetRpm(), robot.shooter.getCurrentRpm());
            if (feed.shooting) telemetry.addData("  next pollen", "%d", burst.getNextBall() + 1);
            telemetry.addData("  power", "%.2f", robot.shooter.getPower());
            telemetry.addData("Intake", "%.2f", robot.intake.getPower());
            telemetry.addData("Supply", feed.spinWait
                    ? burst.spinUpStatus(feed.sinceTrigger())
                    : (feed.feeding ? (feed.supply == 2 ? "FEEDING slow (nonstop)" : "FEEDING")
                                    : String.format(Locale.US, "%.2f", robot.supply.getPower())));
            telemetry.addData("Battery", "%.2f V", robot.getVoltage());
            telemetry.addData("Start trim", burst.getStartTrimInfo());
            telemetry.addData("Waits", burst.getLastWaitInfo());
            telemetry.addData("Double counts", "%d ignored this run", burst.getDoubleCounts());
            telemetry.addData("Loop", "%.1f ms", loopMs);
            telemetry.addLine();
            burst.addTelemetry(telemetry, robot.shooter.model);
            telemetry.addLine();
            ballReport.addTelemetry(telemetry);
            telemetry.update();
        }

        robot.stopAll();
        log.close();
    }
}
