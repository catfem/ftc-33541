package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.control.ShooterFeedController;
import org.firstinspires.ftc.teamcode.control.ShotTuner;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * Team 33541 shooter bot TeleOp.
 *
 * Hardware (names must match the active robot configuration):
 *   LF, LB, RF, RB    - mecanum chassis motors (see MecanumDrive)
 *   "shooter"         - goBILDA 5203 1:1 flywheel motor, PIDF on RPM
 *   "intake"          - goBILDA 5203, spins opposite to "supply"
 *   "supply"          - goBILDA 5203 5.2:1, PIDF on RPM (its ENCODER CABLE must be plugged in)
 *   "ballin"          - ball blocker servo that holds the 4 balls back; travels 0.0 to 0.4
 *   "flower1"         - left flower servo (pollen); goes to 0 at START, moves to 0.58
 *   "flower2"         - right flower servo, mirrored to flower1; goes to 1 at START, moves to 0.42
 *
 * Shooter and supply are both PIDF speed loops (control/ShooterFeedController). Holding RT
 * runs the supply at one constant speed, so the balls go out as a steady stream with no
 * pauses. It starts slower, so the motor can refill the flywheel between balls (each ball takes
 * more energy than it puts back in the ~90 ms full speed allows), then after a set supply
 * travel goes to full speed: the last ball has no ball behind it to push it into the supply
 * wheel, so it only gets out if the wheel drags it up fast. The shooter PIDF holds the
 * flywheel speed, and a "kick" gives it full power while feeding. The gains were tuned in the
 * simulator (tools/shooter-sim).
 *
 * Controls (gamepad1):
 *   Left stick       - drive forward/back (Y) and strafe left/right (X)
 *   Right stick X    - turn
 *   Right trigger    - hold: feed (intake + supply), no pauses: slower start, full-speed
 *                      finish for the last ball.
 *                      Shooter off: collect speed.
 *   Left trigger     - hold: reverse intake + supply at full power (clear a jam)
 *   B                - shooter on/off
 *   Dpad up/down     - shooter target speed +/- 250 RPM
 *   Y                - ball blocker: toggle between 0.0 and 0.4
 *   X                - flowers: toggle between start and 0.58 of travel
 *   A                - EMERGENCY STOP: hold to stop every motor; release to carry on
 *
 * Shot rating (gamepad2): after each burst, rate every ball and the robot adjusts the shooter
 * and supply PIDs, the feed and the shooter target for you (control/ShotTuner):
 *   A / B / Y / X    - next ball: SHORT / IN / LONG / didn't come out
 *   Back             - while rating: take back the last rating; otherwise: undo the last
 *                      applied changes
 *   RB               - rated fewer than 4 balls: done. Changes shown: apply them and save.
 *   LB               - skip this burst (no changes)
 *   Right stick btn  - hold 1.5 s: back to the tuned gains (ShooterFeedController.Gains.tuned())
 * Gains are saved on the Control Hub (/sdcard/FIRST/sysid/33541_shooter_gains.properties) and
 * loaded at every start, and each rated burst is logged next to it (33541_rated_*.csv).
 *
 * Live tuning (gamepad2, also saved):
 *   Dpad left/right  - pick: shooter P, I, D, F, supply P, I, F, start feed RPM up to 3000,
 *                      start feed RPM at 4000, full-speed feed after (supply revs).
 *                      Balls 3-4 short: lower the start feed RPM. Last ball stuck: lower the
 *                      full-speed point. Start feed RPM 1150 = plain full-speed feeding.
 *   Dpad up/down     - selected value x1.25 / /1.25 (up from 0 restores its default)
 *   Left stick btn   - set the selected value to 0
 *
 * Limelight: not fitted yet, to be added later.
 */
@TeleOp(name = "33541: Shooter Bot", group = "33541")
public class ShooterBot33541 extends LinearOpMode {

    // ---------------- Hardware names ----------------
    private static final String SHOOTER_NAME = "shooter";
    private static final String INTAKE_NAME = "intake";
    private static final String SUPPLY_NAME = "supply";
    private static final String BLOCKER_NAME = "ballin";
    private static final String FLOWER1_NAME = "flower1";
    private static final String FLOWER2_NAME = "flower2";

    // ---------------- Shooter ----------------
    /** 5203 1:1 (6000 RPM): 28 encoder ticks per revolution. Flywheel is chained 1:1. */
    private static final double SHOOTER_TICKS_PER_REV = 28.0;
    private static final double SHOOTER_MAX_RPM = 6000.0;
    private static final double SHOOTER_START_RPM = 3000.0;
    private static final double SHOOTER_RPM_STEP = 250.0;

    // ---------------- Supply ----------------
    /** 5203 5.2:1 (1150 RPM): 145.1 encoder ticks per output revolution. */
    private static final double SUPPLY_TICKS_PER_REV = 145.1;

    // Shooter + supply gains: ShooterFeedController.Gains.tuned() (tuned in tools/shooter-sim),
    // or the ones the shot-rating tuner saved.
    private static final double GAIN_STEP = 1.25;

    // ---------------- Shot rating ----------------
    private static final int BALLS = 4;
    /** RT must be held this long (shooter on) for a burst to be rated. */
    private static final double MIN_RATED_FEED_S = 0.15;
    private static final double RESET_HOLD_S = 1.5;
    private static final File LOG_DIR = new File(AppUtil.FIRST_FOLDER, "sysid");

    // ---------------- Ball blocker servo ----------------
    /** Where the blocker sits at START. */
    private static final double BLOCKER_START = 0.0;
    /** The other end of the blocker's travel; it never goes past this. */
    private static final double BLOCKER_OTHER = 0.4;

    // ---------------- Flower servos ----------------
    /**
     * Flower position at START. flower2 is reversed, so the same value puts flower1 at 0 and
     * flower2 at 1, and every move makes them turn opposite ways (mirrored).
     */
    private static final double FLOWER_START = 0.0;
    private static final double FLOWER_OTHER = 0.58; // flowers move 0.58 from start

    // ---------------- Driving ----------------
    private static final double STICK_DEADZONE = 0.05;
    private static final double TRIGGER_DEADZONE = 0.05;

    private static final String[] TUNE_NAMES = {"Shooter P", "Shooter I", "Shooter D", "Shooter F",
            "Supply P", "Supply I", "Supply F", "Start feed RPM up to 3000", "Start feed RPM at 4000",
            "Full-speed feed after (supply revs)"};

    @Override
    public void runOpMode() {
        MecanumDrive drive = new MecanumDrive(hardwareMap);
        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, SHOOTER_NAME);
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, INTAKE_NAME);
        DcMotorEx supply = hardwareMap.get(DcMotorEx.class, SUPPLY_NAME);
        Servo blocker = hardwareMap.get(Servo.class, BLOCKER_NAME);
        Servo flower1 = hardwareMap.get(Servo.class, FLOWER1_NAME);
        Servo flower2 = hardwareMap.get(Servo.class, FLOWER2_NAME);

        // Read every hub sensor once per loop (one bulk read), so the PIDF loops run faster.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Intake and supply spin opposite ways for the same command.
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        supply.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        supply.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE); // holds the balls when stopped

        // Our own PIDF loops set the power; encoders are still read for velocity.
        for (DcMotorEx m : new DcMotorEx[]{shooter, intake, supply}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        // Gains: the ones the shot-rating tuner saved, else the tuned ones.
        File gainsFile = new File(LOG_DIR, ShotTuner.GAINS_FILE_NAME);
        ShotTuner tuner = new ShotTuner();
        ShooterFeedController.Gains loaded = null;
        String gainsSource;
        try {
            loaded = tuner.load(gainsFile);
            gainsSource = loaded == null ? "tuned (nothing saved yet)"
                    : "saved, " + tuner.ratedBursts + " rated bursts";
        } catch (IOException | RuntimeException e) {
            gainsSource = "tuned (saved file unreadable: " + e.getMessage() + ")";
        }
        ShooterFeedController ctrl = new ShooterFeedController(
                loaded != null ? loaded : ShooterFeedController.Gains.tuned());
        ShooterFeedController.Gains d = ShooterFeedController.Gains.tuned();
        final double[] tuneDefaults = {d.shooterKP, d.shooterKI, d.shooterKD, d.shooterKF,
                d.supplyKP, d.supplyKI, d.supplyKF, d.feedRpm, d.feedRpmHigh, d.feedFinishRevs};
        int selected = 0;

        // Shot rating state.
        ShotTuner.Burst burst = new ShotTuner.Burst(SHOOTER_TICKS_PER_REV, SUPPLY_TICKS_PER_REV);
        ShotTuner.Burst rated = null;          // last burst, waiting for ratings
        int[] grades = new int[BALLS];
        int nextBall = 0;
        List<ShotTuner.Change> proposal = null; // shown, waiting for RB (apply) or LB (skip)
        String tunerMessage = "Gains: " + gainsSource;
        double tunerMessageUntil = 8;
        double resetHeldSince = -1;
        ElapsedTime clock = new ElapsedTime();

        // Setting a direction doesn't move a servo, so nothing moves during INIT.
        blocker.setDirection(Servo.Direction.REVERSE);
        flower1.setDirection(Servo.Direction.FORWARD);
        flower2.setDirection(Servo.Direction.REVERSE); // mirrored to flower1

        double shooterTargetRpm = SHOOTER_START_RPM;
        boolean shooterOn = false;
        boolean blockerAtStart = true;
        boolean flowersAtStart = true;
        double supplyNoMotion = 0; // seconds the supply was powered but didn't move

        boolean lastB = false, lastY = false, lastX = false, lastUp = false, lastDown = false;
        boolean last2Left = false, last2Right = false, last2Up = false, last2Down = false;
        boolean last2A = false, last2B = false, last2X = false, last2Y = false;
        boolean last2RB = false, last2LB = false, last2Back = false, last2LS = false;

        telemetry.addLine("33541 Shooter Bot ready - press START");
        telemetry.addLine("Hold A at any time for EMERGENCY STOP");
        telemetry.update();

        waitForStart();

        // Servos go to their start positions once START is pressed.
        blocker.setPosition(BLOCKER_START);
        flower1.setPosition(FLOWER_START);
        flower2.setPosition(FLOWER_START);

        ElapsedTime loopTimer = new ElapsedTime();
        clock.reset();
        double voltage = battery.getVoltage();

        while (opModeIsActive()) {
            double dt = loopTimer.seconds();
            loopTimer.reset();

            for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
                hub.clearBulkCache();
            }
            voltage = 0.9 * voltage + 0.1 * battery.getVoltage();
            double now = clock.seconds();
            double shooterVel = shooter.getVelocity();
            double supplyVel = supply.getVelocity();
            int shooterPos = shooter.getCurrentPosition();
            int supplyPos = supply.getCurrentPosition();
            double shooterRpm = shooterVel * 60.0 / SHOOTER_TICKS_PER_REV;
            double supplyRpm = supplyVel * 60.0 / SUPPLY_TICKS_PER_REV;
            double supplyRevs = supplyPos / SUPPLY_TICKS_PER_REV;

            // ---------------- Live tuning (gamepad2, works even during E-STOP) ----------------
            if (gamepad2.dpad_right && !last2Right) selected = (selected + 1) % TUNE_NAMES.length;
            if (gamepad2.dpad_left && !last2Left) selected = (selected + TUNE_NAMES.length - 1) % TUNE_NAMES.length;
            boolean manualChange = false;
            if (gamepad2.dpad_up && !last2Up) {
                double v = getTune(ctrl, selected);
                setTune(ctrl, selected, v == 0 ? tuneDefaults[selected] : v * GAIN_STEP);
                manualChange = true;
            }
            if (gamepad2.dpad_down && !last2Down) {
                setTune(ctrl, selected, getTune(ctrl, selected) / GAIN_STEP);
                manualChange = true;
            }
            if (gamepad2.left_stick_button && !last2LS) {
                setTune(ctrl, selected, 0);
                manualChange = true;
            }
            if (manualChange) {
                String err = saveGains(tuner, gainsFile, ctrl);
                if (err != null) { tunerMessage = err; tunerMessageUntil = now + 5; }
            }

            // ---------------- Shot rating (gamepad2) ----------------
            boolean p2A = gamepad2.a && !last2A, p2B = gamepad2.b && !last2B;
            boolean p2X = gamepad2.x && !last2X, p2Y = gamepad2.y && !last2Y;
            boolean p2RB = gamepad2.right_bumper && !last2RB, p2LB = gamepad2.left_bumper && !last2LB;
            boolean p2Back = gamepad2.back && !last2Back;
            if (rated != null && proposal == null) {
                int grade = p2A ? ShotTuner.SHORT : p2B ? ShotTuner.IN : p2Y ? ShotTuner.LONG
                        : p2X ? ShotTuner.NOT_OUT : ShotTuner.UNRATED;
                if (grade != ShotTuner.UNRATED && nextBall < BALLS) grades[nextBall++] = grade;
                if (p2Back && nextBall > 0) grades[--nextBall] = ShotTuner.UNRATED;
                if (nextBall == BALLS || (p2RB && nextBall > 0)) {
                    proposal = tuner.suggest(grades, rated, ctrl, rated.targetRpm);
                } else if (p2LB) {
                    tunerMessage = "Burst skipped. " + writeRatedLog(rated, grades, null, "skipped", gainsNow(ctrl));
                    tunerMessageUntil = now + 4;
                    rated = null;
                }
            } else if (rated != null) {
                if (p2RB) {
                    String before = gainsNow(ctrl);
                    if (proposal.isEmpty()) {
                        tuner.countRated();
                    } else {
                        shooterTargetRpm = tuner.apply(proposal, ctrl, shooterTargetRpm);
                    }
                    String err = saveGains(tuner, gainsFile, ctrl);
                    String log = writeRatedLog(rated, grades, proposal, "applied", before);
                    tunerMessage = (proposal.isEmpty() ? "No change needed. " : "Applied " + proposal.size()
                            + " change(s) and saved (gp2 BACK = undo). ") + (err != null ? err + " " : "") + log;
                    tunerMessageUntil = now + 5;
                    rated = null;
                    proposal = null;
                } else if (p2LB) {
                    tunerMessage = "Changes skipped. " + writeRatedLog(rated, grades, proposal, "skipped", gainsNow(ctrl));
                    tunerMessageUntil = now + 4;
                    rated = null;
                    proposal = null;
                }
            } else if (p2Back) {
                if (tuner.canUndo()) {
                    shooterTargetRpm = tuner.undo(ctrl, shooterTargetRpm);
                    String err = saveGains(tuner, gainsFile, ctrl);
                    tunerMessage = "Undid the last changes" + (err != null ? ". " + err : " and saved.");
                } else {
                    tunerMessage = "Nothing to undo.";
                }
                tunerMessageUntil = now + 4;
            }
            // Hold the right stick button: back to the tuned gains.
            if (gamepad2.right_stick_button) {
                if (resetHeldSince < 0) resetHeldSince = now;
                if (now - resetHeldSince >= RESET_HOLD_S) {
                    ctrl = new ShooterFeedController(ShooterFeedController.Gains.tuned());
                    tuner.clear();
                    proposal = null; // it was worked out from the old gains
                    if (rated != null) {
                        grades = new int[BALLS];
                        nextBall = 0;
                    }
                    String err = saveGains(tuner, gainsFile, ctrl);
                    tunerMessage = "Back to the tuned gains" + (err != null ? ". " + err : " (saved).");
                    tunerMessageUntil = now + 5;
                    resetHeldSince = Double.POSITIVE_INFINITY; // once per hold
                }
            } else {
                resetHeldSince = -1;
            }

            last2Right = gamepad2.dpad_right;
            last2Left = gamepad2.dpad_left;
            last2Up = gamepad2.dpad_up;
            last2Down = gamepad2.dpad_down;
            last2A = gamepad2.a;
            last2B = gamepad2.b;
            last2X = gamepad2.x;
            last2Y = gamepad2.y;
            last2RB = gamepad2.right_bumper;
            last2LB = gamepad2.left_bumper;
            last2Back = gamepad2.back;
            last2LS = gamepad2.left_stick_button;

            boolean eStop = gamepad1.a;
            boolean feed = gamepad1.right_trigger > TRIGGER_DEADZONE;
            boolean reverse = gamepad1.left_trigger > TRIGGER_DEADZONE;
            if (feed && reverse) { feed = false; reverse = false; } // both at once: stop

            if (eStop) {
                // ---------------- EMERGENCY STOP ----------------
                // Everything stops and all other buttons are ignored until A is released.
                // Servos stay where they are. On release, the shooter goes back to its
                // previous on/off state.
                drive.stop();
                ctrl.reset();
                shooter.setPower(0);
                intake.setPower(0);
                supply.setPower(0);
            } else {
                // ---------------- Edge-triggered buttons ----------------
                if (gamepad1.b && !lastB) shooterOn = !shooterOn;

                if (gamepad1.dpad_up && !lastUp) {
                    shooterTargetRpm = Range.clip(shooterTargetRpm + SHOOTER_RPM_STEP, 0, SHOOTER_MAX_RPM);
                }
                if (gamepad1.dpad_down && !lastDown) {
                    shooterTargetRpm = Range.clip(shooterTargetRpm - SHOOTER_RPM_STEP, 0, SHOOTER_MAX_RPM);
                }

                if (gamepad1.y && !lastY) {
                    blockerAtStart = !blockerAtStart;
                    blocker.setPosition(blockerAtStart ? BLOCKER_START : BLOCKER_OTHER);
                }

                if (gamepad1.x && !lastX) {
                    flowersAtStart = !flowersAtStart;
                    double pos = flowersAtStart ? FLOWER_START : FLOWER_OTHER;
                    flower1.setPosition(pos);
                    flower2.setPosition(pos);
                }

                // ---------------- Chassis ----------------
                double forward = deadzone(-gamepad1.left_stick_y); // stick Y is negative when pushed up
                // Strafe and turn are negated: on this robot they came out backwards while
                // forward/back was right (usually means left and right motors are swapped
                // in the configuration).
                double strafe = deadzone(-gamepad1.left_stick_x);
                double turn = deadzone(-gamepad1.right_stick_x);
                drive.drive(forward, strafe, turn);

                // ---------------- Shooter + supply + intake ----------------
                ctrl.update(dt, shooterOn, shooterTargetRpm, feed, reverse, shooterRpm, supplyRpm,
                        supplyRevs, voltage);
                shooter.setPower(ctrl.shooterPower);
                supply.setPower(ctrl.supplyPower);
                intake.setPower(ctrl.intakePower);
            }

            // ---------------- Record the burst for rating ----------------
            boolean shooting = !eStop && shooterOn;
            boolean feedingShot = shooting && feed && !reverse;
            if (burst.sample(now, shooting, feedingShot, ctrl.feedFinishing, shooterTargetRpm,
                    ctrl.shooterPower, ctrl.supplyPower, ctrl.intakePower, shooterPos, shooterVel,
                    supplyPos, supplyVel, voltage, ctrl.supplyTargetRpm)) {
                if (burst.feedTime() >= MIN_RATED_FEED_S) {
                    if (rated != null) writeRatedLog(rated, grades, proposal, "unrated", gainsNow(ctrl));
                    burst.analyze();
                    rated = burst;
                    grades = new int[BALLS];
                    nextBall = 0;
                    proposal = null;
                }
                burst = new ShotTuner.Burst(SHOOTER_TICKS_PER_REV, SUPPLY_TICKS_PER_REV);
                burst.sample(now, shooting, feedingShot, ctrl.feedFinishing, shooterTargetRpm,
                        ctrl.shooterPower, ctrl.supplyPower, ctrl.intakePower, shooterPos, shooterVel,
                        supplyPos, supplyVel, voltage, ctrl.supplyTargetRpm);
            }

            lastB = gamepad1.b;
            lastY = gamepad1.y;
            lastX = gamepad1.x;
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;

            // Supply powered but not turning for half a second: encoder unplugged or jammed.
            supplyNoMotion = (ctrl.supplyPower > 0.5 && Math.abs(supplyRpm) < 1) ? supplyNoMotion + dt : 0;

            // ---------------- Telemetry: current settings ----------------
            if (eStop) {
                telemetry.addLine("!!! EMERGENCY STOP - release A to continue !!!");
                telemetry.addLine();
            }
            if (supplyNoMotion > 0.5) {
                telemetry.addLine("!! Supply not moving: check its encoder cable or a jam !!");
            }
            boolean rating = rated != null;
            if (rating && proposal == null) {
                StringBuilder balls = new StringBuilder();
                for (int i = 0; i < BALLS; i++) {
                    if (i > 0) balls.append("  ");
                    balls.append(i + 1).append(' ').append(ShotTuner.GRADE_NAMES[grades[i]]);
                }
                telemetry.addLine("=== RATE THE LAST BURST (gamepad2) ===");
                telemetry.addLine("A=short  B=in  Y=long  X=didn't come out");
                telemetry.addLine("BACK=fix last  RB=done early  LB=skip");
                telemetry.addData("Balls", balls.toString());
                telemetry.addData("Robot saw", "%d flywheel dips%s", rated.dips, Double.isNaN(rated.lastDipTime)
                        ? "" : String.format(Locale.US, ", last %.2f s after RT", rated.lastDipTime));
                telemetry.addLine();
            } else if (rating) {
                telemetry.addLine("=== SUGGESTED CHANGES: RB=apply+save  LB=skip ===");
                if (proposal.isEmpty()) telemetry.addLine("No change needed.");
                for (ShotTuner.Change c : proposal) {
                    telemetry.addLine(String.format(Locale.US, "%s: %s -> %s", c.name,
                            num(c.before), num(c.after)));
                    telemetry.addLine("   " + c.why);
                }
                for (String note : tuner.notes) telemetry.addLine("Note: " + note);
                telemetry.addLine();
            }
            if (now < tunerMessageUntil) {
                telemetry.addLine(tunerMessage);
                telemetry.addLine();
            }
            if (!rating) {
                telemetry.addData("Controls", "Sticks=drive  RT=feed  LT=reverse  B=shooter");
                telemetry.addData("", "Dpad U/D=shooter RPM  Y=blocker  X=flowers  A=E-STOP");
                telemetry.addLine();
            }
            telemetry.addData("Shooter", "%s | target %.0f RPM | actual %.0f RPM%s%s",
                    shooterOn ? "ON" : "OFF", shooterTargetRpm, shooterRpm,
                    ctrl.ready && !eStop ? " | READY" : "", ctrl.kicking ? " | KICK" : "");
            telemetry.addData("Shooter power", "%.2f  (F %.2f  P %.2f  I %.2f  D %.2f)",
                    ctrl.shooterPower, ctrl.shooterPid.getF(), ctrl.shooterPid.getP(),
                    ctrl.shooterPid.getI(), ctrl.shooterPid.getD());
            telemetry.addData("Supply", "target %.0f RPM | actual %.0f RPM | power %.2f%s",
                    ctrl.supplyTargetRpm, supplyRpm, ctrl.supplyPower,
                    ctrl.feedFinishing ? " | FULL SPEED (last ball)" : "");
            telemetry.addData("Tune (gp2)", "%s = %.6f", TUNE_NAMES[selected], getTune(ctrl, selected));
            telemetry.addData("Start feed here", "%.0f RPM | rated bursts %d", ctrl.feedRpmFor(shooterTargetRpm),
                    tuner.ratedBursts);
            if (rating) {
                telemetry.update();
                continue; // keep the rating screen short
            }
            telemetry.addData("Shooter current", "%.2f A", shooter.getCurrent(CurrentUnit.AMPS));
            telemetry.addData("Battery / loop", "%.2f V | %.0f Hz", voltage, dt > 0 ? 1.0 / dt : 0);
            telemetry.addData("Ball blocker", "%.2f", blockerAtStart ? BLOCKER_START : BLOCKER_OTHER);
            telemetry.addData("Flowers", "%s (flower1 %.2f, flower2 mirrored)",
                    flowersAtStart ? "start" : "moved", flowersAtStart ? FLOWER_START : FLOWER_OTHER);
            telemetry.addData("Drive LF / RF", "%.2f / %.2f",
                    drive.leftFront.getPower(), drive.rightFront.getPower());
            telemetry.addData("Drive LB / RB", "%.2f / %.2f",
                    drive.leftBack.getPower(), drive.rightBack.getPower());
            telemetry.update();
        }

        drive.stop();
        shooter.setPower(0);
        intake.setPower(0);
        supply.setPower(0);
    }

    /** Saves the gains; returns an error message, or null when saved. */
    private static String saveGains(ShotTuner tuner, File file, ShooterFeedController ctrl) {
        try {
            tuner.save(file, ctrl);
            return null;
        } catch (IOException | RuntimeException e) {
            return "GAINS NOT SAVED: " + e.getMessage();
        }
    }

    private static String gainsNow(ShooterFeedController ctrl) {
        ctrl.syncGains();
        return ShotTuner.gainsText(ctrl.gains);
    }

    /** Writes one rated burst to /sdcard/FIRST/sysid/33541_rated_<date>.csv; returns a status. */
    private static String writeRatedLog(ShotTuner.Burst b, int[] grades, List<ShotTuner.Change> changes,
                                        String result, String gainsDuring) {
        StringBuilder g = new StringBuilder();
        for (int i = 0; i < grades.length; i++) {
            if (i > 0) g.append(',');
            g.append(ShotTuner.GRADE_NAMES[grades[i]].replace(' ', '_'));
        }
        String meta = String.format(Locale.US, "balls=%d grades=%s dips=%d lastDip=%.3f supplyRise=%.3f"
                        + " supplyRatio=%.3f supplyRipple=%.3f shooterStart=%.3f shooterOvershoot=%.3f"
                        + " shooterHoldF=%.6g",
                grades.length, g, b.dips, b.lastDipTime, b.supplyRiseTime, b.supplyRatio, b.supplyRipple,
                b.shooterStartError, b.shooterOvershoot, b.shooterHoldF);
        String csv = b.toCsv(meta);
        int firstLine = csv.indexOf('\n') + 1;
        StringBuilder head = new StringBuilder(csv.substring(0, firstLine));
        head.append("# result: ").append(result).append('\n');
        if (changes != null) {
            for (ShotTuner.Change c : changes) {
                head.append("# change: ").append(c.toString().replace('=', ':')).append('\n');
            }
        }
        head.append("# gains during burst: ").append(gainsDuring).append('\n');
        String name = "33541_rated_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + ".csv";
        File file = new File(LOG_DIR, name);
        try {
            if (!LOG_DIR.isDirectory() && !LOG_DIR.mkdirs()) throw new IOException("can't create " + LOG_DIR);
            OutputStream out = new FileOutputStream(file);
            try {
                out.write(head.toString().getBytes("UTF-8"));
                out.write(csv.substring(firstLine).getBytes("UTF-8"));
            } finally {
                out.close();
            }
            return "Logged " + name;
        } catch (IOException e) {
            return "LOG NOT SAVED: " + e.getMessage();
        }
    }

    private static String num(double v) {
        double a = Math.abs(v);
        if (a >= 100) return String.format(Locale.US, "%.0f", v);
        if (a >= 1) return String.format(Locale.US, "%.2f", v);
        if (a >= 0.01) return String.format(Locale.US, "%.4f", v);
        return String.format(Locale.US, "%.3g", v);
    }

    private static double deadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0.0 : value;
    }

    private static double getTune(ShooterFeedController c, int index) {
        switch (index) {
            case 0: return c.shooterPid.kP;
            case 1: return c.shooterPid.kI;
            case 2: return c.shooterPid.kD;
            case 3: return c.shooterPid.kF;
            case 4: return c.supplyPid.kP;
            case 5: return c.supplyPid.kI;
            case 6: return c.supplyPid.kF;
            case 7: return c.gains.feedRpm;
            case 8: return c.gains.feedRpmHigh;
            default: return c.gains.feedFinishRevs;
        }
    }

    private static void setTune(ShooterFeedController c, int index, double value) {
        switch (index) {
            case 0: c.shooterPid.kP = value; break;
            case 1: c.shooterPid.kI = value; break;
            case 2: c.shooterPid.kD = value; break;
            case 3: c.shooterPid.kF = value; break;
            case 4: c.supplyPid.kP = value; break;
            case 5: c.supplyPid.kI = value; break;
            case 6: c.supplyPid.kF = value; break;
            case 7: c.gains.feedRpm = value; break;
            case 8: c.gains.feedRpmHigh = value; break;
            default: c.gains.feedFinishRevs = value; break;
        }
    }
}
