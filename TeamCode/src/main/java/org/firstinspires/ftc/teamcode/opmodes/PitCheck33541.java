package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.calib.CalibrationStore;
import org.firstinspires.ftc.teamcode.pit.PitCheck;
import org.firstinspires.ftc.teamcode.pit.PitStep;
import org.firstinspires.ftc.teamcode.pit.PitSteps;
import org.firstinspires.ftc.teamcode.subsystems.BallGate;
import org.firstinspires.ftc.teamcode.subsystems.BallSensor;
import org.firstinspires.ftc.teamcode.subsystems.CameraRest;
import org.firstinspires.ftc.teamcode.subsystems.Flowers;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.tuning.OdometryStore;

import java.io.File;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * Before a match, in the pit: every part of the robot once, PASS or FAIL with what was measured. Robot on a cart, wheels free, no balls
 * in it. What moves only moves while gamepad 1's right trigger is held. A part that is missing fails; it never stops the check.
 * The result also goes in a file (33541_pitcheck_*.csv, copied by pull-logs.ps1).
 */
@TeleOp(name = "33541: Pit Check", group = "33541")
public class PitCheck33541 extends LinearOpMode {

    private final List<PitStep> steps = new ArrayList<>();
    private final List<PitSteps.Turn> wheels = new ArrayList<>();
    private final List<String> missing = new ArrayList<>();
    private final List<DcMotorEx> motors = new ArrayList<>();
    private int names = 0;

    private VoltageSensor battery;
    private Servo light;
    private BallSensor balls;
    private BallGate gate;                                   // made when their step starts: they move at once
    private boolean gateOpen = false;
    private Flowers flowers;
    private volatile double[] cameraStatus = null;
    private volatile boolean over = false;

    @Override
    public void runOpMode() {
        telemetry.setMsTransmissionInterval(100);
        find();
        PitCheck check = new PitCheck(steps);
        telemetry.addLine("Robot on a cart, wheels free, NO balls in it, hands away.");
        telemetry.addLine("Nothing moves before you hold GP1 RIGHT TRIGGER.");
        telemetry.addLine();
        telemetry.addLine("A = yes / go on     B = no, it's wrong     Y = again");
        telemetry.addLine("dpad right = skip     dpad left = back");
        telemetry.addData("Steps", steps.size());
        telemetry.update();
        waitForStart();

        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        String saved = "";
        try {
            while (opModeIsActive()) {
                double t = System.nanoTime() * 1e-9;
                boolean pairing = gamepad1.start;                        // START + A only tells the Driver Station which gamepad it is
                check.update(t, gamepad1.right_trigger > 0.5, gamepad1.a && !pairing, gamepad1.b && !pairing, gamepad1.dpad_right, gamepad1.dpad_left, gamepad1.y);
                if (gate != null) gate.update(gateOpen, false);          // both give their power back by themselves
                if (flowers != null) flowers.update();
                if (check.isDone()) {
                    show(check.count(PitStep.Mark.FAIL) > 0 ? LIGHT_RED : check.getResult().startsWith("READY") ? LIGHT_GREEN : LIGHT_YELLOW);
                    if (!saved.equals(check.toCsv())) save(stamp, saved = check.toCsv());
                }
                tell(check);
            }
        } finally {
            over = true;
            check.stop();
            for (DcMotorEx m : motors) m.setPower(0);
            if (check.getStep() != null) save(stamp, check.toCsv());      // stopped before the end
        }
    }

    private void tell(PitCheck check) {
        PitStep now = check.getStep();
        if (now == null) {
            telemetry.addLine("PIT CHECK " + check.getResult());
        } else {
            telemetry.addLine(check.getNumber() + " of " + steps.size() + ": " + now.name.toUpperCase(Locale.US)
                    + (now.getMark() == PitStep.Mark.OPEN ? "" : "  " + now.getMark().word));
            if (!now.getMeasured().isEmpty()) telemetry.addLine(now.getMeasured());
        }
        if (!check.getPrompt().isEmpty()) telemetry.addLine(">> " + check.getPrompt());
        String hint = PitSteps.compare(wheels);
        if (!hint.isEmpty()) telemetry.addLine("Wheels: " + hint);
        telemetry.addLine();
        for (PitStep step : steps) if (now == null || step != now) telemetry.addLine(now == null ? step.toString() : step.getMark().word + "  " + step.name);
        telemetry.update();
    }

    private static void save(String stamp, String csv) {
        try {
            ReadWriteFile.writeFile(new File(AppUtil.ROBOT_DATA_DIR, "33541_pitcheck_" + stamp + ".csv"), csv);
        } catch (RuntimeException ignored) {
            // never a reason to stop the check
        }
    }

    // ------------------------------------------------------------------ the parts

    private <T> T look(Class<? extends T> type, String name) {
        names++;
        T part = hardwareMap.tryGet(type, name);
        if (part == null) missing.add(name);
        return part;
    }

    private DcMotorEx motor(String name, boolean reverse) {
        DcMotorEx m = look(DcMotorEx.class, name);
        if (m == null) return null;
        m.setDirection(reverse ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motors.add(m);
        return m;
    }

    private void find() {
        CalibrationStore.load();
        battery = hardwareMap.voltageSensor.iterator().next();
        light = look(Servo.class, SHOT_LIGHT_NAME);
        Servo ballin = look(Servo.class, BALLIN), one = look(Servo.class, FLOWER_1), two = look(Servo.class, FLOWER_2);
        RevColorSensorV3 color = look(RevColorSensorV3.class, COLOR_SENSOR);
        GoBildaPinpointDriver pinpoint = Localizer.findPinpoint(hardwareMap);
        names++;
        if (pinpoint == null) missing.add("pinpoint");
        DcMotorEx lf = motor(FRONT_LEFT, REVERSE_LEFT_DRIVE), rf = motor(FRONT_RIGHT, REVERSE_RIGHT_DRIVE), lb = motor(BACK_LEFT, REVERSE_LEFT_DRIVE),
                rb = motor(BACK_RIGHT, REVERSE_RIGHT_DRIVE), intake = motor(INTAKE, REVERSE_INTAKE), supply = motor(SUPPLY, REVERSE_SUPPLY);
        boolean hasShooter = look(DcMotorEx.class, SHOOTER) != null;

        // first what doesn't move
        steps.add(PitSteps.battery(battery::getVoltage));
        steps.add(PitSteps.names(missing, names));
        steps.add(light == null ? PitSteps.missing("Light", SHOT_LIGHT_NAME, false)
                : PitSteps.light(c -> show(c.equals("red") ? LIGHT_RED : c.equals("green") ? LIGHT_GREEN : LIGHT_BLUE)));
        if (color != null) balls = new BallSensor(hardwareMap);
        steps.add(color == null ? PitSteps.missing("Color sensor", COLOR_SENSOR, false) : PitSteps.colorSensor(new PitSteps.Eye() {
            @Override public int getReadings() { balls.update(0, false, true); return balls.getReadings(); }
            @Override public int[] getReading() { return balls.getReading(); }
        }));
        boolean setUp = OdometryStore.load();
        PitSteps.Odometry odo = pinpoint == null ? null : odometry(pinpoint);
        steps.add(odo == null ? PitSteps.missing("Pinpoint", "pinpoint", false) : PitSteps.gyro(odo, setUp, OdometryStore.checked));
        steps.add(camera());

        // then what moves, only while the trigger is held
        String hold = "hold RIGHT TRIGGER: ";
        steps.add(ballin == null ? PitSteps.missing("Gate", BALLIN, false)
                : PitSteps.servo("Gate", hold + "it opens, and closes again", "Did it open, then close?", open -> {
                    if (gate == null && !open) return;
                    if (gate == null) gate = new BallGate(hardwareMap);
                    gateOpen = open;
                    gate.update(open, false);
                }));
        steps.add(one == null || two == null ? PitSteps.missing("Flower arms", FLOWER_1 + "\", \"" + FLOWER_2, false)
                : PitSteps.servo("Flower arms", "room in front of the robot. " + hold + "both go down, and up again", "Did both go down, then up?", down -> {
                    if (flowers == null && !down) return;
                    if (flowers == null) flowers = new Flowers(hardwareMap);
                    flowers.setDown(down);
                }));
        wheel("Left front wheel", FRONT_LEFT, lf);
        wheel("Right front wheel", FRONT_RIGHT, rf);
        wheel("Left back wheel", BACK_LEFT, lb);
        wheel("Right back wheel", BACK_RIGHT, rb);
        steps.add(intake == null ? PitSteps.missing("Intake", INTAKE, false)
                : new PitSteps.Turn("Intake", hold + "it pulls in, then pushes out", "Did it pull in, then push out?", PIT_INTAKE_POWER,
                        intake::setPower, () -> intake.getCurrent(CurrentUnit.AMPS), null, 0));
        steps.add(supply == null ? PitSteps.missing("Supply", SUPPLY, false)
                : new PitSteps.Turn("Supply", "no balls in it. " + hold + "to the shooter, then back", null, PIT_SUPPLY_POWER, supply::setPower,
                        () -> supply.getCurrent(CurrentUnit.AMPS), () -> supply.getVelocity() * 60 / SUPPLY_TICKS_PER_REV, PIT_SUPPLY_MIN_RPM));
        if (hasShooter) {
            PitSteps.SpinUp spinUp = new PitSteps.SpinUp(flywheel(new Shooter(hardwareMap)), battery::getVoltage);
            steps.add(spinUp);
            steps.add(PitSteps.batteryLoad(spinUp));
        } else {
            steps.add(PitSteps.missing("Shooter", SHOOTER, false));
        }

        // last, on the floor
        steps.add(odo == null ? PitSteps.missing("Forward pod", "pinpoint", false) : PitSteps.pod("Forward pod", "forward", "backward", false, odo));
        steps.add(odo == null ? PitSteps.missing("Sideways pod", "pinpoint", false) : PitSteps.pod("Sideways pod", "left", "right", true, odo));
    }

    private void wheel(String name, String config, DcMotorEx m) {
        if (m == null) {
            steps.add(PitSteps.missing(name, config, false));
            return;
        }
        PitSteps.Turn step = new PitSteps.Turn(name, "wheels free. Hold RIGHT TRIGGER: only this wheel turns, forward, then back",
                "Did only this wheel turn, forward, then back?", PIT_DRIVE_POWER, m::setPower, () -> m.getCurrent(CurrentUnit.AMPS), null, 0);
        wheels.add(step);
        steps.add(step);
    }

    private PitSteps.Flywheel flywheel(Shooter shooter) {
        return new PitSteps.Flywheel() {
            @Override public void spin(double rpm) {
                if (rpm > 0) shooter.setTargetRpm(rpm);
                else shooter.stop();
                shooter.update(battery.getVoltage());
            }
            @Override public double getRpm() { return shooter.getCurrentRpm(); }
            @Override public double getPower() { return shooter.getPower(); }
        };
    }

    private static PitSteps.Odometry odometry(GoBildaPinpointDriver pp) {
        // asked once: reading a silent I2C device over and over hung the Control Hub (19 Dec)
        boolean answers = Localizer.pinpointAnswers(pp);
        return new PitSteps.Odometry() {
            private String status = answers ? "NOT READY" : "it doesn't answer";

            @Override public void reset() {
                if (!answers) return;
                Localizer.configure(pp, ODO_FORWARD_SIGN, ODO_SIDEWAYS_SIGN, ODO_FORWARD_LEFT_MM, ODO_SIDEWAYS_AHEAD_MM);
                pp.resetPosAndIMU();
            }

            @Override public boolean read() {
                if (!answers) return false;
                try {
                    pp.update();
                    status = pp.getDeviceStatus().toString();
                    return pp.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ && pp.getLoopTime() > 0;
                } catch (RuntimeException e) {
                    status = "it doesn't answer";
                    return false;
                }
            }

            @Override public String getStatus() { return status; }
            @Override public double getX() { return pp.getPosX(DistanceUnit.INCH); }
            @Override public double getY() { return pp.getPosY(DistanceUnit.INCH); }
            @Override public double getHeading() { return pp.getHeading(UnnormalizedAngleUnit.RADIANS); }
        };
    }

    /** The camera's own page is asked in a thread: an answer can take seconds. */
    private PitStep camera() {
        Limelight3A camera = hardwareMap.tryGet(Limelight3A.class, LIMELIGHT_NAME);
        if (camera == null) return PitSteps.missing("Limelight", LIMELIGHT_NAME, true);
        CameraRest.of(camera).wake(() -> camera.pipelineSwitch(LIMELIGHT_PIPELINE));
        camera.setPollRateHz(20);
        camera.start();
        Thread asks = new Thread(() -> {
            while (!over && !isStopRequested()) {
                try {
                    LLStatus s = camera.getStatus();
                    LLResult r = camera.getLatestResult();
                    cameraStatus = s == null || s.getTemp() <= 0 ? null
                            : new double[]{s.getTemp(), s.getFps(), r == null || r.getFiducialResults() == null ? 0 : r.getFiducialResults().size()};
                    Thread.sleep(500);
                } catch (InterruptedException e) {
                    return;
                } catch (RuntimeException e) {
                    cameraStatus = null;
                }
            }
        }, "33541 pit camera");
        asks.setDaemon(true);
        asks.start();
        return PitSteps.camera(() -> cameraStatus);
    }

    private double shown = Double.NaN;

    private void show(double color) {
        if (light == null || color == shown) return;
        light.setPosition(color);
        shown = color;
    }
}
