package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.calib.Calibration;
import org.firstinspires.ftc.teamcode.calib.CalibrationStore;
import org.firstinspires.ftc.teamcode.calib.DriveCalibration;
import org.firstinspires.ftc.teamcode.calib.Finding;
import org.firstinspires.ftc.teamcode.calib.FlywheelCalibration;
import org.firstinspires.ftc.teamcode.calib.HandParts;
import org.firstinspires.ftc.teamcode.calib.Part;
import org.firstinspires.ftc.teamcode.subsystems.BallSensor;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.tuning.OdometryStore;

import java.io.File;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.function.DoubleConsumer;

/**
 * The robot measures what was set by hand before: odometry, gyro, its size, flywheel, supply timing, and with a person's help the pods'
 * scale, the color sensor's limit and the servos' places (calib/, README "Auto Calibrate").
 *
 * BACK FLAT ON A WALL of the field, 6 ft free in front, 3 ft to each side, no balls in the robot. Hold gamepad 1's RIGHT TRIGGER: it goes
 * through everything by itself. LET GO = everything stops at once; hold again = it goes on.
 * At the end it shows every number before -> now. Nothing is used before Y = SAVE; LB + B puts the old numbers back, also days later.
 */
@TeleOp(name = "33541: Auto Calibrate", group = "33541")
public class AutoCalibrate33541 extends LinearOpMode {

    private VoltageSensor battery;
    private Servo light;
    private Drivetrain drive;
    private Shooter shooter;
    private double volts = NOMINAL_VOLTAGE, shown = Double.NaN;

    @Override
    public void runOpMode() {
        telemetry.setMsTransmissionInterval(100);
        CalibrationStore.load();
        OdometryStore.load();
        battery = hardwareMap.voltageSensor.iterator().next();
        volts = battery.getVoltage();
        light = hardwareMap.tryGet(Servo.class, SHOT_LIGHT_NAME);
        GoBildaPinpointDriver pp = Localizer.findPinpoint(hardwareMap);
        // asked once: reading a silent I2C device over and over hung the Control Hub (19 Dec)
        if (pp != null && !Localizer.pinpointAnswers(pp)) pp = null;

        Calibration.Parts parts = new Calibration.Parts();
        parts.logs = AppUtil.ROBOT_DATA_DIR;
        drive = new Drivetrain(hardwareMap);
        double scalar = Double.NaN;
        if (pp != null && drive.isAvailable()) {
            Localizer.configure(pp, 1, 1, ODO_FORWARD_LEFT_MM, ODO_SIDEWAYS_AHEAD_MM);       // the pods' counts as they come
            scalar = pp.getYawScalar();
            pp.resetPosAndIMU();
            parts.floor = floor(pp);
        }
        if (hardwareMap.tryGet(DcMotorEx.class, SHOOTER) != null) {
            shooter = new Shooter(hardwareMap);
            parts.flywheel = flywheel();
        }
        if (hardwareMap.tryGet(RevColorSensorV3.class, COLOR_SENSOR) != null) {
            BallSensor balls = new BallSensor(hardwareMap);
            parts.eye = new HandParts.Eye() {
                @Override public int getReadings() { balls.update(0, false, true); return balls.getReadings(); }
                @Override public int[] getReading() { return balls.getReading(); }
            };
        }
        parts.gate = servo(BALLIN, false);
        parts.flower1 = servo(FLOWER_1, false);
        parts.flower2 = servo(FLOWER_2, true);

        Calibration cal = new Calibration(parts);
        cal.setScalarNow(scalar);
        telemetry.addLine("AUTO CALIBRATE: the robot drives and turns BY ITSELF, the flywheel runs at full power.");
        telemetry.addLine("1. Its BACK FLAT ON A WALL. Free: 6 ft in front, 3 ft to each side.");
        telemetry.addLine("2. No balls in it, flower arms up, nobody near.");
        telemetry.addLine("3. START, then HOLD GP1 RIGHT TRIGGER (about 2 minutes). LET GO = it stops at once.");
        telemetry.addLine("Nothing is saved before you press Y at the end.");
        if (!cal.getMissing().isEmpty()) telemetry.addLine("Not there, left out: " + cal.getMissing());
        String now = CalibrationStore.describe();
        if (!now.isEmpty()) telemetry.addLine("Now " + now);
        telemetry.addData("Battery", "%.1f V%s", volts, volts < 12.3 ? "  !! take a full one" : "");
        telemetry.update();
        waitForStart();

        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()), saved = "";
        Gamepad was = new Gamepad();
        was.copy(gamepad1);                                  // held at START: not a press
        try {
            while (opModeIsActive()) {
                sleep(5);                                    // room on the I2C bus: at most ~100 reads a second
                Gamepad g = gamepad1;
                boolean pick = g.start;                      // START + A only tells the Driver Station which gamepad it is
                boolean a = g.a && !was.a && !pick, b = g.b && !was.b && !pick, x = g.x && !was.x, y = g.y && !was.y;
                int up = (g.dpad_up && !was.dpad_up ? 1 : 0) - (g.dpad_down && !was.dpad_down ? 1 : 0);
                int right = (g.dpad_right && !was.dpad_right ? 1 : 0) - (g.dpad_left && !was.dpad_left ? 1 : 0);
                was.copy(g);
                if (cal.getPart() != null) {
                    cal.update(System.nanoTime() * 1e-9, g.right_trigger > 0.5, a, x, up, right);
                } else if (cal.isAsking()) {
                    if (a) cal.answer(true);
                    else if (b && !g.left_bumper) cal.answer(false);
                } else {
                    cal.moveCursor(-up);
                    if (x) cal.toggle();
                    if (y) cal.save();
                }
                if (b && g.left_bumper && !cal.isRunning() && CalibrationStore.canUndo()) cal.undo();
                tell(cal);
                show(cal.getPart() == null ? LIGHT_GREEN : cal.isRunning() ? LIGHT_BLUE : LIGHT_YELLOW);
                if (cal.getPart() == null && !saved.equals(cal.toCsv())) save(stamp, saved = cal.toCsv());
            }
        } finally {
            cal.stop(System.nanoTime() * 1e-9);
            drive.stop();
            if (cal.getPart() != null) save(stamp, cal.toCsv());      // stopped before the end
        }
    }

    // ------------------------------------------------------------------ the Driver Station

    private void tell(Calibration cal) {
        Part part = cal.getPart();
        if (part != null) {
            telemetry.addLine(cal.getNumber() + " of " + cal.getParts().size() + ": " + part.name.toUpperCase(Locale.US));
            if (!part.getSays().isEmpty()) telemetry.addLine(part.getSays());
            if (cal.isRunning()) telemetry.addLine(">> LET GO = STOP");
            else if (part.isAlone()) telemetry.addLine(">> HOLD RIGHT TRIGGER: it moves by itself. X = leave this one out");
            else telemetry.addLine(">> " + part.task + ". X = leave this one out");
            telemetry.addLine();
            for (Part p : cal.getParts()) if (p != part && p.getState() != Part.State.OPEN) telemetry.addLine(p.getState().word + "  " + p.name + ": " + p.getSays());
        } else {
            List<Finding> found = cal.getFindings();
            telemetry.addLine("RESULT, before -> now:");
            for (int i = 0; i < found.size(); i++) telemetry.addLine((i == cal.getCursor() ? "> " : "  ") + (found.get(i).isTaken() ? "[X] " : "[  ] ") + found.get(i));
            if (cal.isAsking()) telemetry.addLine(">> When it turned the FIRST time: was that to the LEFT (from above, against the clock)?   A = yes, B = no");
            else telemetry.addLine(cal.canSave() ? ">> Y = SAVE what has an X.   dpad up / down + X = leave a line out" : ">> nothing to save");
        }
        if (!cal.getMessage().isEmpty()) telemetry.addLine(cal.getMessage());
        if (!cal.isRunning() && CalibrationStore.canUndo()) telemetry.addLine("LB + B = put back the numbers from before the last SAVE");
        telemetry.update();
    }

    private static void save(String stamp, String csv) {
        try {
            ReadWriteFile.writeFile(new File(AppUtil.ROBOT_DATA_DIR, "33541_calibration_" + stamp + ".csv"), csv);
        } catch (RuntimeException ignored) {
            // the numbers themselves are saved elsewhere
        }
    }

    private void show(double color) {
        if (light == null || color == shown) return;
        light.setPosition(color);
        shown = color;
    }

    // ------------------------------------------------------------------ the parts

    private DriveCalibration.Floor floor(GoBildaPinpointDriver pp) {
        return new DriveCalibration.Floor() {
            private int forward, sideways, misses = 0;
            private double heading, rate;
            private long next = System.nanoTime();

            /** Silent for longer: asked twice a second only. Asked in a tight loop it hung the Control Hub (19 Dec). */
            @Override public boolean read() {
                if (System.nanoTime() - next < 0) return false;
                boolean ok = ask();
                misses = ok ? 0 : misses + 1;
                next = System.nanoTime() + (ok ? 0 : misses < 5 ? 20_000_000L : 500_000_000L);
                return ok;
            }

            private boolean ask() {
                try {
                    pp.update();
                    GoBildaPinpointDriver.DeviceStatus s = pp.getDeviceStatus();
                    double h = pp.getHeading(UnnormalizedAngleUnit.RADIANS), w = pp.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
                    // a pod that is not plugged in still reads: its part says what is wrong. Zeros instead of an answer don't count.
                    if (s == GoBildaPinpointDriver.DeviceStatus.NOT_READY || s == GoBildaPinpointDriver.DeviceStatus.CALIBRATING
                            || s == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ || pp.getLoopTime() <= 0 || Double.isNaN(h) || Double.isNaN(w)) return false;
                    heading = h;
                    rate = w;
                    forward = pp.getEncoderX();
                    sideways = pp.getEncoderY();
                    return true;
                } catch (RuntimeException e) {
                    return false;
                }
            }

            @Override public int getForwardCount() { return forward; }
            @Override public int getSidewaysCount() { return sideways; }
            @Override public double getHeading() { return heading; }
            @Override public double getTurnRate() { return rate; }

            @Override public void drive(double f, double right, double clockwise) {
                if (f == 0 && right == 0 && clockwise == 0) drive.stop();
                else drive.driveRobotCentric(f, right, clockwise);
            }
        };
    }

    private FlywheelCalibration.Flywheel flywheel() {
        return new FlywheelCalibration.Flywheel() {
            private boolean on = false;

            @Override public void power(double power) {
                if (power == 0 && !on) return;
                on = power != 0 || shooter.getCurrentRpm() > 200;
                volts = battery.getVoltage();
                shooter.setTargetRpm(SHOOTER_NEAR_RPM);
                shooter.setPlannedPower(power);
                shooter.update(volts);
            }

            @Override public double getRpm() { return shooter.getCurrentRpm(); }
            @Override public double getVolts() { return volts; }
        };
    }

    /** Moves only when its part asks for it. null: not in the configuration. */
    private DoubleConsumer servo(String name, boolean reverse) {
        Servo s = hardwareMap.tryGet(Servo.class, name);
        if (s == null) return null;
        return position -> {
            s.setDirection(reverse ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
            s.setPosition(position);
            if (s instanceof PwmControl) ((PwmControl) s).setPwmEnable();
        };
    }
}
