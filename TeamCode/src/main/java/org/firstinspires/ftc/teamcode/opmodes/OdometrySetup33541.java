package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;
import org.firstinspires.ftc.teamcode.tuning.OdometryStore;

import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * 33541 ODOMETRY SETUP - run once (and again if a pod is re-plugged or moved).
 *
 * The two odometry pods are plugged into the encoder plugs of two drive ports. This finds
 * which, which way they count, checks the IMU, and measures where the pods sit by spinning
 * the robot. Saved in FIRST/settings/33541_odometry.txt (only when you press Y at the end).
 *
 *   1. PUSH the robot FORWARD by hand ~2 ft, press A      -> the forward pod's port + sign
 *   2. PUSH the robot LEFT (sideways) ~2 ft, press A      -> the sideways pod's port + sign
 *   3. TURN the robot LEFT (counter-clockwise) ~90 deg by hand, press A -> IMU direction
 *   4. Clear ~1 m around it. HOLD A: the robot spins left in place (let go = stop at once),
 *      5 turns -> where the pods sit. Or press X to keep the CAD numbers.
 *   5. Press Y to SAVE (B = start again).
 * The drive motors coast (no brake) in steps 1-3 so the robot can be pushed.
 */
@TeleOp(name = "33541 Odometry Setup", group = "33541")
public class OdometrySetup33541 extends LinearOpMode {

    private static final String[] PORTS = {FRONT_LEFT, FRONT_RIGHT, BACK_LEFT, BACK_RIGHT};
    private static final double SPIN_POWER = 0.4;
    private static final double SPIN_TURNS = 5;

    private final DcMotorEx[] enc = new DcMotorEx[4];
    private final int[] start = new int[4];
    private IMU imu;
    private double yaw = 0, lastRaw = Double.NaN;

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        Drivetrain drive = new Drivetrain(hardwareMap);
        for (int i = 0; i < 4; i++) enc[i] = Localizer.drivePort(hardwareMap, PORTS[i]);
        imu = hardwareMap.tryGet(IMU.class, IMU_NAME);
        if (imu != null) {
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                    IMU_LOGO_UP ? RevHubOrientationOnRobot.LogoFacingDirection.UP
                                : RevHubOrientationOnRobot.LogoFacingDirection.DOWN,
                    RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
            imu.resetYaw();
        }
        setCoast(true);
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);

        Gamepad prev = new Gamepad();
        int step = 1;
        int fwdPort = -1, sidePort = -1;
        double fwdSign = 1, sideSign = 1, imuSign = IMU_SIGN;
        double leftMm = ODO_FORWARD_LEFT_MM, aheadMm = ODO_SIDEWAYS_AHEAD_MM;
        double yawStart = 0;
        int spinF0 = 0, spinS0 = 0;
        String result = "", warn = "";
        boolean saved = false;

        telemetry.addLine("33541 Odometry Setup. Press START, then follow the steps.");
        telemetry.addLine(imu == null ? "!! no IMU '" + IMU_NAME + "' in the configuration: steps 3-4 can't run !!" : "IMU found.");
        for (int i = 0; i < 4; i++) if (enc[i] == null) telemetry.addLine("!! " + PORTS[i] + " not in the configuration");
        telemetry.update();
        waitForStart();
        mark();

        while (opModeIsActive()) {
            for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.clearBulkCache();
            readYaw();
            int[] d = deltas();
            boolean a = gamepad1.a && !prev.a, b = gamepad1.b && !prev.b, x = gamepad1.x && !prev.x, y = gamepad1.y && !prev.y;

            if (b) {   // start again
                step = 1; fwdPort = -1; sidePort = -1; result = ""; warn = ""; saved = false;
                setCoast(true);
                drive.stop();
                mark();
            }

            switch (step) {
                case 1:
                    telemetry.addLine("STEP 1/5: PUSH the robot FORWARD by hand ~2 ft (60 cm), then press A.");
                    if (a) {
                        int k = biggest(d, -1);
                        if (k < 0 || Math.abs(d[k]) < 2000 || !clearWinner(d, k, -1)) {
                            warn = "Not clear which port moved (biggest " + (k < 0 ? 0 : Math.abs(d[k])) + " counts, need 2000+). Push further and press A again.";
                        } else {
                            fwdPort = k; fwdSign = Math.signum(d[k]); warn = "";
                            result = String.format(Locale.US, "Forward pod: %s (%+d counts = %.0f mm)", PORTS[k], d[k],
                                    Math.abs(d[k]) / ODO_TICKS_PER_MM);
                            step = 2;
                            mark();
                        }
                    }
                    break;
                case 2:
                    telemetry.addLine("STEP 2/5: PUSH the robot LEFT (sideways, not turning) ~2 ft, then press A.");
                    if (a) {
                        int k = biggest(d, fwdPort);
                        if (k < 0 || Math.abs(d[k]) < 2000 || !clearWinner(d, k, fwdPort)) {
                            warn = "Not clear which port moved (biggest " + (k < 0 ? 0 : Math.abs(d[k])) + " counts). Push further and press A again.";
                        } else {
                            sidePort = k; sideSign = Math.signum(d[k]); warn = "";
                            result += String.format(Locale.US, "\nSideways pod: %s (%+d counts = %.0f mm)", PORTS[k], d[k],
                                    Math.abs(d[k]) / ODO_TICKS_PER_MM);
                            step = imu == null ? 5 : 3;
                            mark();
                            yawStart = yaw;
                        }
                    }
                    break;
                case 3:
                    telemetry.addLine("STEP 3/5: TURN the robot LEFT (counter-clockwise seen from above) ~90 deg by hand, then press A.");
                    telemetry.addData("  IMU turned", "%.0f deg", Math.toDegrees(yaw - yawStart));
                    if (a) {
                        double turned = yaw - yawStart;
                        if (Math.abs(turned) < Math.toRadians(30)) {
                            warn = "IMU turned only " + Math.round(Math.toDegrees(turned)) + " deg. Turn more (or check the IMU), press A again.";
                        } else {
                            imuSign = IMU_SIGN * Math.signum(turned);
                            warn = "";
                            result += String.format(Locale.US, "\nIMU: %s (turned %.0f deg)", imuSign == IMU_SIGN ? "direction OK" : "REVERSED - fixed",
                                    Math.toDegrees(turned));
                            step = 4;
                            setCoast(false);
                        }
                    }
                    break;
                case 4:
                    telemetry.addLine("STEP 4/5: clear ~1 m around the robot. HOLD A: it spins LEFT in place, 5 turns.");
                    telemetry.addLine("          Let go of A = it stops. X = skip, keep the CAD pod positions.");
                    if (x) {
                        drive.stop();
                        result += String.format(Locale.US, "\nPod positions: CAD (%.0f mm left, %.0f mm ahead)", leftMm, aheadMm);
                        step = 5;
                        break;
                    }
                    if (gamepad1.a && !prev.a) {   // a new hold starts the count again
                        yawStart = yaw;
                        spinF0 = enc[fwdPort].getCurrentPosition();
                        spinS0 = enc[sidePort].getCurrentPosition();
                    }
                    double spun = imuSign / IMU_SIGN * (yaw - yawStart);
                    if (spun < -0.5) {
                        drive.stop();
                        warn = "The robot turned RIGHT on a left-turn command: a drive motor direction"
                                + " (REVERSE_LEFT/RIGHT_DRIVE) is wrong. Fix it, then B = again.";
                        break;
                    }
                    if (gamepad1.a && spun < SPIN_TURNS * 2 * Math.PI) {
                        drive.driveRobotCentric(0, 0, -SPIN_POWER);           // - = counter-clockwise
                    } else {
                        drive.stop();
                    }
                    telemetry.addData("  spun", "%.2f of %.0f turns", spun / (2 * Math.PI), SPIN_TURNS);
                    if (spun >= SPIN_TURNS * 2 * Math.PI) {
                        drive.stop();
                        double dPar = fwdSign * (enc[fwdPort].getCurrentPosition() - spinF0) / ODO_TICKS_PER_MM;
                        double dPerp = sideSign * (enc[sidePort].getCurrentPosition() - spinS0) / ODO_TICKS_PER_MM;
                        leftMm = -dPar / spun;
                        aheadMm = dPerp / spun;
                        result += String.format(Locale.US, "\nPod positions (spin): forward pod %.1f mm LEFT of centre,"
                                + " sideways pod %.1f mm AHEAD (CAD: |53|, |142.5|)", leftMm, aheadMm);
                        if (Math.abs(Math.abs(leftMm) - 53) > 40 || Math.abs(Math.abs(aheadMm) - 142.5) > 40)
                            warn = "Far from the CAD numbers: check the pods touch the floor (B = again).";
                        step = 5;
                    }
                    break;
                default:
                    telemetry.addLine(saved ? "SAVED. TeleOp uses it from its next start." : "STEP 5/5: Y = SAVE, B = start again.");
                    if (y && fwdPort >= 0 && sidePort >= 0) {
                        ODO_FORWARD_PORT = PORTS[fwdPort];
                        ODO_SIDEWAYS_PORT = PORTS[sidePort];
                        ODO_FORWARD_SIGN = fwdSign;
                        ODO_SIDEWAYS_SIGN = sideSign;
                        ODO_FORWARD_LEFT_MM = leftMm;
                        ODO_SIDEWAYS_AHEAD_MM = aheadMm;
                        IMU_SIGN = imuSign;
                        saved = OdometryStore.save();
                        if (!saved) warn = "Could not write the settings file.";
                    }
                    break;
            }

            telemetry.addLine();
            if (!result.isEmpty()) telemetry.addLine(result);
            if (!warn.isEmpty()) telemetry.addLine("!! " + warn);
            telemetry.addLine();
            telemetry.addLine("Counts since the last step:");
            for (int i = 0; i < 4; i++)
                telemetry.addData("  " + PORTS[i], enc[i] == null ? "not configured" : String.format(Locale.US, "%+d", d[i]));
            telemetry.addData("  IMU heading", imu == null ? "none" : String.format(Locale.US, "%.1f deg", Math.toDegrees(yaw)));
            telemetry.update();
            prev.copy(gamepad1);
        }
        drive.stop();
    }

    private void setCoast(boolean coast) {
        for (DcMotorEx m : new DcMotorEx[]{hw(FRONT_LEFT), hw(FRONT_RIGHT), hw(BACK_LEFT), hw(BACK_RIGHT)})
            if (m != null) m.setZeroPowerBehavior(coast ? DcMotor.ZeroPowerBehavior.FLOAT : DcMotor.ZeroPowerBehavior.BRAKE);
    }

    private DcMotorEx hw(String name) { return hardwareMap.tryGet(DcMotorEx.class, name); }

    private void mark() {
        for (int i = 0; i < 4; i++) if (enc[i] != null) start[i] = enc[i].getCurrentPosition();
    }

    private int[] deltas() {
        int[] d = new int[4];
        for (int i = 0; i < 4; i++) if (enc[i] != null) d[i] = enc[i].getCurrentPosition() - start[i];
        return d;
    }

    private static int biggest(int[] d, int skip) {
        int best = -1;
        for (int i = 0; i < d.length; i++) {
            if (i == skip) continue;
            if (best < 0 || Math.abs(d[i]) > Math.abs(d[best])) best = i;
        }
        return best;
    }

    /** The winner moved at least 3x more than any other port (a pod counts ~17x a drive motor's own encoder). */
    private static boolean clearWinner(int[] d, int k, int skip) {
        for (int i = 0; i < d.length; i++)
            if (i != k && i != skip && Math.abs(d[i]) * 3 > Math.abs(d[k])) return false;
        return true;
    }

    private void readYaw() {
        if (imu == null) return;
        double raw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        if (Double.isNaN(raw)) return;
        if (Double.isNaN(lastRaw)) lastRaw = raw;
        yaw += IMU_SIGN * Localizer.wrap(raw - lastRaw);
        lastRaw = raw;
    }
}
