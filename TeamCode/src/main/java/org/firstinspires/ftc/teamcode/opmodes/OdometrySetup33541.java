package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.kauailabs.NavxMicroNavigationSensor;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;
import org.firstinspires.ftc.teamcode.tuning.OdometryStore;

import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * 33541 ODOMETRY SETUP - run once (and again if a pod is re-plugged, moved, or the Pinpoint is
 * re-mounted).
 *
 * The two pods plug into a goBILDA Pinpoint (X port = forward pod, Y port = sideways pod), the
 * Pinpoint into an I2C port. This checks the plugs, finds which way each pod counts, checks the
 * Pinpoint's gyro, and measures where the pods sit by spinning the robot. Saved in
 * FIRST/settings/33541_odometry.txt (only when you press Y at the end).
 *
 *   1. PUSH the robot FORWARD by hand ~2 ft, press A      -> X pod plugged right? which way it counts
 *   2. PUSH the robot LEFT (sideways) ~2 ft, press A      -> same for the Y pod
 *   3. TURN the robot LEFT (counter-clockwise) ~90 deg by hand, press A -> Pinpoint gyro direction,
 *      and the navX "gyro" checked against it (which way it turns; not used if it disagrees)
 *   4. Clear ~1 m around it. HOLD A: the robot spins left in place (let go = stop at once),
 *      5 turns -> where the pods sit. Or press X to keep the CAD numbers.
 *   5. Optional check: HOLD A again, 2 turns with the new numbers: the position must stay put.
 *      Y = SAVE (B = start again).
 * The drive motors coast (no brake) in steps 1-3 so the robot can be pushed. Keep the robot
 * still at INIT and after B: the Pinpoint's gyro calibrates then.
 */
@TeleOp(name = "33541 Odometry Setup", group = "33541")
public class OdometrySetup33541 extends LinearOpMode {

    private static final double SPIN_POWER = 0.4;
    private static final double SPIN_TURNS = 5;
    private static final double CHECK_TURNS = 2;
    private static final int MIN_COUNTS = 2000;           // ~10 cm of pod travel

    private GoBildaPinpointDriver pp;
    private NavxMicroNavigationSensor nav;
    private int x0, y0;
    private double navYaw = 0, navLast = Double.NaN;
    private boolean navCalibrating = false;
    private String navSilent = null;

    @Override
    public void runOpMode() {
        Drivetrain drive = new Drivetrain(hardwareMap);
        pp = Localizer.findPinpoint(hardwareMap);
        nav = hardwareMap.tryGet(NavxMicroNavigationSensor.class, GYRO_NAME);
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        // A silent I2C device is checked ONCE and then left alone: reading it over and over hung
        // the Control Hub (19 Dec 13:22 hub time).
        if (nav != null && !Localizer.navxAnswers(nav)) {
            navSilent = nav.getConnectionInfo();
            nav = null;
        }
        if (pp != null && !Localizer.pinpointAnswers(pp)) {
            telemetry.addLine("!! The Pinpoint '" + Localizer.nameOf(hardwareMap, pp) + "' does NOT ANSWER.");
            telemetry.addLine("   Configured on: " + pp.getConnectionInfo());
            telemetry.addLine("   Check: is it plugged into THAT hub's I2C port with THAT number (I2C ports, not");
            telemetry.addLine("   the digital/analog/encoder ports that look the same)? Is its light on?");
            telemetry.addLine("   Fix the plug or the configuration, then run this again.");
            telemetry.update();
            while (!isStopRequested()) sleep(100);
            return;
        }

        if (pp == null) {
            telemetry.addLine("!! No goBILDA Pinpoint in the robot configuration.");
            telemetry.addLine("A pod plugged straight into an I2C port can't be read. Plug both pods into a");
            telemetry.addLine("goBILDA Pinpoint (forward pod -> X, sideways pod -> Y), the Pinpoint into an I2C");
            telemetry.addLine("port, and add it to the configuration on that port as");
            telemetry.addLine("'goBILDA Pinpoint Odometry Computer' (any name).");
            telemetry.update();
            waitForStart();
            return;
        }
        String name = Localizer.nameOf(hardwareMap, pp);
        restart();
        setCoast(true);

        while (opModeInInit()) {
            pp.update();
            readNav();
            telemetry.addLine("33541 Odometry Setup. Keep the robot STILL, then press START.");
            telemetry.addData("Pinpoint", "'%s': %s", name, pp.getDeviceStatus());
            telemetry.addData("navX", navText());
            telemetry.update();
            sleep(20);
        }

        Gamepad prev = new Gamepad();
        int step = 1;
        double fwdSign = 1, sideSign = 1, gyroSign = 0, navH0 = 0;
        double leftMm = ODO_FORWARD_LEFT_MM, aheadMm = ODO_SIDEWAYS_AHEAD_MM;
        double h0 = 0, cx0 = 0, cy0 = 0;
        int spinX0 = 0, spinY0 = 0;
        boolean checking = false;
        String result = "", warn = "", check = "";
        boolean saved = false;
        mark();

        while (opModeIsActive()) {
            pp.update();
            readNav();
            GoBildaPinpointDriver.DeviceStatus st = pp.getDeviceStatus();
            int dX = pp.getEncoderX() - x0, dY = pp.getEncoderY() - y0;
            double h = pp.getHeading(UnnormalizedAngleUnit.RADIANS);
            boolean a = gamepad1.a && !prev.a, b = gamepad1.b && !prev.b, x = gamepad1.x && !prev.x, y = gamepad1.y && !prev.y;

            if (b) {   // start again (robot still: the gyro calibrates)
                drive.stop();
                step = 1; fwdSign = 1; sideSign = 1; gyroSign = 0; leftMm = ODO_FORWARD_LEFT_MM; aheadMm = ODO_SIDEWAYS_AHEAD_MM;
                result = ""; warn = ""; check = ""; saved = false; checking = false;
                restart();
                setCoast(true);
                sleep(300);
                pp.update();
                mark();
                prev.copy(gamepad1);
                continue;
            }

            switch (step) {
                case 1:
                    telemetry.addLine("STEP 1/5: PUSH the robot FORWARD by hand ~2 ft (60 cm), then press A.");
                    if (a) {
                        if (Math.abs(dY) >= MIN_COUNTS && Math.abs(dY) > Math.abs(dX)) {
                            warn = "Pushing FORWARD turned the Y pod: the pod plugs are swapped on the Pinpoint"
                                    + " (forward pod must be in X). Swap them, then B.";
                        } else if (Math.abs(dX) < MIN_COUNTS || Math.abs(dX) < 3 * Math.abs(dY)) {
                            warn = "X pod counted " + dX + " (need " + MIN_COUNTS + "+, and 3x the Y pod). Push straight"
                                    + " forward, further, and press A again.";
                        } else {
                            fwdSign = Math.signum(dX); warn = "";
                            result = String.format(Locale.US, "Forward (X) pod: %+d counts = %.0f mm%s", dX,
                                    Math.abs(dX) / ODO_TICKS_PER_MM, fwdSign > 0 ? "" : " (counts backwards - fixed)");
                            step = 2;
                            mark();
                        }
                    }
                    break;
                case 2:
                    telemetry.addLine("STEP 2/5: PUSH the robot LEFT (sideways, not turning) ~2 ft, then press A.");
                    if (a) {
                        if (Math.abs(dY) < MIN_COUNTS || Math.abs(dY) < 3 * Math.abs(dX)) {
                            warn = "Y pod counted " + dY + " (need " + MIN_COUNTS + "+, and 3x the X pod). Push straight"
                                    + " left, further, and press A again.";
                        } else {
                            sideSign = Math.signum(dY); warn = "";
                            result += String.format(Locale.US, "\nSideways (Y) pod: %+d counts = %.0f mm%s", dY,
                                    Math.abs(dY) / ODO_TICKS_PER_MM, sideSign > 0 ? "" : " (counts backwards - fixed)");
                            step = 3;
                            mark();
                            h0 = h;
                            navH0 = navYaw;
                        }
                    }
                    break;
                case 3:
                    telemetry.addLine("STEP 3/5: TURN the robot LEFT (counter-clockwise seen from above) ~90 deg by hand, then press A.");
                    telemetry.addData("  gyro turned", "%.0f deg", Math.toDegrees(h - h0));
                    if (a) {
                        double turned = h - h0;
                        if (turned <= -Math.toRadians(30)) {
                            warn = "The Pinpoint's heading went DOWN on a LEFT turn: it is mounted upside down."
                                    + " Flip it over, then B = again.";
                        } else if (turned < Math.toRadians(30)) {
                            warn = "Gyro turned only " + Math.round(Math.toDegrees(turned)) + " deg. Turn more, press A again.";
                        } else {
                            warn = "";
                            result += String.format(Locale.US, "\nPinpoint gyro: direction OK (turned %.0f deg)", Math.toDegrees(turned));
                            double navTurned = navYaw - navH0, ratio = navTurned / turned;
                            if (nav == null) {
                                gyroSign = 0;
                                result += "\nnavX: not in the configuration";
                            } else if (Math.abs(Math.abs(ratio) - 1) <= 0.2) {
                                gyroSign = Math.signum(ratio);
                                result += String.format(Locale.US, "\nnavX: turned %.0f deg - OK%s, used as the backup gyro",
                                        Math.toDegrees(navTurned), gyroSign > 0 ? "" : " (counts the other way - fixed)");
                            } else {
                                gyroSign = 0;
                                result += String.format(Locale.US, "\nnavX: turned %.0f deg while the Pinpoint turned %.0f - NOT USED"
                                        + " (is it flat? plugged into the I2C port its configuration says?)",
                                        Math.toDegrees(navTurned), Math.toDegrees(turned));
                            }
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
                        Localizer.configure(pp, fwdSign, sideSign, leftMm, aheadMm);
                        result += String.format(Locale.US, "\nPod positions: CAD (%.0f mm left, %.0f mm ahead)", leftMm, aheadMm);
                        step = 5;
                        break;
                    }
                    if (a) {   // a new hold starts the count again
                        h0 = h;
                        spinX0 = pp.getEncoderX();
                        spinY0 = pp.getEncoderY();
                    }
                    double spun = h - h0;
                    if (spun < -0.5) {
                        drive.stop();
                        warn = "The robot turned RIGHT on a left-turn command: a drive motor direction"
                                + " (REVERSE_LEFT/RIGHT_DRIVE) is wrong. Fix it, then B = again.";
                        break;
                    }
                    if (gamepad1.a && spun < SPIN_TURNS * 2 * Math.PI) drive.driveRobotCentric(0, 0, -SPIN_POWER);   // - = counter-clockwise
                    else drive.stop();
                    telemetry.addData("  spun", "%.2f of %.0f turns", spun / (2 * Math.PI), SPIN_TURNS);
                    if (spun >= SPIN_TURNS * 2 * Math.PI) {
                        drive.stop();
                        double dPar = fwdSign * (pp.getEncoderX() - spinX0) / ODO_TICKS_PER_MM;
                        double dPerp = sideSign * (pp.getEncoderY() - spinY0) / ODO_TICKS_PER_MM;
                        leftMm = -dPar / spun;
                        aheadMm = dPerp / spun;
                        Localizer.configure(pp, fwdSign, sideSign, leftMm, aheadMm);
                        result += String.format(Locale.US, "\nPod positions (spin): forward pod %.1f mm LEFT of centre,"
                                + " sideways pod %.1f mm AHEAD (CAD: |53|, |142.5|)", leftMm, aheadMm);
                        warn = Math.abs(Math.abs(leftMm) - 53) > 40 || Math.abs(Math.abs(aheadMm) - 142.5) > 40
                                ? "Far from the CAD numbers: check the pods touch the floor (B = again)." : "";
                        step = 5;
                    }
                    break;
                default:
                    if (saved) telemetry.addLine("SAVED. TeleOp uses it from its next start.");
                    else telemetry.addLine("STEP 5/5: HOLD A = 2-turn check with the new numbers (optional). Y = SAVE, B = start again.");
                    double px = pp.getPosX(DistanceUnit.INCH), py = pp.getPosY(DistanceUnit.INCH);
                    if (a) { checking = true; h0 = h; cx0 = px; cy0 = py; check = ""; }
                    double turnedC = h - h0, moved = Math.hypot(px - cx0, py - cy0);
                    if (checking && gamepad1.a && turnedC < CHECK_TURNS * 2 * Math.PI) {
                        drive.driveRobotCentric(0, 0, -SPIN_POWER);
                        telemetry.addData("  check", "%.2f of %.0f turns, moved %.2f in", turnedC / (2 * Math.PI), CHECK_TURNS, moved);
                    } else {
                        drive.stop();
                        if (checking && turnedC >= CHECK_TURNS * 2 * Math.PI) {
                            check = String.format(Locale.US, "Check: the turning centre moved %.2f in over %.0f turns - %s", moved, CHECK_TURNS,
                                    moved < 1.0 ? "GOOD" : "TOO MUCH: pods touching the floor? B = again");
                            checking = false;
                        }
                    }
                    if (y) {
                        drive.stop();
                        ODO_FORWARD_SIGN = fwdSign;
                        ODO_SIDEWAYS_SIGN = sideSign;
                        ODO_FORWARD_LEFT_MM = leftMm;
                        ODO_SIDEWAYS_AHEAD_MM = aheadMm;
                        GYRO_SIGN = gyroSign;
                        saved = OdometryStore.save();
                        if (!saved) warn = "Could not write the settings file.";
                    }
                    break;
            }

            telemetry.addLine();
            if (!result.isEmpty()) telemetry.addLine(result);
            if (!check.isEmpty()) telemetry.addLine(check);
            if (!warn.isEmpty()) telemetry.addLine("!! " + warn);
            String fault = faultText(st);
            if (fault != null) telemetry.addLine("!! " + fault);
            telemetry.addLine();
            telemetry.addData("Pinpoint", "'%s': %s", name, st);
            telemetry.addData("  X pod (forward)", "%+d counts since the last step", dX);
            telemetry.addData("  Y pod (sideways)", "%+d counts since the last step", dY);
            telemetry.addData("  Pinpoint heading", "%.1f deg", Math.toDegrees(h));
            telemetry.addData("  navX", navText());
            telemetry.update();
            prev.copy(gamepad1);
            // 100 reads a second at most; 2 a second if the Pinpoint stopped answering
            sleep(st == GoBildaPinpointDriver.DeviceStatus.NOT_READY ? 500 : 10);
        }
        drive.stop();
    }

    /** Directions +, CAD offsets, zero the counts and calibrate the gyro (robot still). */
    private void restart() {
        Localizer.configure(pp, 1, 1, ODO_FORWARD_LEFT_MM, ODO_SIDEWAYS_AHEAD_MM);
        pp.resetPosAndIMU();
    }

    /** navX yaw as it reads (no sign applied), unwrapped. */
    private void readNav() {
        if (nav == null) return;
        try {
            navCalibrating = nav.isCalibrating();
            if (navCalibrating) return;
            double raw = nav.getAngularOrientation(AxesReference.INTRINSIC, AxesOrder.ZYX, AngleUnit.RADIANS).firstAngle;
            if (Double.isNaN(raw)) return;
            if (Double.isNaN(navLast)) navLast = raw;
            navYaw += Localizer.wrap(raw - navLast);
            navLast = raw;
        } catch (RuntimeException ignored) {
        }
    }

    private String navText() {
        if (navSilent != null) return "'" + GYRO_NAME + "' does NOT ANSWER (" + navSilent + "): not used";
        if (nav == null) return "'" + GYRO_NAME + "' not in the configuration";
        if (navCalibrating) return "calibrating - keep still";
        return String.format(Locale.US, "%.1f deg", Math.toDegrees(navYaw));
    }

    private void mark() {
        x0 = pp.getEncoderX();
        y0 = pp.getEncoderY();
    }

    private static String faultText(GoBildaPinpointDriver.DeviceStatus st) {
        switch (st) {
            case FAULT_X_POD_NOT_DETECTED: return "X pod not detected: check the forward pod's plug in the Pinpoint's X port.";
            case FAULT_Y_POD_NOT_DETECTED: return "Y pod not detected: check the sideways pod's plug in the Pinpoint's Y port.";
            case FAULT_NO_PODS_DETECTED:   return "No pods detected: plug both pods into the Pinpoint (X and Y ports).";
            case FAULT_IMU_RUNAWAY:        return "Pinpoint gyro fault: keep the robot still and press B.";
            default: return null;
        }
    }

    private void setCoast(boolean coast) {
        for (String n : new String[]{FRONT_LEFT, FRONT_RIGHT, BACK_LEFT, BACK_RIGHT}) {
            DcMotorEx m = hardwareMap.tryGet(DcMotorEx.class, n);
            if (m != null) m.setZeroPowerBehavior(coast ? DcMotor.ZeroPowerBehavior.FLOAT : DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }
}
