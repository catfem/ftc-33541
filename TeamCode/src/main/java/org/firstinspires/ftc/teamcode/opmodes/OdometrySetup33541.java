package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.calib.CalibrationStore;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;
import org.firstinspires.ftc.teamcode.tuning.OdometryCalibration;
import org.firstinspires.ftc.teamcode.tuning.OdometryStore;

import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * 33541 ODOMETRY SETUP - run once (and again if a pod is re-plugged, moved, or the Pinpoint is
 * re-mounted). All with gamepad 1: the drive motors move the robot, nobody turns or pushes it by hand
 * (22 Dec 2026; by hand its middle wandered while turning).
 *
 * The two pods plug into a goBILDA Pinpoint (X port = forward pod, Y port = sideways pod), the
 * Pinpoint into an I2C port. Saved in FIRST/settings/33541_odometry.txt (only when you press Y).
 *
 *   1. HOLD A: it turns 3 times LEFT, then 3 times RIGHT on the spot (needs ~3 ft free all round).
 *      How far each pod rolled per turn = how far it sits from the middle. Did it turn left first? A = yes, X = no.
 *   2. HOLD A: it drives ~20 in FORWARD. Did it go forward? A = yes, X = no.
 *   3. HOLD A: it drives ~20 in LEFT. Did it go left? A = yes, X = no.
 *   4. Y = SAVE. Optional first: HOLD A = 2 turns, its position must stay put; or drive around with
 *      the sticks and come back: the position must come back to 0.
 * Letting go of A stops the robot at once; holding it again goes on. The sticks drive it slowly at
 * any time (to make room). B = start again. Keep the robot still at INIT and after B: the
 * Pinpoint's gyro calibrates then. The measuring itself: tuning/OdometryCalibration.
 *
 * Why the drives: a turn alone can't tell "pod on the left, counting forwards" from "on the right,
 * counting backwards" (or ahead / behind for the sideways pod): both read the same while turning,
 * and the spin check passes either way, but the wrong one makes a push that way read BACKWARDS:
 * the counter hit then drives away from its spot, towards the push, and keeps going
 * (tools/physim/drivesim2d.py backwards: 85-128 in from any hit). A setup saved before 22 Dec is from
 * before the drive motors were rewired: TeleOp uses it, but checks the directions while driving first.
 *
 * A bad floor doesn't stop it (team, 22 Dec): pods that miss counts give a warning. If a drive doesn't show
 * which way a pod counts: HOLD A again, or Y = use it as it is.
 */
@TeleOp(name = "33541 Odometry Setup", group = "33541")
public class OdometrySetup33541 extends LinearOpMode {

    private static final double SPIN_POWER = 0.3, CHECK_TURNS = 2;    // the optional check at the end

    private GoBildaPinpointDriver pp;

    @Override
    public void runOpMode() {
        CalibrationStore.load();
        OdometryStore.load();                              // keeps a measured scale when this one saves
        Drivetrain drive = new Drivetrain(hardwareMap);
        pp = Localizer.findPinpoint(hardwareMap);
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        // A silent I2C device is checked ONCE and then left alone: reading it over and over hung
        // the Control Hub (19 Dec 13:22 hub time).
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
        if (!drive.isAvailable()) {
            telemetry.addLine("!! NO DRIVING: " + drive.getMissing() + " not in the robot configuration.");
            telemetry.addLine("   This setup drives the robot itself. Add the motors, then run it again.");
            telemetry.update();
            waitForStart();
            return;
        }
        String name = Localizer.nameOf(hardwareMap, pp);
        restart();

        while (opModeInInit()) {
            pp.update();
            telemetry.addLine("33541 Odometry Setup. Keep the robot STILL, then press START.");
            telemetry.addLine("THE ROBOT WILL DRIVE ITSELF while gamepad 1 A is held: ~3 ft free all round it.");
            telemetry.addData("Pinpoint", "'%s': %s", name, pp.getDeviceStatus());
            telemetry.update();
            sleep(20);
        }

        Gamepad prev = new Gamepad();
        OdometryCalibration cal = new OdometryCalibration();
        ElapsedTime clock = new ElapsedTime();
        boolean configured = false, checking = false, saved = false;
        double hCheck = 0, cx0 = 0, cy0 = 0, px0 = 0, py0 = 0, h0 = 0;     // where the check began; where step 3 ended
        String check = "";

        while (opModeIsActive()) {
            pp.update();
            GoBildaPinpointDriver.DeviceStatus st = pp.getDeviceStatus();
            double h = pp.getHeading(UnnormalizedAngleUnit.RADIANS), omega = pp.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
            boolean a = gamepad1.a && !gamepad1.start;         // START + A = the Driver Station's gamepad pick
            boolean aNow = a && !prev.a, xNow = gamepad1.x && !prev.x;
            // not READY (or a broken read): stand still, whatever is held
            boolean ok = st == GoBildaPinpointDriver.DeviceStatus.READY && !Double.isNaN(h) && !Double.isNaN(omega);

            if (gamepad1.b && !prev.b) {                       // start again (robot still: the gyro calibrates)
                drive.stop();
                sleep(400);
                restart();
                sleep(300);
                cal = new OdometryCalibration();
                configured = checking = saved = false;
                check = "";
                prev.copy(gamepad1);
                continue;
            }

            if (!ok) {
                drive.stop();
                checking = false;
            } else {
                double f = stick(-gamepad1.left_stick_y), s = stick(gamepad1.left_stick_x), t = stick(gamepad1.right_stick_x);
                cal.update(clock.seconds(), pp.getEncoderX(), pp.getEncoderY(), h, omega, a, aNow, xNow, f, s, t);
                double turnOut = cal.turn;
                if (cal.getStep() == OdometryCalibration.Step.DONE) {
                    if (!configured) {
                        Localizer.configure(pp, cal.forwardSign, cal.sidewaysSign, cal.leftMm, cal.aheadMm);
                        pp.update();
                        px0 = pp.getPosX(DistanceUnit.INCH);
                        py0 = pp.getPosY(DistanceUnit.INCH);
                        h0 = h;
                        configured = true;                     // (this A press was the answer to step 3)
                    } else {
                        double px = pp.getPosX(DistanceUnit.INCH), py = pp.getPosY(DistanceUnit.INCH);
                        if (aNow) { checking = true; hCheck = h; cx0 = px; cy0 = py; check = ""; }
                        double turned = h - hCheck, moved = Math.hypot(px - cx0, py - cy0);
                        if (checking && turned >= CHECK_TURNS * 2 * Math.PI) {
                            check = String.format(Locale.US, "Check: the position moved %.2f in over %.0f turns - %s", moved, CHECK_TURNS,
                                    moved < 1.0 ? "GOOD" : "a lot: uneven floor, or a pod lifts off? Y = save anyway, B = again");
                            checking = false;
                        } else if (checking && a) {
                            turnOut = -SPIN_POWER;             // - = counter-clockwise
                        } else {
                            checking = false;
                        }
                    }
                }
                drive.driveRobotCentric(cal.forward, cal.strafe, turnOut);
            }

            if (gamepad1.y && !prev.y && cal.getStep() == OdometryCalibration.Step.DONE) {
                drive.stop();
                ODO_FORWARD_SIGN = cal.forwardSign;
                ODO_SIDEWAYS_SIGN = cal.sidewaysSign;
                ODO_FORWARD_LEFT_MM = cal.leftMm;
                ODO_SIDEWAYS_AHEAD_MM = cal.aheadMm;
                OdometryStore.checked = cal.directionsChecked;
                saved = OdometryStore.save();
                if (!saved) check = "!! Could not write the settings file.";
            } else if (gamepad1.y && !prev.y && cal.isUnclear()) {
                drive.stop();
                cal.useAsIs();
            }

            switch (cal.getStep()) {
                case SPIN_LEFT:
                case SPIN_RIGHT:
                    telemetry.addLine("STEP 1/3: HOLD A. The robot turns 3 times LEFT, then 3 times RIGHT, on the spot.");
                    telemetry.addData("  " + (cal.getStep() == OdometryCalibration.Step.SPIN_LEFT ? "left" : "right"), "%.1f of %d turns",
                            cal.getProgress() * OdometryCalibration.SPIN_TURNS, OdometryCalibration.SPIN_TURNS);
                    break;
                case CONFIRM_TURN:
                    telemetry.addLine("Did it turn LEFT first (counter-clockwise seen from above), then right?   A = yes   X = no");
                    break;
                case FORWARD:
                    telemetry.addLine("STEP 2/3: HOLD A. The robot drives ~20 in FORWARD and stops.");
                    break;
                case CONFIRM_FORWARD:
                    telemetry.addLine("Did the robot really go FORWARD (intake first)?   A = yes   X = no");
                    break;
                case LEFT:
                    telemetry.addLine("STEP 3/3: HOLD A. The robot drives ~20 in LEFT (sideways) and stops.");
                    break;
                case CONFIRM_LEFT:
                    telemetry.addLine("Did the robot really go LEFT (seen from behind it)?   A = yes   X = no");
                    break;
                case FAILED:
                    telemetry.addLine("STOPPED. Fix what it says below, then B = start again.");
                    break;
                default:
                    telemetry.addLine(saved ? "SAVED. TeleOp uses it from its next start."
                            : "DONE: Y = SAVE. Optional first: HOLD A = 2 turns (the position must stay put), or drive around.");
                    if (configured) {
                        double ex = pp.getPosX(DistanceUnit.INCH) - px0, ey = pp.getPosY(DistanceUnit.INCH) - py0;
                        telemetry.addData("  position", "forward %+.1f in, left %+.1f in (0, 0 = where step 3 ended)",
                                ex * Math.cos(h0) + ey * Math.sin(h0), -ex * Math.sin(h0) + ey * Math.cos(h0));
                    }
                    break;
            }
            if (cal.getStep() != OdometryCalibration.Step.DONE && cal.getStep() != OdometryCalibration.Step.FAILED)
                telemetry.addLine("  Let go = stop. Sticks = drive slowly to make room. B = start again.");
            telemetry.addLine();
            if (!cal.result.isEmpty()) telemetry.addLine(cal.result);
            if (!check.isEmpty()) telemetry.addLine(check);
            if (!cal.warn.isEmpty()) telemetry.addLine("!! " + cal.warn);
            String fault = faultText(st);
            if (fault != null) telemetry.addLine("!! " + fault);
            telemetry.addLine();
            telemetry.addData("Pinpoint", "'%s': %s, %.1f deg", name, st, Math.toDegrees(h));
            telemetry.addData("  counts", "X pod (forward) %+d, Y pod (sideways) %+d", pp.getEncoderX(), pp.getEncoderY());
            telemetry.update();
            prev.copy(gamepad1);
            prev.a = a;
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

    private static double stick(double v) { return Math.abs(v) < STICK_DEADBAND ? 0 : v; }

    private static String faultText(GoBildaPinpointDriver.DeviceStatus st) {
        switch (st) {
            case FAULT_X_POD_NOT_DETECTED: return "X pod not detected: check the forward pod's plug in the Pinpoint's X port.";
            case FAULT_Y_POD_NOT_DETECTED: return "Y pod not detected: check the sideways pod's plug in the Pinpoint's Y port.";
            case FAULT_NO_PODS_DETECTED:   return "No pods detected: plug both pods into the Pinpoint (X and Y ports).";
            case FAULT_IMU_RUNAWAY:        return "Pinpoint gyro fault: keep the robot still and press B.";
            default: return null;
        }
    }
}
