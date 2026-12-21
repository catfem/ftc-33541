package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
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
 * Pinpoint into an I2C port. Saved in FIRST/settings/33541_odometry.txt (only when you press Y).
 *
 *   1. TURN the robot LEFT (counter-clockwise seen from above) BY HAND, 5 full turns, its middle
 *      staying on the same spot, press A. The Pinpoint's own angle counts the turns. How far each
 *      pod rolled per turn = how far it sits from the middle; it also shows swapped pod plugs and
 *      an upside-down Pinpoint.
 *   2. PUSH the robot FORWARD a little (~10 cm), press A: which way the forward pod counts.
 *   3. PUSH the robot LEFT a little (~10 cm, sideways, not turning it), press A: which way the
 *      sideways pod counts.
 *   4. Y = SAVE. Optional first: HOLD A, the robot spins 2 turns itself and its position must
 *      stay put. B = start again (any step).
 * The drive motors coast in steps 1-3 so the robot can be turned and pushed by hand. Keep the
 * robot still at INIT and after B: the Pinpoint's gyro calibrates then.
 *
 * Why the pushes: a turn alone can't tell "pod on the left, counting forwards" from "on the right,
 * counting backwards" (or ahead / behind for the sideways pod): both read the same while turning,
 * and the spin check passes either way, but the wrong one makes a push that way read BACKWARDS:
 * the counter hit then drives away from its spot, towards the push, and keeps going
 * (tools/physim/drivesim2d.py backwards: 85-128 in from any hit). One short push per pod settles it.
 * Before 21 Dec only the forward pod was pushed and the sideways pod's side came from the CAD
 * (ahead of the middle when the forward pod is on the left): such a saved setup is not used any
 * more (OdometryStore "pinpoint2").
 */
@TeleOp(name = "33541 Odometry Setup", group = "33541")
public class OdometrySetup33541 extends LinearOpMode {

    private static final double SPIN_POWER = 0.4;          // the optional 2-turn check only
    private static final double SPIN_TURNS = 5;            // turned by hand in step 1
    private static final double CHECK_TURNS = 2;
    private static final int MIN_COUNTS = 2000;            // ~10 cm of pod travel

    private static final double MAX_PUSH_TURN_RAD = Math.toRadians(6);   // a push must not turn it

    private GoBildaPinpointDriver pp;
    private int x0, y0;
    private double hMark;

    @Override
    public void runOpMode() {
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
        String name = Localizer.nameOf(hardwareMap, pp);
        restart();
        setCoast(true);

        while (opModeInInit()) {
            pp.update();
            telemetry.addLine("33541 Odometry Setup. Keep the robot STILL, then press START.");
            telemetry.addData("Pinpoint", "'%s': %s", name, pp.getDeviceStatus());
            telemetry.update();
            sleep(20);
        }

        Gamepad prev = new Gamepad();
        int step = 1;
        double fwdSign = 1, sideSign = 1;
        double leftMm = ODO_FORWARD_LEFT_MM, aheadMm = ODO_SIDEWAYS_AHEAD_MM;
        double rx = 0, ry = 0;          // step 1: mm each pod rolled per radian of turn, as counted (signed)
        double cx0 = 0, cy0 = 0, px0 = 0, py0 = 0;
        boolean checking = false;
        String result = "", warn = "", check = "";
        boolean saved = false;
        pp.update();
        double h0 = pp.getHeading(UnnormalizedAngleUnit.RADIANS);
        mark();

        while (opModeIsActive()) {
            pp.update();
            GoBildaPinpointDriver.DeviceStatus st = pp.getDeviceStatus();
            int dX = pp.getEncoderX() - x0, dY = pp.getEncoderY() - y0;
            double h = pp.getHeading(UnnormalizedAngleUnit.RADIANS);
            boolean a = gamepad1.a && !prev.a, b = gamepad1.b && !prev.b, y = gamepad1.y && !prev.y;

            if (b) {   // start again (robot still: the gyro calibrates)
                drive.stop();
                step = 1; fwdSign = 1; sideSign = 1; leftMm = ODO_FORWARD_LEFT_MM; aheadMm = ODO_SIDEWAYS_AHEAD_MM;
                result = ""; warn = ""; check = ""; saved = false; checking = false;
                restart();
                setCoast(true);
                sleep(300);
                pp.update();
                h0 = pp.getHeading(UnnormalizedAngleUnit.RADIANS);
                mark();
                prev.copy(gamepad1);
                continue;
            }

            switch (step) {
                case 1: {
                    double turned = h - h0, turns = turned / (2 * Math.PI);
                    telemetry.addLine("STEP 1/3: TURN the robot LEFT (counter-clockwise seen from above) BY HAND,");
                    telemetry.addLine("          5 FULL TURNS, its middle staying on the same spot. Press A at 5.0.");
                    telemetry.addData("  turns (Pinpoint angle)", "%.2f of %.0f", turns, SPIN_TURNS);
                    if (a) {
                        if (turns <= -0.5) {
                            warn = "The Pinpoint's angle went DOWN: you turned it RIGHT, or the Pinpoint is upside"
                                    + " down (flip it). B = again, then turn LEFT.";
                        } else if (turns < SPIN_TURNS) {
                            warn = String.format(Locale.US, "Only %.2f turns: keep turning LEFT, press A at %.1f or more.",
                                    turns, SPIN_TURNS);
                        } else {
                            rx = dX / ODO_TICKS_PER_MM / turned;
                            ry = dY / ODO_TICKS_PER_MM / turned;
                            if (Math.abs(rx) > Math.abs(ry)) {
                                warn = String.format(Locale.US, "The X pod rolled %.0f mm per radian, the Y pod %.0f: the pod"
                                        + " plugs are swapped on the Pinpoint (forward pod -> X, sideways pod -> Y)."
                                        + " Swap them, B = again.", Math.abs(rx), Math.abs(ry));
                            } else if (Math.abs(rx) < 10) {
                                warn = String.format(Locale.US, "The forward pod hardly rolled (%.0f mm per radian): is it"
                                        + " touching the floor? B = again.", Math.abs(rx));
                            } else {
                                warn = Math.abs(Math.abs(rx) - 53) > 40 || Math.abs(Math.abs(ry) - 142.5) > 40
                                        ? "Far from the CAD (53 / 142.5 mm): pods touching the floor? turned about the"
                                          + " middle? (B = again)" : "";
                                result = String.format(Locale.US, "Turned %.2f turns LEFT: Pinpoint gyro OK. From the middle:"
                                        + " forward pod %.1f mm, sideways pod %.1f mm (CAD 53 / 142.5).",
                                        turns, Math.abs(rx), Math.abs(ry));
                                step = 2;
                                mark();
                            }
                        }
                    }
                    break;
                }
                case 2:
                    telemetry.addLine("STEP 2/3: PUSH the robot straight FORWARD a little (~10 cm), then press A.");
                    if (a) {
                        if (Math.abs(Localizer.wrap(h - hMark)) > MAX_PUSH_TURN_RAD) {
                            warn = String.format(Locale.US, "It turned %.0f deg while pushed: push it straight, not turning."
                                    + " Push again from here, press A.", Math.toDegrees(Localizer.wrap(h - hMark)));
                            mark();
                        } else if (Math.abs(dX) < MIN_COUNTS || Math.abs(dX) < 3 * Math.abs(dY)) {
                            warn = "X pod counted " + dX + ", Y pod " + dY + " (need " + MIN_COUNTS + "+ on X, 3x the Y pod)."
                                    + " Push straight forward a bit further, press A again.";
                        } else {
                            fwdSign = Math.signum(dX);
                            leftMm = -fwdSign * rx;                              // turning left, a pod on the LEFT rolls backwards
                            warn = "";
                            result += String.format(Locale.US, "\nForward pod: %.1f mm %s of the middle, %s.",
                                    Math.abs(leftMm), leftMm > 0 ? "LEFT" : "RIGHT",
                                    fwdSign > 0 ? "counts the normal way" : "counts backwards (fixed)");
                            step = 3;
                            mark();
                        }
                    }
                    break;
                case 3:
                    telemetry.addLine("STEP 3/3: PUSH the robot straight LEFT (sideways, towards its left side) a little");
                    telemetry.addLine("          (~10 cm), not turning it, then press A.");
                    if (a) {
                        if (Math.abs(Localizer.wrap(h - hMark)) > MAX_PUSH_TURN_RAD) {
                            warn = String.format(Locale.US, "It turned %.0f deg while pushed: push it straight sideways, not"
                                    + " turning. Push again from here, press A.", Math.toDegrees(Localizer.wrap(h - hMark)));
                            mark();
                        } else if (Math.abs(dY) < MIN_COUNTS || Math.abs(dY) < 3 * Math.abs(dX)) {
                            warn = "Y pod counted " + dY + ", X pod " + dX + " (need " + MIN_COUNTS + "+ on Y, 3x the X pod)."
                                    + " Push straight LEFT a bit further, press A again.";
                        } else {
                            sideSign = Math.signum(dY);                          // + = counts up going LEFT
                            aheadMm = sideSign * ry;                             // turning left, a pod AHEAD rolls left (+)
                            // what the setup before 21 Dec guessed from the CAD instead of this push
                            boolean cadGuessRight = Math.signum(aheadMm) == Math.signum(leftMm);
                            Localizer.configure(pp, fwdSign, sideSign, leftMm, aheadMm);
                            warn = "";
                            result += String.format(Locale.US, "\nSideways pod: %.1f mm %s of the middle, %s.%s",
                                    Math.abs(aheadMm), aheadMm > 0 ? "AHEAD" : "BEHIND",
                                    sideSign > 0 ? "counts the normal way" : "counts backwards (fixed)",
                                    cadGuessRight ? ""
                                            : "\n!! The setup before 21 Dec guessed the OTHER side from the CAD: with it a"
                                              + "\n   sideways push read BACKWARDS (the counter hit drove off towards the push).");
                            step = 4;
                            setCoast(false);
                            pp.update();
                            px0 = pp.getPosX(DistanceUnit.INCH);
                            py0 = pp.getPosY(DistanceUnit.INCH);
                        }
                    }
                    break;
                default: {
                    if (saved) telemetry.addLine("SAVED. TeleOp uses it from its next start.");
                    else telemetry.addLine("DONE: Y = SAVE. Optional first: HOLD A = the robot spins 2 turns itself and its"
                            + " position must stay put. B = start again.");
                    double px = pp.getPosX(DistanceUnit.INCH), py = pp.getPosY(DistanceUnit.INCH);
                    double ex = px - px0, ey = py - py0, c = Math.cos(h), s = Math.sin(h);
                    telemetry.addData("  moved since step 3", "forward %+.1f in, left %+.1f in (push it to see)",
                            ex * c + ey * s, -ex * s + ey * c);
                    if (a) { checking = true; h0 = h; cx0 = px; cy0 = py; check = ""; }
                    double turnedC = h - h0, moved = Math.hypot(px - cx0, py - cy0);
                    if (checking && turnedC < -0.5) {
                        drive.stop();
                        checking = false;
                        check = "The robot turned RIGHT on a left-turn command: a drive motor direction"
                                + " (REVERSE_LEFT/RIGHT_DRIVE) is wrong. The pod numbers are still fine: Y saves them.";
                    } else if (checking && gamepad1.a && turnedC < CHECK_TURNS * 2 * Math.PI) {
                        drive.driveRobotCentric(0, 0, -SPIN_POWER);   // - = counter-clockwise
                        telemetry.addData("  check", "%.2f of %.0f turns, moved %.2f in", turnedC / (2 * Math.PI), CHECK_TURNS, moved);
                    } else {
                        drive.stop();
                        if (checking && turnedC >= CHECK_TURNS * 2 * Math.PI) {
                            check = String.format(Locale.US, "Check: the position moved %.2f in over %.0f turns - %s", moved, CHECK_TURNS,
                                    moved < 1.0 ? "GOOD" : "TOO MUCH: pods touching the floor? turn more steadily about the middle, B = again");
                            checking = false;
                        }
                    }
                    if (y) {
                        drive.stop();
                        ODO_FORWARD_SIGN = fwdSign;
                        ODO_SIDEWAYS_SIGN = sideSign;
                        ODO_FORWARD_LEFT_MM = leftMm;
                        ODO_SIDEWAYS_AHEAD_MM = aheadMm;
                        saved = OdometryStore.save();
                        if (!saved) warn = "Could not write the settings file.";
                    }
                    break;
                }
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

    private void mark() {
        x0 = pp.getEncoderX();
        y0 = pp.getEncoderY();
        hMark = pp.getHeading(UnnormalizedAngleUnit.RADIANS);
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
