package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.List;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Mecanum drivetrain (robot-centric) on LF / RF / LB / RB.
 *
 * Optional: if any of the 4 motors is missing from the Driver Station configuration, the
 * drivetrain stays off (isAvailable() false, getMissing() names them) and the rest of the robot
 * still starts. The hub's config of 17 Dec has LB and RB but not LF and RF.
 */
public class Drivetrain {

    private final DcMotorEx fl, fr, bl, br;
    private final String missing;

    public Drivetrain(HardwareMap hw) {
        List<String> miss = new ArrayList<>();
        fl = find(hw, FRONT_LEFT, miss);
        fr = find(hw, FRONT_RIGHT, miss);
        bl = find(hw, BACK_LEFT, miss);
        br = find(hw, BACK_RIGHT, miss);
        missing = String.join(", ", miss);
        if (!isAvailable()) return;

        DcMotorSimple.Direction left  = REVERSE_LEFT_DRIVE  ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
        DcMotorSimple.Direction right = REVERSE_RIGHT_DRIVE ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
        fl.setDirection(left);
        bl.setDirection(left);
        fr.setDirection(right);
        br.setDirection(right);
        for (DcMotorEx m : new DcMotorEx[]{fl, fr, bl, br}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setPower(0);
        }
    }

    private static DcMotorEx find(HardwareMap hw, String name, List<String> miss) {
        DcMotorEx m = hw.tryGet(DcMotorEx.class, name);
        if (m == null) miss.add(name);
        return m;
    }

    /** All 4 drive motors are in the configuration. */
    public boolean isAvailable() { return missing.isEmpty(); }

    /** Drive motors missing from the configuration, e.g. "LF, RF" ("" = none). */
    public String getMissing() { return missing; }

    /**
     * @param forward  + is forward
     * @param strafe   + is right
     * @param turn     + is clockwise
     */
    public void driveRobotCentric(double forward, double strafe, double turn) {
        if (!isAvailable()) return;
        double denom = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(turn), 1.0);
        fl.setPower((forward + strafe + turn) / denom);
        bl.setPower((forward - strafe + turn) / denom);
        fr.setPower((forward - strafe - turn) / denom);
        br.setPower((forward + strafe - turn) / denom);
    }

    public void stop() {
        driveRobotCentric(0, 0, 0);
    }
}
