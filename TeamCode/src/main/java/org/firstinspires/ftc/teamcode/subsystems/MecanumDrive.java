package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * Team 33541 mecanum drivetrain.
 *
 * Hardware names must match the active robot configuration on the Control Hub:
 *   LF = left front, LB = left back, RF = right front, RB = right back.
 *
 * Use 33541: Hardware Check to verify each wheel after a wiring or configuration change.
 */
public class MecanumDrive {

    // ---- Configuration names (must match the Driver Station robot configuration) ----
    public static final String LEFT_FRONT  = "LF";
    public static final String LEFT_BACK   = "LB";
    public static final String RIGHT_FRONT = "RF";
    public static final String RIGHT_BACK  = "RB";

    // ---- Motor directions: positive power spins every wheel "forward", as in the TeleOp's Drivetrain ----
    private static final DcMotorSimple.Direction LEFT_DIRECTION  = direction(RobotConstants.REVERSE_LEFT_DRIVE);
    private static final DcMotorSimple.Direction RIGHT_DIRECTION = direction(RobotConstants.REVERSE_RIGHT_DRIVE);

    private static DcMotorSimple.Direction direction(boolean reverse) {
        return reverse ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }

    private final DcMotor leftFront;
    private final DcMotor leftBack;
    private final DcMotor rightFront;
    private final DcMotor rightBack;

    private double lfPower, lbPower, rfPower, rbPower;

    public MecanumDrive(HardwareMap hardwareMap) {
        leftFront  = hardwareMap.get(DcMotor.class, LEFT_FRONT);
        leftBack   = hardwareMap.get(DcMotor.class, LEFT_BACK);
        rightFront = hardwareMap.get(DcMotor.class, RIGHT_FRONT);
        rightBack  = hardwareMap.get(DcMotor.class, RIGHT_BACK);

        leftFront.setDirection(LEFT_DIRECTION);
        leftBack.setDirection(LEFT_DIRECTION);
        rightFront.setDirection(RIGHT_DIRECTION);
        rightBack.setDirection(RIGHT_DIRECTION);

        for (DcMotor m : new DcMotor[]{leftFront, leftBack, rightFront, rightBack}) {
            m.setPower(0);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    /**
     * Robot-centric mecanum drive.
     *
     * @param forward +1 = full speed forward, -1 = full speed backward
     * @param strafe  +1 = full speed right,   -1 = full speed left
     * @param turn    +1 = turn clockwise,     -1 = turn counter-clockwise
     */
    public void drive(double forward, double strafe, double turn) {
        double lf = forward + strafe + turn;
        double lb = forward - strafe + turn;
        double rf = forward - strafe - turn;
        double rb = forward + strafe - turn;

        // Scale down so no wheel exceeds 100% while keeping the ratio between wheels.
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(lf), Math.abs(lb)),
                                            Math.max(Math.abs(rf), Math.abs(rb))));

        setPowers(lf / max, lb / max, rf / max, rb / max);
    }

    public void setPowers(double lf, double lb, double rf, double rb) {
        lfPower = lf;
        lbPower = lb;
        rfPower = rf;
        rbPower = rb;
        leftFront.setPower(lf);
        leftBack.setPower(lb);
        rightFront.setPower(rf);
        rightBack.setPower(rb);
    }

    public void report(Telemetry telemetry) {
        telemetry.addData("Drive LF / RF", "%.2f / %.2f", lfPower, rfPower);
        telemetry.addData("Drive LB / RB", "%.2f / %.2f", lbPower, rbPower);
    }

    public void stop() {
        setPowers(0, 0, 0, 0);
    }
}
