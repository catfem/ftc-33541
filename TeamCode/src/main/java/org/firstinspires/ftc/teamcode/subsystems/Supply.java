package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Supply (transfer / feeder) - moves game pieces from the intake into the shooter.
 */
public class Supply {

    private final DcMotorEx motor;
    private double power = 0;

    public Supply(HardwareMap hw) {
        motor = hw.get(DcMotorEx.class, SUPPLY);
        motor.setDirection(REVERSE_SUPPLY ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        // BRAKE so pieces stop instantly and don't drift into the flywheel.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /** Feeds at full power (SUPPLY_FEED_POWER): never slowed, never stopped mid-burst. */
    public void feed()    { setPower(SUPPLY_FEED_POWER); }
    public void reverse() { setPower(SUPPLY_REVERSE_POWER); }
    public void stop()    { setPower(0); }

    public void setPower(double p) {
        power = p;
        motor.setPower(p);
    }

    public double getPower() { return power; }
}
