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
    private double smoothVolts = 0;   // battery, smoothed (~0.7 s) so one noisy read can't jolt the supply

    public Supply(HardwareMap hw) {
        motor = hw.get(DcMotorEx.class, SUPPLY);
        motor.setDirection(REVERSE_SUPPLY ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        // BRAKE so pieces stop instantly and don't drift into the flywheel.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /** Feeds at constant speed: full power scaled down on a high battery (SUPPLY_CONST_VOLTS). */
    public void feed()    { feed(1.0); }
    /** Feeds at f x that speed (the nonstop feed's slow part). */
    public void feed(double f) { setPower(constantSpeedPower(SUPPLY_FEED_POWER * f)); }
    /** Full feed power, no battery slow-down (the fast burst: pollen as fast as the supply goes). */
    public void feedFullPower() { setPower(SUPPLY_FEED_POWER); }
    public void reverse() { setPower(SUPPLY_REVERSE_POWER); }
    public void stop()    { setPower(0); }

    public void setPower(double p) {
        power = p;
        motor.setPower(p);
    }

    public double getPower() { return power; }

    /** Call with each new battery reading. */
    public void setVoltage(double volts) {
        if (volts < 7) return;                          // bad read
        smoothVolts = smoothVolts <= 0 ? volts : 0.7 * smoothVolts + 0.3 * volts;
    }

    /** The power that gives the speed p would give on a SUPPLY_CONST_VOLTS battery. */
    public double constantSpeedPower(double p) {
        if (SUPPLY_CONST_VOLTS <= 0 || smoothVolts <= 0) return p;
        return Math.min(1.0, p * SUPPLY_CONST_VOLTS / smoothVolts);
    }
}
