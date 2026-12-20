package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/** Ground intake roller. */
public class  Intake {

    private final DcMotorEx motor;
    private double power = 0;

    public Intake(HardwareMap hw) {
        motor = hw.get(DcMotorEx.class, INTAKE);
        motor.setDirection(REVERSE_INTAKE ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void in()      { setPower(INTAKE_POWER); }
    public void out()     { setPower(OUTTAKE_POWER); }
    public void stop()    { setPower(0); }

    public void setPower(double p) {
        power = p;
        motor.setPower(p);
    }

    public double getPower() { return power; }
    public boolean isIntaking() { return power > 0; }
}
