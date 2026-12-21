package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** The intake and supply always move together. Reverse remains available to clear a jam. */
public final class Feeder {
    private final DcMotor intake;
    private final DcMotor supply;
    private double power;
    private boolean waiting;

    public Feeder(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotor.class, "intake");
        supply = hardwareMap.get(DcMotor.class, "supply");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        supply.setDirection(DcMotorSimple.Direction.FORWARD);
        for (DcMotor motor : new DcMotor[]{intake, supply}) {
            motor.setPower(0);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    static double requestedPower(boolean forward, boolean reverse, boolean ready) {
        if (forward == reverse) return 0;
        if (reverse) return -1;
        return ready ? 1 : 0;
    }

    public void update(boolean forward, boolean reverse, boolean ready) {
        waiting = forward && !reverse && !ready;
        power = requestedPower(forward, reverse, ready);
        intake.setPower(power);
        supply.setPower(power);
    }

    public void stop() {
        update(false, false, false);
    }

    public void report(Telemetry telemetry) {
        telemetry.addData("Intake + supply", waiting ? "waiting for READY"
                : power > 0 ? "feeding" : power < 0 ? "reverse" : "stopped");
    }
}
