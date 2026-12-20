package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Owns the Shooter Bot's velocity-controlled flywheel and its encoder. (Renamed from Shooter when
 * PR #2 met master: subsystems.Shooter is the 33541 TeleOp's flywheel, with model control.)
 */
public final class BotShooter {
    private final DcMotorEx motor;
    private final ShooterControl control = new ShooterControl();
    private double measuredRpm;

    public BotShooter(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "shooter");
        motor.setPower(0);
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void adjustTarget(int steps) { control.adjustTarget(steps); }
    public void toggle() { control.toggle(); }
    public boolean isReady() { return control.isReady(); }

    public void update() {
        if (control.isEnabled()) {
            motor.setVelocity(ShooterControl.toTicksPerSecond(control.targetRpm()));
            measuredRpm = ShooterControl.toRpm(motor.getVelocity());
            control.sample(measuredRpm, System.nanoTime() / 1_000_000L);
        } else {
            motor.setPower(0);
        }
    }

    public void stop() {
        control.stop();
        motor.setPower(0);
    }

    public int encoderTicks() { return motor.getCurrentPosition(); }

    public void showProfile(Telemetry telemetry) {
        telemetry.addData("Verify flywheel", "%.2f ticks/rev | max %.0f RPM",
                ShooterControl.TICKS_PER_REV, ShooterControl.MAX_RPM);
    }

    public void report(Telemetry telemetry) {
        // Read coasting speed only on telemetry frames.
        double rpm = control.isEnabled() ? measuredRpm : ShooterControl.toRpm(motor.getVelocity());
        String state = isReady() ? "READY" : control.isEnabled() ? "SPINNING UP" : "OFF";
        telemetry.addData("Shooter", "%s | target %.0f RPM | actual %.0f RPM",
                state, control.targetRpm(), rpm);
        telemetry.addData("Shooter current", "%.2f A", motor.getCurrent(CurrentUnit.AMPS));
    }
}
