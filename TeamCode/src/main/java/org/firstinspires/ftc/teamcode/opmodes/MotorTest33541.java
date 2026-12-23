package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * MOTOR TEST: up to 8 motors, each with its own speed (default 6000 rpm).
 * Motors are read by name: motor1, motor2 ... motor8. Names missing from the active
 * configuration show as "not configured" and are skipped.
 * Every motor starts STOPPED.
 *
 * Gamepad 1:
 *   dpad left / right   pick a motor (the one marked >)
 *   dpad up / down      its speed +/- 100 rpm (hold right bumper: +/- 1000), 0-6000
 *   A                   start / stop the picked motor
 *   X                   reverse the picked motor
 *   Y                   start ALL motors
 *   B                   stop ALL motors
 *   left bumper         speed control (encoder, rpm) <-> plain power (rpm / 6000)
 *                       Use plain power for a motor with no encoder cable: speed
 *                       control without an encoder runs the motor at full power.
 */
@TeleOp(name = "Motor Test", group = "33541")
public class MotorTest33541 extends LinearOpMode {

    private static final int MAX_MOTORS = 8;
    private static final double DEFAULT_RPM = 6000;
    private static final double MAX_RPM = 6000;
    private static final double STEP_RPM = 100;
    private static final double BIG_STEP_RPM = 1000;
    /** Encoder ticks per motor-shaft revolution when the configured motor type does not say. */
    private static final double DEFAULT_TICKS_PER_REV = 28;

    private static class Slot {
        String name;
        DcMotorEx motor;
        double rpm = DEFAULT_RPM;
        boolean on = false;
        boolean reversed = false;
        double ticksPerRev;
    }

    @Override
    public void runOpMode() {
        // Fixed names motor1 ... motor8. A name missing from the configuration shows as
        // "not configured" and is skipped.
        List<Slot> slots = new ArrayList<>();
        int found = 0;
        for (int i = 1; i <= MAX_MOTORS; i++) {
            Slot s = new Slot();
            s.name = "motor" + i;
            DcMotorEx m = hardwareMap.tryGet(DcMotorEx.class, s.name);
            s.motor = m;
            s.ticksPerRev = DEFAULT_TICKS_PER_REV;
            if (m != null) {
                found++;
                double tpr = m.getMotorType().getTicksPerRev();
                if (tpr > 0) s.ticksPerRev = tpr;
                m.setPower(0);
                m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            }
            slots.add(s);
        }

        telemetry.addLine(String.format(Locale.US, "Motor Test: %d of motor1-motor8 configured, all start STOPPED", found));
        for (Slot s : slots) telemetry.addLine("  " + s.name + (s.motor == null ? "  (not configured)" : ""));
        telemetry.update();
        waitForStart();

        Gamepad prev = new Gamepad();
        Gamepad now = new Gamepad();
        int sel = 0;
        boolean velocityMode = true;

        while (opModeIsActive()) {
            now.copy(gamepad1);
            int n = slots.size();
            if (n > 0) {
                if (now.dpad_right && !prev.dpad_right) sel = (sel + 1) % n;
                if (now.dpad_left && !prev.dpad_left) sel = (sel + n - 1) % n;
                Slot cur = slots.get(sel);
                double step = now.right_bumper ? BIG_STEP_RPM : STEP_RPM;
                if (now.dpad_up && !prev.dpad_up) cur.rpm = Math.min(MAX_RPM, cur.rpm + step);
                if (now.dpad_down && !prev.dpad_down) cur.rpm = Math.max(0, cur.rpm - step);
                if (now.a && !prev.a) cur.on = !cur.on;
                if (now.x && !prev.x) cur.reversed = !cur.reversed;
                if (now.y && !prev.y) for (Slot s : slots) s.on = true;
                if (now.b && !prev.b) for (Slot s : slots) s.on = false;
            }
            if (now.left_bumper && !prev.left_bumper) {
                velocityMode = !velocityMode;
                for (Slot s : slots) if (s.motor != null) {
                    s.motor.setPower(0);                                         // re-applied below
                    // with RUN_USING_ENCODER the hub takes even setPower() for a speed
                    s.motor.setMode(velocityMode ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                }
            }
            prev.copy(now);

            for (Slot s : slots) {
                if (s.motor == null) continue;
                double sign = s.reversed ? -1 : 1;
                if (!s.on) {
                    s.motor.setPower(0);
                } else if (velocityMode) {
                    s.motor.setVelocity(sign * s.rpm / 60.0 * s.ticksPerRev);
                } else {
                    s.motor.setPower(sign * s.rpm / MAX_RPM);
                }
            }

            telemetry.addLine(velocityMode
                    ? "Mode: SPEED CONTROL (encoder)   [left bumper: plain power]"
                    : "Mode: PLAIN POWER (rpm / 6000)  [left bumper: speed control]");
            telemetry.addLine("dpad L/R pick  U/D +/-100 (RB +/-1000)  A on/off  X reverse  Y all on  B all off");
            for (int i = 0; i < slots.size(); i++) {
                Slot s = slots.get(i);
                if (s.motor == null) {
                    telemetry.addLine(String.format(Locale.US, "%s %-8s not configured", i == sel ? ">" : " ", s.name));
                    continue;
                }
                double measured = s.motor.getVelocity() / s.ticksPerRev * 60.0;
                telemetry.addLine(String.format(Locale.US, "%s %-8s %-3s set %5.0f%s  real %6.0f rpm  %.2f pwr  %.1f A",
                        i == sel ? ">" : " ", s.name, s.on ? "ON" : "off", s.rpm, s.reversed ? " REV" : "",
                        measured, s.motor.getPower(), s.motor.getCurrent(CurrentUnit.AMPS)));
            }
            telemetry.update();
        }
        for (Slot s : slots) if (s.motor != null) s.motor.setPower(0);
    }
}
