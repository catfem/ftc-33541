package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Supply (transfer / feeder) - moves game pieces from the intake into the shooter.
 *
 *   intake()  loading (shooter off): SUPPLY_INTAKE_RPM held by a PID on the motor's own encoder
 *   feed()    shooting: full power, exactly as before the PID
 */
public class Supply {

    private final DcMotorEx motor;
    private double power = 0, sent = Double.NaN;       // wanted; what the hub was told last
    private double rpm = 0;
    private long rpmNs = Long.MIN_VALUE;

    // the intake PID
    private boolean holding = false, upToSpeed = false;
    private long lastNs;
    private double sinceStart, integral, lastRpm, slope;
    private long turnedNs = System.nanoTime();         // it last turned, or was not at full power

    public Supply(HardwareMap hw) { this(hw.get(DcMotorEx.class, SUPPLY)); }

    Supply(DcMotorEx motor) {
        this.motor = motor;
        motor.setDirection(REVERSE_SUPPLY ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        // BRAKE so pieces stop instantly and don't drift into the flywheel.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // No hub speed control: feed() must stay plain full power. The PID below only sets powers.
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /** Feeds at full power (SUPPLY_FEED_POWER): never slowed, never stopped mid-burst. */
    public void feed()    { setPower(SUPPLY_FEED_POWER); }
    public void reverse() { setPower(SUPPLY_REVERSE_POWER); }
    public void stop()    { setPower(0); }

    /** Loading: holds SUPPLY_INTAKE_RPM. Every loop, with the battery voltage; the hub is only used every SUPPLY_PERIOD_S. */
    public void intake(double volts) { intakeAt(volts, System.nanoTime()); }

    void intakeAt(double volts, long now) {
        if (holding && now - lastNs < SUPPLY_PERIOD_S * 1e9) return;
        intake(volts, holding ? (now - lastNs) * 1e-9 : 0);
        lastNs = now;
    }

    void intake(double volts, double dt) {
        if (SUPPLY_INTAKE_RPM <= 0) { feed(); return; }
        rpm = read();
        // Encoder cable out: it reads 0, and the PID ends at full power, as before it existed.
        if (Double.isNaN(rpm)) rpm = 0;
        if (!holding) {
            holding = true;
            upToSpeed = false;
            sinceStart = integral = slope = 0;
            lastRpm = rpm;
            dt = 0;
        }
        dt = Math.max(0, Math.min(0.1, dt));
        sinceStart += dt;
        double missing = SUPPLY_INTAKE_RPM - rpm;
        if (dt > 0) slope = 0.7 * slope + 0.3 * (rpm - lastRpm) / dt;
        lastRpm = rpm;
        double base = SUPPLY_INTAKE_RPM / SUPPLY_FREE_RPM * 12 / Math.max(8, volts) + SUPPLY_KP * missing - SUPPLY_KD * slope;
        // The I part waits until it is up to speed, and stops where the power can't follow: no overshoot.
        if (missing < 100 || sinceStart > 0.4) upToSpeed = true;
        double p = base + integral;
        if (upToSpeed && (p < 1 || missing < 0) && (p > 0 || missing > 0))
            integral = Math.max(-0.5, Math.min(0.7, integral + SUPPLY_KI * missing * dt));
        power = Math.max(0, Math.min(1, base + integral));
        if (Drivetrain.isNews(power, sent)) motor.setPower(sent = power);
    }

    public void setPower(double p) {
        holding = false;
        power = p;
        motor.setPower(sent = p);
    }

    public double getPower() { return power; }

    /** Every loop: at full power for STUCK_S and not turning (jammed, or its encoder cable is out). */
    public boolean isStuck() { return isStuck(System.nanoTime()); }

    boolean isStuck(long nowNs) {
        if (power < 0.95 || Math.abs(getRpm(nowNs)) >= 30) turnedNs = nowNs;
        return nowNs - turnedNs > SUPPLY_STUCK_S * 1e9;
    }

    /**
     * The motor's speed (rpm, + = towards the shooter). Its hub is read for nothing else (~5 ms of the loop), so only the
     * intake PID reads it often (SUPPLY_PERIOD_S); in a burst every 0.1 s is enough (jam, log).
     */
    public double getRpm() { return getRpm(System.nanoTime()); }

    private double getRpm(long nowNs) {
        if (!holding && (rpmNs == Long.MIN_VALUE || nowNs - rpmNs >= 100_000_000L)) {
            rpm = read();
            rpmNs = nowNs;
        }
        return rpm;
    }

    private double read() { return motor.getVelocity() * 60 / SUPPLY_TICKS_PER_REV; }

    public String getStatus() {
        if (!holding) return String.format(java.util.Locale.US, "%.2f", power);
        double rpm = getRpm();
        return String.format(java.util.Locale.US, "INTAKING %.0f of %.0f rpm, power %.2f%s", rpm, SUPPLY_INTAKE_RPM, power,
                power > 0.95 && Math.abs(rpm) < 30 ? "  !! jammed, or its encoder cable is out" : "");
    }
}
