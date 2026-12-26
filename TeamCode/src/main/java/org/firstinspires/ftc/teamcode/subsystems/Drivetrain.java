package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.List;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Mecanum drivetrain on LF / RF / LB / RB (robot-centric commands; field-centric and the holds
 * are in control/DriveAssist).
 *
 * Reversal cap (DRIVE_REVERSAL_CAP): when a motor is told to brake or reverse its wheel, its
 * current is kept at or below its 12 V stall current. The wheel speeds come from the odometry
 * (ground speed, setGroundSpeed); without odometry the cap is off and the drive is as before.
 * It never limits a motor that is speeding its wheel up, and braking at 9.2 A per motor is
 * already more than the tiles can take (see RobotConstants.DRIVE_REVERSAL_CAP), so no movement
 * is slower. What it removes is the plugging current - up to 2x stall per motor from the
 * battery - that pulled the battery to ~5 V in a full-speed reversal (simulated 8.6 V with it).
 *
 * Start cap (DRIVE_START_V, DRIVE_START_S): a wheel that starts gets at most 8 V at first, all of it 0.1 s later. At full
 * power it only spins on the tiles there, and that pulled the battery from 11.7 to 8.9 V at every start (22 Dec logs).
 *
 * Optional: if any of the 4 motors is missing from the Driver Station configuration, the
 * drivetrain stays off (isAvailable() false, getMissing() names them) and the rest of the robot
 * still starts.
 */
public class Drivetrain {

    private final DcMotorEx fl, fr, bl, br;
    private final String missing;

    // wheel speed / free speed at 12 V, from the ground speed (odometry); order fl, bl, fr, br
    private final double[] e = new double[4];
    private final double[] u = new double[4];
    private final double[] sent = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};   // what the hub was told last
    private final double[] startT = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};  // when each wheel started (s, NaN: it doesn't drive)
    private final double[] before = new double[4];
    private boolean groundKnown = false;
    private double volts = NOMINAL_VOLTAGE;
    private int capped = 0;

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
            // RUN_WITHOUT_ENCODER: no hub speed control (the odometry pods are on the Pinpoint).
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
     * Ground speed of the robot (robot frame: forward / left in in/s, turn rate rad/s CCW +)
     * and the battery voltage, once per loop before driving. known = false: no odometry.
     */
    public void setGroundSpeed(double vxIps, double vyIps, double omega, double batteryVolts, boolean known) {
        groundKnown = known;
        volts = batteryVolts > 1 ? batteryVolts : NOMINAL_VOLTAGE;
        if (!known) return;
        double free = DRIVE_FREE_RPM * 2 * Math.PI / 60 * DRIVE_WHEEL_RADIUS_MM / 25.4;   // in/s at 12 V
        double turn = omega * DRIVE_TURN_ARM_MM / 25.4;
        e[0] = (vxIps - vyIps - turn) / free;    // fl
        e[1] = (vxIps + vyIps - turn) / free;    // bl
        e[2] = (vxIps + vyIps + turn) / free;    // fr
        e[3] = (vxIps - vyIps + turn) / free;    // br
    }

    /**
     * @param forward  + is forward
     * @param strafe   + is right
     * @param turn     + is clockwise
     */
    public void driveRobotCentric(double forward, double strafe, double turn) { driveRobotCentric(forward, strafe, turn, false); }

    /** ... idleTurn: the wheels that have power left do the turning (mix). */
    public void driveRobotCentric(double forward, double strafe, double turn, boolean idleTurn) {
        if (!isAvailable()) return;
        // driving sideways turns our robot (most likely LB pushes less than the others): counter it (DRIVE_YAW_FF)
        turn -= DRIVE_YAW_FF * strafe / Math.max(1, Math.abs(forward) + Math.abs(strafe) + Math.abs(turn));
        mix(forward, strafe, turn, idleTurn, u);
        capped = 0;
        if (DRIVE_REVERSAL_CAP && groundKnown) {
            for (int k = 0; k < 4; k++) {
                double c = reversalCap(u[k], e[k], volts);
                if (c != u[k]) capped++;
                u[k] = c;
            }
        }
        double now = System.nanoTime() / 1e9;
        for (int k = 0; k < 4; k++) {
            if (Math.abs(u[k]) < DRIVE_START_FROM) startT[k] = Double.NaN;
            else if (Double.isNaN(startT[k]) || u[k] * before[k] < 0) startT[k] = now;
            u[k] = startCap(u[k], now - startT[k], volts);
            before[k] = u[k];
        }
        send();
    }

    /**
     * The powers of fl, bl, fr, br, none above 1. fl and br push along one diagonal of the robot, bl and fr along the other.
     * idleTurn = false: every wheel gets the same part of the turn, and what is too much is taken from driving and turning alike.
     * true: a pair that is at full power leaves its part of the turn to the other pair, and only what neither has is taken away.
     * The robot is still told to go the same way, with as much power or more; straight ahead or sideways both are the same.
     */
    public static void mix(double forward, double strafe, double turn, boolean idleTurn, double[] u) {
        double a = forward + strafe, b = forward - strafe, t = Math.abs(turn), most = Math.max(Math.abs(a), Math.abs(b));
        double k = 1 / Math.max(1, idleTurn ? Math.max(most, (Math.abs(a) + Math.abs(b)) / 2 + t) : most + t);
        a *= k;
        b *= k;
        t *= k;
        double turnA = t, turnB = t;
        if (idleTurn) {
            double roomA = 1 - Math.abs(a), roomB = 1 - Math.abs(b);
            if (turnA > roomA) { turnA = roomA; turnB = 2 * t - roomA; }
            else if (turnB > roomB) { turnB = roomB; turnA = 2 * t - roomB; }
        }
        turnA = Math.copySign(turnA, turn);
        turnB = Math.copySign(turnB, turn);
        u[0] = a + turnA;
        u[1] = b + turnB;
        u[2] = b - turnB;
        u[3] = a - turnA;
    }

    /** The power for a wheel that started `since` seconds ago (NaN: it doesn't drive): at most DRIVE_START_V, rising to all of it in DRIVE_START_S. */
    public static double startCap(double u, double since, double volts) {
        if (!(since < DRIVE_START_S)) return u;
        double most = (DRIVE_START_V + (13 - DRIVE_START_V) * since / DRIVE_START_S) / Math.max(6.0, volts);
        return Math.max(-most, Math.min(most, u));
    }

    /** Every command takes ~0.7 ms of the loop: only what the wheels would notice (MOTOR_STEP). */
    private void send() {
        DcMotorEx[] motors = {fl, bl, fr, br};
        for (int k = 0; k < 4; k++) if (isNews(u[k], sent[k])) {
            motors[k].setPower(u[k]);
            sent[k] = u[k];
        }
    }

    /** This power is worth a command: MOTOR_STEP away from the last one, or a stop, a start, full power or a reversal. */
    static boolean isNews(double power, double sent) {
        if (power == sent) return false;
        return Double.isNaN(sent) || Math.abs(power - sent) >= MOTOR_STEP || power == 0 || Math.abs(power) == 1 || power * sent <= 0;
    }

    /**
     * Keeps a BRAKING motor's current at or below DRIVE_BRAKE_CAP_V / DRIVE_MOTOR_OHMS.
     * e = wheel speed / free speed at 12 V (back-EMF = 12 e volts). A motor speeding its wheel
     * up (same direction as it turns, or from standing) is never changed.
     */
    public static double reversalCap(double u, double e, double volts) {
        double v = Math.max(6.0, volts);
        double emf = NOMINAL_VOLTAGE * e;
        if (e > 0 && u * v < emf - DRIVE_BRAKE_CAP_V) return Math.min(1, (emf - DRIVE_BRAKE_CAP_V) / v);
        if (e < 0 && u * v > emf + DRIVE_BRAKE_CAP_V) return Math.max(-1, (emf + DRIVE_BRAKE_CAP_V) / v);
        return u;
    }

    /**
     * Battery current of the 4 drive motors (A), from the powers sent last and the ground speed:
     * a motor at power u draws u x (u V - back-EMF) / R from the battery. 0 without odometry.
     */
    public double batteryAmps(double batteryVolts) {
        if (!groundKnown || !isAvailable()) return 0;
        double i = 0;
        for (int k = 0; k < 4; k++) i += u[k] * (u[k] * batteryVolts - NOMINAL_VOLTAGE * e[k]) / DRIVE_MOTOR_OHMS;
        return i;
    }

    /** Power of the last command, all 4 motors together: forward and to the left (-1 to 1). */
    public double getPowerForward() { return (u[0] + u[1] + u[2] + u[3]) / 4; }
    public double getPowerLeft()    { return (u[1] + u[2] - u[0] - u[3]) / 4; }
    public double getPowerTurn()    { return (u[0] + u[1] - u[2] - u[3]) / 4; }   // + = clockwise

    /** The battery (V), as the loop measured it last. */
    public double getVolts() { return volts; }

    /** Motors held by the reversal cap in the last command (0-4). */
    public int getCapped() { return capped; }

    /** All 4 motors to 0 (brake), no cap. */
    public void stop() {
        if (!isAvailable()) return;
        java.util.Arrays.fill(u, 0);
        java.util.Arrays.fill(sent, 0);
        java.util.Arrays.fill(startT, Double.NaN);
        for (DcMotorEx m : new DcMotorEx[]{fl, fr, bl, br}) m.setPower(0);
    }
}
