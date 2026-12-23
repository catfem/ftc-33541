package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.calib.DriveCalibration;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;

import java.util.ArrayDeque;
import java.util.Random;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * One of PathSim's robots (wheels that slip, motors, battery) at a wall of the field, with pods and a gyro that can be wrong in every way
 * Auto Calibrate has to find. The wall is x = 0; the robot stands with its back on it and looks along +x.
 */
public final class CalibSim implements DriveCalibration.Floor {

    private static final double IN = 0.0254, DT = 0.0005;

    private final PathSim.Robot r;
    /** What is really there: how far each side is from the middle of the wheels (in). */
    public double back = 6.45, front = 8.5, left = 7.3, right = 7.3;
    /** The pods (mm left / ahead of the middle), which way they count, counts per mm, and the share they count when rolling backward / to the right. */
    public double podLeft = 40, podAhead = 160, signF = 1, signS = 1, ticks = ODO_TICKS_PER_MM, backward = 1, rightward = 1;
    public boolean plugsSwapped = false, silent = false;
    /** What the gyro says for a turn (-1.. = upside down), its drift (deg a minute). */
    public double gyro = 1, drift = 0;
    /** Which motor hangs on which name (lf, lb, rf, rb), and +1 / -1. */
    public int[] plug = {0, 1, 2, 3};
    public double[] way = {1, 1, 1, 1};
    /** Something the robot can't pass, so far (in) from the wall. */
    public double block = 1e9;

    /** {x, y (m), heading, speeds}: the middle of the wheels. */
    public final double[] b;
    private final double[] ww = new double[4];
    private double[] u = new double[4], next = null;
    private final double[] startT = {Double.NaN, Double.NaN, Double.NaN, Double.NaN}, before = new double[4];
    private double volts, nextAt, podF = 0, podS = 0;
    public double t = 0;
    private final Random random;
    private final ArrayDeque<double[]> past = new ArrayDeque<>();
    private double[] seen = {0, 0, 0, 0, 0};
    /** The farthest it went (in): from the wall (its middle), along the wall; the fastest (in/s), and the hardest push on the wall (N). */
    public double farthest, sideways, fastest, hardest;
    private double wasF, wasS, wasT;

    /** robots: 0-5 aluminium (the robot now), then the wooden ones. fromWall: how far its back is from the wall (in), crooked: deg. */
    public CalibSim(int robot, double fromWall, double crooked) {
        r = robot < PathSim.ALU.length ? PathSim.ALU[robot] : PathSim.WOOD[robot - PathSim.ALU.length];
        volts = r.voc;
        random = new Random((long) r.seed);
        b = new double[]{(back + fromWall + 0.15 * Math.abs(crooked)) * IN, 0, Math.toRadians(crooked), 0, 0, 0};
    }

    public static int robots() { return PathSim.ALU.length + PathSim.WOOD.length; }

    @Override public boolean read() {
        if (silent) return false;
        double[] p = past.isEmpty() ? new double[]{t, podF, podS, b[2], b[5]} : past.peekFirst();
        seen = p;
        return true;
    }

    private int count(double mm) { return (int) Math.floor(mm * ticks); }
    @Override public int getForwardCount() { return count(plugsSwapped ? signS * seen[2] : signF * seen[1]); }
    @Override public int getSidewaysCount() { return count(plugsSwapped ? signF * seen[1] : signS * seen[2]); }
    @Override public double getHeading() { return gyro * seen[3] + Math.toRadians(drift) / 60 * t; }
    @Override public double getTurnRate() { return gyro * seen[4] + Math.toRadians(drift) / 60 + r.wNoise * random.nextGaussian(); }

    /** As Drivetrain.driveRobotCentric does it. */
    @Override public void drive(double forward, double strafe, double turn) {
        wasF = forward; wasS = strafe; wasT = turn;
        turn -= DRIVE_YAW_FF * strafe / Math.max(1, Math.abs(forward) + Math.abs(strafe) + Math.abs(turn));
        double d = Math.max(1, Math.abs(forward) + Math.abs(strafe) + Math.abs(turn));
        double[] want = {(forward + strafe + turn) / d, (forward - strafe + turn) / d, (forward - strafe - turn) / d, (forward + strafe - turn) / d}, out = new double[4];
        for (int k = 0; k < 4; k++) {
            if (Math.abs(want[k]) < DRIVE_START_FROM) startT[k] = Double.NaN;
            else if (Double.isNaN(startT[k]) || want[k] * before[k] < 0) startT[k] = t;
            before[k] = want[k] = Drivetrain.startCap(want[k], t - startT[k], volts);
        }
        for (int k = 0; k < 4; k++) out[plug[k]] = way[k] * want[k];
        next = out;
        nextAt = t + r.cmdAt * r.loop;
    }

    /** What it was told last: forward, right, clockwise. */
    public double[] told() { return new double[]{wasF, wasS, wasT}; }

    /** One loop of the OpMode goes by. */
    public void loop() {
        double until = t + r.loop * (1 + r.jitter * (random.nextDouble() - 0.5)) + r.readCost;
        for (; t < until; t += DT) {
            if (next != null && t >= nextAt) { u = next; next = null; }
            volts = PathSim.battery(r, u, ww, volts, null);
            double x0 = b[0], y0 = b[1], h0 = b[2];
            double[] f = wall();
            PathSim.step(r, b, ww, u, volts, f[0], f[1]);
            b[5] += f[2] / (r.inertia * r.mass * (0.457 * 0.457 * 2) / 12) * DT;
            double mid = (h0 + b[2]) / 2, dx = (b[0] - x0) * 1000, dy = (b[1] - y0) * 1000, dh = b[2] - h0;
            double rollF = dx * Math.cos(mid) + dy * Math.sin(mid) - podLeft * dh, rollS = -dx * Math.sin(mid) + dy * Math.cos(mid) + podAhead * dh;
            podF += rollF * (rollF < 0 ? backward : 1);
            podS += rollS * (rollS < 0 ? rightward : 1);
            past.addLast(new double[]{t, podF, podS, b[2], b[5]});
            while (past.size() > 1 && past.peekFirst()[0] < t - r.lag) past.removeFirst();
            farthest = Math.max(farthest, b[0] / IN);
            sideways = Math.max(sideways, Math.abs(b[1]) / IN);
            fastest = Math.max(fastest, Math.hypot(b[3], b[4]) / IN);
        }
    }

    /** Somebody carries it: the pods roll along. */
    public void carry(double dxIn, double dyIn, double deg) {
        double mid = b[2] + Math.toRadians(deg) / 2, dx = dxIn * 25.4, dy = dyIn * 25.4, dh = Math.toRadians(deg);
        podF += dx * Math.cos(mid) + dy * Math.sin(mid) - podLeft * dh;
        podS += -dx * Math.sin(mid) + dy * Math.cos(mid) + podAhead * dh;
        b[0] += dxIn * IN;
        b[1] += dyIn * IN;
        b[2] += dh;
    }


    /** The wall pushes every corner that is in it: {N, N, Nm}. */
    private double[] wall() {
        double c = Math.cos(b[2]), s = Math.sin(b[2]), fx = 0, fy = 0, tau = 0;
        for (int k = 0; k < 4; k++) {
            double px = (k < 2 ? front : -back) * IN, py = (k % 2 == 0 ? left : -right) * IN, rx = px * c - py * s, ry = px * s + py * c;
            double x = b[0] + rx, vx = b[3] - b[5] * ry, vy = b[4] + b[5] * rx;
            double in = -x, dir = 1;
            if (x > block * IN) { in = x - block * IN; dir = -1; }
            if (in <= 0) continue;
            double n = Math.max(0, 2e5 * in - 1.5e3 * vx * dir), rub = -0.25 * n * Math.tanh(vy / 0.02);
            fx += n * dir;
            fy += rub;
            tau += rx * rub - ry * n * dir;
        }
        hardest = Math.max(hardest, Math.abs(fx));
        return new double[]{fx, fy, tau};
    }
}
