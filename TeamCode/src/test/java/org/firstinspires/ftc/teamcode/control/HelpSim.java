package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.firstinspires.ftc.teamcode.control.PathSim.IN;

/**
 * A driver on the simulated robot (PathSim) between walls, the hives' frame and flowers that can be hit, with the real help code (DriverHelp, NoseFirst, TurnLoop,
 * the drivetrain's caps). DriveAssist needs hardware: its few lines are repeated here.
 */
final class HelpSim {

    private HelpSim() { }

    /** The driver's left stick on the field: x, y (at most 1 long). */
    interface Stick { double[] at(double t, double x, double y); }

    static final class Run {
        /** The fastest it ran into a wall, or into the frame or a flower (in/s, its corner). */
        double wallIps, thingIps;
        /** Every loop: {t, x, y (in), deg, vx, vy (in/s), power x, y asked for, forward, left given, soft 1/0, bent 1/0, turn rate (rad/s)}. */
        final List<double[]> trace = new ArrayList<>();
        double[] last() { return trace.get(trace.size() - 1); }
        /** When it first got there (s), NaN = never. along: 1 = x, 2 = y. */
        double when(int along, double at) {
            double from = trace.get(0)[along];
            for (double[] q : trace) if ((q[along] - at) * (from - at) <= 0) return q[0];
            return Double.NaN;
        }
    }

    static boolean on = true;
    /** The robot thinks it is this much further along x and y than it is (in), and turned that much more (rad). */
    static double wrongX = 0, wrongY = 0, wrongH = 0;
    static boolean things = true, walls = true;

    static Run drive(PathSim.Robot r, double x0, double y0, double deg, double seconds, boolean loading, Stick stick) {
        DriverHelp help = new DriverHelp();
        NoseFirst nose = new NoseFirst();
        TurnLoop turnLoop = new TurnLoop();
        Random rng = new Random((long) r.seed);
        Run out = new Run();
        double[] b = {x0 * IN, y0 * IN, Math.toRadians(deg), 0, 0, 0}, ww = new double[4], u = new double[4], before = new double[4], pend = null;
        double[] startT = {Double.NaN, Double.NaN, Double.NaN, Double.NaN}, read = null;
        double keep = b[2], volts = r.voc, next = 0, pendAt = 0, lastLoop = 0, readT = -1, nextHist = 0, nextNote = 0;
        ArrayDeque<double[]> hist = new ArrayDeque<>();
        for (double t = 0; t < seconds; t += 0.0005) {
            if (t >= nextHist) {
                nextHist += 0.001;
                hist.addLast(new double[]{t, b[0], b[1], b[2], b[3], b[4], b[5]});
                while (hist.size() > 1 && hist.peekFirst()[0] < t - r.lag) hist.removeFirst();
            }
            if (t >= next) {
                if (pend != null) { u = pend; pend = null; }
                boolean reads = read == null || t - readT >= ODO_PERIOD_S;
                if (reads) { read = hist.peekFirst(); readT = t; }
                double age = Math.min(t - readT, 0.1), h = read[3] + read[6] * age, w = read[6] + r.wNoise * rng.nextGaussian(), dt = Math.min(t - lastLoop, 0.1);
                lastLoop = t;
                double c = Math.cos(h), s = Math.sin(h), vx = read[4] / IN + r.velNoise * rng.nextGaussian(), vy = read[5] / IN + r.velNoise * rng.nextGaussian();
                double[] p = stick.at(t, b[0] / IN, b[1] / IN);
                // DriveAssist.drive
                double hh = h + wrongH, px = read[1] / IN + vx * age + wrongX, py = read[2] / IN + vy * age + wrongY;
                boolean moving = p[0] != 0 || p[1] != 0;
                double left = on ? help.turn(px, py, hh, vx, vy, loading && moving, false) : Double.NaN;
                double toNose = nose.update(t, p[0], -p[1], false, h, !loading && !(on && help.isBent()));
                boolean flat = Double.isNaN(toNose) && !Double.isNaN(left);
                if (flat) toNose = left;
                boolean nosing = !Double.isNaN(toNose) && !(flat && Math.abs(left) <= Math.toRadians(NOSE_DONE_DEG));
                if (!Double.isNaN(toNose)) keep = h + toNose;
                double turn = -turnLoop.power(PathPlan.wrap(keep - h), w, 0, true, !moving, nosing ? NOSE_RATE : TURN_MAX, dt);
                double f = p[0] * c + p[1] * s, l = -p[0] * s + p[1] * c;
                if (moving && !nosing) { double[] q = DriveAssist.straighten(f, -l, Math.toRadians(DRIVE_STRAIGHT_DEG)); f = q[0]; l = -q[1]; }
                if (on) { double[] q = help.power(dt, px, py, hh, vx, vy, w, f, l, volts, false); f = q[0]; l = q[1]; }
                // Drivetrain.driveRobotCentric
                turn += DRIVE_YAW_FF * l / Math.max(1, Math.abs(f) + Math.abs(l) + Math.abs(turn));
                double[] want = new double[4];
                Drivetrain.mix(f, -l, turn, DRIVE_IDLE_TURN && moving, want);
                double free = PathSim.FREE_W * 52 / 25.4, vf = vx * c + vy * s, vl = -vx * s + vy * c, tn = w * DRIVE_TURN_ARM_MM / 25.4;
                double[] e = {(vf - vl - tn) / free, (vf + vl - tn) / free, (vf + vl + tn) / free, (vf - vl + tn) / free};
                for (int k = 0; k < 4; k++) {
                    want[k] = Drivetrain.reversalCap(want[k], e[k], volts);
                    if (Math.abs(want[k]) < DRIVE_START_FROM) startT[k] = Double.NaN;
                    else if (Double.isNaN(startT[k]) || want[k] * before[k] < 0) startT[k] = t;
                    before[k] = want[k] = Drivetrain.startCap(want[k], t - startT[k], volts);
                }
                pend = want;
                pendAt = t + r.cmdAt * r.loop;
                next += r.loop * (1 + r.jitter * (rng.nextDouble() - 0.5)) + (reads ? r.readCost : 0);
                out.trace.add(new double[]{t, b[0] / IN, b[1] / IN, Math.toDegrees(b[2]), b[3] / IN, b[4] / IN, p[0], p[1], f, l, help.isSoft() ? 1 : 0, help.isBent() ? 1 : 0, b[5]});
            }
            if (pend != null && t >= pendAt) { u = pend; pend = null; }
            volts = PathSim.battery(r, u, ww, volts, null);
            double[] hit = walls ? PathSim.walls(b, ROBOT_FRONT_IN) : new double[4], box = things ? boxes(b) : new double[4];
            out.wallIps = Math.max(out.wallIps, hit[3] / IN);
            out.thingIps = Math.max(out.thingIps, box[3] / IN);
            PathSim.step(r, b, ww, u, volts, hit[0] + box[0], hit[1] + box[1], hit[2] + box[2]);
        }
        return out;
    }

    /** The frame and the flowers against the robot, like PathSim.walls: {push x, y (N), turning (Nm), the fastest it runs into one (m/s)}. */
    private static double[] boxes(double[] b) {
        double[] out = new double[4];
        double c = Math.cos(b[2]), s = Math.sin(b[2]), front = ROBOT_FRONT_IN * IN, back = ROBOT_BACK_IN * IN, side = ROBOT_LEFT_IN * IN;
        for (double[] q : PathPlan.things()) {
            double qx = q[0] * IN, qy = q[1] * IN, ax = q[2] * IN, ay = q[3] * IN;
            if (Math.abs(qx - b[0]) > ax + 0.4 || Math.abs(qy - b[1]) > ay + 0.4) continue;
            for (int k = 0; k < 4; k++) {
                // a corner of the robot in the box
                double rx = (k < 2 ? front : -back) * c - (k % 2 == 0 ? side : -side) * s, ry = (k < 2 ? front : -back) * s + (k % 2 == 0 ? side : -side) * c;
                double dx = b[0] + rx - qx, dy = b[1] + ry - qy, ix = ax - Math.abs(dx), iy = ay - Math.abs(dy);
                if (ix > 0 && iy > 0) push(out, b, rx, ry, ix < iy ? Math.signum(dx) : 0, ix < iy ? 0 : Math.signum(dy), Math.min(ix, iy));
                // a corner of the box in the robot
                double wx = qx + (k < 2 ? ax : -ax) - b[0], wy = qy + (k % 2 == 0 ? ay : -ay) - b[1], f = wx * c + wy * s, l = -wx * s + wy * c;
                double in = f > 0 ? front - f : back + f, il = side - Math.abs(l);
                if (in > 0 && il > 0) {
                    double nf = in < il ? -Math.signum(f) : 0, nl = in < il ? 0 : -Math.signum(l);
                    push(out, b, wx, wy, nf * c - nl * s, nf * s + nl * c, Math.min(in, il));
                }
            }
        }
        return out;
    }

    /** Pushed out along n at the robot's point r, deep inside. */
    private static void push(double[] out, double[] b, double rx, double ry, double nx, double ny, double deep) {
        double vx = b[3] - b[5] * ry, vy = b[4] + b[5] * rx, into = -(vx * nx + vy * ny), along = -vx * ny + vy * nx;
        double force = Math.max(0, 1e5 * deep + 850 * into), rub = -0.3 * force * Math.tanh(along / 0.02), fx = force * nx - rub * ny, fy = force * ny + rub * nx;
        out[0] += fx;
        out[1] += fy;
        out[2] += rx * fy - ry * fx;
        out[3] = Math.max(out[3], into);
    }
}
