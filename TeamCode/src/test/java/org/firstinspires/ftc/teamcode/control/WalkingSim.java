package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.ShotLight;
import org.firstinspires.ftc.teamcode.subsystems.SimShotDatabase;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Random;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.firstinspires.ftc.teamcode.control.PathSim.IN;

/**
 * Shooting while driving, on the robot and the shooter of PathSim: the driver's left stick and trigger, TeleOp's loop (WalkingShot, ShotLight,
 * the turning and field-centric part of DriveAssist, FeedControl, BurstController). It writes down where every pollen left, how fast the
 * robot was then and how far its speed was from its aim. main() prints that for tools/physim/walkin.cjs, which flies them.
 */
final class WalkingSim {

    private WalkingSim() { }

    /** The driver: start place (in from the cell: out, sideways), the stick's way on the field (deg, 0 = away from the hive) and what it does. */
    static final class Drive {
        final String name;
        final double out, side, way;
        final int kind;                                     // 0 = straight on, 1 = turns round every 0.8 s, 2 = stops and goes, 3 = a circle
        Drive(String name, double out, double side, double way, int kind) { this.name = name; this.out = out; this.side = side; this.way = way; this.kind = kind; }

        double way(double t) { return kind == 1 && (int) (t / 0.8) % 2 == 1 ? way + 180 : kind == 3 ? way + 90 * t : way; }
        double push(double t) { return kind == 2 && t % 1.0 > 0.6 ? 0 : 1; }
    }

    static final Drive[] DRIVES = {
            new Drive("across", 44, 32, -90, 0), new Drive("across, close", 34, -32, 90, 0), new Drive("away", 30, 10, 0, 0), new Drive("toward", 44, -42, 136, 0),
            new Drive("diagonal in", 44, 40, -115, 0), new Drive("diagonal out", 32, -25, 45, 0), new Drive("left and right", 44, 10, -90, 1),
            new Drive("stop and go", 44, 30, -90, 2), new Drive("curve", 43, 25, -150, 3)};

    /** One pollen as it leaves: when, which, place from the cell (in), heading, speed on the field (in/s), aimed at rpm more than at the wall, off that aim by, degrees off the right way. */
    static final class Pollen {
        double t, x, y, h, vx, vy, distance, off, turn, range, bearing;
        int k;
    }

    static final class Result {
        final List<Pollen> pollen = new ArrayList<>();
        double feedS = Double.NaN;                          // supply starts (s after the trigger)
        double way;                                         // in driven in 1.5 s
    }

    static double maxWait = 6;
    /** The driver starts to drive then (s; the trigger is pulled at 1.0). In the logs of 25 Dec 2026 0.3 s before the trigger to 0.1 s after it. */
    static double driveAt = 0.8;
    /** The one button (right trigger): the shooter is off until it is pulled. */
    static boolean oneButton = false;
    /** The driver doesn't drive at all. */
    static boolean stands = false;
    private static final boolean TRACE = Boolean.getBoolean("trace");

    /**
     * Drives like the real ones of 25 Dec 2026 (17 bursts: 26-52 in away, mostly at the hive at an angle), and every other way too: the start
     * place, the stick, when it begins to drive and how far it is turned away, by chance.
     */
    static Drive chance(Random rng, int n) {
        while (true) {
            double range = 28 + 30 * rng.nextDouble(), bearing = Math.toRadians(-50 + 100 * rng.nextDouble()), kind = rng.nextDouble();
            double way = Math.toRadians(rng.nextDouble() < 0.5 ? 360 * rng.nextDouble() : 180 + Math.toDegrees(bearing) + (rng.nextBoolean() ? 1 : -1) * (20 + 50 * rng.nextDouble()));
            double x = range * Math.cos(bearing), y = range * Math.sin(bearing), endX = x + STAYS_IN * Math.cos(way), endY = y + STAYS_IN * Math.sin(way);
            if (inRoom(x, y) && (kind > 0.75 || inRoom(endX, endY)))
                return new Drive("chance " + n, x, y, Math.toDegrees(PathPlan.wrap(way)), kind < 0.75 ? 0 : kind < 0.87 ? 2 : 3);
        }
    }
    /** It has this far (in) to go before the edge. */
    private static final double STAYS_IN = 38;
    /** On our side of the field, not in the wall under the hive: from the cell this far out and sideways (in). */
    static boolean inRoom(double out, double side) {
        return out > 28 && out + SimShotDatabase.CELL_OFFSET_IN < 61 && Math.abs(side + SimShotDatabase.RED_INIT_Y) < 60;
    }

    /** mode 0 = heading held (as before), 1 = auto aim on, no waiting, 2 = WalkingShot, 3 = WalkingShot with auto aim on before the trigger, 4 = the one button: it aims from the press on (-DleadAlways=true: as before 24 Dec). */
    static Result shoot(PathSim.Robot r, Drive d, double stick, double startOff, int mode) {
        ShotLight light = new ShotLight();
        PathSim.Shooter shooter = new PathSim.Shooter(4);
        WalkingShot walk = new WalkingShot();
        TurnLoop turnLoop = new TurnLoop();
        Random rng = new Random((long) r.seed);
        Result out = new Result();
        double cx = SimShotDatabase.CELL_OFFSET_IN, cy = SimShotDatabase.RED_INIT_Y;
        double[] b = {(cx + d.out) * IN, (cy + d.side) * IN, 0, 0, 0, 0}, ww = new double[4], u = new double[4], pend = null;
        b[2] = Math.atan2(-d.side, -d.out) + startOff;
        double[] before = new double[4], startT = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
        double keep = b[2], volts = r.voc, t = 0, pendAt = 0, nextLoop = 0, lastLoop = 0, tryT = -1, readT = -1, nextHist = 0;
        double px = 0, py = 0, ph = 0, pvx = 0, pvy = 0, pw = 0;
        final double pressT = 1.0, driveT = driveAt;        // the flywheel is up before
        int left = 4;
        ArrayDeque<double[]> hist = new ArrayDeque<>();
        shooter.rpm = oneButton ? 0 : 4000;
        while (t < pressT + maxWait) {
            if (t >= nextLoop) {
                if (pend != null) { u = pend; pend = null; }
                boolean read = tryT < 0 || t - tryT >= ODO_PERIOD_S;
                if (read) {
                    tryT = t;
                    double[] p = hist.isEmpty() ? new double[]{t, b[0], b[1], b[2], b[5]} : hist.peekFirst();
                    if (readT >= 0) {
                        pvx = (p[1] / IN - px) / (t - readT) + r.velNoise * rng.nextGaussian() * 0.3;
                        pvy = (p[2] / IN - py) / (t - readT) + r.velNoise * rng.nextGaussian() * 0.3;
                    }
                    px = p[1] / IN; py = p[2] / IN; ph = p[3]; pw = p[4] + r.wNoise * rng.nextGaussian();
                    readT = t;
                }
                double age = Math.min(t - readT, 0.1), hh = ph + pw * age, c = Math.cos(hh), s = Math.sin(hh);
                double vf = pvx * c + pvy * s, vl = -pvx * s + pvy * c, dt = Math.min(t - lastLoop, 0.1), speed = Math.hypot(vf, vl);
                double[] pose = {px + pvx * age, py + pvy * age, hh};
                lastLoop = t;
                // the driver
                boolean pressed = t >= pressT, room = inRoom(pose[0] - cx, pose[1] - cy);
                double st = t < driveT || !room ? 0 : stick * d.push(t - driveT), a = Math.toRadians(d.way(t - driveT));
                boolean drives = st > 0;
                if (stands) { st = 0; drives = false; }
                if (mode >= 2 && pressed && !(shooter.feeding && shooter.burst.getNextBall() >= 4)) st *= WalkingShot.share(st, volts, shooter.burst.strength());
                // TeleOp
                walk.update(dt, mode >= 2 && pressed, mode == 4 && pressed, drives, false, speed);
                double[] aim = mode == 1 || walk.isAiming() ? light.presetAim(pose, vf, vl, t)
                        : mode == 3 ? light.presetAim(pose, vf, vl, t, pressed || Boolean.getBoolean("leadAlways")) : null;
                double err = aim != null ? aim[0] : PathPlan.wrap(keep - hh);
                if (aim != null) keep = hh;
                double turn = turnLoop.power(err, pw, aim != null ? aim[1] : 0, true, !drives, dt);
                double fx = st * Math.cos(a), fy = st * Math.sin(a), f = fx * c + fy * s, l = -fx * s + fy * c;
                if (drives && (aim == null || Math.abs(aim[0]) <= Math.toRadians(AIM_DONE_DEG))) {
                    double[] way = DriveAssist.straighten(f, -l, Math.toRadians(DRIVE_STRAIGHT_DEG));
                    f = way[0];
                    l = -way[1];
                }
                double[] spot = light.presetSpot(pose, vf, vl);
                boolean waits = mode >= 2 && walk.waits(shooter.feeding, aim, light.canGoIn(pose, vf, vl));
                shooter.burst.setWalking(walk.isOn(), waits);
                shooter.loop(t, volts, !oneButton || pressed, false, pressed, waits, spot);
                if (TRACE && t > 0.7) System.out.printf(Locale.US, "T %.3f v %3.0f,%3.0f aim %5.1f on %b wait %b | feed %b sup %b hits %d rpm %4.0f aim %4.0f drive %4.0f range %.0f%n", t - pressT, pvx, pvy,
                        aim == null ? Double.NaN : Math.toDegrees(aim[0]), walk.isOn(), waits, shooter.feeding, shooter.supply, shooter.burst.getNextBall(), shooter.seen(), shooter.burst.getCurrentAim(), spot[2], spot[0]);
                if (shooter.feeding && Double.isNaN(out.feedS)) out.feedS = t - pressT;
                // Drivetrain.driveRobotCentric
                turn += DRIVE_YAW_FF * -l / Math.max(1, Math.abs(f) + Math.abs(l) + Math.abs(turn));
                double free = PathSim.FREE_W * 52 / 25.4, spin = pw * DRIVE_TURN_ARM_MM / 25.4;
                double[] want = new double[4];
                Drivetrain.mix(f, -l, -turn, DRIVE_IDLE_TURN && drives && aim == null, want);
                double[] e = {(vf - vl - spin) / free, (vf + vl - spin) / free, (vf + vl + spin) / free, (vf - vl + spin) / free};
                for (int k = 0; k < 4; k++) {
                    want[k] = Drivetrain.reversalCap(want[k], e[k], volts);
                    if (Math.abs(want[k]) < DRIVE_START_FROM) startT[k] = Double.NaN;
                    else if (Double.isNaN(startT[k]) || want[k] * before[k] < 0) startT[k] = t;
                    before[k] = want[k] = Drivetrain.startCap(want[k], t - startT[k], volts);
                }
                pend = want;
                pendAt = t + r.cmdAt * r.loop;
                nextLoop += r.loop * (1 + r.jitter * (rng.nextDouble() - 0.5)) + (read ? r.readCost : 0);
            }
            if (pend != null && t >= pendAt) { u = pend; pend = null; }
            volts = PathSim.battery(r, u, ww, volts, shooter);
            shooter.step(t, volts);
            if (shooter.balls < left) {
                Pollen p = new Pollen();
                p.t = t - pressT;
                p.k = 4 - left;
                p.x = b[0] / IN - cx;
                p.y = b[1] / IN - cy;
                p.h = b[2];
                p.vx = b[3] / IN;
                p.vy = b[4] / IN;
                p.distance = shooter.burst.getDistanceRpm();
                // Counted one too far, the aim of pollen k stands still at an older place; the next one's is for here.
                p.off = shooter.left - shooter.burst.getAims()[Math.min(3, Math.max(p.k, shooter.burst.getNextBall()))];
                double c = Math.cos(b[2]), s = Math.sin(b[2]), vf = p.vx * c + p.vy * s, vl = -p.vx * s + p.vy * c;
                double[] pose = {b[0] / IN, b[1] / IN, b[2]}, spot = light.presetSpot(pose, vf, vl);
                p.turn = Math.toDegrees(light.presetAim(pose, vf, vl)[0]);
                p.range = spot[0];
                p.bearing = spot[1];
                out.pollen.add(p);
                left = shooter.balls;
                if (left == 0) break;
            }
            PathSim.step(r, b, ww, u, volts, 0, 0);
            t += 0.0005;
            if (t < driveT + 1.5) out.way += Math.hypot(b[3], b[4]) * 0.0005 / IN;
            if (t >= nextHist) {
                nextHist += 0.001;
                hist.addLast(new double[]{t, b[0], b[1], b[2], b[5]});
                while (hist.size() > 1 && hist.peekFirst()[0] < t - r.lag) hist.removeFirst();
            }
        }
        return out;
    }

    /** args: mode [one robot of PathSim.ALU]. -Dset=NAME=value;... changes RobotConstants. One line per pollen: drive, stick, start off, robot, feed s, then the pollen. */
    public static void main(String[] args) throws ReflectiveOperationException {
        int mode = Integer.parseInt(args[0]);
        PathSim.window(true);
        PathSim.Shooter.spread = Double.parseDouble(System.getProperty("spread", "0"));
        for (String set : System.getProperty("set", "").split(";")) if (!set.isEmpty()) {
            java.lang.reflect.Field field = org.firstinspires.ftc.teamcode.RobotConstants.class.getField(set.split("=")[0]);
            field.setDouble(null, Double.parseDouble(set.split("=")[1]));
        }
        oneButton = Boolean.getBoolean("oneButton");
        stands = Boolean.getBoolean("stands");
        if (System.getProperty("chance") != null) {                         // -Dchance=how many -Dseed=which: robot, battery and driver by chance
            int many = Integer.getInteger("chance"), seed = Integer.getInteger("seed", 1);
            for (int n = 0; n < many; n++) {
                Random rng = new Random(seed * 100003L + n);
                Drive d = chance(rng, n);
                PathSim.Robot r = PathSim.ALU[n % PathSim.ALU.length];
                r.voc = System.getProperty("voc") != null ? Double.parseDouble(System.getProperty("voc")) : 11.8 + 1.4 * rng.nextDouble();
                r.loop = Double.parseDouble(System.getProperty("loop", "0.005"));                                             // in a burst, logs of 25-26 Dec 2026; the Pinpoint has its own thread
                r.readCost = 0;
                double stick = rng.nextDouble() < 0.6 ? 1 : 0.3 + 0.7 * rng.nextDouble(), off = 35 * rng.nextGaussian();
                driveAt = 0.5 + 0.6 * rng.nextDouble();
                print(d, stick, off, r, shoot(r, d, stick, Math.toRadians(off), mode));
            }
            return;
        }
        double[] sticks = System.getProperty("sticks") == null ? new double[]{0.3, 0.5, 0.75, 1} : new double[]{Double.parseDouble(System.getProperty("sticks"))};
        for (Drive d : DRIVES) for (double stick : sticks) for (double off : new double[]{0, 50, 150}) for (int i = 0; i < PathSim.ALU.length; i++) {
            if (System.getProperty("one") != null && !System.getProperty("one").equals(d.name + "|" + stick + "|" + off)) continue;
            if (args.length > 1 && i != Integer.parseInt(args[1])) continue;
            if (System.getProperty("off") != null && off != Double.parseDouble(System.getProperty("off"))) continue;
            if (Boolean.getBoolean("quick") && (i % 2 == 1 || off == 50 || stick == 0.3 || stick == 0.75)) continue;
            PathSim.Robot r = PathSim.ALU[i];
            if (System.getProperty("voc") != null) r.voc = Double.parseDouble(System.getProperty("voc"));
            if (System.getProperty("stick") != null) r.stick = Double.parseDouble(System.getProperty("stick"));   // 0.17: 5-7 in/s at 0.24 of the stick, as in the logs of 25 Dec
            driveAt = Double.parseDouble(System.getProperty("driveAt", "" + driveAt));
            print(d, stick, off, r, shoot(r, d, stick, Math.toRadians(off), mode));
        }
    }

    private static void print(Drive d, double stick, double off, PathSim.Robot r, Result a) {
        System.out.printf(Locale.US, "R|%s|%.2f|%.0f|%.0f|%.3f|%.1f|%.2f%n", d.name, stick, off, r.seed, a.feedS, a.way, r.voc);
        for (Pollen p : a.pollen) System.out.printf(Locale.US, "P|%s|%.2f|%.0f|%d|%.3f|%.2f|%.2f|%.4f|%.1f|%.1f|%.0f|%.0f|%.1f|%.1f|%.0f%n",
                d.name, stick, off, p.k, p.t, p.x, p.y, p.h, p.vx, p.vy, p.distance, p.off, p.turn, p.range, p.bearing);
    }
}
