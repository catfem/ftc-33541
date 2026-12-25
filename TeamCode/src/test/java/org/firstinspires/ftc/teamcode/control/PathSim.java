package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.PodDirections;
import org.firstinspires.ftc.teamcode.subsystems.ShotZone;
import org.firstinspires.ftc.teamcode.tuning.BurstController;
import org.firstinspires.ftc.teamcode.tuning.ShooterGainStore;
import org.firstinspires.ftc.teamcode.tuning.ShotWindow;

import java.io.File;
import java.io.IOException;
import java.io.PrintWriter;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * A simulated robot that drives a path with the real code (PathPlan, PathFollower, TurnLoop, the reversal cap). The physics and
 * the robots are those of tools/physim/drivesim2d.py: mecanum wheels that slip on tiles, motors, battery, the Pinpoint read
 * every 20 ms, loop times like the robot's. ALU = the robot now (fitted to the drives of 22 Dec), WOOD = the prototype.
 * The bursts: the real PathEvents and BurstController, on the flywheel of the Shooter Test of 19 Dec 18:22 and the feed measured
 * on 23 Dec (FeedMotor: every pollen needs the same travel of a supply that takes time to start), with one battery for everything. (FeedControl and DriveAssist need hardware: their few lines are repeated here.)
 */
public final class PathSim {

    private PathSim() { }

    static final double IN = 0.0254, FREE_W = 435 * 2 * Math.PI / 60, STALL_T = 18.7 * 0.0980665, R_M = 12 / 9.2;
    private static final double KT = STALL_T / 9.2, KE = (12 - 0.25 * R_M) / FREE_W, WHEEL_R = 0.052, J_W = 5.5e-4, DT = 0.0005, SQ2 = Math.sqrt(2);
    private static final double[][] WHEELS = {{0.1075, 0.145, 1}, {-0.1075, 0.145, -1}, {0.1075, -0.145, -1}, {-0.1075, -0.145, 1}};

    /** One robot: name=value like in drivesim2d.py. */
    static final class Robot {
        double loop = 0.022, readCost = 0.004, jitter = 0.4, lag = 0.005, drag = 7, mass = 14, inertia = 1, mu = 1, voc = 12.6, stick = 0.05,
                cmdAt = 0.5, velNoise = 0.15, wNoise = 0.004, seed = 1;
        /** The Pinpoint's drift: share of the way it counts too much. 0 = perfect. */
        double drift = 0;
        /** The weight this far in front of the middle of the wheels (in; - = behind). Ours: see drivesim2d.py, ALU_LOG. */
        double cg = 0;
        /** Share of its torque the left back wheel gets on the floor. */
        double weakLb = 1;

        Robot(Object... set) {
            for (int i = 0; i < set.length; i += 2) {
                try {
                    Robot.class.getDeclaredField((String) set[i]).setDouble(this, ((Number) set[i + 1]).doubleValue());
                } catch (ReflectiveOperationException e) {
                    throw new IllegalArgumentException(e);
                }
            }
        }
    }

    static final Robot[] ALU = {
            new Robot("cg", 0.3, "weakLb", 0.85, "mass", 11.35, "inertia", 0.78, "stick", 0.105, "drag", 8.4, "mu", 0.49, "cmdAt", 0.8, "seed", 71),
            new Robot("cg", 0.3, "weakLb", 0.85, "mass", 11.35, "inertia", 0.40, "stick", 0.13, "drag", 8.4, "mu", 0.49, "cmdAt", 1, "seed", 72),
            new Robot("cg", 0.3, "weakLb", 0.85, "mass", 11.35, "inertia", 1.20, "stick", 0.12, "drag", 6, "mu", 0.44, "cmdAt", 0.8, "voc", 12.0, "seed", 73),
            new Robot("cg", 0.3, "weakLb", 0.85, "mass", 10.5, "inertia", 0.78, "stick", 0.09, "drag", 8.4, "mu", 0.65, "cmdAt", 1, "voc", 13.2, "seed", 74),
            new Robot("cg", 0.3, "weakLb", 0.85, "mass", 12.3, "inertia", 0.78, "stick", 0.12, "drag", 8.4, "mu", 0.40, "cmdAt", 0.6, "velNoise", 0.6, "wNoise", 0.03, "seed", 75),
            new Robot("cg", 0.3, "weakLb", 0.85, "mass", 11.35, "inertia", 0.30, "stick", 0.12, "drag", 8.4, "mu", 0.49, "cmdAt", 1, "loop", 0.028, "lag", 0.012, "seed", 76)};
    static final Robot[] WOOD = {
            new Robot("mass", 19, "inertia", 0.60, "stick", 0.11, "cmdAt", 0.8, "seed", 51),
            new Robot("mass", 19, "inertia", 0.30, "stick", 0.14, "cmdAt", 0.8, "seed", 52),
            new Robot("mass", 16, "inertia", 0.45, "stick", 0.11, "cmdAt", 1, "mu", 1.2, "voc", 13.2, "seed", 53),
            new Robot("mass", 19, "inertia", 0.80, "stick", 0.08, "cmdAt", 0.6, "mu", 0.8, "voc", 12.0, "seed", 54),
            new Robot("mass", 17, "inertia", 0.45, "stick", 0.13, "cmdAt", 0.8, "velNoise", 0.6, "wNoise", 0.03, "seed", 55),
            new Robot("mass", 14, "inertia", 0.40, "stick", 0.09, "cmdAt", 1, "voc", 13.2, "seed", 56),
            new Robot("mass", 19, "inertia", 0.20, "stick", 0.14, "cmdAt", 1, "seed", 61),
            new Robot("mass", 19, "inertia", 0.20, "stick", 0.12, "cmdAt", 1, "loop", 0.028, "seed", 62),
            new Robot("mass", 14, "inertia", 0.20, "stick", 0.10, "cmdAt", 1, "lag", 0.012, "seed", 63),
            new Robot("mass", 19, "inertia", 0.30, "stick", 0.11, "cmdAt", 1, "loop", 0.028, "lag", 0.012, "seed", 64)};

    /** A push (N, field) from t0 to t1; or a wall it can't pass: nothing beyond x = wallX (in). */
    static final class Trouble {
        double t0 = 9e9, t1, fx, fy, wallX = Double.NaN, wallGone = 9e9, stopAt = 9e9;
        /** The position is unknown from here to there (s). */
        double blind0 = 9e9, blind1;
        /** Loading at a stop with a wait: the 1st ball so long after it got there, then one after the other (s). The floor and the garden: 3 to 4 were in when
         *  it got there or within a second (6 autos, 23-24 Dec). A flower (arms down): 20 visits in TeleOp, 24-25 Dec. */
        double floorFirst = 0.1, floorEach = 0.25, flowerFirst = 0.5, flowerEach = 0.6;
        /** More than 0: a flower gives nothing while it is pushed steadily, only every so many-th new push brings a ball. The Autos of 25 Dec 13:20 and
         *  13:30: 3 pollen in 10 pushes, all within 0.2 s after a push began (few: 2 or 5 fit as well). */
        double flowerPushes = 0;
        /** At a wall or a flower balls come in only when its front is this near to touching (in). Strict: 1.4-2 in off the garden's wall 0, 2 and 3 came in 2 s (25 Dec). */
        double touchIn = 0.7;
        /** The garden's 4th pollen lies in the corner, 0-2.8 in from the side wall. The intake ends 1.2 in inside the robot's side (CAD): it can get it only when that
         *  side is this near to the wall (in; an assumption). Autos that stood 1.5 in and more off it shot 3 at most, 25 Dec; the one that pushed to the side got 4 in. */
        double cornerIn = 0.5;
        /** Loading away from the walls = what fell out of the hive that just tipped: on the floor so long after the burst (s; a guess, it was never timed). */
        double fallS = 2;
        /** So many balls are there to load, at every place; the color sensor works. */
        int there = 4;
        boolean sensor = true;
        /** The robot stands this much beside the auto's start, and knows it (the camera). */
        double besideX, besideY, besideH;
        /** The robot believes it is this much further along x and y than it is (in): the camera or the start is wrong. */
        double wrongX, wrongY;
    }

    static final class Result {
        double seconds, worst, mean, end, endDeg, worstDeg, minVolts = 99, back;
        /** Loading at a wall or a flower: seconds it touched there; the fastest it hit a wall (in/s). */
        double touchS, hitIps;
        /** ... the nearest its side came to a wall there (in), and how long it let go to push again (s). */
        double besideIn = 99, letGoS;
        PathFollower.State state;
        Trouble trouble;
        /** One per burst: {got there, trigger, supply starts, over (s), pollen counted, degrees off the hive at the trigger, inches off the point, slowest pollen (rpm it left with, as at the wall), pollen left in the robot}. */
        final List<double[]> bursts = new ArrayList<>();
        /** Seconds the intake ran, and the flower arms were down. */
        double loadS, armsS;
        /** The time guard left a stop early. */
        boolean cut;
        /** The intake ran while the shooter was on (the gate is open then). */
        boolean loadedIntoShooter;
        final List<double[]> trace = new ArrayList<>();
        final List<String> doing = new ArrayList<>();

        @Override public String toString() {
            return String.format(java.util.Locale.US, "%-8s %5.2f s | off the path: worst %4.1f in, average %4.2f | end %4.2f in, %4.1f deg | heading worst %5.1f deg | %.1f V",
                    state, seconds, worst, mean, end, endDeg, worstDeg, minVolts);
        }
    }

    // ------------------------------------------------------------------ the shooter

    /** A scoring window like the robot's (IN 4140-4660 rpm), for BurstController; null: none. */
    static void window(boolean on) {
        ShooterGainStore.persist = !on;
        ShotWindow.simLoadFile = null;
        BurstController.simClock = null;
        org.firstinspires.ftc.teamcode.tuning.AutoAdjust.forget();           // what another test's shooter had learned moved these times
        if (!on) return;
        if (System.getProperty("window") != null) {                          // -Dwindow=the robot's own reports
            ShotWindow.simLoadFile = new File(System.getProperty("window"));
            return;
        }
        try {
            File file = File.createTempFile("window", ".txt");
            file.deleteOnExit();
            try (PrintWriter w = new PrintWriter(file)) {
                for (int k = 0; k < 4; k++) for (int v = 4040; v <= 4760; v += 40) w.printf("obs A %s %d %d%n", v < 4140 ? "LOW" : v > 4660 ? "HIGH" : "IN", v, k);
            }
            ShotWindow.simLoadFile = file;
        } catch (IOException e) {
            throw new IllegalStateException(e);
        }
    }

    private static final Random SPACING = new Random(5);

    /** Flywheel, supply and the pollen in it. */
    static final class Shooter {
        final FlywheelModel model = new FlywheelModel(13272.8, 2781.9, 104.6);
        final BurstController burst = new BurstController();
        final ArrayDeque<double[]> hist = new ArrayDeque<>();
        double rpm, power, contact, touchedAt, triggerT, slow = 9999, left;
        int balls;
        boolean on, supply, loading, triggered, started, feeding, pushing;
        final IntakePush push = new IntakePush();
        final FeedMotor line = new FeedMotor(), intake = new FeedMotor();
        double clock;
        /** Loaded since the last burst; when it got to the place where it loads. */
        int in;
        double loadsFrom = -1, burstOver = 0;
        /** The front is at a wall (the arms' tips, when they are down); the robot's side is at one too, and since when (s, -1 = not yet). */
        boolean touches, atSide;
        double cornerFrom = -1;
        /** At this flower: pushes that touched, and if this one did already. */
        int pushes = 0;
        boolean pushed = false;
        /** The travel of the supply every pollen needs, and by how much it differs from burst to burst (s; the logs of 24-25 Dec: 0.015, and then these on average). */
        static double spread = 0;
        final double[] need = spread > 0 ? new double[]{0.072, 0.082, 0.072, 0.064} : new double[]{0.072, 0.072, 0.068, 0.072};

        /** The intake runs: at a stop with a wait the balls come one after the other, on the way to somewhere all at once. */
        void load(double t, PathPlan plan, PathFollower follower, Trouble w) {
            int stop = follower.getStop(), at = follower.getAt();
            while (stop < plan.stops.length - 1 && plan.lowerS[stop] > 0 && plan.waits[stop] == 0 && !plan.shoots[stop]) stop++;   // only for the flower arms
            boolean there = follower.getState() == PathFollower.State.AT_STOP && stop == follower.getStop();
            boolean atWall = plan.press[Math.min(stop, plan.press.length - 1)] > 0;
            if (there && loadsFrom < 0 && (touches || !atWall)) loadsFrom = t;
            boolean waits = stop < plan.stops.length && plan.waits[stop] > 0 && plan.intake[plan.stops[stop] - 1];
            int now = w.there;
            if (loadsFrom >= 0) {
                boolean flower = plan.arms[Math.max(0, at - 1)];
                boolean spilled = !flower && Math.max(Math.abs(plan.x[at]), Math.abs(plan.y[at])) < 50;
                double first = flower ? w.flowerFirst : spilled ? Math.max(w.floorFirst, burstOver + w.fallS - loadsFrom) : w.floorFirst, each = flower ? w.flowerEach : w.floorEach;
                now = Math.min(w.there, (int) Math.floor((t - loadsFrom - first) / each) + 1);
                if (flower && w.flowerPushes > 0) now = Math.min(w.there, (int) (pushes / w.flowerPushes));
            } else if (waits || !plan.intake[at]) now = 0;                    // (driving on with the intake still running: nothing lies there)
            if (cornerFrom < 0 && there && touches && atSide) cornerFrom = t;
            if (there && plan.side[stop] != 0 && (cornerFrom < 0 || t < cornerFrom + w.floorEach)) now = Math.min(now, 3);
            if (now > in) { balls = Math.min(4, balls + now - in); in = now; }
        }

        Shooter(int balls) {
            this.balls = balls;
            if (spread > 0) for (int k = 0; k < 4; k++) need[k] = Math.max(0.03, need[k] + spread * SPACING.nextGaussian());
            BurstController.simClock = () -> clock;
        }

        double seen() {                                                     // the hub's speed: a 50 ms average in steps
            double sum = 0;
            for (double[] p : hist) sum += p[1];
            return hist.isEmpty() ? 0 : Math.round(sum / hist.size() / 42.857) * 42.857;
        }

        /** The OpMode and FeedControl, once per loop. */
        void loop(double t, double volts, PathEvents events, double[] spot) {
            loop(t, volts, events.isSpinning(), events.isLoading(), events.isFiring(), false, spot);
        }

        void loop(double t, double volts, boolean spins, boolean loads, boolean fires, boolean waits, double[] spot) {
            clock = t;
            on = spins;
            loading = loads;
            burst.setSpot(spot[0], spot[1], spot.length > 2 ? spot[2] : 0);
            boolean shooting = fires && on;
            if (shooting && !triggered) triggerT = t;
            triggered = shooting;
            if (!shooting) { started = false; push.reset(); slow = 9999; }
            if (shooting && !started && !waits && burst.startReady(t - triggerT, SHOOTER_NEAR_RPM)) started = true;
            feeding = shooting && started;
            supply = feeding && !burst.holdSupply();
            double p = burst.update(t, on, SHOOTER_NEAR_RPM, seen(), power, volts, model, feeding, shooting);
            if (supply && burst.holdSupply()) supply = false;
            pushing = feeding && push.update(t, supply, burst.getNextBall()) > 0;
            power = !on ? 0 : Double.isNaN(p) ? Math.min(1, model.holdPower(SHOOTER_NEAR_RPM) * 12 / volts) : p;
        }

        void step(double t, double volts) {
            double full = 13272.8 * power * volts / 12 - 2781.9 * rpm / 1000 - 104.6;
            rpm += (power <= 0.02 ? rpm > 500 ? -(rpm - 500) / 1.65 : 0 : full) * DT;
            line.update(t, supply ? 1 : 0, volts);
            intake.update(t, loading ? 1 : pushing ? INTAKE_PUSH_POWER : 0, volts);
            if (balls <= 0 || loading) touchedAt = line.getMoved();   // pollen 1 counts from the supply's start
            if (balls > 0 && line.getMoved() - touchedAt >= need[Math.min(3, burst.getNextBall())]) {
                touchedAt = line.getMoved();
                balls--;
                left = rpm;
                slow = Math.min(slow, rpm - burst.getDistanceRpm());
                contact = 338;
            }
            if (contact > 0) { double d = Math.min(contact, 338 / 0.025 * DT); rpm -= d; contact -= d; }
            if (hist.isEmpty() || t - hist.peekLast()[0] >= 0.002) hist.addLast(new double[]{t, rpm});
            while (hist.peekFirst()[0] < t - 0.05) hist.removeFirst();
        }

        /** From the battery: flywheel motor (goBILDA 5203), supply and intake (a loaded 1620 rpm motor each). */
        double amps(double volts) { return power * (power * volts - (12 - 0.25 * R_M) / 6000 * rpm) / R_M + line.amps() + intake.amps(); }
    }

    static Result drive(PathPlan plan, Robot r, Trouble trouble) { return drive(plan, r, trouble, 4); }

    /** @param balls  in the robot at START; loading fills it up again (Trouble.there) */
    static Result drive(PathPlan plan, Robot r, Trouble trouble, int balls) {
        Shooter shooter = plan.bursts() > 0 ? new Shooter(balls) : null;
        Random rng = new Random((long) r.seed);
        PathFollower follower = new PathFollower(plan);
        PathEvents events = new PathEvents(plan, follower);
        TurnLoop turnLoop = new TurnLoop();
        HoldSpot hold = new HoldSpot();
        boolean held = false;
        double[] now = null;                                                // the burst it is at (Result.bursts)
        PodDirections pods = new PodDirections(true);
        Result out = new Result();
        out.trouble = trouble;
        double x = (plan.x[0] + trouble.besideX) * IN, y = (plan.y[0] + trouble.besideY) * IN, h = plan.h[0] + trouble.besideH, vx = 0, vy = 0, w = 0, volts = r.voc;
        double[] ww = new double[4], u = new double[4], before = new double[4], startT = {Double.NaN, Double.NaN, Double.NaN, Double.NaN}, pend = null;
        double pendAt = 0, nextLoop = 0, lastLoop = 0, t = 0, readT = -1, tryT = -1, nextHist = 0;
        double px = 0, py = 0, ph = 0, pvx = 0, pvy = 0, pw = 0, sumOff = 0, driftX = 0, driftY = 0, doneAt = -1;
        int samples = 0;
        boolean armsOut = false;
        ArrayDeque<double[]> hist = new ArrayDeque<>();
        while (t < 60) {
            if (t >= nextLoop) {
                if (pend != null) { u = pend; pend = null; }
                boolean read = tryT < 0 || t - tryT >= ODO_PERIOD_S;
                if (read) {                                                 // Localizer.readPinpoint
                    tryT = t;
                    double[] p = hist.isEmpty() ? new double[]{t, x, y, h, w} : hist.peekFirst();
                    double nx = p[1] / IN + driftX + trouble.wrongX, ny = p[2] / IN + driftY + trouble.wrongY;
                    if (readT >= 0) {
                        pvx = (nx - px) / (t - readT) + r.velNoise * rng.nextGaussian() * 0.3;
                        pvy = (ny - py) / (t - readT) + r.velNoise * rng.nextGaussian() * 0.3;
                    }
                    px = nx; py = ny; ph = p[3]; pw = p[4] + r.wNoise * rng.nextGaussian();
                    readT = t;
                }
                double age = Math.min(t - readT, 0.1), hh = ph + pw * age, c = Math.cos(hh), s = Math.sin(hh);
                double vf = pvx * c + pvy * s, vl = -pvx * s + pvy * c, dt = Math.min(t - lastLoop, 0.1);
                lastLoop = t;
                double[] p;
                boolean atShot = follower.getState() == PathFollower.State.AT_STOP, aimed = false;
                double ex = px + pvx * age, ey = py + pvy * age;
                if (atShot) {                                               // DriveAssist.drive with the auto aim
                    ShotZone zone = ShotZone.at(plan.blue, ex, ey, hh);
                    double speed = Math.hypot(vf, vl);
                    if (!held && speed < HOLD_ENGAGE_SPEED_IPS) { held = true; hold.set(new double[]{ex, ey, hh}); }
                    p = new double[3];
                    if (held) {
                        hold.update(new double[]{ex, ey, hh}, null, false);
                        double[] back = HoldSpot.power(hold.reachable(pods), vf, vl, shooter != null && shooter.triggered ? HOLD_MAX_POWER_SHOOTING : HOLD_MAX_POWER, pods);
                        p[0] = back[0];
                        p[1] = back[1];
                    }
                    boolean shoots = plan.shoots[follower.getStop()];
                    if (!shoots) zone = null;
                    double[] push = events.isPressing() ? follower.press(ex, ey, hh, events.isLettingGo()) : null;
                    if (push != null) {                                     // DriveAssist.press
                        p[0] = push[0];
                        p[1] = push[1];
                        held = false;
                    }
                    p[2] = turnLoop.power(shoots ? zone.turn : PathPlan.wrap(plan.h[plan.stops[follower.getStop()]] - hh), pw, 0, push == null, push == null, dt);
                    aimed = shoots && Math.abs(zone.turn) <= Math.toRadians(AIM_DONE_DEG) && Math.abs(pw) < HEADING_LOCK_RATE && speed < HOLD_ENGAGE_SPEED_IPS;
                    if (shoots && now == null) out.bursts.add(now = new double[]{t, 0, 0, 0, 0, 0, offPoint(plan, follower, x / IN, y / IN), 0, 0});
                    if (shoots && events.isFiring() && now[1] == 0) { now[1] = t; now[5] = Math.toDegrees(Math.abs(ShotZone.at(plan.blue, x / IN, y / IN, h).turn)); }
                } else if (t >= trouble.blind0 && t < trouble.blind1) {
                    follower.paused();
                    p = new double[3];
                } else {
                    p = follower.update(dt, ex, ey, hh, vf, vl, pw, volts, pods);
                }
                int counted = events.update(dt, aimed, shooter != null && shooter.feeding, shooter == null ? 0 : shooter.burst.getNextBall(), trouble.stopAt - t,
                        shooter != null && trouble.sensor && events.isLoading() ? shooter.in : -1);
                if (events.isArmsDown()) out.armsS += dt;
                if (events.isCut()) out.cut = true;
                if (follower.getState() != PathFollower.State.AT_STOP) held = false;
                if (counted >= 0) {
                    now[3] = t;
                    now[4] = counted;
                    now[8] = shooter.balls;
                    shooter.in = 0;
                    shooter.loadsFrom = shooter.cornerFrom = -1;
                    shooter.pushes = 0;
                    shooter.pushed = false;
                    shooter.burstOver = t;
                    now = null;
                    held = false;
                    turnLoop.reset();
                }
                if (events.isLoading()) out.loadS += dt;
                double reach = events.isArmsDown() ? ROBOT_FRONT_ARMS_IN : ROBOT_FRONT_IN, near = 99;
                for (int side = -1; side <= 1; side += 2) near = Math.min(near, FIELD_SIZE_IN / 2
                        - Math.max(Math.abs(x / IN + reach * Math.cos(h) - side * ROBOT_LEFT_IN * Math.sin(h)), Math.abs(y / IN + reach * Math.sin(h) + side * ROBOT_LEFT_IN * Math.cos(h))));
                boolean along = Math.abs(Math.cos(h)) > Math.abs(Math.sin(h));
                double beside = FIELD_SIZE_IN / 2 - ROBOT_LEFT_IN - Math.abs(along ? y : x) / IN;
                if (atShot && events.isPressing()) out.besideIn = Math.min(out.besideIn, beside);
                if (events.isLettingGo()) out.letGoS += dt;
                if (shooter != null) {
                    shooter.touches = near < trouble.touchIn;
                    shooter.atSide = beside < trouble.cornerIn;
                    if (!events.isPressing() || events.isLettingGo() || !events.isArmsDown()) shooter.pushed = false;
                    else if (!shooter.pushed && near < 0.15) {              // back at the wall: a new push
                        shooter.pushed = true;
                        shooter.pushes++;
                    }
                }
                if (atShot && events.isLoading() && near < trouble.touchIn) out.touchS += dt;
                armsOut = events.isArmsDown();
                if (events.isLoading() && events.isSpinning()) out.loadedIntoShooter = true;
                if (shooter != null) {
                    if (events.isLoading()) shooter.load(t, plan, follower, trouble);
                    double[] spot = {Double.NaN, Double.NaN};
                    int next = plan.nextShot(follower.getStop());
                    if (next >= 0) {
                        double[] place = plan.stopPlace(next);
                        ShotZone zone = atShot ? ShotZone.at(plan.blue, ex, ey, hh) : ShotZone.at(plan.blue, place[0], place[1], place[2]);
                        spot = new double[]{zone.distance, Math.toDegrees(zone.approach)};
                    }
                    shooter.loop(t, volts, events, spot);
                    if (shooter.feeding && now != null && now[2] == 0) now[2] = t;
                    if (now != null && shooter.slow < 9999) now[7] = shooter.slow;
                }
                // Drivetrain.driveRobotCentric
                p[2] -= DRIVE_YAW_FF * p[1] / Math.max(1, Math.abs(p[0]) + Math.abs(p[1]) + Math.abs(p[2]));
                double den = Math.max(1, Math.abs(p[0]) + Math.abs(p[1]) + Math.abs(p[2])), f = p[0] / den, st = -p[1] / den, tn = -p[2] / den;
                double free = FREE_W * 52 / 25.4, turn = pw * DRIVE_TURN_ARM_MM / 25.4;
                double[] want = {f + st + tn, f - st + tn, f - st - tn, f + st - tn};
                double[] e = {(vf - vl - turn) / free, (vf + vl - turn) / free, (vf + vl + turn) / free, (vf - vl + turn) / free};
                for (int k = 0; k < 4; k++) {
                    want[k] = Drivetrain.reversalCap(want[k], e[k], volts);
                    if (Math.abs(want[k]) < DRIVE_START_FROM) startT[k] = Double.NaN;
                    else if (Double.isNaN(startT[k]) || want[k] * before[k] < 0) startT[k] = t;
                    before[k] = want[k] = Drivetrain.startCap(want[k], t - startT[k], volts);
                }
                pend = want;
                pendAt = t + r.cmdAt * r.loop;
                nextLoop += r.loop * (1 + r.jitter * (rng.nextDouble() - 0.5)) + (read ? r.readCost : 0) + (rng.nextDouble() < 0.02 ? 0.008 + 0.01 * rng.nextDouble() : 0);
                boolean busy = (follower.getState() == PathFollower.State.DRIVING || follower.getState() == PathFollower.State.AT_STOP) && t < trouble.stopAt;
                if (!busy && doneAt < 0) doneAt = t;
                double off = offPath(plan, x / IN, y / IN), hOff = Math.abs(Math.toDegrees(PathPlan.wrap(follower.getTarget()[2] - h)));
                if (doneAt < 0 && !atShot) {
                    out.worst = Math.max(out.worst, off);
                    out.worstDeg = Math.max(out.worstDeg, hOff);
                    sumOff += off;
                    samples++;
                }
                out.trace.add(new double[]{t, x / IN, y / IN, Math.toDegrees(h), Math.hypot(vx, vy) / IN, follower.getWantedIps(), off, p[0], p[1], p[2], volts, follower.getDone(), shooter == null ? 0 : shooter.rpm, shooter == null ? 0 : shooter.burst.getNextBall(), events.isArmsDown() ? 1 : 0});
                out.doing.add(events.describe());
                if (doneAt >= 0 && t > doneAt + 0.6) break;                  // it may still roll
            }
            if (pend != null && t >= pendAt) { u = pend; pend = null; }
            volts = battery(r, u, ww, volts, shooter);
            out.minVolts = Math.min(out.minVolts, volts);
            if (shooter != null) shooter.step(t, volts);
            double fx = 0, fy = 0;
            if (t >= trouble.t0 && t < trouble.t1) { fx = trouble.fx; fy = trouble.fy; }
            if (x > trouble.wallX * IN && t < trouble.wallGone) fx -= 2e5 * (x - trouble.wallX * IN) + 1700 * vx;
            double[] b = {x, y, h, vx, vy, w}, wall = walls(b, armsOut ? ROBOT_FRONT_ARMS_IN : ROBOT_FRONT_IN);
            out.hitIps = Math.max(out.hitIps, wall[3] / IN);
            step(r, b, ww, u, volts, fx + wall[0], fy + wall[1], wall[2]);
            x = b[0]; y = b[1]; h = b[2]; vx = b[3]; vy = b[4]; w = b[5];
            driftX += r.drift * vx * DT / IN;
            driftY += r.drift * vy * DT / IN;
            t += DT;
            if (t >= nextHist) {
                nextHist += 0.001;
                hist.addLast(new double[]{t, x, y, h, w});
                while (hist.size() > 1 && hist.peekFirst()[0] < t - r.lag) hist.removeFirst();
            }
        }
        out.state = follower.getState();
        out.seconds = doneAt < 0 ? t : doneAt;
        out.mean = sumOff / Math.max(1, samples);
        out.end = Math.hypot(x / IN - plan.x[plan.n - 1], y / IN - plan.y[plan.n - 1]);
        out.endDeg = Math.abs(Math.toDegrees(PathPlan.wrap(h - plan.h[plan.n - 1])));
        return out;
    }

    /** The battery's voltage with these motor powers and wheel speeds, and the shooter's motors. */
    static double battery(Robot r, double[] u, double[] ww, double volts, Shooter shooter) {
        for (int k = 0; k < 3; k++) {
            double amps = 0.6;
            for (int m = 0; m < 4; m++) amps += u[m] * (u[m] * volts - KE * ww[m]) / R_M;
            if (shooter != null) amps += shooter.amps(volts);
            volts = r.voc - 0.166 * amps;
        }
        return volts;
    }

    /** The field's walls against the robot's 4 corners: {push x, push y (N), turning (Nm), the fastest a corner runs into one (m/s)}. */
    private static double[] walls(double[] b, double front) {
        double c = Math.cos(b[2]), s = Math.sin(b[2]), half = FIELD_SIZE_IN / 2 * IN;
        double[] out = new double[4];
        for (int k = 0; k < 4; k++) {
            double a = (k < 2 ? front : -ROBOT_BACK_IN) * IN, l = (k % 2 == 0 ? ROBOT_LEFT_IN : -ROBOT_RIGHT_IN) * IN;
            double rx = a * c - l * s, ry = a * s + l * c, vx = b[3] - b[5] * ry, vy = b[4] + b[5] * rx;
            for (int axis = 0; axis < 2; axis++) {
                double at = axis == 0 ? b[0] + rx : b[1] + ry, deep = Math.abs(at) - half, side = Math.signum(at);
                if (deep <= 0) continue;
                double into = side * (axis == 0 ? vx : vy), along = axis == 0 ? vy : vx;
                double force = Math.max(0, 1e5 * deep + 850 * into), rub = 0.3 * force * Math.tanh(along / 0.02);
                double fx = axis == 0 ? -side * force : -rub, fy = axis == 0 ? -rub : -side * force;
                out[0] += fx;
                out[1] += fy;
                out[2] += rx * fy - ry * fx;
                out[3] = Math.max(out[3], into);
            }
        }
        return out;
    }

    static void step(Robot r, double[] b0, double[] ww, double[] u, double volts, double pushX, double pushY) { step(r, b0, ww, u, volts, pushX, pushY, 0); }

    /** One step of DT. b = {x, y (m), heading, their speeds} on the field, ww = the wheels' speeds, u = the motors' powers, fx / fy = a push (N), pushTurn (Nm). */
    static void step(Robot r, double[] b0, double[] ww, double[] u, double volts, double pushX, double pushY, double pushTurn) {
        double fmax = r.mu * r.mass * 9.81 / 4, stick = r.stick * STALL_T, inertia = r.inertia * r.mass * (0.457 * 0.457 * 2) / 12;
        double w = b0[5], c = Math.cos(b0[2]), s = Math.sin(b0[2]), vf = b0[3] * c + b0[4] * s, vl = -b0[3] * s + b0[4] * c;
        double ff = 0, fl = 0, tau = pushTurn;
        for (int k = 0; k < 4; k++) {
            double load = 1 + Math.signum(WHEELS[k][0]) * r.cg * IN / 0.1075;
            double wx = WHEELS[k][0] - r.cg * IN, wy = WHEELS[k][1], cs = WHEELS[k][2], cx = vf - w * wy, cy = vl + w * wx;
            double slip = (WHEEL_R * ww[k] - cx + cs * cy) / SQ2, fp = fmax * load * Math.tanh(slip / 0.03);
            if (Math.abs(slip) > 0.05) fp *= 0.85;
            double va = (cs * cx + cy) / SQ2, a = fp / SQ2 - r.drag * load * va * cs / SQ2, b = -cs * fp / SQ2 - r.drag * load * va / SQ2;
            ff += a;
            fl += b;
            tau += wx * b - wy * a;
            double tq = KT * (u[k] * volts - KE * ww[k]) / R_M * (k == 1 ? r.weakLb : 1) - WHEEL_R * fp / SQ2;
            if (Math.abs(ww[k]) < 0.3 && Math.abs(tq) <= stick) ww[k] = 0;
            else ww[k] += (tq - stick * Math.signum(ww[k] != 0 ? ww[k] : tq)) / J_W * DT;
        }
        b0[3] += (ff * c - fl * s + pushX) / r.mass * DT;
        b0[4] += (ff * s + fl * c + pushY) / r.mass * DT;
        b0[5] += tau / inertia * DT;
        b0[0] += b0[3] * DT;
        b0[1] += b0[4] * DT;
        b0[2] += b0[5] * DT;
    }

    private static double offPoint(PathPlan plan, PathFollower follower, double x, double y) {
        double[] place = plan.stopPlace(follower.getStop());
        return Math.hypot(place[0] - x, place[1] - y);
    }

    static double offPath(PathPlan plan, double x, double y) {
        double best = 1e9;
        for (int i = 0; i + 1 < plan.n; i++) {
            double len = plan.s[i + 1] - plan.s[i], d = Math.max(0, Math.min(len, (x - plan.x[i]) * plan.ux[i] + (y - plan.y[i]) * plan.uy[i]));
            best = Math.min(best, Math.hypot(plan.x[i] + plan.ux[i] * d - x, plan.y[i] + plan.uy[i] * d - y));
        }
        return best;
    }

    /** {name, text, start x, y, degrees}. From the red wall and from the middle: lines, curves, corners, turns on the way, there and back. */
    static final String[][] PATHS = {
            {"line, front first", "100;0,0,180,h", "60", "0", "180"},
            {"line, sideways", "100;0,40,180,h", "0", "-40", "180"},
            {"short line", "100;50,0,180,h", "60", "0", "180"},
            {"line, turns 180", "100;-50,10,0,h", "50", "10", "180"},
            {"S curve", "100;-40,40,180,h,0,-30,0,40", "50", "-30", "180"},
            {"curve, front first", "100;0,50,90,f,0,0", "55", "0", "180"},
            {"square corner", "100;0,-50,180,h;0,0,180,h", "55", "-50", "180"},
            {"corner, front first", "100;0,-50,180,f;0,0,90,f", "55", "-50", "180"},
            {"there and back", "100;10,0,180,h;60,0,180,h", "60", "0", "180"},
            {"three legs", "100;40,-50,90,h,60,-50;0,-55,180,h;-45,-45,180,h,-30,-60;-50,20,90,f", "63", "-13", "180"},
            {"three legs, half speed", "50;40,-50,90,h,60,-50;0,-55,180,h;-45,-45,180,h,-30,-60;-50,20,90,f", "63", "-13", "180"},
    };

    /** The same with intake (i) and bursts (s). Red and blue, with the spin-up on the way and after loading. */
    static final String[][] AUTOS = {
            {"shoot at S, park", "100s;40,-50,180,h", "64", "-13", "180"},
            {"drive, shoot, park", "100;50,-20,168,hs;40,-50,180,h", "64", "-13", "180"},
            {"load, come back, shoot", "100s;40,-52,270,fi;56,-24,160,hs", "64", "-13", "180"},
            {"blue: two bursts, loads between", "75;-46,12,2,hs;-40,52,90,fi;-52,30,322,hs;-60,50,90,h", "-64", "13", "0"},
            {"turns there: front first", "100;50,-30,0,fs;30,-52,180,f", "63", "-50", "90"},
            {"loads on the way to the shot", "100;50,-40,130,his", "63", "-62", "90"},
            {"a long way to the shot", "100;0,-58,180,h;-52,-32,28,hs;-60,-50,90,h", "64", "-50", "180"},
            {"the same at 50 %", "50;0,-58,180,h;-52,-32,28,hs;-60,-50,90,h", "64", "-50", "180"},
    };

    /** For the web page's preview: this auto with our robot, every loop {t, x, y, heading (deg)}, and what it does then. */
    public static void play(Auto auto, List<double[]> rows, List<String> doing) {
        window(true);
        Result r = drive(auto.plan(), ALU[0], new Trouble());
        window(false);
        for (double[] q : r.trace) rows.add(new double[]{q[0], q[1], q[2], q[3]});
        doing.addAll(r.doing);
    }

    /** The ready-made autos, for red and for blue, like AUTOS. */
    static List<String[]> ready() {
        List<String[]> out = new ArrayList<>();
        for (Auto a : Auto.READY) for (int k = 0; k < 2; k++) {
            Auto b = a.forAlliance(k == 1);
            out.add(new String[]{b.name + (k == 1 ? ", blue" : ", red"), b.path, "" + b.start.x, "" + b.start.y, "" + b.start.degrees});
        }
        return out;
    }

    static PathPlan plan(String[] p) {
        return PathPlan.parse(p[1], Double.parseDouble(p[2]), Double.parseDouble(p[3]), Math.toRadians(Double.parseDouble(p[4])));
    }

    static Trouble push(double t0, double t1, double fx, double fy) {
        Trouble t = new Trouble();
        t.t0 = t0; t.t1 = t1; t.fx = fx; t.fy = fy;
        return t;
    }

    static Trouble noPosition(double from, double to) {
        Trouble t = new Trouble();
        t.blind0 = from; t.blind1 = to;
        return t;
    }

    static Trouble wall(double x) {
        Trouble t = new Trouble();
        t.wallX = x;
        return t;
    }

    private static void trouble() {
        for (int i : new int[]{0, 4, 9}) {
            PathPlan plan = plan(PATHS[i]);
            for (Robot r : new Robot[]{ALU[0], ALU[4], WOOD[1]}) {
                System.out.println(PATHS[i][0]);
                System.out.println("   pushed 120 N, 0.3 s     " + drive(plan, r, push(1, 1.3, 40, 113)));
                System.out.println("   no position 0.5 s       " + drive(plan, r, noPosition(1, 1.5)));
            }
        }
        PathPlan plan = PathPlan.parse("100;60,0,0,h", 0, 0, 0);
        for (Robot r : new Robot[]{ALU[0], ALU[4], WOOD[1]}) System.out.println("a wall in the way            " + drive(plan, r, wall(40)));
    }

    // ------------------------------------------------------------------ search for the settings

    private static final String[] NAMES = {"PATH_POWER", "PATH_TURN_MAX", "PATH_ACCEL_IPS2", "PATH_BRAKE_IPS2", "PATH_SIDE_IPS2", "PATH_CUT_IN",
            "PATH_KP", "PATH_KV", "PATH_LEAD", "PATH_DELAY_S", "PATH_AHEAD_IPS"};
    private static final double[] LOW = {0.75, 2, 60, 50, 50, 0.5, 2, 0.2, 0, 0, 5}, HIGH = {1.0, 6, 220, 150, 150, 2.5, 12, 3, 1.5, 0.08, 40};

    private static double[] settings(double[] set) {
        double[] now = new double[NAMES.length];
        try {
            for (int i = 0; i < NAMES.length; i++) {
                java.lang.reflect.Field f = org.firstinspires.ftc.teamcode.RobotConstants.class.getField(NAMES[i]);
                if (set != null) f.setDouble(null, set[i]);
                now[i] = f.getDouble(null);
            }
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException(e);
        }
        return now;
    }

    /** Seconds, plus what being off the path, ending beside the point and turning late are worth. Sees every robot, the wooden ones for a third. */
    static double cost(boolean print) {
        double sum = 0, seconds = 0, worst = 0, mean = 0, end = 0, deg = 0;
        int count = 0;
        for (int k = 0; k < PATHS.length; k++) {
            PathPlan plan = plan(PATHS[k]);
            for (int j = 0; j < 9; j++) {
                Robot r = j < 6 ? ALU[j] : WOOD[(k + j * 3) % WOOD.length];
                Result q = drive(plan, r, j == 1 ? push(0.3, 0.5, 60, 80) : new Trouble());
                double c = q.seconds + 0.25 * q.worst + 0.8 * q.mean + 2 * Math.max(0, q.end - 0.5) + 0.02 * q.worstDeg + 0.3 * Math.max(0, q.endDeg - 1.5)
                        + (q.state == PathFollower.State.DONE ? 0 : 10);
                sum += c * (j < 6 ? 1 : 0.33);
                if (j < 6) { seconds += q.seconds; worst += q.worst; mean += q.mean; end = Math.max(end, q.end); deg = Math.max(deg, q.worstDeg); count++; }
            }
        }
        if (print) System.out.printf(java.util.Locale.US, "cost %.2f | average %.2f s, worst off %.2f in, off %.2f in | most: end %.2f in, heading %.1f deg%n", sum / count, seconds / count, worst / count, mean / count, end, deg);
        return sum / count;
    }

    /** Settings on robots that react later, are stronger or weaker and noisier than ours: does it start to swing? Settings as name=value. */
    private static void late(String[] args) throws ReflectiveOperationException {
        for (int i = 1; i < args.length; i++) {
            String[] a = args[i].split("=");
            org.firstinspires.ftc.teamcode.RobotConstants.class.getField(a[0]).setDouble(null, Double.parseDouble(a[1]));
        }
        cost(true);
        Robot[] odd = {
                new Robot("mass", 11.35, "inertia", 0.5, "stick", 0.1, "drag", 8.4, "mu", 0.49, "cmdAt", 1, "loop", 0.04, "lag", 0.03),
                new Robot("mass", 11.35, "inertia", 0.5, "stick", 0.05, "drag", 3, "mu", 1.0, "cmdAt", 1, "voc", 13.4, "lag", 0.02),
                new Robot("mass", 14, "inertia", 1.0, "stick", 0.18, "drag", 14, "mu", 0.4, "cmdAt", 1, "voc", 11.6),
                new Robot("mass", 11.35, "inertia", 0.5, "stick", 0.1, "drag", 8.4, "mu", 0.49, "cmdAt", 1, "velNoise", 4, "wNoise", 0.05)};
        String[] names = {"late", "strong", "weak", "noisy"};
        for (int k = 0; k < odd.length; k++) {
            double worst = 0, mean = 0, end = 0, sec = 0, shake = 0;
            int bad = 0;
            for (String[] p : PATHS) {
                Result q = drive(plan(p), odd[k], new Trouble());
                worst = Math.max(worst, q.worst); mean += q.mean / PATHS.length; end = Math.max(end, q.end); sec += q.seconds / PATHS.length;
                if (q.state != PathFollower.State.DONE) bad++;
                double sum = 0;                                               // how much the power jumps from loop to loop
                for (int i = 1; i < q.trace.size(); i++) sum += Math.abs(q.trace.get(i)[7] - q.trace.get(i - 1)[7]) + Math.abs(q.trace.get(i)[8] - q.trace.get(i - 1)[8]);
                shake += sum / q.trace.size() / PATHS.length;
            }
            System.out.printf(java.util.Locale.US, "   %-7s %.2f s, off %.2f in, worst %.1f in, end %.2f in, power jumps %.3f, not done %d%n", names[k], sec, mean, worst, end, shake, bad);
        }
    }

    /** Whole autos, with the shooter. A number: that auto step by step. */
    private static void autos(String[] args) {
        window(true);
        if (args.length > 1 && args[1].equals("spinup")) {
            for (double lead : new double[]{0.6, 0.8, 1.0, 1.2, 1.4, 1.6, 2.0, 2.5}) {
                PATH_SPINUP_S = lead;
                double wait = 0, sum = 0, low = 99, worst = 0, off = 0;
                int n = 0, runs = 0, left = 0;
                for (String[] a : AUTOS) for (Robot r : ALU) {
                    Result q = drive(plan(a), r, new Trouble());
                    for (double[] b : q.bursts) left += (int) b[8];
                    for (double[] b : q.bursts) if (b[0] > 0) { double w = b[2] - b[0]; wait += w; worst = Math.max(worst, w); n++; }
                    sum += q.seconds; low = Math.min(low, q.minVolts); off = Math.max(off, q.worst); runs++;
                }
                System.out.printf(java.util.Locale.US, "spin-up %.1f s before: waits %.2f s at the point (worst %.2f), whole auto %.2f s, lowest %.1f V, off the path %.1f in, pollen left %d%n", lead, wait / n, worst, sum / runs, low, off, left);
            }
            return;
        }
        if (args.length > 1) {
            Result r = drive(plan(AUTOS[Integer.parseInt(args[1])]), ALU[args.length > 2 ? Integer.parseInt(args[2]) : 0], new Trouble());
            for (int i = 0; i < r.trace.size(); i += 3) {
                double[] q = r.trace.get(i);
                System.out.printf(java.util.Locale.US, "%5.2f  x %6.1f y %6.1f h %6.1f | %5.1f in/s | f %+.2f l %+.2f t %+.2f | %.1f V | %-8s %5.0f rpm %.0f%n", q[0], q[1], q[2], q[3], q[4], q[7], q[8], q[9], q[10], r.doing.get(i), q[12], q[13]);
            }
            return;
        }
        List<String[]> all = ready();
        if (args.length == 0 || !args[0].equals("ready")) all.addAll(java.util.Arrays.asList(AUTOS));
        for (String[] a : all) {
            PathPlan plan = plan(a);
            System.out.printf(java.util.Locale.US, "%s: %.0f in, planned %.2f s | %s | %s | %s%n", a[0], plan.length(), plan.seconds, Auto.score(plan), plan.warning, plan.startNote);
            for (Robot r : ALU) {
                Result q = drive(plan, r, new Trouble());
                System.out.print("   " + q + String.format(java.util.Locale.US, " | intake %.1f s, touches %.1f s, hits at %.0f in/s", q.loadS, q.touchS, q.hitIps));
                for (double[] b : q.bursts) System.out.printf(java.util.Locale.US, " | there %.2f, trigger +%.2f, feeds +%.2f, over +%.2f: %.0f pollen, %.1f deg, %.1f in off, slowest %.0f rpm", b[0], b[1] - b[0], b[2] - b[1], b[3] - b[2], b[4], b[5], b[6], b[7]);
                System.out.println();
            }
        }
    }

    private static void tune(long seed, double forSeconds) {
        Random rng = new Random(seed);
        double[] best = settings(null);
        double bestCost = cost(true), start = System.nanoTime();
        while ((System.nanoTime() - start) * 1e-9 < forSeconds) {
            double left = 1 - (System.nanoTime() - start) * 1e-9 / forSeconds;
            double[] set = best.clone();
            for (int i = 0; i < set.length; i++)
                if (rng.nextDouble() < 0.4) set[i] = Math.max(LOW[i], Math.min(HIGH[i], set[i] + (HIGH[i] - LOW[i]) * (0.03 + 0.2 * left) * rng.nextGaussian()));
            settings(set);
            double c = cost(false);
            if (c < bestCost) { bestCost = c; best = set; }
        }
        settings(best);
        cost(true);
        for (int i = 0; i < best.length; i++) System.out.printf(java.util.Locale.US, "%s=%.3f ", NAMES[i], best[i]);
        System.out.println();
    }

    /** Prints every path on every robot; "alu" / "wood", and a path's number for its trace. */
    public static void main(String[] args) throws ReflectiveOperationException {
        if (args.length > 0 && args[0].equals("tune")) { tune(Long.parseLong(args[1]), Double.parseDouble(args[2])); return; }
        if (args.length > 0 && args[0].equals("late")) { late(args); return; }
        if (args.length > 0 && args[0].equals("trouble")) { trouble(); return; }
        if (args.length > 0 && (args[0].equals("autos") || args[0].equals("ready"))) { autos(args); return; }
        Robot[] robots = args.length > 0 && args[0].equals("wood") ? WOOD : ALU;
        if (args.length > 1) {
            Result r = drive(plan(PATHS[Integer.parseInt(args[1])]), robots[args.length > 2 ? Integer.parseInt(args[2]) : 0], new Trouble());
            for (int i = 0; i < r.trace.size(); i += 2) {
                double[] q = r.trace.get(i);
                System.out.printf(java.util.Locale.US, "%5.2f  x %6.1f y %6.1f h %6.1f | %5.1f of %5.1f in/s | off %4.1f | f %+.2f l %+.2f t %+.2f | %.1f V %3.0f%%%n", q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7], q[8], q[9], q[10], 100 * q[11]);
            }
            return;
        }
        for (String[] p : PATHS) {
            PathPlan plan = plan(p);
            System.out.printf(java.util.Locale.US, "%s: %.0f in, planned %.2f s%n", p[0], plan.length(), plan.seconds);
            for (Robot r : robots) System.out.println("   " + drive(plan, r, new Trouble()));
        }
    }
}
