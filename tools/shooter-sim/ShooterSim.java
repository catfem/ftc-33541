import org.firstinspires.ftc.teamcode.control.ShooterFeedController;
import org.firstinspires.ftc.teamcode.control.ShooterFeedController.Gains;

import java.io.File;
import java.util.Locale;
import java.util.Random;

/**
 * Team 33541 shooter + supply simulator and PIDF tuner.
 *
 * Runs the robot's own ShooterFeedController (same Java file as on the robot) against a
 * physics model of the shooter, supply, ball and battery, then searches for the gains that
 * give the most consistent 4-ball burst.
 *
 * Build and run from the repo root (any JDK 8+):
 *   javac -d build/sim TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/*.java tools/shooter-sim/*.java
 *   java -cp build/sim ShooterSim [iterations] [--robot tools/shooter-sim/robot.properties] [--feed RPM]
 *        [--drag-scale 3000:2.5,4000:1.75]
 *   --feed fixes the supply feed speed (how fast the balls come out) instead of searching it.
 *   --drag-scale multiplies the fitted ball squeeze drag at each target RPM (linear in between),
 *        so the speed each ball takes out of the flywheel matches the robot's burst logs at
 *        that RPM (see README.md, "Check the per-ball drop").
 *
 * The physics is in ShooterPlant. If tools/shooter-sim/robot.properties exists (written by
 * SysIdFit from logs recorded on the robot), its fitted numbers replace the estimates below,
 * so the tuning is done against the real robot. See README.md.
 *
 * Geometry and parts come from the team CAD (Car Copy 1.step):
 *   shooter: goBILDA 5203 1:1 (6000 RPM), 10T:10T chain, 60 mm steel flywheel (551 g*cm^2)
 *   supply:  goBILDA 5203 5.2:1 (1150 RPM), 48 mm GripForce Gecko wheels (assumed 1:1 chain)
 *   ball:    2.8 in diameter, squeezed 0.1 in
 * Numbers marked ASSUMED are not in the CAD; change them if you measure better ones.
 */
public class ShooterSim {

    static class Result {
        double[] exitV = new double[4], exitT = new double[4];
        /** Flywheel RPM at the moment each ball first touched it. */
        double[] contactRpm = new double[4];
        /** Supply ticks since feed start when the first ball touched the flywheel. */
        double firstBallTicks;
        /** Average gap between balls (s) and how uneven the gaps are (std / mean). */
        double meanGap, gapCv;
        int shots;
        double burstTime, spinupTime, overshoot, trackError, minRpm;
        /** While firing: mean |shooter - target| / target, and mean |supply - feedRpm| / feedRpm. */
        double burstTrack, supplyTrack;
        double burstT, supplyN;
        double cost;
    }

    static final double FIRE_TIME = 1.8, END_TIME = 5.0;

    /**
     * Supply encoder ticks from pressing feed until the first ball touches the flywheel. The
     * 2026-12-15 two-flywheel burst logs show 111-147 ticks (balls loaded the normal way, queued
     * up behind the flywheel); each run picks a value in this range.
     */
    static double firstBallTicksMin = 110, firstBallTicksMax = 150;

    /**
     * Ball squeeze drag multiplier per target RPM, {target, multiplier} sorted by target, linear
     * in between (--drag-scale). Empty = the fitted drag at every speed. SysIdFit fits one drag
     * value for all speeds, but the robot's balls cost relatively more at lower speeds than the
     * model says: with the gains on the robot when the 2026-12-15 logs were recorded, the fitted
     * model gave 3096/2987/3003 RPM at balls 1-3 at 3000 RPM where the robot measured 3092/2865/
     * 2825; 2.5x the drag at 3000 and 1.75x at 4000 matched both speeds.
     */
    static double[][] dragScale = {};

    static double dragScaleFor(double target) {
        int n = dragScale.length;
        if (n == 0) return 1;
        if (target <= dragScale[0][0]) return dragScale[0][1];
        for (int i = 1; i < n; i++) {
            if (target <= dragScale[i][0]) {
                double f = (target - dragScale[i - 1][0]) / (dragScale[i][0] - dragScale[i - 1][0]);
                return dragScale[i - 1][1] + f * (dragScale[i][1] - dragScale[i - 1][1]);
            }
        }
        return dragScale[n - 1][1];
    }

    static double[][] parseDragScale(String s) {
        String[] parts = s.split(",");
        double[][] out = new double[parts.length][];
        for (int i = 0; i < parts.length; i++) {
            String[] kv = parts[i].split(":");
            out[i] = new double[]{Double.parseDouble(kv[0]), Double.parseDouble(kv[1])};
        }
        java.util.Arrays.sort(out, (x, y) -> Double.compare(x[0], y[0]));
        return out;
    }

    /** The robot numbers: robot.properties (fitted by SysIdFit) if present, else defaults. */
    static ShooterPlant.Params robot = new ShooterPlant.Params();

    static Result run(ShooterPlant.Params r, Gains g, double target, long seed) {
        Random rnd = new Random(seed);
        ShooterFeedController ctrl = new ShooterFeedController(g.copy());
        ShooterPlant.Params pr = r.copy();
        pr.rollDrag *= dragScaleFor(target);
        ShooterPlant plant = new ShooterPlant(pr);
        Result res = new Result();
        res.minRpm = 1e9;
        // Where the first ball waits: as far back as on the robot (queue moves queueSlip times
        // the supply wheel's surface).
        double startTicks = firstBallTicksMin + (firstBallTicksMax - firstBallTicksMin) * rnd.nextDouble();
        plant.front = -startTicks / r.supplyTicksPerRev * 2 * Math.PI * r.supplyR * r.queueSlip;
        double supplyAtFeed = Double.NaN;

        double vMeas = r.vBatt;
        int logN = (int) (END_TIME * 1000) + 10;
        double[] logS = new double[logN], logP = new double[logN];
        int logged = 0;
        double nextControl = 0, nextLog = 0, lastControl = 0;

        int n = 4;
        double firstContact = -1, lastExit = -1;
        boolean reachedReady = false;

        while (plant.t < END_TIME) {
            double t = plant.t;
            double dt = plant.anyContact() ? 2e-5 : 2e-4;

            // ---- encoder log (1 kHz) ----
            if (t >= nextLog && logged < logN) {
                logS[logged] = plant.shooterTicks();
                logP[logged] = plant.supplyTicks();
                logged++;
                nextLog += 0.001;
            }

            // ---- robot control loop ----
            if (t >= nextControl) {
                int back = (int) Math.round(r.velWindow * 1000);
                int now = logged - 1, past = Math.max(0, now - back);
                double win = Math.max(0.001, (now - past) * 0.001);
                double rpmS = (logS[now] - logS[past]) / win * 60 / r.shooterTicksPerRev;
                double rpmP = (logP[now] - logP[past]) / win * 60 / r.supplyTicksPerRev;
                vMeas = 0.9 * vMeas + 0.1 * (plant.vb + rnd.nextGaussian() * 0.02);
                double cdt = t - lastControl;
                lastControl = t;
                ctrl.update(cdt > 0 ? cdt : r.controlPeriod, true, target, t >= FIRE_TIME, false,
                        rpmS, rpmP, logP[now] / r.supplyTicksPerRev, vMeas);
                if (t >= FIRE_TIME + 0.25 && res.shots < n && !ctrl.feedFinishing) {
                    // Supply must actually run at the feed speed (a steady stream).
                    double feedTarget = ctrl.supplyTargetRpm;
                    res.supplyTrack += Math.abs(rpmP - feedTarget) / feedTarget;
                    res.supplyN++;
                }
                nextControl += r.controlPeriod * (0.9 + 0.2 * rnd.nextDouble());
            }

            int shotsBefore = plant.shots;
            plant.forces(dt, ctrl.shooterPower, ctrl.supplyPower, ctrl.intakePower, Double.NaN);
            for (int i = shotsBefore; i < plant.shots && res.shots < n; i++) {
                res.exitT[res.shots] = t;
                res.exitV[res.shots++] = plant.exitV[i];
                lastExit = t;
            }

            // ---- queue pushed by the supply ----
            if (t >= FIRE_TIME) {
                if (Double.isNaN(supplyAtFeed)) supplyAtFeed = plant.supplyTicks();
                int before = plant.injected;
                plant.feedQueue(dt, n);
                for (int i = before; i < plant.injected && i < n; i++) {
                    res.contactRpm[i] = plant.shooterRpm();
                    if (i == 0) res.firstBallTicks = plant.supplyTicks() - supplyAtFeed;
                }
                if (firstContact < 0 && plant.injected > 0) firstContact = t;
            }

            plant.integrate(dt);

            double rpm = plant.shooterRpm();
            t = plant.t;
            if (t < FIRE_TIME) {
                if (!reachedReady && Math.abs(rpm - target) < 0.02 * target) {
                    reachedReady = true;
                    res.spinupTime = t;
                }
                res.overshoot = Math.max(res.overshoot, (rpm - target) / target);
                if (t > FIRE_TIME - 0.5) res.trackError = Math.max(res.trackError, Math.abs(rpm - target) / target);
            } else if (firstContact >= 0 && res.shots < n) {
                res.minRpm = Math.min(res.minRpm, rpm);
                // Shooter must hold the target while firing, not just give equal (slow) shots.
                res.burstTrack += Math.abs(rpm - target) / target * dt;
                res.burstT += dt;
            }
            if (res.shots == n && t > lastExit + 0.3) break;
        }
        if (!reachedReady) res.spinupTime = FIRE_TIME;
        if (res.burstT > 0) res.burstTrack /= res.burstT;
        if (res.supplyN > 0) res.supplyTrack /= res.supplyN;
        res.burstTime = res.shots > 0 ? lastExit - FIRE_TIME : END_TIME;

        // ---- cost ----
        if (res.shots < n) {
            res.cost = 1000 + 100 * (n - res.shots);
        } else {
            double mean = 0;
            for (double x : res.exitV) mean += x / n;
            double var = 0;
            for (double x : res.exitV) var += (x - mean) * (x - mean) / n;
            double cv = Math.sqrt(var) / mean;
            double worstDrop = 0;
            for (int i = 1; i < n; i++) worstDrop = Math.max(worstDrop, (res.exitV[0] - res.exitV[i]) / res.exitV[0]);
            // Even spacing between balls (a steady stream, no pauses).
            double gapMean = (res.exitT[n - 1] - res.exitT[0]) / (n - 1), gapVar = 0;
            for (int i = 1; i < n; i++) {
                double gap = res.exitT[i] - res.exitT[i - 1];
                gapVar += (gap - gapMean) * (gap - gapMean) / (n - 1);
            }
            res.meanGap = gapMean;
            res.gapCv = gapMean > 0 ? Math.sqrt(gapVar) / gapMean : 0;
            res.cost = 300 * cv + 150 * Math.max(0, worstDrop)
                    + 20 * res.gapCv
                    + 150 * res.burstTrack
                    + 200 * res.supplyTrack
                    + burstWeight * res.burstTime
                    + 1.0 * res.spinupTime
                    + 200 * Math.max(0, res.overshoot - 0.03)
                    + 500 * res.trackError;
            if (spreadLimit > 0) {
                double hi = 0, lo = 1e9;
                for (double x : res.exitV) { hi = Math.max(hi, x); lo = Math.min(lo, x); }
                res.cost += 2000 * Math.max(0, (hi - lo) / hi - spreadLimit);
            }
        }
        return res;
    }

    // ======================= Scenarios =======================
    static final double[] TARGETS = {3000, 3500, 4000};
    /** Ball weights to test: 25-65 g if unknown, +/-15% around the weighed ball otherwise. */
    static double[] MASSES = {0.025, 0.045, 0.065};

    /**
     * Runs per scenario. The robot loop timing and the shooter's on/off switching make every
     * run a little different, so each scenario is averaged over several, otherwise the search
     * rewards gains that were only lucky.
     */
    static final int SEEDS = 3;

    /** Tuner cost per second from the first press to the last ball out: higher = faster bursts,
     *  at the price of a bigger speed drop on the later balls. */
    static double burstWeight = 3;
    /** If > 0: heavy cost for any burst whose exit speeds spread more than this fraction, so
     *  with a high burstWeight the tuner finds the fastest burst that keeps them this even. */
    static double spreadLimit = 0;

    static double score(Gains g, boolean print, String label) {
        double sum = 0, worst = 0;
        int k = 0, scenario = 0;
        if (print) System.out.println("---- " + label);
        for (double target : TARGETS) {
            for (double m : MASSES) {
                double scenarioCost = 0, spreadSum = 0, burstSum = 0, minRpm = 1e9, gapSum = 0, gapCvSum = 0;
                Result worstRun = null;
                for (int s = 0; s < SEEDS; s++) {
                    ShooterPlant.Params r = robot.copy();
                    r.ballMass = m;
                    Result res = run(r, g, target, 1234 + 97 * scenario + s);
                    scenarioCost += res.cost / SEEDS;
                    spreadSum += spread(res);
                    burstSum += res.burstTime;
                    gapSum += res.meanGap;
                    gapCvSum += res.gapCv;
                    minRpm = Math.min(minRpm, res.minRpm);
                    if (worstRun == null || spread(res) > spread(worstRun)) worstRun = res;
                    k++;
                }
                scenario++;
                sum += scenarioCost * SEEDS;
                worst = Math.max(worst, scenarioCost);
                if (print) {
                    StringBuilder sb = new StringBuilder();
                    for (int i = 0; i < worstRun.shots; i++) sb.append(String.format(Locale.US, "%5.2f ", worstRun.exitV[i]));
                    System.out.printf(Locale.US,
                            "  target %4.0f, ball %2.0f g | spread avg %4.1f%% worst %5.1f%% (exit m/s %s) | gap %3.0f ms +/-%2.0f%% | min %4.0f RPM | spin-up %.2f s | overshoot %4.1f%%%n",
                            target, m * 1000, spreadSum / SEEDS * 100, spread(worstRun) * 100, sb.toString().trim(),
                            gapSum / SEEDS * 1000, gapCvSum / SEEDS * 100, minRpm, worstRun.spinupTime,
                            Math.max(0, worstRun.overshoot) * 100);
                }
            }
        }
        double total = sum / k + 0.5 * worst;
        if (print) System.out.printf(Locale.US, "  score %.2f (lower is better)%n", total);
        return total;
    }

    static double spread(Result r) {
        if (r.shots < 4) return 1;
        double lo = 1e9, hi = -1e9;
        for (double x : r.exitV) { lo = Math.min(lo, x); hi = Math.max(hi, x); }
        return (hi - lo) / hi;
    }

    // ======================= Tuner =======================
    // Parameter vector: log-scaled gains plus the (linear) feeding boost and burst kick.
    static final String[] NAMES = {"shooterKP", "shooterKI", "shooterKD", "shooterKF",
            "supplyKP", "supplyKI", "supplyKF", "feedRpm", "boost",
            "kickDrop", "kickEnd", "kickPower", "feedRpmHigh", "feedFinishRevs"};
    static final boolean[] LOG = {true, true, true, true, true, true, true, true, false,
            false, false, false, true, false};
    // kickDrop below 0 = kick from the moment feeding starts (shooter below target * 1.x).
    static final double[] MIN = {1e-6, 1e-7, 1e-8, 5e-5, 1e-5, 1e-6, 2e-4, 100, 0.0,
            -0.1, -0.05, 0.3, 100, 1.5};
    static final double[] MAX = {0.1, 0.01, 0.01, 5e-4, 0.05, 0.05, 2e-3, 1150, 0.5,
            0.15, 0.15, 1.5, 1150, 3.5};

    static double[] toVec(Gains g) {
        return new double[]{g.shooterKP, g.shooterKI, g.shooterKD, g.shooterKF,
                g.supplyKP, g.supplyKI, g.supplyKF, g.feedRpm, g.boost,
                g.kickDrop, g.kickEnd, g.kickPower, g.feedRpmHigh, g.feedFinishRevs};
    }

    static Gains fromVec(double[] x, Gains base) {
        Gains g = base.copy();
        g.shooterKP = x[0]; g.shooterKI = x[1]; g.shooterKD = x[2]; g.shooterKF = x[3];
        g.supplyKP = x[4]; g.supplyKI = x[5]; g.supplyKF = x[6]; g.feedRpm = x[7];
        g.boost = x[8];
        g.kickDrop = x[9]; g.kickEnd = x[10]; g.kickPower = x[11];
        g.feedRpmHigh = x[12]; g.feedFinishRevs = x[13];
        return g;
    }

    static Gains tune(Gains start, int iters, long seed) {
        Random rnd = new Random(seed);
        double[] best = toVec(start);
        for (int i = 0; i < best.length; i++) best[i] = Math.max(MIN[i], Math.min(MAX[i], best[i]));
        double bestScore = score(fromVec(best, start), false, "");
        double step = 0.5;
        for (int it = 0; it < iters; it++) {
            double[] x = best.clone();
            int changes = 1 + rnd.nextInt(3);
            for (int c = 0; c < changes; c++) {
                int i = rnd.nextInt(x.length);
                if (LOG[i]) x[i] *= Math.exp(rnd.nextGaussian() * step);
                else x[i] += rnd.nextGaussian() * step * 0.1 * (MAX[i] - MIN[i]);
                x[i] = Math.max(MIN[i], Math.min(MAX[i], x[i]));
            }
            double sc = score(fromVec(x, start), false, "");
            if (sc < bestScore) {
                bestScore = sc;
                best = x;
            }
            if (it % 100 == 99) {
                step = Math.max(0.08, step * 0.85);
                System.out.printf(Locale.US, "  iter %4d  best score %.2f%n", it + 1, bestScore);
            }
        }
        return fromVec(best, start);
    }

    static void printGains(Gains g) {
        System.out.printf(Locale.US,
                "  shooter  kP=%.6g kI=%.6g kD=%.6g kF=%.6g%n" +
                "  supply   kP=%.6g kI=%.6g kD=%.6g kF=%.6g  minPower=%.2f%n" +
                "  feedRpm=%.0f  feedRpmHigh=%.0f  feedFinishRevs=%.2f  boost=%.4f%n" +
                "  kick     drop=%.4f end=%.4f power=%.3f%n",
                g.shooterKP, g.shooterKI, g.shooterKD, g.shooterKF,
                g.supplyKP, g.supplyKI, g.supplyKD, g.supplyKF, g.supplyMinPower,
                g.feedRpm, g.feedRpmHigh, g.feedFinishRevs, g.boost, g.kickDrop, g.kickEnd, g.kickPower);
    }

    public static void main(String[] args) {
        int iters = 1500;
        File robotFile = new File("tools/shooter-sim/robot.properties");
        for (int i = 0; i < args.length; i++) {
            if (args[i].equals("--robot")) robotFile = new File(args[++i]);
            else if (args[i].equals("--burst-weight")) { burstWeight = Double.parseDouble(args[++i]); }
            else if (args[i].equals("--max-spread")) { spreadLimit = Double.parseDouble(args[++i]) / 100; }
            else if (args[i].equals("--feed")) { MIN[7] = MAX[7] = Double.parseDouble(args[++i]); }
            else if (args[i].equals("--drag-scale")) dragScale = parseDragScale(args[++i]);
            else iters = Integer.parseInt(args[i]);
        }
        if (robotFile.isFile()) {
            try {
                robot = ShooterPlant.Params.load(robotFile);
            } catch (java.io.IOException e) {
                throw new RuntimeException(e);
            }
            System.out.println("Using fitted robot numbers from " + robotFile + " (" + robot.loaded.size() + " values)");
            if (robot.loaded.contains("ballMass")) {
                double m = robot.ballMass;
                MASSES = new double[]{0.85 * m, m, 1.15 * m};
            }
        } else {
            System.out.println("No " + robotFile + ": using estimated robot numbers (run SysIdFit to measure them)");
        }
        for (double[] ds : dragScale) {
            System.out.printf(Locale.US, "Ball drag x%.2f at %.0f RPM%n", ds[1], ds[0]);
        }

        // 1) Your original hand-tuned shooter gains, supply at full power.
        Gains today = new Gains();
        today.shooterKP = 0.032526; today.shooterKI = 0.000586; today.shooterKD = 0.002647; today.shooterKF = 0.007401;
        today.supplyKP = 0; today.supplyKI = 0; today.supplyKD = 0; today.supplyKF = 1.0; // = full power
        today.supplyMinPower = 0; today.feedRpm = 1; today.collectRpm = 1;
        today.boost = 0;
        score(today, true, "ORIGINAL: your hand-tuned shooter gains, supply full power");

        // 2) Starting point for the search.
        Gains start = new Gains();
        start.shooterKP = 0.032526; start.shooterKI = 0.000586; start.shooterKD = 0.002647; start.shooterKF = 1.0 / 6000;
        start.supplyKP = 0.002; start.supplyKI = 0.002; start.supplyKD = 0; start.supplyKF = 1.0 / 1150;
        start.supplyMinPower = 0.0; start.feedRpm = 600; start.collectRpm = 1000;
        start.boost = 0.05;
        double startScore = score(start, true, "START: your P/I/D with F=1/6000, supply PIDF 600 RPM");

        // The gains on the robot right now; search from whichever start is better.
        Gains current = Gains.tuned();
        double currentScore = score(current, true, "CURRENT: gains in ShooterFeedController.Gains.tuned()");
        if (currentScore < startScore) start = current;

        // 3) Search, once letting the supply brake and once not, keep the better one.
        System.out.println("Tuning (supply may not brake)...");
        Gains a = tune(start, iters, 1);
        Gains startBrake = start.copy();
        startBrake.supplyMinPower = start.supplyMinPower < 0 ? 0.0 : -1.0;
        System.out.println("Tuning (supply may brake)...");
        Gains b = tune(startBrake, iters, 2);
        double sa = score(a, false, ""), sb = score(b, false, "");
        Gains best = sa <= sb ? a : b;
        System.out.printf(Locale.US, "first search %.2f, second search (supply braking %s) %.2f%n",
                sa, startBrake.supplyMinPower < 0 ? "allowed" : "off", sb);

        score(best, true, "TUNED");
        System.out.println("TUNED GAINS:");
        printGains(best);

        // 4) Robustness: heavier flywheel load / weaker battery / different friction.
        ShooterPlant.Params[] variants = new ShooterPlant.Params[4];
        for (int i = 0; i < 4; i++) variants[i] = robot.copy();
        variants[0].vBatt = 12.0;
        variants[1].shooterJ *= 1.3;
        variants[2].muFly = 0.45; variants[2].stiffness = 9000;
        variants[3].overlap = 0.035;
        String[] vn = {"battery 12.0 V", "flywheel inertia +30%", "less grip, stiffer ball", "longer supply overlap"};
        for (double target : new double[]{3000, 4000}) {
            System.out.printf(Locale.US, "---- ROBUSTNESS (tuned gains, %.0f RPM, %.0f g ball)%n", target, robot.ballMass * 1000);
            for (int i = 0; i < 4; i++) {
                Result res = run(variants[i], best, target, 99);
                StringBuilder sbx = new StringBuilder();
                for (int k = 0; k < res.shots; k++) sbx.append(String.format(Locale.US, "%5.2f ", res.exitV[k]));
                System.out.printf(Locale.US, "  %-24s exit m/s: %s| spread %4.1f%% | burst %.2f s%n",
                        vn[i], sbx, spread(res) * 100, res.burstTime);
            }
        }
    }
}
