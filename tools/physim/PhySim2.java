import org.firstinspires.ftc.teamcode.control.*;
import org.firstinspires.ftc.teamcode.tuning.*;
import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import java.io.File;
import java.util.*;

/**
 * Physics simulator of a 33541 burst for the PUSH-WHEEL robot (17 Dec 2026), running the REAL
 * robot code (BurstController incl. waits and late caps, PollenDetector, FlywheelModel,
 * ShotWindow learning from the simulated gamepad 2 reports, PIDF) in simulated time.
 *
 * Plant, from the push-wheel logs of 17 Dec (runs 013210..022453):
 *   flywheel   d(rpm)/dt = (FREE12 * u * V/12 - rpm) / TAU   (hub's learned model: 4784 rpm, 0.32 s);
 *              coasts (FLOAT) to 500 rpm with tau 1.65 s
 *   battery    V = VOC - 1.6*u*(1 - rpm/top) - 0.55*supply - 0.30*pollen in contact + noise
 *   sensor     50 ms average of the true speed, 42.86 rpm steps, new value every 10-18 ms
 *   feed       pollen 1: 0.14 s + |N|*0.06 after the supply starts, 15% of bursts 0.15-0.45 s later
 *              pollen 2: already in the push wheel: 92 +- 15 ms after pollen 1 whatever the supply does
 *              pollen 3 / 4 move only while the supply runs (22 ms to restart after a stop) and are
 *              committed once they reach the push wheel: 100 / 193 ms of running after pollen 1;
 *              then 66 ms to the roller whatever the supply does
 *              (reproduces 74 / 121 / 146 ms before pollen 3 for no / 25 / 50 ms pollen-3 waits and
 *              93 / ~265 / ~220 ms before pollen 4 for no / 80 / 40 ms last waits, as logged)
 *   pollen     each takes DROP rpm out of the flywheel over CONTACT s  (x -Ddropx for the new build)
 *   landing    lands as if it left at  robot-seen speed + SHIFT[k] + Normal(0, SIGMA); IN if LO..HI
 *              (+ -Dwin=rpm moves the whole window: new launch angle); pollen 3 LOW if pollen 4
 *              leaves > 150 rpm faster (it catches pollen 3 in the air)
 *
 * Calibrated 17 Dec 2026 against run 015145 (seen below pollen 1: real 283/780/755, sim ~300/730/760;
 * IN per burst: real 1.86, sim 1.8). Landing window fitted to 55 reported push-wheel pollen (pwfit.py).
 * CAD of the next build (more squeeze at the roller): try -Ddropx=1.3..1.6 and -Dwin=-300..+300.
 *
 * Build + run (from the repo root, Git Bash; compiles the robot code against the FTC SDK jars that
 * Gradle downloaded):
 *   sh tools/physim/run.sh learn 40 1 12.9 -Ddropx=1.25 -Dlo=4360 -Dhi=5160 -Dsigma=120 -Dbias=4,260,50,-25
 * Recalibrated 17 Dec 2026 (evening) for the NEW build, 28 complete bursts of runs 054837/055458:
 *   -Ddropx=1.25 -Dlo=4360 -Dhi=5160 -Dsigma=120 -Dbias=4,260,50,-25 (VOC 12.9)
 *   real: seen below p1 286/843/804, gaps 82/138/234 ms, ~2.3 IN/burst; sim: ~360/800/850, 2.0-2.2.
 *   Plans (6 seeds x 40 bursts, last half): no waits 1.9 IN/burst (pollen 3/4 never IN, 263 ms);
 *   waits 50/40 ms (the robot's) 2.1; waits 200/80 ms 3.1 (624 ms); 300/120 ms 3.3 but collides on
 *   a fresh battery.
 * usage: PhySim2 mode bursts seed VOC [logFile]     mode = learn (every burst reported) | calib
 *   -Dw3=ms -Dw4=ms waits before pollen 3 / 4   -Dland=seen: land on the robot-seen speed (old)
 *   -Ddropx=1.0 -Dwin=0 -Dcaps=on|off -Dquiet=1
 */
public class PhySim2 {
    static double FREE12 = d("free", 4784), TAU = d("tau", 0.319), COAST_TAU = 1.65, FLOOR = 500;
    static double DROP = d("drop", 520) * d("dropx", 1.0), CONTACT = d("contact", 0.07);
    static double VOC = 13.1, SENSOR_AVG = 0.050;
    static double LO = d("lo", 4500) + d("win", 0), HI = d("hi", 5180) + d("win", 0), SIGMA = d("sigma", 310);
    static double[] SHIFT = Arrays.stream(System.getProperty("shift", "0,0,0,0").split(",")).mapToDouble(Double::parseDouble).toArray();
    static double C3 = 0.100, C4 = 0.193, TRAVEL = 0.066, LAG = d("lag", 0.022), SUPPLY_SAG = d("ssag", 0.30);
    // New build (17 Dec evening): pollen 2 82 +- 13 ms after pollen 1, pollen 1 ~134 ms after the start
    static double G2M = d("g2m", 0.082), G2S = d("g2s", 0.013), F0 = d("f0", 0.10), FS = d("fs", 0.04);
    // Landing on the TRUE exit speed + BIAS[k] (robot-seen minus true, measured with the normal waits):
    // the robot-seen speed is a 50 ms average and is wrong in a different way when pollen come closer.
    static boolean LAND_TRUE = !System.getProperty("land", "true").equals("seen");
    static double[] BIAS = Arrays.stream(System.getProperty("bias", "0,0,0,0").split(",")).mapToDouble(Double::parseDouble).toArray();
    static double sumDur = 0; static double[] sumSeenTrue = new double[4]; static int nSeenTrue = 0;

    static double d(String k, double def) { return Double.parseDouble(System.getProperty(k, String.valueOf(def))); }

    static Random rnd;
    static double t = 0, rpm = 4900, power = 0, volts = 13.0, meas = 4900, nextMeas = 0;
    static final ArrayDeque<double[]> hist = new ArrayDeque<>();
    static double contactLeft = 0, contactRate = 0;
    static PIDFController pid;
    static FlywheelModel model;
    static BurstController burst;
    static ShooterLog log;
    static double planned = Double.NaN, target = 4900;

    static double top(double v) { return FREE12 * v / 12; }

    static void loop(boolean feeding, boolean held, String stage) {
        double dtLoop = 0.0036 + (rnd.nextDouble() - 0.5) * 0.0008;
        int n = 9;
        for (int i = 0; i < n; i++) {
            double dt = dtLoop / n;
            double acc = power > 0.02 ? (top(volts) * power - rpm) / TAU : -(rpm - FLOOR) / COAST_TAU;
            rpm += acc * dt;
            if (contactLeft > 0) { double dd = Math.min(contactLeft, contactRate * dt); rpm -= dd; contactLeft -= dd; }
            t += dt;
            hist.addLast(new double[]{t, rpm});
            while (hist.peekFirst()[0] < t - SENSOR_AVG) hist.removeFirst();
        }
        if (t >= nextMeas) {
            double s = 0;
            for (double[] h : hist) s += h[1];
            meas = Math.round(s / hist.size() / 42.857) * 42.857;
            nextMeas = t + 0.010 + rnd.nextDouble() * 0.008;
        }
        volts = VOC - 1.6 * power * Math.max(0, 1 - rpm / top(VOC)) - (feeding ? SUPPLY_SAG : 0)
                - (contactLeft > 0 ? 0.30 : 0) + (rnd.nextDouble() - 0.5) * 0.06;
        if (MODEL_CONTROL) model.applyGains();
        pid.setCoefficients(SHOOTER_KP, SHOOTER_KI, SHOOTER_KD, SHOOTER_KF, SHOOTER_KS);
        double p = burst.update(t, true, target, meas, power, volts, model, feeding, held);
        if (!Double.isNaN(planned) && Double.isNaN(p)) pid.reset();
        planned = p;
        pid.setOutputRange(0, volts / 12.0);
        power = !Double.isNaN(p) ? Math.max(0, Math.min(1, p))
                : Math.max(0, Math.min(1, pid.calculate(target, meas) * 12.0 / volts));
        if (log != null) log.log(t, stage, power, volts, meas, target, feeding, burst.getLogBurst(), burst.getNextBall(),
                burst.getLastExit(), burst.getCurrentAim(), burst.isDisturbed(t), burst.getLastHitGapMs());
    }

    static double g() { return rnd.nextGaussian(); }
    static double[] trueExit = new double[4], measExit = new double[4], arrT = new double[4];
    static double vmin, eachHeld, lastHeld;

    static void runBurst() {
        double e = t + 2.0;
        while (t < e) loop(false, false, "TELEOP");
        double t0 = t;
        while (t < t0 + BURST_SPINUP_DELAY) loop(false, true, "TELEOP");
        double feedStart = t;
        Arrays.fill(measExit, Double.NaN);
        Arrays.fill(arrT, Double.NaN);
        double first = F0 + FS * Math.abs(g()) + (rnd.nextDouble() < 0.05 ? 0.15 + 0.30 * rnd.nextDouble() : 0);
        double g2 = Math.max(0.055, G2M + G2S * g());
        double need3 = C3 + 0.008 * g(), need4 = C4 + 0.012 * g();
        double prog = 0, lag = 0, commit3 = Double.NaN, commit4 = Double.NaN;   // supply running since pollen 1
        // -Dp2hold=C2: what-if pollen 2 can be held: it is committed after C2 s of supply running
        // after pollen 1's hit (instead of always 82 ms behind pollen 1)
        double C2 = d("p2hold", -1), prog2 = 0, commit2 = Double.NaN;
        boolean wasStopped = false;
        int next = 0, seen = 0;
        vmin = 99; eachHeld = 0; lastHeld = 0;
        double end = Double.NaN;
        while (Double.isNaN(end) || t < end) {
            // TeleOp order (FeedControl): the planned wait, else feed
            boolean hold = burst.holdLastPollen();
            double dt = 0.0036;
            if (hold) {
                wasStopped = true;
                if (next >= 1 && next <= 2) eachHeld += dt;
                if (next == 3) lastHeld += dt;
            } else {
                if (wasStopped) { lag = LAG; wasStopped = false; }
                if (lag > 0) lag -= dt;
                else if (next >= 1) { prog += dt; prog2 += dt; }
            }
            if (C2 >= 0 && next >= 1 && Double.isNaN(commit2) && prog2 >= C2) commit2 = t;
            if (Double.isNaN(commit3) && prog >= need3) commit3 = t;
            if (Double.isNaN(commit4) && prog >= need4) commit4 = t;
            boolean due = false;
            if (next == 0 && t >= feedStart + first) due = true;
            else if (next == 1 && C2 < 0 && t >= arrT[0] + g2) due = true;
            else if (next == 1 && C2 >= 0 && !Double.isNaN(commit2) && t >= commit2 + Math.max(0.03, g2 - C2)) due = true;
            else if (next == 2 && !Double.isNaN(commit3) && t >= commit3 + TRAVEL) due = true;
            else if (next == 3 && !Double.isNaN(commit4) && t >= commit4 + TRAVEL && t >= arrT[2] + 0.05) due = true;
            if (due) {
                arrT[next] = t;
                trueExit[next] = rpm;
                double dd = DROP * (0.9 + 0.2 * rnd.nextDouble());
                contactLeft = dd; contactRate = dd / CONTACT;
                next++;
                if (next == 4) end = t + 0.25;
            }
            if (t > feedStart + 3) end = t;       // safety
            loop(true, true, "TELEOP");
            vmin = Math.min(vmin, volts);
            int h = burst.getNextBall();
            if (h > seen && h <= 4) { measExit[h - 1] = burst.getLastExit(); seen = h; }
        }
        e = t + 0.3;
        while (t < e) loop(false, false, "TELEOP");
    }

    static BallReport.Status[] land() {
        BallReport.Status[] st = new BallReport.Status[4];
        for (int k = 0; k < 4; k++) {
            double base = LAND_TRUE ? trueExit[k] + BIAS[k] : !Double.isNaN(measExit[k]) ? measExit[k] : trueExit[k];
            double x = base + SHIFT[k] + SIGMA * g();
            st[k] = x < LO ? BallReport.Status.LOW : x > HI ? BallReport.Status.HIGH : BallReport.Status.IN;
        }
        if (trueExit[3] - trueExit[2] > 150) st[2] = BallReport.Status.LOW;   // collision in the air
        return st;
    }

    public static void main(String[] a) throws Exception {
        String mode = a[0];
        int bursts = Integer.parseInt(a[1]);
        rnd = new Random(Long.parseLong(a[2]));
        VOC = Double.parseDouble(a[3]);
        BurstController.simClock = () -> t;
        ShooterGainStore.persist = false;
        // Robot state as saved on the hub in backup v17dec-learned (backups/v17dec-learned)
        MODEL_A = 14797.81; MODEL_B = 3047.357; MODEL_C = 5.0649;
        BURST_GAP_S = 0.1725; BURST_START_BOOST_RPM = 400;
        SHOOTER_NEAR_RPM = 5000;
        MODEL_CONTROL = true;
        // Other waits (ms): -Dw3=0 -Dw4=0 = no waits at all. Default: the robot's (RobotConstants).
        if (System.getProperty("w3") != null) { BURST_EACH_PAUSE_S = d("w3", 0) / 1000; BURST_LAST_PAUSE_S = d("w4", 0) / 1000; }
        if (System.getProperty("caps", "on").equals("off")) LATE_CAP_RPM = new double[]{0, 0, 0, 0};
        if (System.getProperty("cap1", "on").equals("off")) LATE_CAP_RPM[1] = 0;
        target = SHOOTER_NEAR_RPM;

        model = new FlywheelModel();
        model.applyGains();
        burst = new BurstController();
        pid = new PIDFController(SHOOTER_KP, SHOOTER_KI, SHOOTER_KD, SHOOTER_KF, SHOOTER_KS);
        pid.setOutputRange(0, 1);
        pid.setIntegralLimit(0.15);
        pid.setDerivativeFilter(0.8);
        if (a.length > 4) log = new ShooterLog(new File(a[4]));
        while (t < 3) loop(false, false, "TELEOP");

        int[] inByPos = new int[4];
        int all4 = 0, all4Late = 0; int[] lowBy = new int[4], highBy = new int[4];
        int totalIn = 0, lateIn = 0, nLate = 0, full = 0, coll = 0;
        double[] seenOff = new double[4]; int nOff = 0;
        double[] gaps = new double[4];
        List<String> lines = new ArrayList<>();
        for (int b = 0; b < bursts; b++) {
            runBurst();
            BallReport.Status[] st = land();
            if (trueExit[3] - trueExit[2] > 150) coll++;
            int in = 0;
            for (int k = 0; k < 4; k++) if (st[k] == BallReport.Status.IN) { in++; inByPos[k]++; }
            for (int k = 0; k < 4; k++) { if (st[k] == BallReport.Status.LOW) lowBy[k]++; if (st[k] == BallReport.Status.HIGH) highBy[k]++; }
            totalIn += in;
            if (in == 4) { all4++; if (b >= bursts / 2) all4Late++; }
            if (b >= bursts / 2) { lateIn += in; nLate++; }
            boolean all = true;
            for (int k = 0; k < 4; k++) all &= !Double.isNaN(measExit[k]);
            if (all) { full++; nOff++; for (int k = 1; k < 4; k++) seenOff[k] += measExit[0] - measExit[k]; }
            for (int k = 1; k < 4; k++) gaps[k] += arrT[k] - arrT[k - 1];
            sumDur += arrT[3] - arrT[0];
            if (all) { nSeenTrue++; for (int k = 0; k < 4; k++) sumSeenTrue[k] += measExit[k] - trueExit[k]; }
            if (mode.equals("learn")) burst.applyReport(st);
            if (mode.equals("calib") || (b < 3 || b % 10 == 9))
                lines.add(String.format(Locale.US, "  burst %2d: seen %4.0f %4.0f %4.0f %4.0f  true %4.0f %4.0f %4.0f %4.0f  gaps %3.0f %3.0f %3.0f ms  %s/%s/%s/%s  V %.2f | %s",
                        b + 1, measExit[0], measExit[1], measExit[2], measExit[3], trueExit[0], trueExit[1], trueExit[2], trueExit[3],
                        1000 * (arrT[1] - arrT[0]), 1000 * (arrT[2] - arrT[1]), 1000 * (arrT[3] - arrT[2]),
                        st[0].label, st[1].label, st[2].label, st[3].label, vmin, burst.getLastAction()));
        }
        if (!System.getProperty("quiet", "").equals("1")) for (String l : lines) System.out.println(l);
        System.out.printf(Locale.US, "%s VOC %.2f dropx %.2f win %+.0f caps %s: %.2f IN/burst (last half %.2f) | p1-4 IN %.0f%% %.0f%% %.0f%% %.0f%% | seen below p1 %.0f %.0f %.0f | gaps %.0f %.0f %.0f ms | waits %.0f/%.0f ms | collisions %d%n",
                mode, VOC, d("dropx", 1), d("win", 0), System.getProperty("caps", "on"), (double) totalIn / bursts, (double) lateIn / Math.max(1, nLate),
                100.0 * inByPos[0] / bursts, 100.0 * inByPos[1] / bursts, 100.0 * inByPos[2] / bursts, 100.0 * inByPos[3] / bursts,
                seenOff[1] / Math.max(1, nOff), seenOff[2] / Math.max(1, nOff), seenOff[3] / Math.max(1, nOff),
                1000 * gaps[1] / bursts, 1000 * gaps[2] / bursts, 1000 * gaps[3] / bursts,
                1000 * BURST_EACH_PAUSE_S, 1000 * BURST_LAST_PAUSE_S, coll);
        System.out.printf(Locale.US, "   4of4 %.0f%% (last half %.0f%%) | LOW %d %d %d %d HIGH %d %d %d %d%n", 100.0 * all4 / bursts, 100.0 * all4Late / Math.max(1, nLate),
                lowBy[0], lowBy[1], lowBy[2], lowBy[3], highBy[0], highBy[1], highBy[2], highBy[3]);
        System.out.printf(Locale.US, "   pollen 1->4 %.0f ms | seen-true %.0f %.0f %.0f %.0f%n", 1000 * sumDur / bursts,
                sumSeenTrue[0] / Math.max(1, nSeenTrue), sumSeenTrue[1] / Math.max(1, nSeenTrue),
                sumSeenTrue[2] / Math.max(1, nSeenTrue), sumSeenTrue[3] / Math.max(1, nSeenTrue));
        if (log != null) log.close();
    }
}
