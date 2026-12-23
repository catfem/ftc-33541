package org.firstinspires.ftc.teamcode.tuning;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.control.FlywheelModel;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Calibrates the shooter from a {@link ShooterLog} CSV (normally the latest one). This and the
 * gamepad 2 reports are the only ways the robot's settings change.
 *
 * 1. Flywheel model: batch least squares over every clean stretch of the log (no pollen
 *    touching), fitting  dw/dt = A*u*(V/12) - B*w/1000 - C  with the CAD values as a weak
 *    prior, so a short log can't produce nonsense.
 * 2. Bursts: time from supply start to pollen 1, gap between pollen, RPM each pollen takes,
 *    and each pollen's average exit speed vs the target.
 * apply() writes the model and the burst gap into RobotConstants and saves them.
 */
public class ShooterCalibrator {

    public static class Result {
        public boolean modelOk;
        public double a, b, c;
        public int windows;
        public double rmsResidual;
        public double tau, freeRpm, friction;
        public int bursts, balls;
        public double firstHit = Double.NaN, gap = Double.NaN, drop = Double.NaN;
        public final double[] exitVsTarget = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
        public final int[] exitCount = new int[4];
        public final List<String> lines = new ArrayList<>();
        public String error;
    }

    private static final double NOISE = 800;     // rpm/s, same as FlywheelModel

    public static Result calibrate(File csv) {
        Result r = new Result();
        List<double[]> rows = new ArrayList<>();
        // columns: t,stage,power,volts,rpm,target,feeding,burst,hits,exit,aim,dist
        try (BufferedReader in = new BufferedReader(new FileReader(csv))) {
            String line = in.readLine();
            if (line == null || !line.startsWith("t,")) {
                r.error = "not a shooter log";
                return r;
            }
            while ((line = in.readLine()) != null) {
                String[] f = line.split(",");
                if (f.length < 12) continue;
                try {
                    rows.add(new double[]{
                            Double.parseDouble(f[0]), Double.parseDouble(f[2]), Double.parseDouble(f[3]),
                            Double.parseDouble(f[4]), Double.parseDouble(f[5]), Double.parseDouble(f[6]),
                            Double.parseDouble(f[7]), Double.parseDouble(f[8]), Double.parseDouble(f[9]),
                            Double.parseDouble(f[11])});
                } catch (NumberFormatException ignored) {
                    // broken line (e.g. power cut while writing)
                }
            }
        } catch (IOException e) {
            r.error = "can't read " + csv.getName();
            return r;
        }
        if (rows.size() < 50) {
            r.error = "log too short (" + rows.size() + " lines)";
            return r;
        }
        fitModel(rows, r);
        burstStats(rows, r);
        describe(r, csv);
        return r;
    }

    // indexes into a row
    private static final int T = 0, P = 1, V = 2, W = 3, TGT = 4, FEED = 5, BURST = 6, HITS = 7, EXIT = 8, DIST = 9;

    // ================================================================ 1. model

    private static void fitModel(List<double[]> rows, Result r) {
        // Prior from the CAD (same as FlywheelModel.resetToPrior()).
        double tau0 = FlywheelModel.priorTau(), free0 = FlywheelModel.priorFreeRpm();
        double b0 = 1000.0 / tau0, a0 = free0 / tau0 / 0.98, c0 = 0.02 * a0;
        double[] prior = {a0, b0, c0};
        double[] sig = {0.4 * a0, 0.6 * b0, 0.05 * a0};

        double[][] m = new double[3][3];
        double[] v = new double[3];
        for (int i = 0; i < 3; i++) {
            m[i][i] = 1 / (sig[i] * sig[i]);
            v[i] = prior[i] / (sig[i] * sig[i]);
        }

        List<double[]> all = new ArrayList<>();   // {phi0, phi1, phi2, y, avgRpm}
        double start = -1, startW = 0, sumUV = 0, sumW = 0, span = 0;
        for (int k = 0; k + 1 < rows.size(); k++) {
            double[] a = rows.get(k), nx = rows.get(k + 1);
            double dt = nx[T] - a[T];
            boolean clean = a[TGT] > 0 && a[P] >= 0.05 && a[DIST] == 0 && nx[DIST] == 0
                    && a[FEED] == 0 && nx[FEED] == 0
                    && a[V] > 7 && dt > 0 && dt < 0.1;
            if (!clean) {
                start = -1;
                continue;
            }
            if (start < 0) {
                start = a[T]; startW = a[W]; sumUV = 0; sumW = 0; span = 0;
            }
            sumUV += a[P] * a[V] / NOMINAL_VOLTAGE * dt;
            sumW += a[W] * dt;
            span += dt;
            if (span >= 0.08) {
                double y = (nx[W] - startW) / span;
                all.add(new double[]{sumUV / span, -(sumW / span) / 1000.0, -1.0, y, sumW / span});
                start = nx[T]; startW = nx[W]; sumUV = 0; sumW = 0; span = 0;
            }
        }
        // Pass 1 on windows that aren't slowing down hard, then keep only DRIVING windows (the
        // hub coasts instead of braking when the power is below the steady power - different
        // physics, it made friction negative).
        List<double[]> samples = new ArrayList<>();
        for (double[] s : all) if (s[3] > -300) samples.add(s);
        double[] th0 = solveWith(m, v, samples, null);
        if (th0 != null) {
            samples = new ArrayList<>();
            for (double[] s : all) {
                double steady = (th0[0] * s[0] - th0[2]) / (th0[1] / 1000.0);
                if (steady >= s[4] - 150) samples.add(s);
            }
        }
        // Robust: fit, drop the worst 5% (bumps, a missed pollen), fit again.
        double[] th = solveWith(m, v, samples, null);
        if (th != null && samples.size() > 40) {
            List<Double> res = new ArrayList<>();
            for (double[] s : samples) res.add(Math.abs(s[3] - dot(s, th)));
            List<Double> sorted = new ArrayList<>(res);
            Collections.sort(sorted);
            double cut = sorted.get((int) (sorted.size() * 0.95));
            boolean[] keep = new boolean[samples.size()];
            for (int i = 0; i < keep.length; i++) keep[i] = res.get(i) <= cut;
            th = solveWith(m, v, samples, keep);
        }
        r.windows = samples.size();
        if (th == null || samples.size() < 30) {
            r.modelOk = false;
            return;
        }
        double ss = 0;
        for (double[] s : samples) ss += Math.pow(s[3] - dot(s, th), 2);
        r.rmsResidual = Math.sqrt(ss / samples.size());
        r.a = th[0]; r.b = th[1]; r.c = th[2];
        r.tau = 1000.0 / r.b;
        r.freeRpm = (r.a - r.c) * 1000.0 / r.b;
        r.friction = r.c / r.a;
        r.modelOk = FlywheelModel.valid(r.a, r.b, r.c);
    }

    private static double[] solveWith(double[][] m0, double[] v0, List<double[]> samples, boolean[] keep) {
        double[][] m = new double[3][3];
        double[] v = v0.clone();
        for (int i = 0; i < 3; i++) m[i] = m0[i].clone();
        double w = 1 / (NOISE * NOISE);
        for (int s = 0; s < samples.size(); s++) {
            if (keep != null && !keep[s]) continue;
            double[] x = samples.get(s);
            for (int i = 0; i < 3; i++) {
                v[i] += x[i] * x[3] * w;
                for (int j = 0; j < 3; j++) m[i][j] += x[i] * x[j] * w;
            }
        }
        return solve3(m, v);
    }

    private static double dot(double[] s, double[] th) {
        return s[0] * th[0] + s[1] * th[1] + s[2] * th[2];
    }

    /** Gaussian elimination with partial pivoting. */
    private static double[] solve3(double[][] a, double[] b) {
        int n = 3;
        double[][] m = new double[n][n + 1];
        for (int i = 0; i < n; i++) {
            System.arraycopy(a[i], 0, m[i], 0, n);
            m[i][n] = b[i];
        }
        for (int col = 0; col < n; col++) {
            int piv = col;
            for (int r = col + 1; r < n; r++) if (Math.abs(m[r][col]) > Math.abs(m[piv][col])) piv = r;
            double[] tmp = m[col]; m[col] = m[piv]; m[piv] = tmp;
            if (Math.abs(m[col][col]) < 1e-30) return null;
            for (int r = 0; r < n; r++) {
                if (r == col) continue;
                double f = m[r][col] / m[col][col];
                for (int c = col; c <= n; c++) m[r][c] -= f * m[col][c];
            }
        }
        return new double[]{m[0][n] / m[0][0], m[1][n] / m[1][1], m[2][n] / m[2][2]};
    }

    // ================================================================ 2. bursts

    /**
     * Finds the pollen again with {@link PollenDetector} and the model just fitted, instead of
     * trusting the hits written in the log (older code counted wrong ones).
     */
    private static void burstStats(List<double[]> rows, Result r) {
        FlywheelModel model = r.modelOk ? new FlywheelModel(r.a, r.b, r.c) : new FlywheelModel();
        PollenDetector det = new PollenDetector();
        List<Double> firsts = new ArrayList<>(), gaps = new ArrayList<>(), drops = new ArrayList<>();
        double[] sum = new double[4];
        boolean wasFeeding = false, active = false;
        int hits = 0;
        double feedStart = -1, lastHitT = -1, lastFeed = -100, lastDrop = Double.NaN;
        for (double[] a : rows) {
            boolean feeding = a[FEED] == 1;
            if (feeding) lastFeed = a[T];
            if (a[TGT] <= 0) {
                det.reset();
                active = false;
                wasFeeding = false;
                continue;
            }
            if (feeding && !wasFeeding && !active) {
                active = true;
                r.bursts++;
                hits = 0;
                feedStart = a[T];
                lastHitT = -1;
            }
            wasFeeding = feeding;
            int n = det.update(a[T], a[W], a[P], a[V], model, a[T] - lastFeed < SHOT_FEED_WINDOW);
            if (det.getLastDrop() != lastDrop && !Double.isNaN(det.getLastDrop())) {
                lastDrop = det.getLastDrop();
                drops.add(lastDrop);
            }
            if (active && n > 0) {
                if (hits == 0) firsts.add(a[T] - feedStart);
                else gaps.add(a[T] - lastHitT);
                lastHitT = a[T];
                if (hits < 4) {
                    sum[hits] += det.getLastImpactRpm() - a[TGT];
                    r.exitCount[hits]++;
                }
                hits++;
                r.balls++;
            }
            if (active && (hits >= BALLS_PER_BURST || (!feeding && a[T] - lastFeed > SHOT_FEED_WINDOW))) {
                active = false;
            }
        }
        for (int i = 0; i < 4; i++) if (r.exitCount[i] > 0) r.exitVsTarget[i] = sum[i] / r.exitCount[i];
        r.firstHit = median(firsts);
        r.gap = median(gaps);
        r.drop = median(drops);
    }

    private static double median(List<Double> v) {
        if (v.isEmpty()) return Double.NaN;
        List<Double> s = new ArrayList<>(v);
        Collections.sort(s);
        int n = s.size();
        return n % 2 == 1 ? s.get(n / 2) : (s.get(n / 2 - 1) + s.get(n / 2)) / 2;
    }

    // ================================================================ report / apply

    private static void describe(Result r, File csv) {
        r.lines.add("Log: " + csv.getName());
        if (r.modelOk) {
            r.lines.add(String.format(Locale.US, "Model: tau %.3fs  free %.0f rpm  friction %.3f  (%d windows, fit +-%.0f rpm/s)",
                    r.tau, r.freeRpm, r.friction, r.windows, r.rmsResidual));
            double kf = r.b / 1000 / r.a, ks = r.c / r.a;
            double kp = Math.max(MODEL_KP_MIN, Math.min(MODEL_KP_MAX, (r.tau / SHOOTER_RESPONSE_TAU - 1) / (r.a * r.tau)));
            r.lines.add(String.format(Locale.US, "Gains: kF %.7f  kS %.3f  kP %.6f", kf, ks, kp));
        } else {
            r.lines.add(r.windows < 30 ? "Model: NOT calibrated (" + r.windows + " clean windows - run the STEP test)"
                    : String.format(Locale.US, "Model: fit rejected (tau %.2fs free %.0f friction %.3f) - kept the old one",
                            r.tau, r.freeRpm, r.friction));
        }
        r.lines.add(String.format(Locale.US, "Bursts %d, pollen %d: first hit %.2fs, gap %.2fs, pollen takes %.0f rpm",
                r.bursts, r.balls, r.firstHit, r.gap, r.drop));
        StringBuilder sb = new StringBuilder("Exit vs target:");
        for (int i = 0; i < 4; i++) {
            sb.append(Double.isNaN(r.exitVsTarget[i]) ? String.format(Locale.US, "  %d: --", i + 1)
                    : String.format(Locale.US, "  %d:%+.0f", i + 1, r.exitVsTarget[i]));
        }
        r.lines.add(sb.toString());
    }

    /** Puts the calibration into RobotConstants and saves it. Returns what was applied. */
    public static String apply(Result r) {
        StringBuilder done = new StringBuilder();
        if (r.modelOk) {
            RobotConstants.MODEL_A = r.a;
            RobotConstants.MODEL_B = r.b;
            RobotConstants.MODEL_C = r.c;
            new FlywheelModel().applyGains();   // the saved fixed gains (model control OFF) follow
            AutoAdjust.shared().calibrated();   // what it learned about the old model is in the new one
            done.append("model");
        }
        if (!Double.isNaN(r.gap) && r.gap > 0.03 && r.gap < 1) {
            RobotConstants.BURST_GAP_S = r.gap;
            done.append(done.length() > 0 ? ", " : "").append("gap");
        }
        if (done.length() == 0) return "Nothing calibrated";
        return ShooterGainStore.save() ? "Calibrated + saved: " + done : "Calibrated (SAVE FAILED): " + done;
    }
}
