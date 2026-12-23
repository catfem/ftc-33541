package org.firstinspires.ftc.teamcode.calib;

import org.firstinspires.ftc.teamcode.control.FeedMotor;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * How far the supply must run up to each pollen (POLLEN_TRAVEL_S), from the shooter logs that are still on the robot: the last bursts with all
 * 4 pollen. Nothing moves. The files are read in a thread of their own.
 */
public final class SupplyTiming extends Part {

    /** So many of the last bursts, at most. */
    private static final int LAST = 40, MAX_FILES = 25;

    private final File dir;
    private Thread reader;
    private volatile double[] found;
    private volatile int bursts;
    private volatile boolean ready = false;

    /** Seconds at full speed up to pollen 1-4, or null: too few bursts. */
    double[] travel;

    public SupplyTiming(File dir) {
        super("Supply timing", "");
        this.dir = dir;
    }

    @Override protected boolean run(double t) {
        if (reader == null) {
            reader = new Thread(() -> {
                List<double[]> all = new ArrayList<>();
                try {
                    all = fromLogs(dir);
                } catch (RuntimeException ignored) { }
                bursts = all.size();
                found = all.size() < CAL_BURSTS ? null : middle(all);
                ready = true;
            }, "33541 supply timing");
            reader.setDaemon(true);
            reader.start();
        }
        show("reads the last bursts from the logs");
        if (!ready) return false;
        travel = found;
        if (travel == null) return done(say("only %d bursts of 4 in the logs on the robot (%d needed): stays as it is", bursts, CAL_BURSTS));
        return done(say("from the last %d bursts: %.0f / %.0f / %.0f / %.0f ms", bursts, 1000 * travel[0], 1000 * travel[1], 1000 * travel[2], 1000 * travel[3]));
    }

    static double[] middle(List<double[]> bursts) {
        double[] out = new double[4];
        for (int k = 0; k < 4; k++) {
            double[] v = new double[bursts.size()];
            for (int i = 0; i < v.length; i++) v[i] = bursts.get(i)[k];
            Arrays.sort(v);
            out[k] = (v[(v.length - 1) / 2] + v[v.length / 2]) / 2;
        }
        return out;
    }

    /** The newest logs first, until there are enough bursts. */
    static List<double[]> fromLogs(File dir) {
        List<double[]> out = new ArrayList<>();
        File[] files = dir.listFiles((d, n) -> n.startsWith("33541_shooter_") && n.endsWith(".csv"));
        if (files == null) return out;
        Arrays.sort(files, (a, b) -> b.getName().compareTo(a.getName()));       // the date is in the name
        for (int i = 0; i < Math.min(files.length, MAX_FILES) && out.size() < LAST; i++) {
            try (BufferedReader in = new BufferedReader(new FileReader(files[i]), 1 << 16)) {
                List<double[]> one = fromLog(in);
                out.addAll(one.subList(Math.max(0, one.size() - (LAST - out.size())), one.size()));
            } catch (IOException ignored) {
                // the next one
            }
        }
        return out;
    }

    /** One log: for every burst with all 4 pollen, what the line moved up to each. */
    static List<double[]> fromLog(BufferedReader in) throws IOException {
        List<double[]> out = new ArrayList<>();
        String line = in.readLine();
        if (line == null) return out;
        List<String> names = Arrays.asList(line.trim().split(","));
        int cT = names.indexOf("t"), cV = names.indexOf("volts"), cF = names.indexOf("feeding"), cH = names.indexOf("hits"), cS = names.indexOf("supply_power");
        if (cT < 0 || cV < 0 || cF < 0 || cH < 0 || cS < 0) return out;          // from before 22 Dec 2026
        FeedMotor motor = new FeedMotor();
        double[] whenT = new double[64], moved = new double[64], mine = null;
        double from = 0;
        int rows = 0, hits = 0;
        boolean good = false, was = false;
        while ((line = in.readLine()) != null) {
            String[] f = line.split(",");
            if (f.length <= cS) continue;
            double t, volts, supply;
            int n;
            try {
                t = Double.parseDouble(f[cT]);
                volts = Double.parseDouble(f[cV]);
                supply = Double.parseDouble(f[cS]);
                n = Integer.parseInt(f[cH].trim());
            } catch (NumberFormatException e) {
                continue;
            }
            motor.update(t, Math.max(0, Double.isNaN(supply) ? 0 : supply), volts);
            whenT[rows % 64] = t;
            moved[rows++ % 64] = motor.getMoved();
            boolean feeding = f[cF].trim().equals("1");
            if (feeding && !was) {
                from = motor.getMoved();
                hits = n;
                good = n == 0;
                mine = new double[4];
            }
            was = feeding;
            if (!feeding || mine == null) continue;
            if (n - hits > 1) good = false;                                      // two at once: not clear when
            while (hits < Math.min(n, 4)) {
                double at = at(t - POLLEN_SEEN_S, whenT, moved, rows);
                mine[hits++] = at - from;
                from = at;
                if (hits == 4 && good) out.add(mine);
            }
        }
        return out;
    }

    private static double at(double t, double[] whenT, double[] moved, int rows) {
        int i = rows - 1, last = Math.max(0, rows - 64);
        while (i > last && whenT[(i - 1) % 64] > t) i--;
        if (i == last) return moved[i % 64];
        double t0 = whenT[(i - 1) % 64], t1 = whenT[i % 64], m0 = moved[(i - 1) % 64], m1 = moved[i % 64];
        return t1 <= t0 ? m1 : m0 + (m1 - m0) * Math.min(1, (t - t0) / (t1 - t0));
    }
}
