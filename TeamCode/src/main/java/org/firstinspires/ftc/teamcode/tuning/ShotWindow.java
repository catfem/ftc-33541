package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * THE ONE LEARNER of the robot. Learns the SCORING WINDOW (the flywheel speeds at which a pollen
 * goes in) from the gamepad 2 reports, and picks the burst's start speed that puts the most pollen
 * inside it. It learns ONLY when a report is submitted (learn()): nothing changes by itself.
 *
 * Why: with the supply at full speed, pollen 2-4 always come at FULL power and each one leaves
 * slower than the one before (~200-500 rpm, more on a weak battery). The only free choice is how
 * fast pollen 1 leaves. Measured 16 Dec 2026 (A speed): IN 4371-4714, HIGH 5014-5100, LOW
 * 4071-4286 - a ~600 rpm window, narrower than a 4-pollen burst on a weak battery. Chasing
 * pollen 4 then pushes pollen 1 out the top; this picks the best compromise instead.
 *
 * Every report adds observations (speed, IN / LOW / HIGH, pollen 1-4) per preset (A or Y: they
 * are different shots). The edges are the thresholds that best separate LOW|IN and IN|HIGH. The
 * burst shape (how far below pollen 1 each pollen leaves) is learned from the detected speeds of
 * each REPORTED burst with all 4 pollen seen. Saved in FIRST/settings/ (FILE_NAME).
 *
 * 19 Dec 2026 BUILD: the shot itself changed (the roller now pinches the pollen against the moving
 * front stack, so the same flywheel speed throws ~1100 rpm-worth faster), so the 16-18 Dec reports
 * say nothing about it. The window starts EMPTY in its own file (FILE_NAME); the old file
 * 33541_shooter_window.txt stays on the hub untouched. Until the first IN is reported every pollen
 * aims at the A / Y speed + its trim: set the A speed with gamepad 1 dpad up / down.
 *
 * PER-POLLEN SHIFT: the pollen do not all land alike at the same speed. 146 reports (16 Dec 2026):
 * pollen 3 went IN 5 of 5 at 4329-4371 rpm while pollen 4 went LOW 13 of 14 at 4329-4457 (pollen 4
 * has nothing pushing it from behind; the side video showed it leaving 10-15 deg flatter). With
 * ONE shared window those pollen-4 LOWs looked like "the window starts at 4420", the plan thought
 * pollen 4 at 4490 had a 76% chance (it had ~16%) and sacrificed pollen 1 for it (start 5341 ->
 * always pollen 1 HIGH, pollen 4 LOW). Now each pollen k is judged at  speed + shift[k]
 * (pollen 2 = reference, 0), all fitted together; a shift only moves away from 0 when the
 * reports of that pollen clearly say so.
 */
public class ShotWindow {

    public static final int LOW = -1, IN = 0, HIGH = 1;
    private static final int MAX_OBS = 120;             // per preset: recent ones only (~30 bursts)
    private static final double UNKNOWN_EDGE = 100;      // edge never seen: assume this past the INs

    private static final class Obs {
        final String tag;
        final int status;
        final double rpm;
        final int pos;                                   // pollen 0-3 in its burst, -1 = unknown
        Obs(String tag, int status, double rpm, int pos) {
            this.tag = tag; this.status = status; this.rpm = rpm; this.pos = pos;
        }
    }

    private final List<Obs> obs = new ArrayList<>();
    /** How far below pollen 1 each pollen leaves (rpm), learned per reported burst. */
    private final double[] offsets = {0, 430, 720, 940};
    /** Bursts the shape has learned from (a saved shape without a count counts as settled). */
    private int shapeN = 0;
    // Undo of the last learn(): how many observations it added, and the shape before it.
    private int lastAdded = 0, shapeNBefore = 0;
    private double[] offsetsBefore = null;

    /** One plan: start speed for pollen 1, each pollen's speed and chance to go in. */
    public static final class Plan {
        public final double start, lo, hi;
        /** Expected number of pollen IN (sum of the chances). */
        public final double expectedIn;
        public final double[] speeds = new double[4];
        public final double[] chance = new double[4];
        /** speeds[k] = each pollen's planned speed (speeds[0] = the start speed). */
        Plan(double[] speeds, double lo, double hi, ShotWindow w, String tag) {
            this.start = speeds[0]; this.lo = lo; this.hi = hi;
            double sum = 0;
            for (int k = 0; k < 4; k++) {
                this.speeds[k] = speeds[k];
                chance[k] = w.chanceIn(tag, speeds[k], k);
                sum += chance[k];
            }
            expectedIn = sum;
        }
    }

    // Fitted chance curves, per preset (recomputed only when the reports change).
    private String fitTag = null;
    private double fitLo, fitLoS, fitHi, fitHiS;
    /** Per-pollen shift (rpm added to a pollen's speed before judging it), pollen 2 = 0. */
    private final double[] fitShift = new double[4];
    private static final double SHIFT_PRIOR = 250;       // rpm: how far a shift may go on thin data
    private static final double SHIFT_MAX = 600;

    public ShotWindow() {
        // No seed on the 19 Dec build: the 16 Dec reports (seed()) were a different shot.
    }

    /** The reports of 16 Dec 2026 (preset A, 4900 rpm), so it works from the first burst. */
    private void seed() {
        obs.clear();
        double[] in = {4714, 4371, 4500}, high = {5100, 5100, 5014}, low = {4114, 4200, 4286, 4071};
        for (double r : low) obs.add(new Obs("A", LOW, r, -1));
        for (double r : in) obs.add(new Obs("A", IN, r, -1));
        for (double r : high) obs.add(new Obs("A", HIGH, r, -1));
    }

    // ================================================================ learning

    /**
     * Learns from ONE reported burst: status = IN / LOW / HIGH per pollen (Integer.MIN_VALUE = not
     * reported), exits = detected speed of pollen 1-4 (NaN = not seen). The reported pollen move
     * the window edges; the burst shape moves only if all 4 speeds were seen.
     */
    public void learn(String tag, int[] status, double[] exits) {
        lastAdded = 0;
        offsetsBefore = offsets.clone();
        shapeNBefore = shapeN;
        if (tag == null) return;
        for (int i = 0; i < status.length && i < exits.length; i++) {
            if (status[i] == Integer.MIN_VALUE || Double.isNaN(exits[i])) continue;
            obs.add(new Obs(tag, status[i], exits[i], i < 4 ? i : -1));
            lastAdded++;
        }
        if (lastAdded > 0) learnShape(exits);
        trim(tag);
        fitTag = null;
    }

    /** Undoes the last learn() (its observations and its burst-shape change). */
    public void undoLast() {
        for (int i = 0; i < lastAdded && !obs.isEmpty(); i++) obs.remove(obs.size() - 1);
        if (offsetsBefore != null) {
            System.arraycopy(offsetsBefore, 0, offsets, 0, offsets.length);
            shapeN = shapeNBefore;
        }
        lastAdded = 0;
        offsetsBefore = null;
        fitTag = null;
    }

    /** How much one burst moves the learned burst shape. */
    private static final double SHAPE_RATE = 0.1;

    /**
     * Learns the burst shape from one burst's detected speeds. Slowly: one burst's drops vary by
     * 100-200 rpm (battery, when each pollen arrives), and at 0.4 per burst the plan's start
     * jumped ~100 rpm burst to burst chasing that noise (17 Dec: 5123 -> 5028 right after a 4-IN
     * burst). At 0.1 it follows real trends (battery running down) over ~10 bursts.
     * Fresh start (no saved shape): the first bursts count fully (1, 1/2, 1/3 ...), then 0.1 -
     * the default shape was ~170 rpm off for the push wheel (17 Dec 2026).
     */
    private void learnShape(double[] exits) {
        int last = 3;
        for (int k = 0; k <= last; k++) if (k >= exits.length || Double.isNaN(exits[k])) return;
        double rate = Math.max(SHAPE_RATE, 1.0 / (shapeN + 1));
        shapeN++;
        for (int k = 1; k <= last; k++) {
            double d = exits[0] - exits[k];
            if (d < 0 || d > 2000) continue;
            offsets[k] = (1 - rate) * offsets[k] + rate * d;
        }
    }

    private void trim(String tag) {
        int n = 0;
        for (int i = obs.size() - 1; i >= 0; i--) {
            if (!obs.get(i).tag.equals(tag)) continue;
            if (++n > MAX_OBS) obs.remove(i);
        }
    }

    // ================================================================ window

    /** True when there is at least one IN for this preset. */
    public boolean known(String tag) {
        if (tag == null) return false;
        for (Obs o : obs) if (o.tag.equals(tag) && o.status == IN) return true;
        return false;
    }

    /** Lower edge (pollen 2 speed; pollen k: minus shift(k)): 50% chance of LOW (vs IN). */
    public double lo(String tag) { fit(tag); return fitLo; }

    /** Upper edge (pollen 2 speed; pollen k: minus shift(k)): 50% chance of HIGH (vs IN). */
    public double hi(String tag) { fit(tag); return fitHi; }

    /**
     * Chance that pollen `pos` (0-3; -1 = like pollen 2) leaving at this speed goes IN:
     *   P(not LOW) * P(not HIGH),  each a logistic curve fitted to the reports.
     * Near an edge the same speed was seen to land both ways (16 Dec: 5186 IN but 5100 HIGH,
     * 4329 IN but 4414 LOW), so a sharp edge would make the plan jump; chances average it out.
     */
    public double chanceIn(String tag, double rpm, int pos) {
        fit(tag);
        if (Double.isNaN(fitLo)) return 0;
        double v = rpm + shiftOf(pos);
        return sig((v - fitLo) / fitLoS) * sig((fitHi - v) / fitHiS);
    }

    /** rpm added to pollen k's speed before it is judged against the window (pollen 2 = 0). */
    public double shift(String tag, int k) { fit(tag); return shiftOf(k); }

    private double shiftOf(int pos) { return pos >= 0 && pos < 4 ? fitShift[pos] : 0; }

    private static double sig(double x) {
        if (x > 30) return 1;
        if (x < -30) return 0;
        return 1 / (1 + Math.exp(-x));
    }

    private void fit(String tag) {
        if (tag == null) return;
        if (tag.equals(fitTag)) return;
        fitTag = tag;
        java.util.Arrays.fill(fitShift, 0);
        // Edges and shifts together: edges for the shifts, shifts for the edges, a few rounds.
        for (int round = 0; round < 4; round++) {
            double[] lo = fitSide(tag, LOW), hi = fitSide(tag, HIGH);
            fitLo = lo[0]; fitLoS = lo[1];
            fitHi = hi[0]; fitHiS = hi[1];
            if (Double.isNaN(fitLo) || round == 3) break;
            for (int k = 0; k < 4; k++) if (k != 1) fitShift[k] = fitPollenShift(tag, k);
        }
    }

    /**
     * Most likely shift for pollen k given the edges, pulled toward 0 (a Normal prior of
     * SHIFT_PRIOR rpm) so a few reports can't move it far. 0 when this pollen has no reports.
     */
    private double fitPollenShift(String tag, int k) {
        List<Obs> mine = new ArrayList<>();
        for (Obs o : obs) if (o.tag.equals(tag) && o.pos == k) mine.add(o);
        if (mine.isEmpty()) return 0;
        double best = -Double.MAX_VALUE, bestS = 0;
        for (double s = -SHIFT_MAX; s <= SHIFT_MAX + 1e-6; s += 10) {
            double ll = -s * s / (2 * SHIFT_PRIOR * SHIFT_PRIOR);
            for (Obs o : mine) {
                double v = o.rpm + s;
                double p = o.status == LOW ? sig((fitLo - v) / fitLoS)
                         : o.status == HIGH ? sig((v - fitHi) / fitHiS)
                         : sig((v - fitLo) / fitLoS) * sig((fitHi - v) / fitHiS);
                ll += Math.log(Math.max(1e-9, p));
            }
            if (ll > best + 1e-9) { best = ll; bestS = s; }
        }
        return bestS;
    }

    private static final double[] SOFT = {40, 60, 90, 130, 180, 250};

    /**
     * Maximum-likelihood logistic edge between IN and LOW (side = LOW) or IN and HIGH, by grid
     * search: edge every 5 rpm, softness from SOFT (40 rpm floor = about one sensor step).
     * Returns {edge, softness}; edge NaN when there is no IN yet.
     */
    private double[] fitSide(String tag, int side) {
        List<Double> ins = new ArrayList<>(), out = new ArrayList<>();
        for (Obs o : obs) {
            if (!o.tag.equals(tag)) continue;
            double v = o.rpm + shiftOf(o.pos);
            if (o.status == IN) ins.add(v);
            else if (o.status == side) out.add(v);
        }
        if (ins.isEmpty()) return new double[]{Double.NaN, 60};
        double minIn = Double.MAX_VALUE, maxIn = -Double.MAX_VALUE;
        for (double v : ins) { minIn = Math.min(minIn, v); maxIn = Math.max(maxIn, v); }
        if (out.isEmpty()) return new double[]{side == LOW ? minIn - UNKNOWN_EDGE : maxIn + UNKNOWN_EDGE, 60};
        double lo = Math.min(minIn, Double.MAX_VALUE), hi = maxIn;
        for (double v : out) { lo = Math.min(lo, v); hi = Math.max(hi, v); }
        double bestLL = -Double.MAX_VALUE, bestE = (minIn + maxIn) / 2, bestS = 60;
        for (double s : SOFT) {
            for (double e = lo - 100; e <= hi + 100; e += 5) {
                double ll = 0;
                for (double v : ins) ll += Math.log(Math.max(1e-9, side == LOW ? sig((v - e) / s) : sig((e - v) / s)));
                for (double v : out) ll += Math.log(Math.max(1e-9, side == LOW ? sig((e - v) / s) : sig((v - e) / s)));
                if (ll > bestLL + 1e-9) { bestLL = ll; bestE = e; bestS = s; }
            }
        }
        // Separable data: every edge in the gap fits equally well at 40 -> take the gap middle.
        if (bestS == SOFT[0]) {
            double gapLo = side == LOW ? -Double.MAX_VALUE : maxIn, gapHi = side == LOW ? minIn : Double.MAX_VALUE;
            for (double v : out) {
                if (side == LOW) gapLo = Math.max(gapLo, v); else gapHi = Math.min(gapHi, v);
            }
            if (gapLo < gapHi) bestE = (gapLo + gapHi) / 2;
        }
        return new double[]{bestE, bestS};
    }

    /**
     * Start speed for pollen 1 with the MOST POLLEN EXPECTED IN (sum of each pollen's chance,
     * each with its own shift), up to what the motor can reach now (topRpm, battery).
     */
    public Plan plan(String tag, double topRpm) {
        if (!known(tag)) return null;
        double lo = lo(tag), hi = hi(tag);
        double max = Math.max(lo, topRpm - 30);
        double bestS = lo, best = -1;
        for (double s = lo - 200; s <= max + 1e-6; s += 5) {
            double sum = 0;
            for (int k = 0; k < 4; k++) sum += chanceIn(tag, s - offsets[k], k);
            if (sum > best + 1e-6) { best = sum; bestS = s; }
        }
        double[] sp = new double[4];
        for (int k = 0; k < 4; k++) sp[k] = bestS - offsets[k];
        return new Plan(sp, lo, hi, this, tag);
    }

    /**
     * PER-POLLEN plan (RobotConstants.BURST_PER_POLLEN): every pollen gets ITS OWN best speed, the
     * middle of the speeds where its chance to go IN (with its own shift) is highest, at most
     * maxStart for pollen 1 and maxRest for pollen 2-4 (what the flywheel can reach in time).
     */
    public Plan planPerPollen(String tag, double maxStart, double maxRest) {
        if (!known(tag)) return null;
        double[] sp = new double[4];
        for (int k = 0; k < 4; k++) sp[k] = bestSpeed(tag, k, k == 0 ? maxStart : maxRest);
        return new Plan(sp, lo(tag), hi(tag), this, tag);
    }

    /** Pollen k's best speed: the middle of the plateau of its highest chance IN, at most maxRpm. */
    public double bestSpeed(String tag, int k, double maxRpm) {
        double lo = lo(tag), hi = hi(tag), s = shiftOf(k);
        double from = lo - s - 300, to = Math.min(hi - s + 300, maxRpm);
        if (to < from) return to;
        double best = -1;
        for (double v = from; v <= to + 1e-6; v += 5) best = Math.max(best, chanceIn(tag, v, k));
        double a = Double.NaN, b = Double.NaN;
        for (double v = from; v <= to + 1e-6; v += 5) {
            if (chanceIn(tag, v, k) >= best - 0.005) {
                if (Double.isNaN(a)) a = v;
                b = v;
            }
        }
        return Double.isNaN(a) ? to : (a + b) / 2;
    }

    public double offset(int k) { return offsets[k]; }

    public int count(String tag) {
        int n = 0;
        for (Obs o : obs) if (o.tag.equals(tag)) n++;
        return n;
    }

    // ================================================================ file

    /** PC simulation only: start from this saved window file (null on the robot). */
    /** The 19 Dec build's own window file (the old one, 33541_shooter_window.txt, is not read). */
    public static final String FILE_NAME = "33541_shooter_window_dec19.txt";

    public static File simLoadFile = null;

    private static File file() {
        return AppUtil.getInstance().getSettingsFile(FILE_NAME);
    }

    public void load() {
        if (!ShooterGainStore.persist && simLoadFile == null) return;
        try {
            File f = simLoadFile != null ? simLoadFile : file();
            if (!f.exists()) return;                     // keep the seed
            List<Obs> read = new ArrayList<>();
            int offn = -1;
            boolean sawOff = false;
            for (String line : (simLoadFile != null ? readPlain(f) : ReadWriteFile.readFile(f)).split("\n")) {
                String[] p = line.trim().split("\\s+");
                try {
                    if ((p.length == 4 || p.length == 5) && p[0].equals("obs")) {
                        int st = p[2].equals("IN") ? IN : p[2].equals("LOW") ? LOW : p[2].equals("HIGH") ? HIGH : 99;
                        int pos = p.length == 5 ? Integer.parseInt(p[4]) : -1;   // old files: unknown
                        if (pos < -1 || pos > 3) pos = -1;
                        if (st != 99) read.add(new Obs(p[1], st, Double.parseDouble(p[3]), pos));
                    } else if (p.length == 5 && p[0].equals("off")) {
                        for (int k = 0; k < 4; k++) offsets[k] = Double.parseDouble(p[k + 1]);
                        sawOff = true;
                    } else if (p.length == 2 && p[0].equals("offn")) {
                        offn = Math.max(0, Integer.parseInt(p[1]));
                    }
                } catch (NumberFormatException ignored) {
                    // skip a broken line
                }
            }
            shapeN = offn >= 0 ? offn : sawOff ? 10 : 0;   // old file without "offn": settled
            if (!read.isEmpty()) {
                obs.clear();
                obs.addAll(read);
            }
            fitTag = null;
        } catch (RuntimeException ignored) {
            // corrupt file: keep the seed
        }
    }

    /** Plain java.io read (the PC simulation has no Android time library for ReadWriteFile). */
    private static String readPlain(File f) {
        StringBuilder sb = new StringBuilder();
        try (java.io.BufferedReader r = new java.io.BufferedReader(new java.io.FileReader(f))) {
            for (String line; (line = r.readLine()) != null; ) sb.append(line).append('\n');
        } catch (java.io.IOException e) {
            return "";
        }
        return sb.toString();
    }

    public void save() {
        if (!ShooterGainStore.persist) return;
        try {
            StringBuilder sb = new StringBuilder();
            sb.append(String.format(Locale.US, "offn %d\n", shapeN));
            sb.append(String.format(Locale.US, "off %.0f %.0f %.0f %.0f\n", offsets[0], offsets[1], offsets[2], offsets[3]));
            for (Obs o : obs) {
                sb.append(String.format(Locale.US, "obs %s %s %.0f %d\n", o.tag,
                        o.status == IN ? "IN" : o.status == LOW ? "LOW" : "HIGH", o.rpm, o.pos));
            }
            ReadWriteFile.writeFile(file(), sb.toString());
        } catch (RuntimeException ignored) {
            // can't save: keep going
        }
    }
}
