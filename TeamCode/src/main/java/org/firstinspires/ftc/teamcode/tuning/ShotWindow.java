package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.RobotConstants;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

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
 * each REPORTED burst with all 4 pollen seen. Saved in FIRST/settings/ (fileName()).
 *
 * 19 Dec 2026 BUILD: its own file (fileName()); the old file 33541_shooter_window.txt stays on the
 * hub but is not read. The window is ALWAYS fitted on the 26 reported bursts this build shot on
 * 19 Dec (SEED_19DEC, preset A: window ~4280-4600 rpm true speed) PLUS the team's own reports
 * since (fileName(), the last MAX_OBS pollen). It learns only when a report is submitted.
 * RobotConstants.SHOT_WINDOW_BUILD other than "dec19": a fresh window and file, no seed.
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
    private static final double PLAN_STEP = 10;          // rpm, planPerPollen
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

    /** The team's own reports since this build's file was started: saved, trimmed, undoable. */
    private final List<Obs> obs = new ArrayList<>();
    /**
     * The analyzed reports (SEED_19DEC): ALWAYS part of the fit, never saved, trimmed or undone,
     * so new reports add to them instead of pushing them out (team request, 19 Dec 2026: "not wipe
     * out, but combined with the analyzed report"). Nothing is learned without a report.
     */
    private final List<Obs> base = new ArrayList<>();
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
        seed();
    }

    /**
     * The 19 Dec 2026 reports of THIS build (26 bursts, 19 Dec 01:47-02:04 laptop time, the 18 Dec
     * nonstop burst, 12.1-13.3 V): 80 pollen, "speed + I/L/H + pollen 0-3", oldest first. Pollen 1
     * went HIGH 21 of 26 at 4629-5057 (read), pollen 4 LOW 15 of 18 at 3986-4329 (never IN).
     * The speeds are TRUE speeds: what the robot read minus how far its reading (a 50 ms average)
     * ran ahead of the falling flywheel in that burst, 11 / 67 / 139 / 118 rpm for pollen 1-4
     * (simulator). Per-pollen control shoots from a steady flywheel, where the reading is about
     * the true speed. Fit (tools/physim/PhySim2.java): window 4278-4598, 27% landing at random.
     * Always in the fit, together with the team's own reports (saved in fileName()), while
     * RobotConstants.SHOT_WINDOW_BUILD is "dec19".
     */
    static final String SEED_19DEC = ""
            + "4618I0 4219I1 4018H2 3868H3 4618I0 4304I1 4104I2 3868H3 4660I0 4304I1 4104H2 3953H3 "
            + "4660H0 4262H1 4061L2 3953L3 4618H0 4304L1 4018L2 3911L3 4618H0 4219L1 4018L2 3868L3 "
            + "4618H0 4262I1 4147L2 3953L3 4703H0 4390I1 4061L2 3953L3 4703H0 4746H0 4433I1 4190I2 "
            + "3911L3 4618I0 4304I1 4018L2 3868L3 4618H0 4262L1 4018L2 3868L3 4660H0 4703H0 4660H0 "
            + "4660H0 4262L1 4061L2 3868L3 4703I0 4304I1 3932I2 3868L3 5003H0 5046H0 4776L1 4404L2 "
            + "4125L3 5046H0 5003H0 4690L1 4447L2 4211L3 4960H0 4960H0 4647I1 4361I2 4125L3 4918H0 "
            + "4918H0 4604I1 4404I2 4168L3 4875H0 4562H1 4361L2 4082L3 ";
    /** The burst shape of the same bursts (25 with all 4 seen, as read): pollen k this far below pollen 1. */
    static final double[] SEED_19DEC_OFFSETS = {0, 290, 468, 674};

    private void seed() {
        base.clear();
        if (!SEED_BUILD.equals(RobotConstants.SHOT_WINDOW_BUILD)) {
            // Another build (the shot itself changed): a fresh window from its own reports only.
            shapeN = 0;
            fitTag = null;
            return;
        }
        for (String t : SEED_19DEC.trim().split("\\s+")) {
            int n = t.length();
            char s = t.charAt(n - 2);
            base.add(new Obs("A", s == 'I' ? IN : s == 'L' ? LOW : HIGH, Double.parseDouble(t.substring(0, n - 2)),
                    t.charAt(n - 1) - '0'));
        }
        System.arraycopy(SEED_19DEC_OFFSETS, 0, offsets, 0, 4);
        shapeN = 25;
        fitTag = null;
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
        for (Obs o : all()) if (o.tag.equals(tag) && o.status == IN) return true;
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
        for (Obs o : all()) if (o.tag.equals(tag) && o.pos == k) mine.add(o);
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
        for (Obs o : all()) {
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
     * PER-POLLEN plan (RobotConstants.BURST_PER_POLLEN): every pollen gets ITS OWN speed, at most maxStart for pollen 1
     * and maxRest for pollen 2-4 (what the flywheel can reach in time).
     *
     * All 4 in, and soon (team, 23 Dec 2026: "not only 4/4 in, keep shooting time lowest possible"). Between two pollen the
     * flywheel must win back what the last one took (POLLEN_TAKES_RPM), plus how much faster the next one has to leave. So
     * pollen 1 leaves near the top of its window and the later ones lower in theirs. The best 4 speeds together have the
     * highest   ln(chance that all 4 go in) - BURST_TIME_WEIGHT x seconds.
     * @param topRpm  the flywheel's speed at full power now      @param tau  its time constant (s)
     */
    public Plan planPerPollen(String tag, double maxStart, double maxRest, double topRpm, double tau) {
        if (!known(tag)) return null;
        double[] sp = new double[4];
        if (BURST_TIME_WEIGHT <= 0) {
            for (int k = 0; k < 4; k++) sp[k] = bestSpeed(tag, k, k == 0 ? maxStart : maxRest);
            return new Plan(sp, lo(tag), hi(tag), this, tag);
        }
        int n = (int) ((hi(tag) - lo(tag) + 200) / PLAN_STEP) + 1;
        double[][] speed = new double[4][n], score = new double[4][n];
        int[][] from = new int[4][n];
        double[] start = new double[n];
        for (int k = 0; k < 4; k++) {
            double max = Math.min(k == 0 ? maxStart : maxRest, topRpm - 50), low = Math.min(lo(tag) - shiftOf(k) - 100, max);
            for (int i = 0; i < n; i++) {
                speed[k][i] = Math.min(low + i * PLAN_STEP, max);
                double ln = Math.log(Math.max(1e-9, chanceIn(tag, speed[k][i], k)));
                if (k == 0) { score[0][i] = ln; continue; }
                // full power from speed a to b takes tau x ln((top - a) / (top - b))
                double end = Math.log(topRpm - speed[k][i]);
                double best = -Double.MAX_VALUE;
                for (int j = 0; j < n; j++) {
                    double s = score[k - 1][j] - BURST_TIME_WEIGHT * Math.max(BURST_LEAST_GAP_S, tau * (start[j] - end));
                    if (s > best) { best = s; from[k][i] = j; }
                }
                score[k][i] = best + ln;
            }
            for (int i = 0; i < n; i++) start[i] = Math.log(topRpm - speed[k][i] + POLLEN_TAKES_RPM);
        }
        int i = 0;
        for (int j = 1; j < n; j++) if (score[3][j] > score[3][i]) i = j;
        for (int k = 3; k >= 0; k--) {
            sp[k] = speed[k][i];
            i = from[k][i];
        }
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

    /** Reported pollen the window uses for this preset: the analyzed base + the team's own. */
    public int count(String tag) {
        int n = 0;
        for (Obs o : all()) if (o.tag.equals(tag)) n++;
        return n;
    }

    /** The team's own reported pollen since this build's file started (without the base). */
    public int ownCount(String tag) {
        int n = 0;
        for (Obs o : obs) if (o.tag.equals(tag)) n++;
        return n;
    }

    private List<Obs> all() {
        List<Obs> a = new ArrayList<>(base);
        a.addAll(obs);
        return a;
    }

    // ================================================================ file

    /** The build SEED_19DEC was shot on: only this build's window starts from it. */
    static final String SEED_BUILD = "dec19";

    /**
     * Each build's own window file: 33541_shooter_window_<RobotConstants.SHOT_WINDOW_BUILD>.txt
     * (19 Dec build: 33541_shooter_window_dec19.txt; the old 33541_shooter_window.txt is not read).
     */
    public static String fileName() {
        return "33541_shooter_window_" + RobotConstants.SHOT_WINDOW_BUILD + ".txt";
    }

    /** PC simulation only: start from this saved window file (null on the robot). */
    public static File simLoadFile = null;

    private static File file() {
        return AppUtil.getInstance().getSettingsFile(fileName());
    }

    public void load() {
        if (!ShooterGainStore.persist && simLoadFile == null) return;
        try {
            File f = simLoadFile != null ? simLoadFile : file();
            if (!f.exists()) return;                     // no own reports yet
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
            // corrupt file: the base stays, no own reports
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
