package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.SimShotDatabase;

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
 *
 * SHORT SHARE (23 Dec 2026): the 28 reports of pollen 4 since the screws are LOW 9 times, just as often at 4414 as at 4329
 * rpm: more speed does not help those. "This share of pollen k falls short whatever its speed" explains the reports ~70
 * times better than "pollen k needs more speed", so both are fitted (short[k], shift[k]) and pollen 4 no longer waits for a
 * speed that brings nothing.
 *
 * FALLS BACK (25 Dec 2026): a LOW is not always too slow. A pollen a little too fast hits the top edge of the cell and in the
 * simulation (tools/physim/hive.cjs) more than half of those drop in front of it, which looks LOW. The reports since the new
 * grip say the same: from 45 in, above 4300 rpm, 6 LOW, 2 HIGH, 2 IN. So up to SHOT_FALLS_BACK_RPM over the high edge a LOW is
 * as likely as SHOT_FALLS_BACK says; before, every such LOW made the next burst faster still.
 */
public class ShotWindow {

    public static final int LOW = -1, IN = 0, HIGH = 1;
    private static final int MAX_OBS = 120;             // per preset: recent ones only (~30 bursts)
    private static final double PLAN_STEP = 10;          // rpm, planPerPollen
    private static final double START_AS_GOOD = 0.99;

    private static final class Obs {
        final String tag;
        final int status;
        final double rpm;
        final int pos;                                   // pollen 0-3 in its burst, -1 = unknown
        final double counts;                             // 1 = shot at the wall, as the robot shoots now (faded)
        Obs(String tag, int status, double rpm, int pos, double counts) {
            this.tag = tag; this.status = status; this.rpm = rpm; this.pos = pos; this.counts = counts;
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

    /** One plan: start speed for pollen 1, each pollen's speed and chance to go in. */
    public static final class Plan {
        public final double start, lo, hi;
        /** Expected number of pollen IN (sum of the chances). */
        public final double expectedIn;
        public final double[] speeds = new double[4];
        public final double[] chance = new double[4];
        /** Any speed from speeds[k] up to most[k] scores at least as well. */
        public final double[] most = new double[4];
        /** Pollen 1 may already start from this speed: it scores nearly as well (START_AS_GOOD) as at speeds[0]. */
        public final double least;
        /** speeds[k] = each pollen's planned speed (speeds[0] = the start speed). */
        Plan(double[] speeds, double lo, double hi, ShotWindow w, String tag, double narrower) {
            this.start = speeds[0]; this.lo = lo; this.hi = hi;
            double sum = 0;
            for (int k = 0; k < 4; k++) {
                this.speeds[k] = most[k] = speeds[k];
                chance[k] = w.chanceIn(tag, speeds[k], k, narrower);
                while (most[k] < hi && w.chanceIn(tag, most[k] + PLAN_STEP, k, narrower) >= chance[k]) most[k] += PLAN_STEP;
                sum += chance[k];
            }
            double v = speeds[0];
            while (v - PLAN_STEP > lo && w.chanceIn(tag, v - PLAN_STEP, 0, narrower) >= START_AS_GOOD * chance[0]) v -= PLAN_STEP;
            least = v;
            expectedIn = sum;
        }
    }

    // Fitted chance curves, per preset (recomputed only when the reports change).
    private String fitTag = null;
    private double fitLo, fitHi;
    /** Per-pollen shift (rpm added to a pollen's speed before judging it), pollen 2 = 0. */
    private final double[] fitShift = new double[4];
    private static final double SHIFT_PRIOR = 100;       // rpm: how far a shift may go on thin data
    /** Share of pollen k that falls short whatever its speed. */
    private final double[] fitShort = new double[4];
    private static final double[] SHORT = {0, 0.1, 0.2, 0.3, 0.4};
    private static final double SHORT_PRIOR = 0.15;      // on thin data a small share is the better guess (0.15-0.3 fit the real reports alike)

    public ShotWindow() {
        seed();
    }

    /** The same reports, burst shape and fit: a new report is learned and fitted on a copy, beside the drive loop. */
    ShotWindow copy() {
        ShotWindow w = new ShotWindow();
        w.obs.addAll(obs);
        System.arraycopy(offsets, 0, w.offsets, 0, offsets.length);
        w.shapeN = shapeN;
        w.fitTag = fitTag;
        w.fitLo = fitLo;
        w.fitHi = fitHi;
        w.fitFrom = fitFrom;
        System.arraycopy(fitShift, 0, w.fitShift, 0, 4);
        System.arraycopy(fitShort, 0, w.fitShort, 0, 4);
        System.arraycopy(over, 0, w.over, 0, 4);             // a new fit makes new ones
        System.arraycopy(past, 0, w.past, 0, 4);
        return w;
    }

    /** Does the slow part now (the first lo(), hi() or plan after a report does it otherwise). */
    void prepare(String tag) { fit(tag); }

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
        for (String t : SEED_19DEC.trim().split("\\s+")) base.add(read(t));
        System.arraycopy(SEED_19DEC_OFFSETS, 0, offsets, 0, 4);
        shapeN = 25;
        fitTag = null;
    }

    // ================================================================ learning

    /**
     * Learns from ONE reported burst: status = IN / LOW / HIGH per pollen (Integer.MIN_VALUE = not
     * reported), exits = detected speed of pollen 1-4 (NaN = not seen), counts = how much it says about
     * the wall (1 = shot there). The reported pollen move the window edges; the burst shape moves only if
     * all 4 speeds were seen.
     */
    public void learn(String tag, int[] status, double[] exits, double counts) {
        if (tag == null) return;
        boolean any = false;
        for (int i = 0; i < status.length && i < exits.length; i++) {
            if (status[i] == Integer.MIN_VALUE || Double.isNaN(exits[i])) continue;
            obs.add(new Obs(tag, status[i], exits[i], i < 4 ? i : -1, counts));
            any = true;
        }
        if (any) learnShape(exits);
        trim(tag);
        fitTag = null;
    }

    /**
     * Did the shot itself change before this burst (a new grip layer, tightened screws)? The chance of that: how much better
     * the burst fits a window that has moved by some speed (CHANGE_RPM) than the one learned so far.
     */
    double changed(String tag, int[] status, double[] exits, double narrower) {
        if (!known(tag)) return 0;
        double moved = 0, total = 0, same = 0;
        for (int d = -8; d <= 8; d++) {
            double likely = 1, prior = Math.exp(-d * d / 8.0);   // two steps = CHANGE_RPM
            for (int k = 0; k < status.length && k < exits.length; k++)
                if (status[k] != Integer.MIN_VALUE && !Double.isNaN(exits[k])) likely *= chance(tag, status[k], exits[k] - d * CHANGE_RPM / 2, k, narrower);
            moved += prior * likely;
            total += prior;
            if (d == 0) same = likely;
        }
        double odds = CHANGE_CHANCE * moved / total / Math.max(1e-12, same);
        return odds / (1 + odds);
    }

    /** The reports so far were shot like today's only by this share: they count that much less from now on. */
    void fade(String tag, double share) {
        for (int i = 0; i < obs.size(); i++) {
            Obs o = obs.get(i);
            if (o.tag.equals(tag)) obs.set(i, new Obs(o.tag, o.status, o.rpm, o.pos, o.counts * share));
        }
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
    public double chanceIn(String tag, double rpm, int pos) { return chanceIn(tag, rpm, pos, 0); }

    /** The same where the window's edges are this much (rpm) farther in than at the wall (DistanceSpeed.narrower). */
    private double chanceIn(String tag, double rpm, int pos, double narrower) {
        fit(tag);
        if (Double.isNaN(fitLo)) return 0;
        int k = pos >= 0 && pos < 4 ? pos : 1;
        return (1 - fitShort[k]) * seen(at(over[k], rpm - narrower) * (1 - at(past[k], rpm + narrower)), STRAY_IN);
    }

    /** Chance that a pollen leaving at this speed is reported LOW / IN / HIGH, with the window's edges this much farther in. */
    public double chance(String tag, int status, double rpm, int pos, double narrower) {
        if (status == IN) return chanceIn(tag, rpm, pos, narrower);
        fit(tag);
        if (Double.isNaN(fitLo)) return 1;                   // no window yet: says nothing
        int k = pos >= 0 && pos < 4 ? pos : 1;
        double fast = at(past[k], rpm + narrower), back = SHOT_FALLS_BACK * (fast - at(past[k], rpm + narrower - SHOT_FALLS_BACK_RPM));
        return status == LOW ? (1 - fitShort[k]) * seen(1 - at(over[k], rpm - narrower) + back, STRAY_OUT) + fitShort[k]
                : (1 - fitShort[k]) * seen(fast - back, STRAY_OUT);
    }

    /** What the reports see of a chance: SHOT_STRAY of the pollen land anywhere, this share of those the same way. */
    private static double seen(double p, double stray) { return (1 - SHOT_STRAY) * p + SHOT_STRAY * stray; }
    private static final double STRAY_IN = 0.3, STRAY_OUT = 0.35;

    /** rpm added to pollen k's speed before it is judged against the window (pollen 2 = 0). */
    public double shift(String tag, int k) { fit(tag); return shiftOf(k); }

    private double shiftOf(int pos) { return pos >= 0 && pos < 4 ? fitShift[pos] : 0; }

    private static double sig(double x) { return 1 / (1 + Math.exp(-x)); }

    /** Share of pollen k that falls short whatever its speed. */
    public double shortShare(String tag, int k) { fit(tag); return fitShort[k]; }

    /** Chance that pollen k at speed fitFrom + i x U is over the low edge / past the high edge, averaged over the fits. */
    private final double[][] over = new double[4][], past = new double[4][];
    private static final int U = 10;                     // rpm: step of the fit's tables
    private int fitFrom = 0;
    private static final int[] SOFT = {30, 45, 60, 85, 120};

    private double at(double[] t, double rpm) {
        double x = Math.max(0, Math.min(t.length - 1.001, (rpm - fitFrom) / U));
        int i = (int) x;
        return t[i] + (x - i) * (t[i + 1] - t[i]);
    }

    /**
     * The window from the reports: not the one that fits best (two dozen reports more or less move its edges by 100 rpm), but
     * the average of all that could be true, each as likely as it makes the reports (Bayes). A window has a low edge, a width
     * (about the hive's: SimShotDatabase.WALL_WINDOW_RPM), a softness (how much the pollen scatter), and per pollen a shift
     * (Normal, SHIFT_PRIOR) and a short share. So where the reports leave an edge open, the chance falls off gently there.
     */
    private void fit(String tag) {
        if (tag == null || tag.equals(fitTag)) return;
        fitTag = tag;
        fitLo = fitHi = Double.NaN;
        java.util.Arrays.fill(fitShift, 0);
        java.util.Arrays.fill(fitShort, 0);
        int minIn = Integer.MAX_VALUE, maxIn = 0;
        List<List<double[]>> mine = new ArrayList<>();   // per pollen {speed in U, status, how much those count}
        for (int k = 0; k < 4; k++) mine.add(new ArrayList<>());
        for (Obs o : all()) {
            if (!o.tag.equals(tag)) continue;
            int v = (int) Math.round(o.rpm / U);
            List<double[]> of = mine.get(o.pos >= 0 && o.pos < 4 ? o.pos : 1);
            double[] same = null;
            for (double[] x : of) if (x[0] == v && x[1] == o.status) same = x;
            if (same == null) of.add(new double[]{v, o.status, o.counts}); else same[2] += o.counts;
            if (o.status == IN) { minIn = Math.min(minIn, v); maxIn = Math.max(maxIn, v); }
        }
        if (maxIn == 0) return;

        int width = (int) Math.round(SimShotDatabase.WALL_WINDOW_RPM / U), widthStep = (int) Math.max(1, Math.round(0.8 * SHOT_WIDTH_SURE_RPM / U));
        int falls = (int) Math.round(SHOT_FALLS_BACK_RPM / U);
        int shiftStep = 3, shifts = (int) (2.5 * SHIFT_PRIOR / U / shiftStep);
        int first = minIn - width - 3 * widthStep, last = maxIn + 3 * widthStep;
        int from = first - shifts * shiftStep, n = last + width + 3 * widthStep + shifts * shiftStep - from + 1;
        double[][][] low = new double[4][SOFT.length][n], high = new double[4][SOFT.length][n];
        double[][] step = new double[SOFT.length][2001];
        double sum = 0, lo = 0, hi = 0;
        for (int s = 0; s < SOFT.length; s++) {
            for (int i = 0; i < 2001; i++) step[s][i] = sig((i - 1000) * U / (double) SOFT[s]);
            for (int dw = -3; dw <= 3; dw++) {
                // How likely this window makes pollen k's reports (over all short shares), with the low edge at e for it: a
                // shift only moves that edge, so every value is needed for many windows.
                int wide = width + dw * widthStep;
                double[][] likely = new double[4][n], shorts = new double[4][n];
                for (int k = 0; k < 4; k++) for (int e = first - shifts * shiftStep; e <= last + shifts * shiftStep; e++) for (double q : SHORT) {
                    double p = -q / SHORT_PRIOR;
                    for (double[] o : mine.get(k)) {
                        double in = step[s][clip((int) o[0] - e)], out = step[s][clip((int) o[0] - e - wide)];
                        double back = SHOT_FALLS_BACK * (out - step[s][clip((int) o[0] - e - wide - falls)]);
                        p += o[2] * Math.log(2 * ((1 - q) * (o[1] == LOW ? seen(1 - in + back, STRAY_OUT) : o[1] == HIGH ? seen(out - back, STRAY_OUT)
                                : seen(in * (1 - out), STRAY_IN)) + (o[1] == LOW ? q : 0)));
                    }
                    p = Math.exp(p);
                    likely[k][e - from] += p;
                    shorts[k][e - from] += p * q;
                }
                double off = dw * widthStep * U / SHOT_WIDTH_SURE_RPM, prior = Math.exp(-off * off / 2);
                for (int l = first; l <= last; l += 2) {
                    double w = prior;
                    double[] mass = new double[4];
                    for (int k = 0; k < 4; k++) {
                        for (int j = k == 1 ? 0 : -shifts; j <= (k == 1 ? 0 : shifts); j++) mass[k] += far(j * shiftStep) * likely[k][l - j * shiftStep - from];
                        w *= mass[k];
                    }
                    if (!(w > 0)) continue;
                    sum += w;
                    lo += w * l;
                    hi += w * (l + wide);
                    for (int k = 0; k < 4; k++) for (int j = k == 1 ? 0 : -shifts; j <= (k == 1 ? 0 : shifts); j++) {
                        int e = l - j * shiftStep - from;
                        double p = w / mass[k] * far(j * shiftStep);
                        fitShort[k] += p * shorts[k][e];
                        p *= likely[k][e];
                        fitShift[k] += p * j * shiftStep * U;
                        low[k][s][e] += p;
                        high[k][s][e + wide] += p;
                    }
                }
            }
        }
        fitLo = lo / sum * U;
        fitHi = hi / sum * U;
        fitFrom = from * U;
        for (int k = 0; k < 4; k++) {
            fitShort[k] /= sum;
            fitShift[k] /= sum;
            over[k] = new double[n];
            past[k] = new double[n];
            for (int s = 0; s < SOFT.length; s++) for (int e = 0; e < n; e++) {
                double a = low[k][s][e] / sum, b = high[k][s][e] / sum;
                if (a + b > 1e-9) for (int i = 0; i < n; i++) {
                    double p = step[s][clip(i - e)];
                    over[k][i] += a * p;
                    past[k][i] += b * p;
                }
            }
        }
    }

    /** Prior of a shift (in U): pollen 2, the reference, has none. */
    private static double far(int shift) { double z = shift * U / SHIFT_PRIOR; return Math.exp(-z * z / 2); }

    private static int clip(int i) { return Math.max(0, Math.min(2000, i + 1000)); }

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
        return new Plan(sp, lo, hi, this, tag, 0);
    }

    /**
     * PER-POLLEN plan (RobotConstants.BURST_PER_POLLEN): every pollen gets ITS OWN speed, at most maxStart for pollen 1
     * and maxRest for pollen 2-4 (what the flywheel can reach in time).
     *
     * All 4 in, and soon (team, 23 Dec 2026: "not only 4/4 in, keep shooting time lowest possible"). Between two pollen the
     * flywheel must win back what the last one took (POLLEN_TAKES_RPM), plus how much faster the next one has to leave. So
     * pollen 1 leaves near the top of its window and the later ones lower in theirs. Of all plans that give up at most
     * BURST_GIVE_UP of the best chance that all 4 go in, this is the fastest.
     * @param topRpm    the flywheel's speed at full power now      @param tau  its time constant (s)
     * @param feedTop   the same while the supply starts and pulls the battery down, for feedS seconds before each touch: the
     *                  flywheel gains next to nothing then, or even loses speed, so it must be there before
     * @param narrower  the window's edges are this much (rpm) farther in than at the wall (from the side the hive looks narrower)
     */
    public Plan planPerPollen(String tag, double maxStart, double maxRest, double topRpm, double tau,
                              double feedTop, double feedS, double narrower) {
        return planPerPollen(tag, maxStart, maxRest, topRpm, tau, feedTop, feedS, narrower, BURST_GIVE_UP, null);
    }

    /**
     * ... giving up this share of the best chance (a weak battery: less, BurstController.giveUp).
     * now = the plan so far (null: none). Often two plans are nearly as good, and the smallest change of the battery made it jump between them,
     * 30 rpm on pollen 1, while the flywheel waited at its speed. So it stays until another one is clearly better: it gives up a fifth more than it may (KEEP_SHARE), or takes KEEP_S (s) longer.
     */
    public Plan planPerPollen(String tag, double maxStart, double maxRest, double topRpm, double tau,
                              double feedTop, double feedS, double narrower, double giveUp, Plan now) {
        if (!known(tag)) return null;
        double[] sp = new double[4];
        if (giveUp <= 0) {
            for (int k = 0; k < 4; k++) sp[k] = bestSpeed(tag, k, k == 0 ? maxStart : maxRest);
            return new Plan(sp, lo(tag), hi(tag), this, tag, narrower);
        }
        int n = (int) ((hi(tag) - lo(tag) + 200) / PLAN_STEP) + 1;
        double[][] speed = new double[4][n], ln = new double[4][n];
        // from pollen k-1 at speed j to pollen k at speed i: tau x (start[k-1][j] - end[k][i]) s, never less than 0
        double[][] start = new double[4][n], end = new double[4][n];
        double lost = Math.exp(feedS / tau) - 1;
        for (int k = 0; k < 4; k++) {
            double max = Math.min(k == 0 ? maxStart : maxRest, topRpm - 50), low = Math.min(lo(tag) - shiftOf(k) - 100, max);
            for (int i = 0; i < n; i++) {
                speed[k][i] = Math.min(low + i * PLAN_STEP, max);
                ln[k][i] = Math.log(Math.max(1e-9, chanceIn(tag, speed[k][i], k, narrower)));
                if (k == 0) continue;
                // the supply may start when the flywheel is here; full power from a to b takes tau x ln((top - a) / (top - b))
                double there = speed[k][i] + (speed[k][i] - feedTop) * lost;
                end[k][i] = Math.log(Math.max(20, topRpm - there));
            }
            for (int i = 0; i < n; i++) start[k][i] = Math.log(topRpm - speed[k][i] + POLLEN_TAKES_RPM);
        }
        // More weight on the time = faster and less sure: the most weight that still keeps enough of the chance.
        int[] best = path(ln, start, end, tau * SURE);
        double enough = chance(ln, best) + Math.log(1 - giveUp), a = SURE, b = HURRY;
        for (int t = 0; t < 8; t++) {
            double weight = t == 0 ? b : Math.sqrt(a * b);
            int[] p = path(ln, start, end, tau * weight);
            if (chance(ln, p) >= enough) { best = p; a = weight; } else b = weight;
        }
        for (int k = 0; k < 4; k++) sp[k] = speed[k][best[k]];
        if (now != null) {
            double same = 0;
            boolean may = true;
            for (int k = 0; k < 4; k++) {
                may &= now.speeds[k] <= Math.min(k == 0 ? maxStart : maxRest, topRpm - 50);
                same += Math.log(Math.max(1e-9, chanceIn(tag, now.speeds[k], k, narrower)));
            }
            if (may && same >= enough - KEEP_SHARE * giveUp && seconds(now.speeds, topRpm, tau, feedTop, lost) <= seconds(sp, topRpm, tau, feedTop, lost) + KEEP_S)
                sp = now.speeds;
        }
        return new Plan(sp, lo(tag), hi(tag), this, tag, narrower);
    }
    /** What a second counts against ln(chance): next to nothing, and more than any plan is worth. */
    private static final double SURE = 0.01, HURRY = 10;
    private static final double KEEP_SHARE = 0.2, KEEP_S = 0.02;

    /** The time (s) the flywheel needs between the pollen of a burst with these speeds, as planPerPollen counts it. */
    private static double seconds(double[] v, double topRpm, double tau, double feedTop, double lost) {
        double s = 0;
        for (int k = 1; k < 4; k++)
            s += Math.max(0, Math.log(topRpm - v[k - 1] + POLLEN_TAKES_RPM) - Math.log(Math.max(20, topRpm - v[k] - (v[k] - feedTop) * lost)));
        return tau * s;
    }

    /** ln(chance that all 4 go in) with these speeds. */
    private static double chance(double[][] ln, int[] path) {
        return ln[0][path[0]] + ln[1][path[1]] + ln[2][path[2]] + ln[3][path[3]];
    }

    /**
     * The 4 speeds with the highest  ln(chance that all 4 go in) - weight x seconds. A faster pollen k-1 leaves less to win back: from
     * speed j = free on there is no wait at all. So one pass each way finds the best j for every i (this runs in the drive loop).
     */
    private static int[] path(double[][] ln, double[][] start, double[][] end, double weight) {
        int n = ln[0].length;
        int[][] from = new int[4][n];
        int[] waits = new int[n], none = new int[n];         // the best j up to here if it waits, from here on if it doesn't
        double[] score = ln[0];
        for (int k = 1; k < 4; k++) {
            double[] s = start[k - 1], next = new double[n];
            for (int j = 1; j < n; j++) waits[j] = score[j] - weight * s[j] > score[waits[j - 1]] - weight * s[waits[j - 1]] ? j : waits[j - 1];
            none[n - 1] = n - 1;
            for (int j = n - 2; j >= 0; j--) none[j] = score[j] >= score[none[j + 1]] ? j : none[j + 1];
            for (int i = 0, free = 0; i < n; i++) {
                while (free < n && s[free] > end[k][i]) free++;
                double best = -Double.MAX_VALUE;
                if (free > 0) {
                    int j = from[k][i] = waits[free - 1];
                    best = score[j] - weight * (s[j] - end[k][i]);
                }
                if (free < n && score[none[free]] > best) best = score[from[k][i] = none[free]];
                next[i] = best + ln[k][i];
            }
            score = next;
        }
        int[] path = new int[4];
        for (int j = 1; j < n; j++) if (score[j] > score[path[3]]) path[3] = j;
        for (int k = 3; k > 0; k--) path[k - 1] = from[k][path[k]];
        return path;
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

    /** The speeds of the last n reported pollen. */
    double[] newest(int n) {
        double[] v = new double[n];
        for (int i = 0; i < n; i++) v[i] = obs.get(obs.size() - n + i).rpm;
        return v;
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
            if (!f.exists()) { start(); return; }        // no own reports yet
            List<Obs> read = new ArrayList<>();
            int offn = -1;
            boolean sawOff = false;
            for (String line : (simLoadFile != null ? readPlain(f) : ReadWriteFile.readFile(f)).split("\n")) {
                String[] p = line.trim().split("\\s+");
                try {
                    if (p.length >= 4 && p.length <= 6 && p[0].equals("obs")) {
                        int st = p[2].equals("IN") ? IN : p[2].equals("LOW") ? LOW : p[2].equals("HIGH") ? HIGH : 99;
                        int pos = p.length >= 5 ? Integer.parseInt(p[4]) : -1;   // old files: unknown
                        double counts = p.length == 6 ? Double.parseDouble(p[5]) : 1;
                        if (pos < -1 || pos > 3) pos = -1;
                        if (st != 99) read.add(new Obs(p[1], st, Double.parseDouble(p[3]), pos, counts >= 0 && counts <= 1 ? counts : 1));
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

    /**
     * The wall's window of 25 Dec 2026, 08:00: the team's last 30 reported bursts from there (24 and 25 Dec), "4324I0*0.71" = pollen 1, 4324 rpm,
     * IN, and how much it still counts. Learned again from the logs in the order they were reported, because the robot had them wrong: its
     * camera error was 2.5 in off (LL_LEARN_SHARE), so every burst looked that much nearer to the hive than it was shot, and it forgot too fast
     * (CHANGE_CHANCE). The build START_BUILD starts from these like from its own reports: new ones push them out, a changed shot fades them.
     */
    static final String START_REPORTS = ""
            + "4374H0*0.45 4208H1*0.45 4381I2*0.45 4390I3*0.45 4324I0*0.45 4247I1*0.45 4414I2*0.45 4173L3*0.45 4328I0*0.45 4318I1*0.45 "
            + "4129I2*0.45 4397L3*0.45 4268H0*0.45 4287I1*0.45 4306I2*0.45 4283L3*0.45 4237I0*0.45 4226L1*0.45 4247L2*0.45 4017I3*0.45 "
            + "4257H0*0.45 4258I1*0.45 4263I2*0.45 4243H3*0.45 4234I0*0.38 4322L1*0.38 4326L2*0.38 4404L3*0.38 4248I0*0.46 4269I1*0.46 "
            + "4340L2*0.46 4371I3*0.46 4266I0*0.48 4340L1*0.48 4318H2*0.48 4369H3*0.48 4169L0*0.49 4248L1*0.49 4185H2*0.49 4216H3*0.49 "
            + "4150I0*0.49 4219I1*0.49 4185I2*0.49 4170I3*0.49 4248I0*0.55 4262I1*0.55 4262I2*0.55 4259I3*0.55 4254I0*0.59 4297L1*0.59 "
            + "4261I2*0.59 4260L3*0.59 4286L0*0.60 4318I1*0.60 4295I2*0.60 4324H3*0.60 4260I0*0.60 4317I1*0.60 4298I2*0.60 4345I3*0.60 "
            + "4319I0*0.40 4316I1*0.40 4310I2*0.40 4339L3*0.40 4278I0*0.49 4264I1*0.49 4276I2*0.49 4214I3*0.49 4281I0*0.54 4310I1*0.54 "
            + "4291I2*0.54 4147L3*0.54 4298I0*0.63 4282I1*0.63 4269I2*0.63 4320I3*0.63 4302I0*0.44 4323L1*0.44 4266I2*0.44 4262I3*0.44 "
            + "4261L0*0.74 4283I1*0.74 4275L2*0.74 4284L3*0.74 4283I0*0.81 4322I1*0.81 4291L2*0.81 4302I3*0.81 4313I0*0.75 4324I1*0.75 "
            + "4310I2*0.75 4298I3*0.75 4290H0*0.53 4307I1*0.53 4310I2*0.53 4320L3*0.53 4305I0*0.63 4308I1*0.63 4284I2*0.63 4288I3*0.63 "
            + "4282I0*0.88 4292I1*0.88 4292I2*0.88 4296L3*0.88 4278I0*0.57 4284L1*0.57 4284I2*0.57 4268L3*0.57 4280I0*0.61 4303I1*0.61 "
            + "4298I2*0.61 4301L3*0.61 4302I0*0.59 4305L1*0.59 4289I2*0.59 4307I3*0.59 4216I0*0.90 4248L1*0.90 4093I2*0.90 4107L3*0.90 ";
    static final String START_BUILD = "dec25b";

    /** This build has no file yet: the corrected reports are its first ones. */
    void start() {
        if (!START_BUILD.equals(RobotConstants.SHOT_WINDOW_BUILD)) return;
        obs.clear();
        for (String t : START_REPORTS.trim().split("\\s+")) obs.add(read(t));
        fitTag = null;
    }

    /** "4618I0*0.71": a pollen 1 that went in at 4618 rpm, and counts 0.71 (without a number: all of it). */
    private static Obs read(String t) {
        if (t.indexOf('*') < 0) t += "*1";
        int n = t.indexOf('*');
        char s = t.charAt(n - 2);
        return new Obs("A", s == 'I' ? IN : s == 'L' ? LOW : HIGH, Double.parseDouble(t.substring(0, n - 2)), t.charAt(n - 1) - '0', Double.parseDouble(t.substring(n + 1)));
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
                sb.append(String.format(Locale.US, "obs %s %s %.0f %d %.3f\n", o.tag,
                        o.status == IN ? "IN" : o.status == LOW ? "LOW" : "HIGH", o.rpm, o.pos, o.counts));
            }
            ReadWriteFile.writeFile(file(), sb.toString());
        } catch (RuntimeException ignored) {
            // can't save: keep going
        }
    }
}
