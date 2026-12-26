package org.firstinspires.ftc.teamcode.subsystems;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * COUNTS HOW OFTEN THE HIVES TIP, AND WORKS OUT HOW MANY OF OUR BALLS GO IN (team, 26 Dec 2026: "count the hive tips and show the hit rate").
 *
 * The camera's tags say which cell of a hive is up (HiveTags.getUp). Seen up on the other side than before = it has tipped. That is only
 * seen once the robot looks at the hive from the other side, so a tip is counted late: usually when the robot comes with the next balls.
 *
 * THE HIT RATE: a cell tips with TIP_BALLS in it (team). If N balls were shot from one tip to the next, 7 went in before the last few, or it would
 * have tipped with an earlier burst. How likely that is for every hit rate, over all these tips, gives the most likely one and how sure it is.
 * (7 / N alone reads ~8 % too low: the tip comes in the middle of a burst, and what follows can't count. Simulated: right on average from 40 to 90 %;
 * the tips in the logs of 24 to 26 Dec: 64 +- 2 %.) The first tip has no N: nobody knows what was in the cell before.
 *
 * It is an estimate. It can't see: balls of the other robot, or a hive tipped by hand (fewer than 7 balls since the last tip: counted as a tip, but not
 * for the rate), and two tips between two looks (more than MOST_BALLS: not for the rate). Nothing learns from it: only gamepad 2's reports teach.
 *
 * No hardware in here.
 */
public final class HiveTips {

    /** So many balls in the raised cell tip it (team: "7ball tip the hive"). */
    static final int TIP_BALLS = 7;
    private static final int MOST_BALLS = 30;
    /** The other cell must be seen up in so many pictures, over so long (s), without one that says something else: on its way over it passes both heights. */
    private static final int SURE_PICTURES = 3;
    private static final double SURE_S = 0.25;
    /** Auto's count goes on in the TeleOp that starts within this time (s). */
    private static final double KEEP_S = 60;

    private static final class Hive {
        int up = 0, tips = 0;
        int other = 0, pictures = 0;                         // seen up on the other side: since when, how often
        double since = 0;
        boolean from = false;                                // it has tipped before, with so many balls shot then
        int shot = 0;
        final List<int[]> rounds = new ArrayList<>();        // from tip to tip: {balls shot, those of the last burst}
    }

    private final Hive red = new Hive(), blue = new Hive();
    private int picture = 0, shot = 0, lastBurst = 0;
    private double[] rate = null;
    private Hive rateOf = null;
    private int rateTips = -1;

    /** Every round since the robot was switched on, for the screen before START, and how the last run ended. */
    private static final List<int[]> ALL = new ArrayList<>();
    private static String lastRun = "";
    private static HiveTips kept = null;
    private static long keptAt = 0;

    /** For the TeleOp right after Auto: the same count goes on. Else a new one. */
    public static synchronized HiveTips goOn(boolean afterAuto, long nowNs) {
        HiveTips t = kept, now = new HiveTips();
        kept = null;
        if (t == null || !afterAuto || (nowNs - keptAt) * 1e-9 > KEEP_S) return now;
        t.red.shot -= t.shot;                                // the balls are counted from 0 again
        t.blue.shot -= t.shot;
        t.shot = t.lastBurst = t.picture = 0;
        t.red.other = t.blue.other = 0;
        return t;
    }

    /** The run is over: for the screen before the next one, and Auto's for the TeleOp after it. */
    public void keep(boolean isBlue, long nowNs) {
        synchronized (HiveTips.class) {
            kept = this;
            keptAt = nowNs;
            if (of(isBlue).tips > 0) lastRun = of(isBlue).tips + (of(isBlue).tips == 1 ? " tip" : " tips") + rateText(rate(of(isBlue).rounds));
        }
    }

    /**
     * Once per loop.
     * @param t         s, going on
     * @param picture   number of the newest picture with hive tags (Localizer.getPictures): each one counts once
     * @param redUp     which cell of the red hive is up in it (HiveTags.getUp), 0 = it doesn't show it     @param blueUp  the same for blue
     * @param shot      balls shot in this run    @param lastBurst  how many of them in the last burst
     */
    public void update(double t, int picture, int redUp, int blueUp, int shot, int lastBurst) {
        this.shot = shot;
        this.lastBurst = lastBurst;
        if (picture == this.picture) return;
        this.picture = picture;
        look(red, t, redUp);
        look(blue, t, blueUp);
    }

    private void look(Hive h, double t, int up) {
        if (up == 0) return;
        if (up == h.up) {
            h.other = 0;
            return;
        }
        if (h.other != up) {
            h.other = up;
            h.pictures = 0;
            h.since = t;
        }
        if (++h.pictures < SURE_PICTURES || t - h.since < SURE_S) return;
        h.other = 0;
        if (h.up != 0) {
            int n = shot - h.shot;
            if (h.from && n >= TIP_BALLS && n <= MOST_BALLS) {
                int[] round = {n, Math.max(1, Math.min(n, lastBurst))};
                h.rounds.add(round);
                synchronized (HiveTips.class) { ALL.add(round); }
            }
            h.tips++;
            h.from = true;
            h.shot = shot;
        }
        h.up = up;
    }

    private Hive of(boolean isBlue) { return isBlue ? blue : red; }

    /** The cell of this hive that is up, as last seen: 1 = at the audience, -1 = away from it, 0 = not seen yet. */
    public int getUp(boolean isBlue) { return of(isBlue).up; }
    /** How often this hive was seen to tip. */
    public int getTips(boolean isBlue) { return of(isBlue).tips; }

    /** Share of our balls that go in, and how sure that is: {0 to 1, +- 0 to 1}, null = it hasn't tipped twice yet. */
    public double[] getRate(boolean isBlue) {
        Hive h = of(isBlue);
        if (rateOf != h || rateTips != h.tips) {             // only worked out again after a tip
            rateOf = h;
            rateTips = h.tips;
            rate = rate(h.rounds);
        }
        return rate;
    }

    /** The mean of every hit rate from 20 to 100 %, each weighed with how likely these rounds are with it. */
    static double[] rate(List<int[]> rounds) {
        if (rounds.isEmpty()) return null;
        double[] w = new double[81];
        double best = Double.NEGATIVE_INFINITY, sum = 0, mean = 0, wide = 0;
        for (int i = 0; i < w.length; i++) {
            for (int[] r : rounds) w[i] += Math.log(Math.max(1e-12, enough(r[0], 0.2 + 0.01 * i) - enough(r[0] - r[1], 0.2 + 0.01 * i)));
            best = Math.max(best, w[i]);
        }
        for (int i = 0; i < w.length; i++) {
            w[i] = Math.exp(w[i] - best);
            sum += w[i];
            mean += w[i] * (0.2 + 0.01 * i);
        }
        mean /= sum;
        for (int i = 0; i < w.length; i++) wide += w[i] / sum * (0.2 + 0.01 * i - mean) * (0.2 + 0.01 * i - mean);
        return new double[]{mean, Math.sqrt(wide)};
    }

    /** Chance that of n balls at least TIP_BALLS go in. */
    private static double enough(int n, double p) {
        if (n < TIP_BALLS) return 0;
        if (p >= 1) return 1;
        double one = Math.pow(1 - p, n), less = 0;           // exactly k of them
        for (int k = 0; k < TIP_BALLS; k++) {
            less += one;
            one *= (n - k) / (k + 1.0) * p / (1 - p);
        }
        return 1 - less;
    }

    private static String rateText(double[] r) {
        return r == null ? "" : String.format(Locale.US, ", about %.0f %% go in (+-%.0f)", 100 * r[0], 100 * r[1]);
    }

    /** For the Driver Station. */
    public String describe(boolean isBlue) {
        Hive h = of(isBlue);
        String up = h.up == 0 ? "not seen yet" : (h.up > 0 ? "audience" : "far") + " cell UP";
        return up + " | " + h.tips + (h.tips == 1 ? " tip" : " tips") + (getRate(isBlue) != null ? rateText(getRate(isBlue))
                : h.tips == 0 ? "" : ", hit rate: after the next tip");
    }

    /** Before START: the last run, and all since the robot was switched on. "" = no tip yet. */
    public static synchronized String describeBefore() {
        double[] all = rate(ALL);
        return lastRun.isEmpty() ? "" : "Last run: " + lastRun + (all == null ? "" : String.format(Locale.US, " | all runs since power-on: %.0f %% (+-%.0f)", 100 * all[0], 100 * all[1]));
    }

    /** Tests. */
    static synchronized void forget() {
        ALL.clear();
        lastRun = "";
        kept = null;
    }
}
