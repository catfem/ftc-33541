package org.firstinspires.ftc.teamcode.control;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Properties;

/**
 * Team 33541 shot-rating tuner. After each burst the driver rates every ball (short, in, long,
 * or didn't come out). From those ratings, and from what the robot measured during the burst,
 * it suggests small changes to the shooter and supply PIDs, the feed and the shooter target.
 * Each change says why. Plain Java (no FTC classes), so the simulator (tools/shooter-sim) can
 * test it too.
 *
 * From the ratings (one rule per burst, in this order):
 *  - A ball didn't come out        -> the supply goes full speed sooner (it drags the last ball).
 *  - All in                        -> start feed a little faster, to shoot quicker, but never
 *                                     back up to a speed that made later balls fall short.
 *  - Later balls shorter / longer  -> start feed slower / faster: the flywheel needs more time
 *                                     to refill between balls / has time to spare. Slower also
 *                                     starts the kick (full shooter power) sooner.
 *  - Short and long mixed          -> the flywheel speed swings: gentler shooter P and I.
 *  - Mostly short / mostly long    -> shooter target RPM up / down 2-3%.
 *  - One later ball short          -> start feed a little slower.
 * From the measurements (every burst):
 *  - Supply slow to reach its speed (not at full power)  -> supply P up.
 *  - Supply runs below / above its target                -> supply F (and I) up / F down.
 *  - Supply speed swings                                 -> supply P and I down.
 *  - Flywheel overshoots its target                      -> shooter I down, kick ends sooner.
 *  - Flywheel holds its speed with more / less power than
 *    F gives (steady stretch before RT, 8% or more off)   -> shooter F up / down (at most x1.3).
 */
public class ShotTuner {

    public static final int UNRATED = 0, SHORT = 1, IN = 2, LONG = 3, NOT_OUT = 4;
    public static final String[] GRADE_NAMES = {"?", "SHORT", "IN", "LONG", "NOT OUT"};

    /** File, in the robot's log folder, that keeps the gains between runs. */
    public static final String GAINS_FILE_NAME = "33541_shooter_gains.properties";

    public static final String SHOOTER_P = "Shooter P", SHOOTER_I = "Shooter I", SHOOTER_F = "Shooter F",
            SUPPLY_P = "Supply P", SUPPLY_I = "Supply I", SUPPLY_F = "Supply F",
            FEED_LOW = "Start feed RPM (<=3000)", FEED_HIGH = "Start feed RPM (4000+)",
            FINISH = "Full speed after (revs)", KICK_START = "Kick start",
            KICK_END = "Kick end", TARGET = "Shooter target RPM";

    /** One suggested change. */
    public static class Change {
        public final String name;
        public final double before;
        public double after;
        public String why;

        Change(String name, double before, double after, String why) {
            this.name = name;
            this.before = before;
            this.after = after;
            this.why = why;
        }

        @Override
        public String toString() {
            return String.format(Locale.US, "%s %s -> %s: %s", name, num(before), num(after), why);
        }
    }

    // ---- Step sizes ----
    /** Start feed after a burst where every ball went in (shoots quicker each time). */
    public double pushStep = 1.04;
    /** Pushes stay this far below a start feed that made later balls fall short. */
    public double ceilingMargin = 0.97;
    public double fullSpeedStepRevs = 0.4;
    public double targetStep = 0.02;
    /** Set false to stop speeding the feed up after all-in bursts. */
    public boolean pushWhenAllIn = true;

    // ---- State (saved with the gains) ----
    /** Start feed speeds that made later balls fall short; NaN = none yet. */
    public double ceilingLow = Double.NaN, ceilingHigh = Double.NaN;
    public int ratedBursts = 0;

    /** Hints from the last suggest() that are not gain changes (for example "fire after READY"). */
    public final List<String> notes = new ArrayList<String>();

    private final ShooterFeedController.Gains defaults = ShooterFeedController.Gains.tuned();
    private final List<List<Change>> history = new ArrayList<List<Change>>();
    private final List<double[]> ceilingHistory = new ArrayList<double[]>();

    // =====================================================================================
    // Suggest / apply / undo
    // =====================================================================================

    /**
     * Changes suggested by one rated burst.
     *
     * @param grades    one per ball in the order they were fed (UNRATED ones are ignored)
     * @param burst     what the robot measured (analyze() already called), or null
     * @param c         the controller now running (its gains are not changed here)
     * @param targetRpm shooter target the burst was shot at
     */
    public List<Change> suggest(int[] grades, Burst burst, ShooterFeedController c, double targetRpm) {
        notes.clear();
        Map<String, Change> out = new LinkedHashMap<String, Change>();
        pending = out;
        proposedCeilLow = proposedCeilHigh = Double.NaN;

        // ---- Ratings ----
        double[] s = new double[grades.length];
        int n = 0, notOut = 0, nShort = 0, nLong = 0, nIn = 0;
        for (int g : grades) {
            if (g == NOT_OUT) notOut++;
            else if (g == SHORT) { s[n++] = -1; nShort++; }
            else if (g == IN) { s[n++] = 0; nIn++; }
            else if (g == LONG) { s[n++] = 1; nLong++; }
        }
        double level = 0;
        for (int i = 0; i < n; i++) level += s[i] / n;
        // Trend: straight-line fit through the ratings, last ball minus first ball
        // (negative = later balls shorter).
        double trend = 0;
        if (n >= 2) {
            double mi = (n - 1) / 2.0, sxy = 0, sxx = 0;
            for (int i = 0; i < n; i++) { sxy += (i - mi) * (s[i] - level); sxx += (i - mi) * (i - mi); }
            trend = sxy / sxx * (n - 1);
        }
        boolean firedEarly = burst != null && burst.shooterStartError < -0.03;

        if (notOut > 0) {
            set(out, c, targetRpm, FINISH, get(c, targetRpm, FINISH) - fullSpeedStepRevs,
                    notOut + (notOut == 1 ? " ball" : " balls") + " didn't come out: the supply goes"
                            + " full speed sooner to drag the last ball up");
        }
        if (n >= 1) {
            String feed = feedName(c, targetRpm);
            double feedNow = c.feedRpmFor(targetRpm);
            if (nIn == n && notOut == 0) {
                if (pushWhenAllIn && n >= 2) {
                    double ceiling = ceiling(feed);
                    double next = feedNow * pushStep;
                    if (!Double.isNaN(ceiling)) next = Math.min(next, ceiling * ceilingMargin);
                    if (next > feedNow * 1.005) {
                        scaleFeed(out, c, targetRpm, next / feedNow,
                                "all in: feed a little faster to shoot quicker");
                    } else {
                        notes.add("All in, and the feed is already just under the speed where balls"
                                + " started falling short.");
                    }
                }
            } else if (n >= 2 && Math.abs(trend) >= 0.5
                    && !(nShort > 0 && nLong > 0 && Math.abs(trend) < 1)
                    && !(trend < 0 && nShort == 0 && level >= 0.5)
                    && !(trend > 0 && nLong == 0 && level <= -0.5)) {
                // (Short and long mixed with only a weak trend is a swinging flywheel, early balls
                // long and the rest in mostly a too-high target, early balls short and the rest
                // in a too-low one: those go to the rules below.)
                if (trend < 0) {
                    double factor = trend <= -1.2 ? 0.85 : trend <= -0.7 ? 0.90 : 0.95;
                    // Only a feed that made balls fall short limits later speed-ups.
                    if (nShort > 0) setCeiling(feed, feedNow);
                    scaleFeed(out, c, targetRpm, factor, "later balls short: the flywheel loses speed"
                            + " through the burst, so the feed slows to give it time to refill");
                    set(out, c, targetRpm, KICK_START, get(c, targetRpm, KICK_START) - 0.01,
                            "full shooter power starts sooner after each ball");
                } else if (firedEarly) {
                    notes.add("Ball 1 left while the flywheel was still below target: fire after READY.");
                } else {
                    double factor = trend >= 1.2 ? 1.10 : 1.06;
                    double ceiling = ceiling(feed);
                    double next = feedNow * factor;
                    if (!Double.isNaN(ceiling)) next = Math.min(next, ceiling * ceilingMargin);
                    if (next > feedNow * 1.005) {
                        scaleFeed(out, c, targetRpm, next / feedNow, "later balls long: the flywheel"
                                + " refills with time to spare, so the feed speeds up");
                    }
                }
            } else if (nShort > 0 && nLong > 0) {
                set(out, c, targetRpm, SHOOTER_P, get(c, targetRpm, SHOOTER_P) * 0.90,
                        "short and long mixed: the flywheel speed swings, so the shooter PID gets gentler");
                set(out, c, targetRpm, SHOOTER_I, get(c, targetRpm, SHOOTER_I) * 0.85,
                        "short and long mixed: less integral windup");
            } else if (Math.abs(level) >= 0.5) {
                double step = targetStep * (Math.abs(level) >= 1 ? 1.5 : 1.0);
                double next = Math.round(targetRpm * (1 - Math.signum(level) * step) / 10.0) * 10.0;
                set(out, c, targetRpm, TARGET, next, level < 0
                        ? "balls short: more shooter speed" : "balls long: less shooter speed");
            } else if (nShort > 0 && s[0] >= 0) {
                // One later ball short, the rest in: the feed is just a little too fast.
                setCeiling(feed, feedNow);
                scaleFeed(out, c, targetRpm, 0.95, "a later ball short: the feed slows a little");
            }
        }
        if (firedEarly && notes.isEmpty()) {
            notes.add(String.format(Locale.US, "Fired with the flywheel %.0f%% below target: wait for READY.",
                    -burst.shooterStartError * 100));
        }

        // ---- Measurements ----
        if (burst != null) {
            if (!Double.isNaN(burst.shooterHoldF)) {
                // F off by more than 8%: the integral holds the speed instead, and it is slow
                // to give that back after each ball. Move F most of the way (at most x1.3).
                double f = get(c, targetRpm, SHOOTER_F), ratio = burst.shooterHoldF / f;
                if (f > 0 && (ratio < 0.92 || ratio > 1.08)) {
                    double step = Math.pow(Math.max(1 / 1.3, Math.min(1.3, ratio)), 0.8);
                    set(out, c, targetRpm, SHOOTER_F, f * step, String.format(Locale.US,
                            "flywheel needs %.0f%% %s power to hold its speed than F gives",
                            Math.abs(ratio - 1) * 100, ratio > 1 ? "more" : "less"));
                }
            }
            if (burst.supplyRiseTime > 0.12 && !burst.supplyRiseSaturated) {
                set(out, c, targetRpm, SUPPLY_P, get(c, targetRpm, SUPPLY_P) * 1.15, String.format(Locale.US,
                        "supply took %.0f ms to reach its speed", burst.supplyRiseTime * 1000));
            }
            if (burst.supplyRatio < 0.90) {
                set(out, c, targetRpm, SUPPLY_F, get(c, targetRpm, SUPPLY_F) * Math.min(1.12, 1 / burst.supplyRatio),
                        String.format(Locale.US, "supply ran %.0f%% below its target", (1 - burst.supplyRatio) * 100));
                set(out, c, targetRpm, SUPPLY_I, get(c, targetRpm, SUPPLY_I) * 1.10,
                        "supply ran below its target: integral catches up faster");
            } else if (burst.supplyRatio > 1.10) {
                set(out, c, targetRpm, SUPPLY_F, get(c, targetRpm, SUPPLY_F) / Math.min(1.12, burst.supplyRatio),
                        String.format(Locale.US, "supply ran %.0f%% above its target", (burst.supplyRatio - 1) * 100));
            }
            if (burst.supplyRipple > 0.15) {
                String why = String.format(Locale.US, "supply speed swung +/-%.0f%%", burst.supplyRipple * 100);
                set(out, c, targetRpm, SUPPLY_I, get(c, targetRpm, SUPPLY_I) * 0.85, why);
                set(out, c, targetRpm, SUPPLY_P, get(c, targetRpm, SUPPLY_P) * 0.90, why);
            }
            if (burst.shooterOvershoot > 0.05) {
                String why = String.format(Locale.US, "flywheel overshot its target by %.0f%%",
                        burst.shooterOvershoot * 100);
                set(out, c, targetRpm, SHOOTER_I, get(c, targetRpm, SHOOTER_I) * 0.90, why);
                set(out, c, targetRpm, KICK_END, get(c, targetRpm, KICK_END) - 0.01, why);
            }
        }

        pending = null;
        List<Change> list = new ArrayList<Change>();
        for (Change ch : out.values()) {
            if (Math.abs(ch.after - ch.before) > 1e-12 * Math.max(1, Math.abs(ch.before))) list.add(ch);
        }
        return list;
    }

    /** Applies changes to the controller; returns the new shooter target RPM. */
    public double apply(List<Change> changes, ShooterFeedController c, double targetRpm) {
        for (Change ch : changes) targetRpm = put(c, targetRpm, ch.name, ch.after);
        history.add(changes);
        ceilingHistory.add(new double[]{ceilingLow, ceilingHigh});
        if (!Double.isNaN(proposedCeilLow)) ceilingLow = Double.isNaN(ceilingLow) ? proposedCeilLow : Math.min(ceilingLow, proposedCeilLow);
        if (!Double.isNaN(proposedCeilHigh)) ceilingHigh = Double.isNaN(ceilingHigh) ? proposedCeilHigh : Math.min(ceilingHigh, proposedCeilHigh);
        ratedBursts++;
        return targetRpm;
    }

    /** Counts a rated burst that needed no change. */
    public void countRated() {
        ratedBursts++;
    }

    public boolean canUndo() {
        return !history.isEmpty();
    }

    /** Reverts the last applied changes; returns the shooter target RPM. */
    public double undo(ShooterFeedController c, double targetRpm) {
        if (history.isEmpty()) return targetRpm;
        List<Change> last = history.remove(history.size() - 1);
        double[] ceilings = ceilingHistory.remove(ceilingHistory.size() - 1);
        ceilingLow = ceilings[0];
        ceilingHigh = ceilings[1];
        for (int i = last.size() - 1; i >= 0; i--) targetRpm = put(c, targetRpm, last.get(i).name, last.get(i).before);
        ratedBursts = Math.max(0, ratedBursts - 1);
        return targetRpm;
    }

    /** Forgets the feed ceilings, rated-burst count and undo history. */
    public void clear() {
        ceilingLow = ceilingHigh = Double.NaN;
        ratedBursts = 0;
        history.clear();
        ceilingHistory.clear();
        notes.clear();
    }

    // =====================================================================================
    // Values by name
    // =====================================================================================

    /** The start feed that sets the speed at this target. */
    public String feedName(ShooterFeedController c, double targetRpm) {
        ShooterFeedController.Gains g = c.gains;
        double f = (targetRpm - g.feedSlowFrom) / Math.max(1, g.feedHighTarget - g.feedSlowFrom);
        return f < 0.5 ? FEED_LOW : FEED_HIGH;
    }

    private void scaleFeed(Map<String, Change> out, ShooterFeedController c, double targetRpm,
                           double factor, String why) {
        ShooterFeedController.Gains g = c.gains;
        double f = (targetRpm - g.feedSlowFrom) / Math.max(1, g.feedHighTarget - g.feedSlowFrom);
        // Between the two settings both move, so the feed at this target moves by the full step.
        if (f < 0.65) set(out, c, targetRpm, FEED_LOW, get(c, targetRpm, FEED_LOW) * factor, why);
        if (f > 0.35) set(out, c, targetRpm, FEED_HIGH, get(c, targetRpm, FEED_HIGH) * factor, why);
    }

    private double ceiling(String feed) {
        return feed.equals(FEED_LOW) ? ceilingLow : ceilingHigh;
    }

    /** Remembers (once the changes are applied) a start feed that made later balls fall short. */
    private void setCeiling(String feed, double rpm) {
        if (feed.equals(FEED_LOW)) proposedCeilLow = rpm;
        else proposedCeilHigh = rpm;
    }

    private double proposedCeilLow = Double.NaN, proposedCeilHigh = Double.NaN;

    /** Adds (or updates) a pending change, kept inside safe limits. */
    private void set(Map<String, Change> out, ShooterFeedController c, double targetRpm,
                     String name, double value, String why) {
        double[] lim = limits(name);
        value = Math.max(lim[0], Math.min(lim[1], value));
        Change ch = out.get(name);
        if (ch == null) {
            out.put(name, new Change(name, read(c, targetRpm, name), value, why));
        } else {
            ch.after = value;
            if (!ch.why.equals(why)) ch.why = ch.why + "; " + why;
        }
    }

    private Map<String, Change> pending;

    /** Current value, counting changes already suggested in this call. */
    private double get(ShooterFeedController c, double targetRpm, String name) {
        if (pending != null && pending.containsKey(name)) return pending.get(name).after;
        return read(c, targetRpm, name);
    }

    private double[] limits(String name) {
        ShooterFeedController.Gains d = defaults;
        if (name.equals(SHOOTER_P)) return around(d.shooterKP);
        if (name.equals(SHOOTER_I)) return around(d.shooterKI);
        if (name.equals(SHOOTER_F)) return new double[]{d.shooterKF / 1.5, d.shooterKF * 1.5};
        if (name.equals(SUPPLY_P)) return around(d.supplyKP);
        if (name.equals(SUPPLY_I)) return around(d.supplyKI);
        if (name.equals(SUPPLY_F)) return around(d.supplyKF);
        if (name.equals(FEED_LOW) || name.equals(FEED_HIGH)) return new double[]{120, 1150};
        if (name.equals(FINISH)) return new double[]{1.0, 4.0};
        if (name.equals(KICK_START)) return new double[]{-0.08, 0.10};
        if (name.equals(KICK_END)) return new double[]{-0.08, 0.05};
        if (name.equals(TARGET)) return new double[]{1000, 6000};
        return new double[]{-1e9, 1e9};
    }

    private static double[] around(double v) {
        return new double[]{v / 3, v * 3};
    }

    public static double read(ShooterFeedController c, double targetRpm, String name) {
        if (name.equals(SHOOTER_P)) return c.shooterPid.kP;
        if (name.equals(SHOOTER_I)) return c.shooterPid.kI;
        if (name.equals(SHOOTER_F)) return c.shooterPid.kF;
        if (name.equals(SUPPLY_P)) return c.supplyPid.kP;
        if (name.equals(SUPPLY_I)) return c.supplyPid.kI;
        if (name.equals(SUPPLY_F)) return c.supplyPid.kF;
        if (name.equals(FEED_LOW)) return c.gains.feedRpm;
        if (name.equals(FEED_HIGH)) return c.gains.feedRpmHigh;
        if (name.equals(FINISH)) return c.gains.feedFinishRevs;
        if (name.equals(KICK_START)) return c.gains.kickDrop;
        if (name.equals(KICK_END)) return c.gains.kickEnd;
        if (name.equals(TARGET)) return targetRpm;
        throw new IllegalArgumentException(name);
    }

    /** Sets a value; returns the shooter target RPM (changed only by TARGET). */
    private static double put(ShooterFeedController c, double targetRpm, String name, double v) {
        if (name.equals(SHOOTER_P)) c.shooterPid.kP = c.gains.shooterKP = v;
        else if (name.equals(SHOOTER_I)) c.shooterPid.kI = c.gains.shooterKI = v;
        else if (name.equals(SHOOTER_F)) c.shooterPid.kF = c.gains.shooterKF = v;
        else if (name.equals(SUPPLY_P)) c.supplyPid.kP = c.gains.supplyKP = v;
        else if (name.equals(SUPPLY_I)) c.supplyPid.kI = c.gains.supplyKI = v;
        else if (name.equals(SUPPLY_F)) c.supplyPid.kF = c.gains.supplyKF = v;
        else if (name.equals(FEED_LOW)) c.gains.feedRpm = v;
        else if (name.equals(FEED_HIGH)) c.gains.feedRpmHigh = v;
        else if (name.equals(FINISH)) c.gains.feedFinishRevs = v;
        else if (name.equals(KICK_START)) c.gains.kickDrop = v;
        else if (name.equals(KICK_END)) c.gains.kickEnd = v;
        else if (name.equals(TARGET)) return v;
        return targetRpm;
    }

    static String num(double v) {
        double a = Math.abs(v);
        if (a >= 100) return String.format(Locale.US, "%.0f", v);
        if (a >= 1) return String.format(Locale.US, "%.2f", v);
        if (a >= 0.01) return String.format(Locale.US, "%.4f", v);
        return String.format(Locale.US, "%.3g", v);
    }

    // =====================================================================================
    // Saving the gains between runs
    // =====================================================================================

    /** Saves every gain (PIDs, feed, kick) and the tuner's state. */
    public void save(File file, ShooterFeedController c) throws IOException {
        c.syncGains();
        Properties p = new Properties();
        try {
            for (Field f : ShooterFeedController.Gains.class.getFields()) {
                if (f.getType() == double.class) p.setProperty(f.getName(), Double.toString(f.getDouble(c.gains)));
            }
        } catch (IllegalAccessException e) {
            throw new IOException(e.toString());
        }
        p.setProperty("tuner.ceilingLow", Double.toString(ceilingLow));
        p.setProperty("tuner.ceilingHigh", Double.toString(ceilingHigh));
        p.setProperty("tuner.ratedBursts", Integer.toString(ratedBursts));
        File dir = file.getParentFile();
        if (dir != null && !dir.isDirectory() && !dir.mkdirs()) throw new IOException("can't create " + dir);
        OutputStream out = new FileOutputStream(file);
        try {
            p.store(out, "Team 33541 shooter gains, written by the shot-rating tuner");
        } finally {
            out.close();
        }
    }

    /**
     * Gains saved by save(), on top of Gains.tuned() (so a gain added later keeps its tuned
     * value); null if the file doesn't exist. Also restores the tuner's state.
     */
    public ShooterFeedController.Gains load(File file) throws IOException {
        if (!file.isFile()) return null;
        Properties p = new Properties();
        InputStream in = new FileInputStream(file);
        try {
            p.load(in);
        } finally {
            in.close();
        }
        ShooterFeedController.Gains g = ShooterFeedController.Gains.tuned();
        try {
            for (Field f : ShooterFeedController.Gains.class.getFields()) {
                String v = p.getProperty(f.getName());
                if (f.getType() == double.class && v != null) f.setDouble(g, Double.parseDouble(v));
            }
        } catch (IllegalAccessException e) {
            throw new IOException(e.toString());
        } catch (NumberFormatException e) {
            throw new IOException("bad number in " + file + ": " + e.getMessage());
        }
        ceilingLow = parse(p.getProperty("tuner.ceilingLow"));
        ceilingHigh = parse(p.getProperty("tuner.ceilingHigh"));
        String rb = p.getProperty("tuner.ratedBursts");
        ratedBursts = rb == null ? 0 : Integer.parseInt(rb);
        return g;
    }

    /** Every gain as "name=value" pairs separated by spaces (for log headers). */
    public static String gainsText(ShooterFeedController.Gains g) {
        StringBuilder b = new StringBuilder();
        try {
            for (Field f : ShooterFeedController.Gains.class.getFields()) {
                if (f.getType() != double.class) continue;
                if (b.length() > 0) b.append(' ');
                b.append(f.getName()).append('=').append(f.getDouble(g));
            }
        } catch (IllegalAccessException e) {
            b.append("gains=unreadable");
        }
        return b.toString();
    }

    private static double parse(String s) {
        if (s == null) return Double.NaN;
        try {
            return Double.parseDouble(s);
        } catch (NumberFormatException e) {
            return Double.NaN;
        }
    }

    // =====================================================================================
    // Burst recording
    // =====================================================================================

    /**
     * Records one burst: about 0.4 s before RT is pressed, the feed, and 0.5 s after it is
     * released. Call sample() every loop; it returns true once the burst is over.
     */
    public static class Burst {
        static final double BEFORE = 0.4, AFTER = 0.5;
        static final byte PH_BEFORE = 0, PH_FEED = 1, PH_FULL = 2, PH_AFTER = 3;
        static final String[] PHASES = {"before", "feed", "full", "after"};

        public final double shooterTicksPerRev, supplyTicksPerRev;
        public double targetRpm;
        final int cap;
        int n;
        final double[] t, sP, pP, iP, sPos, sVel, pPos, pVel, volts, pTarget;
        final byte[] phase;
        int feedStart = -1;
        double feedStartT = Double.NaN, feedEndT = Double.NaN;

        // ---- Results of analyze() ----
        /** Seconds from RT until the supply first reached 90% of its start speed (NaN: never). */
        public double supplyRiseTime = Double.NaN;
        /** True if the supply was at full power for most of that time (then P can't speed it up). */
        public boolean supplyRiseSaturated;
        /** Supply speed / its target, average and spread, during the start feed after the rise. */
        public double supplyRatio = Double.NaN, supplyRipple = Double.NaN;
        /** Flywheel speed / target - 1 when RT was pressed, and the most above target after. */
        public double shooterStartError = Double.NaN, shooterOvershoot = Double.NaN;
        /**
         * Shooter F that would hold the flywheel's speed on its own (power at 12 V / RPM, from
         * the steady stretch before RT; NaN if it wasn't steady or was at full power).
         */
        public double shooterHoldF = Double.NaN;
        /** Flywheel speed dips seen (about one per ball) and seconds from RT to the last one. */
        public int dips;
        public double lastDipTime = Double.NaN;

        public Burst(double shooterTicksPerRev, double supplyTicksPerRev) {
            this(shooterTicksPerRev, supplyTicksPerRev, 6000);
        }

        public Burst(double shooterTicksPerRev, double supplyTicksPerRev, int capacity) {
            this.shooterTicksPerRev = shooterTicksPerRev;
            this.supplyTicksPerRev = supplyTicksPerRev;
            cap = capacity;
            t = new double[cap]; sP = new double[cap]; pP = new double[cap]; iP = new double[cap];
            sPos = new double[cap]; sVel = new double[cap]; pPos = new double[cap]; pVel = new double[cap];
            volts = new double[cap]; pTarget = new double[cap];
            phase = new byte[cap];
        }

        public boolean started() {
            return feedStart >= 0;
        }

        /** Seconds RT was held. */
        public double feedTime() {
            return feedEndT - feedStartT;
        }

        /**
         * One loop of data. feeding = shooter on and RT held; finishing = supply at full speed
         * for the last ball. Velocities in encoder ticks per second, positions in ticks.
         * Returns true when the burst is over: then start a new Burst and pass it this same sample.
         */
        public boolean sample(double time, boolean shooterOn, boolean feeding, boolean finishing,
                              double targetRpm, double shooterPower, double supplyPower,
                              double intakePower, double shooterPos, double shooterVel,
                              double supplyPos, double supplyVel, double voltage,
                              double supplyTargetRpm) {
            byte ph;
            if (!started()) {
                if (!shooterOn) {
                    n = 0; // nothing worth keeping from before the shooter was on
                    return false;
                }
                if (feeding) {
                    feedStart = n;
                    feedStartT = time;
                    this.targetRpm = targetRpm;
                    ph = finishing ? PH_FULL : PH_FEED;
                } else {
                    ph = PH_BEFORE;
                    // Keep only the last BEFORE seconds.
                    int drop = 0;
                    while (drop < n && time - t[drop] > BEFORE) drop++;
                    if (drop > 0 && (drop > 32 || n >= cap)) shift(drop);
                }
            } else if (Double.isNaN(feedEndT)) {
                if (feeding) {
                    ph = finishing ? PH_FULL : PH_FEED;
                } else {
                    feedEndT = time;
                    ph = PH_AFTER;
                }
            } else {
                if (feeding || time - feedEndT > AFTER) return true;
                ph = PH_AFTER;
            }
            if (n < cap) {
                t[n] = time; sP[n] = shooterPower; pP[n] = supplyPower; iP[n] = intakePower;
                sPos[n] = shooterPos; sVel[n] = shooterVel; pPos[n] = supplyPos; pVel[n] = supplyVel;
                volts[n] = voltage; pTarget[n] = supplyTargetRpm; phase[n] = ph;
                n++;
            }
            return false;
        }

        private void shift(int k) {
            for (double[] a : new double[][]{t, sP, pP, iP, sPos, sVel, pPos, pVel, volts, pTarget}) {
                System.arraycopy(a, k, a, 0, n - k);
            }
            System.arraycopy(phase, k, phase, 0, n - k);
            n -= k;
        }

        /** Works out the results above from the samples. */
        public void analyze() {
            if (!started() || targetRpm <= 0) return;
            double sk = 60.0 / shooterTicksPerRev, pk = 60.0 / supplyTicksPerRev;

            // Flywheel when RT was pressed: average of the last few samples before.
            double sum = 0;
            int m = 0;
            for (int i = Math.max(0, feedStart - 3); i <= feedStart && i < n; i++) { sum += sVel[i] * sk; m++; }
            if (m > 0) shooterStartError = sum / m / targetRpm - 1;

            // Hold power before RT: with the flywheel at a steady speed the motor only makes up
            // for friction, so power / speed is the F that holds it without help from I.
            double rpmSum = 0, rpmMin = 1e9, rpmMax = -1e9, powSum = 0, tFirst = Double.NaN;
            int k0 = 0;
            boolean saturated = false;
            for (int i = 0; i < feedStart && i < n; i++) {
                if (phase[i] != PH_BEFORE) continue;
                double rpm = sVel[i] * sk;
                if (Double.isNaN(tFirst)) tFirst = t[i];
                rpmSum += rpm; rpmMin = Math.min(rpmMin, rpm); rpmMax = Math.max(rpmMax, rpm);
                powSum += sP[i] * Math.max(volts[i], 6.0) / ShooterFeedController.NOMINAL_VOLTAGE;
                if (sP[i] >= 0.97) saturated = true;
                k0++;
            }
            if (k0 >= 8 && feedStartT - tFirst >= 0.25 && !saturated) {
                double rpm = rpmSum / k0;
                if (rpm > 0.5 * targetRpm && rpmMax - rpmMin <= 0.03 * rpm) shooterHoldF = powSum / k0 / rpm;
            }

            // Supply rise.
            int rise = -1, satCount = 0, riseCount = 0;
            for (int i = feedStart; i < n && phase[i] == PH_FEED; i++) {
                if (pTarget[i] > 0 && pVel[i] * pk >= 0.9 * pTarget[i]) { rise = i; break; }
                riseCount++;
                if (pP[i] >= 0.97) satCount++;
            }
            if (rise >= 0) {
                supplyRiseTime = t[rise] - feedStartT;
                supplyRiseSaturated = riseCount > 0 && satCount >= 0.7 * riseCount;
                // Skip the first 0.1 s after the rise (the overshoot of getting there).
                double sr = 0, sr2 = 0, t0 = t[rise] + 0.1, t1 = t0;
                int k = 0;
                for (int i = rise; i < n && phase[i] == PH_FEED; i++) {
                    if (pTarget[i] <= 0 || t[i] < t0) continue;
                    double r = pVel[i] * pk / pTarget[i];
                    sr += r; sr2 += r * r; k++; t1 = t[i];
                }
                if (k >= 5 && t1 - t0 >= 0.12) {
                    supplyRatio = sr / k;
                    supplyRipple = Math.sqrt(Math.max(0, sr2 / k - supplyRatio * supplyRatio));
                }
            }

            // Flywheel overshoot (after the first 50 ms) and speed dips (about one per ball).
            // A dip: 2.5% below both the target and the highest speed since the last dip; over
            // once 1.5% back up.
            double maxOver = -1, peak = -1, dipMin = 1e9, dipMinT = Double.NaN;
            boolean inDip = false;
            for (int i = feedStart; i < n; i++) {
                double r = sVel[i] * sk / targetRpm;
                if (t[i] - feedStartT > 0.05) maxOver = Math.max(maxOver, r - 1);
                if (!inDip) {
                    peak = Math.max(peak, r);
                    if (r <= peak - 0.025 && r <= 0.975) { inDip = true; dips++; dipMin = r; dipMinT = t[i]; }
                } else {
                    if (r < dipMin) { dipMin = r; dipMinT = t[i]; }
                    if (r >= dipMin + 0.015) { inDip = false; peak = r; lastDipTime = dipMinT - feedStartT; }
                }
            }
            if (inDip) lastDipTime = dipMinT - feedStartT;
            shooterOvershoot = maxOver;
        }

        /** The burst as a CSV log, in the same columns as the SysId burst logs. */
        public String toCsv(String meta) {
            StringBuilder b = new StringBuilder(n * 90 + 512);
            b.append(String.format(Locale.US,
                    "# test=rated target=%.0f rows=%d shooterTicksPerRev=%.1f supplyTicksPerRev=%.1f %s\n",
                    targetRpm, n, shooterTicksPerRev, supplyTicksPerRev, meta));
            b.append("t,phase,shooterPower,supplyPower,intakePower,feed,shooterPos,shooterVel,")
             .append("supplyPos,supplyVel,voltage,shooterAmps,supplyAmps,supplyTarget\n");
            double t0 = n > 0 ? t[0] : 0;
            for (int i = 0; i < n; i++) {
                int feed = phase[i] == PH_FEED || phase[i] == PH_FULL ? 1 : 0;
                b.append(String.format(Locale.US, "%.4f,%s,%.4f,%.4f,%.4f,%d,%.0f,%.1f,%.0f,%.1f,%.3f,,,%.1f\n",
                        t[i] - t0, PHASES[phase[i]], sP[i], pP[i], iP[i], feed, sPos[i], sVel[i],
                        pPos[i], pVel[i], volts[i], pTarget[i]));
            }
            return b.toString();
        }
    }
}
