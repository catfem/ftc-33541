package org.firstinspires.ftc.teamcode.tuning;

import org.firstinspires.ftc.teamcode.control.FlywheelModel;

import java.util.ArrayDeque;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Finds pollen hitting the flywheel (hardware-free: used live by BurstController and offline
 * by ShooterCalibrator on a log).
 *
 * Every loop the flywheel model predicts the next RPM from the power applied; "missing" speed =
 * predicted - measured, added up over time. One pollen takes ~340 rpm (real logs, 19 Dec 2026), and it takes them within ~80 ms
 * because the hub's velocity is a ~50 ms average (in 42.9 rpm steps).
 *
 *  - A hit: SHOT_ON_RPM missing within the last SHOT_LOOK_S, AND a real fall of the measured RPM.
 *  - Pollen right behind each other look like one long fall. The missing speed since the start of the hit then counts them:
 *    another one for every SHOT_POLLEN_RPM, once SHOT_NEXT_RPM of it are there.
 *  - The hub's average reacts ~30 ms after a power change, so the power used for the prediction is delayed by SHOT_SENSOR_LAG.
 *  - A hit is only sure ~50 ms after the pollen touches. isTouchLikely() says so sooner (~20-30 ms
 *    after the touch, smaller thresholds SHOT_TOUCH_*): per-pollen control stops the supply on it
 *    so the next pollen can't follow the one being shot into the roller (19 Dec logs).
 *
 * It works in times, not in loops (22 Dec 2026). The version before added up only the last 20 ms. That was tuned at 5-7 ms per loop;
 * with the drive the loop takes ~25 ms, and then it saw one reading at a time and missed pollen (README "The pollen counter").
 */
public class PollenDetector {

    /** How far back the readings go (s), and the longest hit (s). */
    private static final double KEEP_S = 0.16, LONGEST_S = 0.5;
    /** The highest speed of this long (s) is the speed before the pollen; a hit ends when the last END_S lose nothing any more. */
    private static final double PEAK_S = 0.08, END_S = 0.02;

    private final ArrayDeque<double[]> seen = new ArrayDeque<>();   // {t, missing speed added up, rpm}
    private final ArrayDeque<double[]> powers = new ArrayDeque<>(); // {t, power, volts}
    private double prevT = -1, prevRpm, missing;
    private boolean on = false, touch = false;
    private double onSince, endT, lastHitT = -100, before, lastImpactRpm = 0;
    private int eventHits;
    private double lastDrop = Double.NaN;
    // What the last pollen took, TOOK_S after its hit was seen (by then the reading shows all of it); aloneT: that hit
    private static final double TOOK_S = 0.06;
    private double aloneT = Double.NaN, aloneBefore, took = Double.NaN;
    // The same for every hit, by averages: the last hit, the missing speed before its event, the event's hits up to it
    private double checkT = Double.NaN, levelBefore, lost = Double.NaN;
    private int checkHits;
    private static final double CLOSE_S = 0.15;
    // AutoAdjust: what one pollen takes now, as a share of the normal (SHOT_POLLEN_RPM)
    private double takes = 1;
    private boolean nextPossible = true;

    public void reset() {
        seen.clear();
        powers.clear();
        prevT = -1;
        missing = 0;
        on = false;
        touch = false;
        aloneT = checkT = took = lost = Double.NaN;
    }

    /** The hit just reported can't be a pollen (the caller knows): the next one is looked for from here on, as if it hadn't been. */
    public void notAPollen() {
        on = touch = false;
        endT = prevT;
        lastHitT = -100;
        aloneT = checkT = Double.NaN;
    }

    /**
     * What one pollen takes now against the normal (1 = SHOT_POLLEN_RPM), and whether the supply has run far enough since
     * the last touch to bring another one (if not, more missing speed is one pollen that takes more, not two).
     */
    public void expect(double takes, boolean nextPossible) {
        this.takes = takes;
        this.nextPossible = nextPossible;
    }

    /** One loop. Returns how many new pollen were detected (0 or 1). */
    public int update(double now, double rpm, double power, double voltage,
                      FlywheelModel model, boolean recentlyFed) {
        double dt = now - prevT;
        if (prevT >= 0 && (dt <= 0 || dt > 0.1)) reset();
        powers.addLast(new double[]{now, power, voltage});
        while (powers.size() > 2 && powers.peekFirst()[0] < now - SHOT_SENSOR_LAG - 0.2) powers.pollFirst();
        touch = false;
        int hits = 0;
        if (prevT < 0) {
            endT = now;
            seen.addLast(new double[]{now, 0, rpm});
        } else {
            double should = prevRpm;                 // in small steps: the power may have changed in a long loop
            int steps = (int) Math.ceil(dt / 0.006);
            for (int i = 0; i < steps; i++) {
                double[] p = powerAt(prevT + dt * i / steps - SHOT_SENSOR_LAG);
                should = model.predict(should, p[1], dt / steps, p[2]);
            }
            missing += should - rpm;
            seen.addLast(new double[]{now, missing, rpm});
            while (seen.size() > 2 && seen.peekFirst()[0] < now - KEEP_S) seen.pollFirst();

            double from = Math.max(now - SHOT_LOOK_S, endT), gone = missing - at(from, 1), peak = rpm;
            for (double[] r : seen) if (r[0] >= now - PEAK_S) peak = Math.max(peak, r[2]);
            boolean gapOk = now - lastHitT >= SHOT_MIN_GAP_S;

            touch = !on && recentlyFed && gapOk && peak - rpm >= SHOT_TOUCH_FALL_RPM
                    && missing - at(Math.max(now - Math.max(0.02, dt), endT), 1) > SHOT_TOUCH_ON_RPM;
            if (!on) {
                if (recentlyFed && gapOk && gone > SHOT_ON_RPM && peak - rpm >= SHOT_MIN_FALL_RPM) {
                    on = true;
                    onSince = now;
                    before = at(from, 1);
                    eventHits = hits = 1;
                    // The reading falls in steps: one pollen's fall can seem over and go on. So right after a hit both are checked together.
                    boolean close = now - lastHitT < CLOSE_S;
                    if (!close) levelBefore = mean(now - SHOT_LOOK_S - 0.03, now - SHOT_LOOK_S + 0.01);
                    checkHits = close ? checkHits + 1 : 1;
                    lastHitT = aloneT = checkT = now;
                    aloneBefore = before;
                    lastImpactRpm = before(now);
                }
            } else {
                if (gapOk && gone > SHOT_ON_RPM && missing - before >= takes * (eventHits * SHOT_POLLEN_RPM + (nextPossible ? SHOT_NEXT_RPM : SHOT_NEXT_SURE_RPM))) {
                    eventHits++;                     // the next one right behind it
                    checkHits++;
                    checkT = now;
                    aloneT = Double.NaN;
                    hits = 1;
                    lastHitT = now;
                    lastImpactRpm = at(now - 0.02, 2);
                }
                if (missing - at(now - END_S, 1) < SHOT_OFF_RPM || now - onSince > LONGEST_S) {
                    on = false;
                    endT = now;
                    lastDrop = (missing - before) / eventHits;
                }
            }
        }
        took = lost = Double.NaN;
        if (now >= aloneT + TOOK_S) {
            took = at(aloneT + TOOK_S, 1) - aloneBefore;
            aloneT = Double.NaN;
        }
        if (now >= checkT + TOOK_S) {
            lost = mean(checkT + 0.6 * TOOK_S, now) - levelBefore - (checkHits - 1) * takes * SHOT_POLLEN_RPM;
            checkT = Double.NaN;
        }
        prevT = now;
        prevRpm = rpm;
        return hits;
    }

    /** Missing speed (column 1) or rpm (2) at that time, between the readings. */
    private double at(double t, int column) {
        double[] a = null;
        for (double[] b : seen) {
            if (b[0] >= t) return a == null ? b[column] : a[column] + (t - a[0]) / (b[0] - a[0]) * (b[column] - a[column]);
            a = b;
        }
        return a[column];
    }

    /**
     * The flywheel's speed when the pollen just seen touched it: the readings of 60 ms before, on average, carried on to the touch
     * with the model. (Their highest one, as before 25 Dec 2026, is mostly jitter: 20-25 rpm too much on a steady flywheel.)
     */
    private double before(double now) {
        double touch = Math.max(now - (POLLEN_SEEN_S - SHOT_SENSOR_LAG), seen.peekFirst()[0]);
        return at(touch, 1) + at(touch, 2) - mean(now - 0.115, now - 0.055);
    }

    /** The missing speed on average between two times: one reading jitters by 34 rpm. */
    private double mean(double a, double b) {
        double sum = 0;
        int n = 0;
        for (double[] r : seen) if (r[0] >= a && r[0] <= b) { sum += r[1]; n++; }
        return n > 0 ? sum / n : at(b, 1);
    }

    private double[] powerAt(double t) {
        double[] best = powers.peekFirst();
        for (double[] p : powers) {
            if (p[0] <= t) best = p;
            else break;
        }
        return best;
    }

    /**
     * This loop: the speed has started to fall the way a pollen touching does (SHOT_TOUCH_*), before
     * the hit is sure. Can be wrong: the caller must give up if no hit follows.
     */
    public boolean isTouchLikely() { return touch; }
    /** True while a pollen is pulling the flywheel down. */
    public boolean isInContact() { return on; }
    /** Flywheel RPM right before the last pollen (= that pollen's speed). */
    public double getLastImpactRpm() { return lastImpactRpm; }
    /** The speed (rpm) a pollen took that came alone, in the one loop it is known; otherwise NaN. */
    public double getTook() { return took; }
    /**
     * TOOK_S after a hit: what that pollen really took, from averages before and after (less the ones right before it); otherwise NaN.
     * The reading jitters so much that it looks like a pollen, or like two, now and then; but only a pollen leaves the flywheel slower.
     */
    public double getLost() { return lost; }
    /** The last hit was seen less than TOOK_S ago: getLost() still has to say if it was a pollen. */
    public boolean isUnsure() { return !Double.isNaN(checkT); }
    /** getLost() says the last hit was no pollen: the real one is looked for again. */
    public void takeBack() {
        if (eventHits < 2) notAPollen();
        else {
            eventHits--;
            checkHits--;
        }
    }
    /** The flywheel's speed now: the reading shows it SHOT_SENSOR_LAG ago, the powers since then are added with the model. */
    public double speedNow(double now, double read, FlywheelModel model) {
        double rpm = read, from = now - SHOT_SENSOR_LAG;
        double[] on = null;                                  // {since, power, volts}: on until the next one
        for (double[] p : powers) {
            if (on != null && p[0] > from) rpm = model.predict(rpm, on[1], p[0] - Math.max(from, on[0]), on[2]);
            on = p;
        }
        return on == null || on[0] >= now ? rpm : model.predict(rpm, on[1], now - Math.max(from, on[0]), on[2]);
    }
    /** Power and volts that the reading shows at that time (SHOT_SENSOR_LAG before it). */
    public double[] powerSeen(double now) { return powerAt(now - SHOT_SENSOR_LAG); }
    /** RPM per pollen of the last finished hit (the calibrator's statistics). */
    public double getLastDrop() { return lastDrop; }
}
