package org.firstinspires.ftc.teamcode.tuning;

import org.firstinspires.ftc.teamcode.control.FlywheelModel;

import java.util.ArrayDeque;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Finds pollen hitting the flywheel (hardware-free: used live by BurstController and offline
 * by ShooterCalibrator on a log).
 *
 * Every loop the flywheel model predicts the next RPM from the power applied; "missing" speed =
 * predicted - measured. A pollen is a burst of missing speed, AND a real fall of the measured RPM.
 *
 * What the real logs (16 Dec 2026) showed, and why it is built this way:
 *  - The hub's velocity is a ~50 ms average in 42.9 rpm steps, so it reacts ~30 ms after a
 *    power change. The power used for the prediction is therefore delayed by SHOT_SENSOR_LAG,
 *    otherwise a power step (start of a planned burst) looked like a pollen.
 *  - Pollen arrive ~75 ms apart and each one pulls the RPM down for ~40-60 ms. A hit starts when
 *    the missing speed in 20 ms passes SHOT_ON_RPM and ends when it falls under SHOT_OFF_RPM
 *    or under half of this hit's peak. If one "hit" still lasts longer than SHOT_SPLIT_S, two
 *    pollen ran together: count another (its speed = the RPM at the quietest moment between).
 *  - A hit is only sure ~50 ms after the pollen touches. isTouchLikely() says so sooner (~20-30 ms
 *    after the touch, smaller thresholds SHOT_TOUCH_*): per-pollen control stops the supply on it
 *    so the next pollen can't follow the one being shot into the roller (19 Dec logs).
 */
public class PollenDetector {

    private final ArrayDeque<double[]> rate = new ArrayDeque<>();   // {t, missing}
    private final ArrayDeque<double[]> rpms = new ArrayDeque<>();   // {t, rpm}
    private final ArrayDeque<double[]> powers = new ArrayDeque<>(); // {t, power, volts}
    private double prevT = -1, prevRpm;
    private boolean on = false, touch = false;
    private double onSince, lastHitT = -100, eventMissing, lastImpactRpm = 0;
    private double peakR, valleyR, valleyRpm;
    private int eventHits;
    private double lastDrop = Double.NaN;

    public void reset() {
        rate.clear();
        rpms.clear();
        powers.clear();
        prevT = -1;
        on = false;
        touch = false;
    }

    /** One loop. Returns how many new pollen were detected (0 or 1). */
    public int update(double now, double rpm, double power, double voltage,
                      FlywheelModel model, boolean recentlyFed) {
        powers.addLast(new double[]{now, power, voltage});
        while (powers.size() > 2 && powers.peekFirst()[0] < now - SHOT_SENSOR_LAG - 0.1) powers.pollFirst();
        rpms.addLast(new double[]{now, rpm});
        while (!rpms.isEmpty() && now - rpms.peekFirst()[0] > 0.08) rpms.pollFirst();

        int hits = 0;
        touch = false;
        if (prevT >= 0) {
            double dt = now - prevT;
            if (dt <= 0 || dt > 0.1) {
                reset();
                prevT = now;
                prevRpm = rpm;
                return 0;
            }
            double[] p = powerAt(prevT - SHOT_SENSOR_LAG);
            double missing = model.predict(prevRpm, p[1], dt, p[2]) - rpm;
            rate.addLast(new double[]{now, missing});
            while (!rate.isEmpty() && now - rate.peekFirst()[0] > 0.02) rate.pollFirst();
            double r = 0;
            for (double[] m : rate) r += m[1];

            double peak = rpm;                       // highest speed of the last 80 ms
            for (double[] w : rpms) peak = Math.max(peak, w[1]);

            touch = !on && recentlyFed && r > SHOT_TOUCH_ON_RPM && peak - rpm >= SHOT_TOUCH_FALL_RPM
                    && now - lastHitT >= SHOT_MIN_GAP_S;
            if (!on) {
                if (recentlyFed && r > SHOT_ON_RPM && peak - rpm >= SHOT_MIN_FALL_RPM
                        && now - lastHitT >= SHOT_MIN_GAP_S) {
                    on = true;
                    onSince = now;
                    eventMissing = r;
                    eventHits = 1;
                    hits = 1;
                    lastHitT = now;
                    lastImpactRpm = peak;            // speed right before the pollen touched
                    peakR = r;
                    valleyR = Double.MAX_VALUE;
                }
            } else {
                eventMissing += missing;
                if (r > peakR) {
                    peakR = r;
                    valleyR = Double.MAX_VALUE;
                } else if (r < valleyR) {
                    valleyR = r;
                    valleyRpm = rpm;
                }
                if (now - lastHitT > SHOT_SPLIT_S) { // two pollen ran together
                    eventHits++;
                    hits = 1;
                    lastHitT = now;
                    lastImpactRpm = valleyR < Double.MAX_VALUE ? valleyRpm : rpm;
                    peakR = r;
                    valleyR = Double.MAX_VALUE;
                }
                if (r < Math.max(SHOT_OFF_RPM, 0.5 * peakR) || now - onSince > 0.4) {
                    on = false;
                    lastDrop = eventMissing / eventHits;
                }
            }
        }
        prevT = now;
        prevRpm = rpm;
        return hits;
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
    /** RPM per pollen of the last finished hit (the calibrator's statistics). */
    public double getLastDrop() { return lastDrop; }
}
