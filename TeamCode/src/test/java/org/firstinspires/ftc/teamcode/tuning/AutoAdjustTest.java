package org.firstinspires.ftc.teamcode.tuning;

import org.firstinspires.ftc.teamcode.control.FlywheelModel;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayDeque;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

/** The shooter's own corrections: right size, right direction, inside their limits, and off when switched off. */
public class AutoAdjustTest {

    private static final FlywheelModel MODEL = new FlywheelModel(13272.8, 2781.9, 104.6);

    @Before public void normal() {
        ShooterGainStore.persist = false;
        AutoAdjust.forget();
    }
    @After public void onAgain() {
        ShooterGainStore.persist = true;
        AUTO_ADJUST = true;
        AutoAdjust.forget();
    }

    /** 3 s of climbing and holding 4300 rpm with a motor that pushes s times as hard as the model says. */
    private static double strengthSeen(double s, double loop) {
        AutoAdjust adjust = new AutoAdjust();
        FlywheelModel real = MODEL.withStrength(s);
        ArrayDeque<double[]> last = new ArrayDeque<>();
        double rpm = 0, u = 1, next = 0, volts = 12.8;
        for (double t = 0; t < 3; t += 0.001) {
            rpm = real.predict(rpm, u, 0.001, volts);
            last.addLast(new double[]{t, rpm, u});
            while (last.peekFirst()[0] < t - 0.05) last.removeFirst();
            if (t < next) continue;
            next = t + loop;
            double sum = 0;
            for (double[] r : last) sum += r[1];
            double read = Math.round(sum / last.size() / 42.857) * 42.857;
            double before = u;
            for (double[] r : last) if (r[0] <= t - SHOT_SENSOR_LAG) before = r[2];
            adjust.wheel(t, true, read, before, volts, adjust.real(MODEL));
            u = read < 4285 ? 1 : Math.min(1, (real.holdPower(4300) + 0.0009 * (4300 - read)) * NOMINAL_VOLTAGE / volts);
        }
        return adjust.getStrength();
    }

    @Test public void seesHowHardTheMotorPushes() {
        for (double loop : new double[]{0.010, 0.020, 0.030}) for (double s : new double[]{0.88, 0.95, 1.0, 1.05}) {
            assertEquals("push " + s + ", loop " + loop, s, strengthSeen(s, loop), 0.025);
        }
    }

    @Test public void learnsAStrongerGripWithinAFewPollen() {
        AutoAdjust adjust = new AutoAdjust();
        for (int i = 0; i < 5; i++) adjust.pollenTook(470);
        assertEquals(470, adjust.getTakes(), 20);
        for (int i = 0; i < 12; i++) adjust.pollenTook(300);           // worn in: back to normal, not below it
        assertEquals(POLLEN_TAKES_RPM, adjust.getTakes(), 1);
    }

    @Test public void ignoresWhatCannotBeOnePollen() {
        AutoAdjust adjust = new AutoAdjust();
        for (double rpm : new double[]{Double.NaN, 40, 620, 900}) adjust.pollenTook(rpm);
        assertEquals(POLLEN_TAKES_RPM, adjust.getTakes(), 0);
        for (int i = 0; i < 50; i++) adjust.pollenTook(adjust.getTakes() * 1.6);
        assertTrue(adjust.getTakes() <= ADJUST_TAKES_MAX);
    }

    @Test public void waitsLongerOnlyForPollenThatLeaveTooSlow() {
        AutoAdjust adjust = new AutoAdjust();
        for (int i = 0; i < 20; i++) {
            adjust.left(0, 4340, 4200);
            adjust.left(1, 4310, 4230);
            adjust.left(2, 4380, 4350);
            adjust.left(3, 4440, Double.NaN);
        }
        assertEquals(0, adjust.getExtra(0), 0);                        // pollen 1 waits at its aim anyway
        assertEquals(ADJUST_EXTRA_MAX, adjust.getExtra(1), 0);
        assertEquals("a little too slow: no earlier start, no wait", 0, adjust.getExtra(2), ADJUST_DOWN_RPM);
        assertEquals("nothing seen: as at first", -ADJUST_EARLY_RPM, adjust.getExtra(3), 0);
        for (int i = 0; i < 25; i++) adjust.left(1, 4310, 4310);
        assertEquals(0, adjust.getExtra(1), ADJUST_DOWN_RPM);
    }

    /** Pollen 2-4 leave above their aim (25 Dec 2026: 22 rpm): the supply starts earlier until as many leave above it as below it. */
    @Test public void startsEarlierForPollenThatLeaveTooFast() {
        for (double tooFast : new double[]{0, 30, 60, 200}) {
            AutoAdjust adjust = new AutoAdjust();
            java.util.Random random = new java.util.Random(3);
            double sum = 0;
            for (int i = 0; i < 200; i++) {
                adjust.left(2, 4300, 4300 + tooFast + adjust.getExtra(2) + 15 * random.nextGaussian());
                if (i >= 20) sum += adjust.getExtra(2);
            }
            assertEquals("" + tooFast, -Math.min(tooFast, ADJUST_EARLY_MAX), sum / 180, 6);
        }
    }

    /** 25 Dec 2026: one burst's error says nothing about the next. The waits must not run after it, but follow a real change. */
    @Test public void chanceDoesNotMoveTheWaitsMuchButARealChangeDoes() {
        double[] wander = new double[2];
        for (int calm = 0; calm < 2; calm++) {
            double was = ADJUST_CALM;
            if (calm == 0) ADJUST_CALM = 1;
            try {
                AutoAdjust adjust = new AutoAdjust();
                java.util.Random random = new java.util.Random(5);
                double sum = 0, squares = 0;
                int n = 0;
                for (int i = 0; i < 5000; i++) {
                    adjust.left(2, 4300, 4300 + 12 + 40 + adjust.getExtra(2) + 40 * random.nextGaussian());
                    if (i < 50) continue;
                    n++;
                    sum += adjust.getExtra(2);
                    squares += adjust.getExtra(2) * adjust.getExtra(2);
                }
                wander[calm] = Math.sqrt(squares / n - sum / n * sum / n);
                double before = adjust.getExtra(2);          // now it leaves 100 rpm slower: a new grip, a chain that slips
                int bursts = 0;
                while (adjust.getExtra(2) < before + 60 && bursts < 100) {
                    adjust.left(2, 4300, 4300 - 100 + 40 * random.nextGaussian());
                    bursts++;
                }
                assertTrue("followed after " + bursts + " bursts", bursts <= 6);
            } finally {
                ADJUST_CALM = was;
            }
        }
        assertTrue("wandered " + wander[0] + ", now " + wander[1], wander[1] < 0.85 * wander[0]);
    }

    @Test public void offMeansTheFixedNumbers() {
        AutoAdjust adjust = new AutoAdjust();
        for (int i = 0; i < 5; i++) {
            adjust.pollenTook(500);
            adjust.left(1, 4310, 4100);
        }
        AUTO_ADJUST = false;
        assertEquals(POLLEN_TAKES_RPM, adjust.getTakes(), 0);
        assertEquals(1, adjust.getStrength(), 0);
        assertEquals(0, adjust.getExtra(1), 0);
        assertTrue(adjust.real(MODEL) == MODEL);
    }

    @Test public void theNextOpModeKeepsWhatWasLearned() {
        for (int i = 0; i < 5; i++) AutoAdjust.shared().pollenTook(470);
        assertEquals(470, new BurstController().getAdjust().getTakes(), 20);
        AutoAdjust.forget();
        assertEquals(POLLEN_TAKES_RPM, AutoAdjust.shared().getTakes(), 0);
    }
}
