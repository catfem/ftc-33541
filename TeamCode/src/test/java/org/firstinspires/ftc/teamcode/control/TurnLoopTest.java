package org.firstinspires.ftc.teamcode.control;

import org.junit.Test;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.*;

/** The heading hold's speed loop on a made-up robot that needs real power to start turning, like ours (22 Dec logs: ~0.11). */
public class TurnLoopTest {
    private static final double START = 0.11, FREE = 9;       // turn power; rad/s at full power

    /** Turns from errDeg off; the gyro's reading is late seconds old. @return {deg off at the end, deg past it, s until within 1 deg for good, deg it still swings} */
    private static double[] turn(double errDeg, double dt, double late) { return turn(errDeg, dt, late, 1, false); }

    /** loose: to break loose it needs this many times START. {..., share of the last second with turn power}. */
    private static double[] turn(double errDeg, double dt, double late, double loose, boolean mayRest) {
        TurnLoop loop = new TurnLoop();
        int ms = (int) Math.round(dt * 1000), back = (int) Math.round(late * 1000), n = mayRest ? 9000 : 3000, pushing = 0;
        double[] h = new double[n + 1], w = new double[n + 1];
        double target = Math.toRadians(errDeg), p = 0, past = 0, on = 0, lo = 9, hi = -9;
        for (int i = 0; i < n; i++) {
            if (i % ms == 0) {
                int k = Math.max(0, i - back);
                p = loop.power(target - h[k], w[k], 0, true, mayRest, dt);
            }
            if (i >= n - 1000 && p != 0) pushing++;
            if (Math.abs(w[i]) < 0.02 && Math.abs(p) <= START * (w[i] == 0 ? loose : 1)) {
                w[i + 1] = 0;
            } else {
                double drag = START * Math.signum(w[i] != 0 ? w[i] : p);
                w[i + 1] = w[i] + ((p - drag) * FREE - w[i]) * 0.001 / 0.15;
            }
            h[i + 1] = h[i] + w[i + 1] * 0.001;
            double off = Math.toDegrees(target - h[i + 1]);
            past = Math.max(past, -off * Math.signum(errDeg));
            if (Math.abs(off) > 1) on = i / 1000.0;
            if (i > 2000) { lo = Math.min(lo, off); hi = Math.max(hi, off); }
        }
        return new double[]{Math.toDegrees(Math.abs(target - h[n])), past, on, hi - lo, pushing / 1000.0};
    }

    @Test public void turnsThereWithoutStoppingShortOrSwinging() {
        for (double e : new double[]{2, -3, 8, -30, 100, 179}) {
            for (double dt : new double[]{0.02, 0.026, 0.037}) {
                double[] r = turn(e, dt, 0.015);
                String s = "from " + e + " deg, loop " + dt + ": ends " + r[0] + " off, " + r[1] + " past, on it after " + r[2] + " s, swings " + r[3];
                assertTrue(s, r[0] < 0.5 && r[1] < 3 && r[2] < 1.3 && r[3] < 0.6);
            }
        }
    }

    @Test public void restsOnceItStandsCloseEnough() {
        for (double e : new double[]{0.4, 2, -8, 30, -100}) {
            for (double loose : new double[]{1.3, 1.6}) {
                double[] r = turn(e, 0.02, 0.015, loose, true);
                String s = "from " + e + " deg, loose " + loose + ": ends " + r[0] + " off, power on " + r[4];
                assertTrue(s, r[0] < 1.2 && r[4] == 0);
            }
        }
        TurnLoop loop = new TurnLoop();
        assertEquals(0, loop.power(Math.toRadians(0.6), 0, 0, true, true, 0.02), 0);
        assertEquals("pushed a little: still", 0, loop.power(Math.toRadians(1.1), 0, 0, true, true, 0.02), 0);
        assertTrue("too far off", loop.power(Math.toRadians(1.3), 0, 0, true, true, 0.02) > 0.05);
        assertTrue("and back to where it rests", loop.power(Math.toRadians(1.1), 0, 0, true, true, 0.02) > 0.05);
        assertEquals(0, loop.power(Math.toRadians(0.6), 0, 0, true, true, 0.02), 0);
        assertTrue("a hit turns it: brakes at once", loop.power(Math.toRadians(0.6), -1, 0, true, true, 0.02) > 0.1);
        loop.reset();
        assertTrue("driving: never rests", loop.power(Math.toRadians(0.6), 0, 0, true, false, 0.02) > 0.02);
    }

    /** Turns even more easily than the robot of 23 Dec 14:03 on its fresh battery (~95 rad/s2 per full power), 40 ms late: 0.18 swings 3 deg. */
    @Test public void doesNotSwingOnAFreshBattery() {
        for (double start : new double[]{0.3, 0.8, 1.5}) {                     // rad/s it still turns when the hold begins
            for (int ms : new int[]{14, 18, 21}) {
                TurnLoop loop = new TurnLoop();
                int late = 40, n = 4000;
                double[] h = new double[n + 1], w = new double[n + 1], p = new double[n + 1];
                w[0] = start;
                double lo = 9, hi = -9, power = 0;
                for (int i = 0; i < n; i++) {
                    if (i % ms == 0) power = loop.power(-h[i], w[i], 0, true, true, ms / 1000.0);
                    p[i] = power;
                    double u = i < late ? 0 : p[i - late], a = 125 * u - 9 * w[i], rub = 125 * 0.02;
                    if (w[i] == 0 && Math.abs(u) < 0.04) a = 0;
                    else a -= rub * Math.signum(w[i] != 0 ? w[i] : u);
                    w[i + 1] = w[i] + a * 0.001;
                    if (w[i] * w[i + 1] < 0 && Math.abs(u) < 0.04) w[i + 1] = 0;
                    h[i + 1] = h[i] + w[i + 1] * 0.001;
                    if (i > 1500) { lo = Math.min(lo, h[i]); hi = Math.max(hi, h[i]); }
                }
                String s = "turning " + start + " rad/s, loop " + ms + " ms: swings " + Math.toDegrees(hi - lo) + " deg, off " + Math.toDegrees(h[n]);
                assertTrue(s, Math.toDegrees(hi - lo) < 0.3 && Math.abs(Math.toDegrees(h[n])) < 1.2);
            }
        }
    }

    @Test public void theFurtherOffTheFasterButItCanStillBrake() {
        TurnLoop loop = new TurnLoop();
        assertTrue(loop.power(0.3, 0, 0, false, 0.02) > loop.power(0.1, 0, 0, false, 0.02));
        double fast = Math.sqrt(2 * TURN_BRAKE * 0.5) + 1;                     // too fast to stop in 0.5 rad
        assertTrue(loop.power(0.5, fast, 0, false, 0.02) < loop.power(0.5, fast - 1, 0, false, 0.02));
        assertTrue(loop.power(0.2, 5, 0, false, 0.02) < 0);
    }

    @Test public void thePushGrowsOnlyWhileItIsStuckAndAllowed() {
        TurnLoop loop = new TurnLoop();
        double first = loop.power(0.02, 0, 0, true, 0.026), p = 0;
        for (int i = 0; i < 200; i++) p = loop.power(0.02, 0, 0, true, 0.026);
        assertEquals("stuck", first + TURN_PUSH_MAX, p, 0.01);
        assertEquals("the counter hit pushes", new TurnLoop().power(0.02, 0, 0, false, 0.026), loop.power(0.02, 0, 0, false, 0.026), 0);
        for (int i = 0; i < 200; i++) loop.power(0.02, 0, 0, true, 0.026);
        assertEquals("there", 0, loop.power(0.001, 0, 0, true, 0.026), 0);
        for (int i = 0; i < 200; i++) loop.power(0.02, 0, 0, true, 0.026);
        assertEquals("turns too fast", new TurnLoop().power(0.02, 0.6, 0, false, 0.026), loop.power(0.02, 0.6, 0, true, 0.026), 0);
    }

    @Test public void followsATargetThatTurns() {
        TurnLoop loop = new TurnLoop();
        assertTrue(loop.power(0, 0, 1, true, 0.026) > 0.2);                    // on the hive, but driving past it
        assertEquals("already as fast as the target", 1 / 9.0, loop.power(0, 1, 1, true, 0.026), 0.03);
    }
}
