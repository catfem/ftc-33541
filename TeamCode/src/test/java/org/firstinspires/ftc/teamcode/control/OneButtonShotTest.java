package org.firstinspires.ftc.teamcode.control;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.SHOT_EMPTY_S;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

/** Gamepad 1's right trigger: one button for spin-up, 1 to 4 balls and off again. The burst is the simulated robot's (PathSim.Shooter). */
public class OneButtonShotTest {

    @Before public void window() { PathSim.window(true); }
    @After public void restore() { PathSim.window(false); }

    /** One press. {balls left inside, pollen counted, s from the press until the last was out, s until the shooter was off, bursts}. */
    private static double[] press(int balls, double volts, double holdS, boolean spinning) { return press(balls, volts, holdS, 9, spinning); }

    /** @param upTo  let go when so many are out */
    private static double[] press(int balls, double volts, double holdS, int upTo, boolean spinning) {
        PathSim.Shooter s = new PathSim.Shooter(balls);
        OneButtonShot one = new OneButtonShot();
        boolean on = spinning, ran = false;
        double last = Double.NaN, off = Double.NaN;
        int left = balls, counted = 0;
        double battery = volts, start = spinning ? 3 : 0.5;
        for (double t = 0, next = 0; t < start + 9; t += 0.001) {
            if (t >= next) {                                 // TeleOp + FeedControl, once per loop
                next = t + 0.012;
                boolean go = one.update(t, t >= start && t < start + holdS && counted < upTo, on, ran, s.burst.getLiveCount(), s.burst.getBurstsDone());
                counted = Math.max(counted, s.burst.getLiveCount());
                if (one.turnsOn()) on = true;
                if (one.turnsOff()) { on = false; if (Double.isNaN(off)) off = t - start; }
                s.loop(t, battery, on, false, go, false, new double[]{48.29, 0});
                ran = s.feeding && s.supply;
            }
            s.step(t, battery);
            battery = volts - 0.166 * s.amps(battery);
            if (s.balls < left) { left = s.balls; last = t - start; }
        }
        assertFalse("off at the end", on);
        return new double[]{left, counted, last, off, s.burst.getBurstsDone()};
    }

    @Test public void onePressShootsWhateverIsIn() {
        for (double volts : new double[]{11.8, 12.6, 13.4}) {
            for (int balls = 1; balls <= 4; balls++) {
                double[] r = press(balls, volts, 99, false), warm = press(balls, volts, 99, true);
                String what = String.format(Locale.US, "%.1f V, %d balls: last out %.2f s, off %.2f s; spinning before: %.2f s, off %.2f s", volts, balls, r[2], r[3], warm[2], warm[3]);
                System.out.println(what);
                for (double[] q : new double[][]{r, warm}) {
                    assertEquals(what, 0, q[0], 0);
                    assertEquals(what, balls, q[1], 0);
                    assertEquals(what + ": held on, it shoots only once", 1, q[4], 0);
                    assertTrue(what, q[3] < q[2] + (balls == 4 ? 1.6 : SHOT_EMPTY_S + 1.2));
                }
                assertTrue(what, r[2] < 4.5 && warm[2] < r[2]);
            }
        }
    }

    @Test public void lettingGoStopsIt() {
        assertEquals("before the first", 4, press(4, 12.6, 0.3, false)[0], 0);
        for (int k = 1; k <= 3; k++) {
            double[] some = press(4, 12.6, 99, k, false);
            assertTrue("let go after " + k + ": " + some[0] + " left", some[0] <= 4 - k && some[0] >= 3 - k);   // the next may be on its way
            assertTrue(some[3] < some[2] + 0.5);
        }
    }

    @Test public void nothingInside() {
        double[] r = press(0, 12.6, 99, false);
        assertEquals(0, r[1], 0);
        assertTrue("off after " + r[3], r[3] < 5);
    }

    /** The steps one by one, 0.01 s apart: on, burst, and off only one loop after the burst (it is counted while the shooter is on). */
    @Test public void theShooterGoesOffAfterTheBurstWasCounted() {
        OneButtonShot one = new OneButtonShot();
        assertFalse(one.update(0, false, false, false, 0, 0));
        assertTrue(one.update(0.01, true, false, false, 0, 0));
        assertTrue(one.turnsOn());
        assertTrue(one.update(0.02, true, true, true, 3, 0));
        assertFalse(one.turnsOn());
        assertFalse("the 4th is counted", one.update(0.03, true, true, true, 0, 1));
        assertTrue(one.isOverByItself() && one.isBusy());
        assertFalse(one.turnsOff());
        assertFalse(one.update(0.04, true, true, false, 0, 1));
        assertTrue(one.turnsOff());
        for (int k = 5; k < 9; k++) assertFalse("still held: no second burst", one.update(k * 0.01, true, false, false, 0, 1));
        assertFalse(one.isBusy());
        assertFalse(one.update(0.10, false, false, false, 0, 1));
        assertTrue("pressed again", one.update(0.11, true, false, false, 0, 1));

        assertFalse("B: off at once", one.update(0.12, true, false, false, 0, 1));
        assertFalse(one.isBusy());
        assertFalse(one.update(0.13, true, false, false, 0, 1));
        one.update(0.14, false, false, false, 0, 1);
        assertTrue(one.update(0.15, true, true, false, 0, 1));
        assertFalse("A was pressed before", one.turnsOn());
    }

    /** The robot aims from the press until the burst is over, and not again until the next press. */
    @Test public void itWantsToAimWhileItShoots() {
        OneButtonShot one = new OneButtonShot();
        assertFalse(one.wants(false));
        assertTrue("before the first update", one.wants(true));
        one.update(0.01, true, false, false, 0, 0);
        assertTrue(one.wants(true));
        one.update(0.02, true, true, true, 0, 1);            // the 4th is counted
        for (int k = 3; k < 9; k++) {
            assertFalse("still held after the burst", one.wants(true));
            one.update(k * 0.01, true, k < 4, false, 0, 1);
        }
        one.update(0.10, false, false, false, 0, 1);
        assertTrue("pressed again", one.wants(true));
    }

    /** Waiting for the flywheel with the supply stopped is not "empty". */
    @Test public void onlyTheRunningSupplyCounts() {
        OneButtonShot one = new OneButtonShot();
        assertTrue(one.update(0, true, true, false, 0, 0));
        double t = 0;
        for (int k = 0; k < 300; k++) assertTrue(one.update(t += 0.01, true, true, k < 20, 1, 0));
        int more = 0;
        while (one.update(t += 0.01, true, true, true, 1, 0)) more++;
        assertEquals(100 * SHOT_EMPTY_S - 20, more, 3);
        assertEquals("1 out, empty", one.getEnded());
    }
}
