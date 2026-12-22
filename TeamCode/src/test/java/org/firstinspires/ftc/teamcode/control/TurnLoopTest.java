package org.firstinspires.ftc.teamcode.control;

import org.junit.Test;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.*;

/** The heading hold's speed loop on a made-up robot that needs real power to start turning, like ours (22 Dec logs: ~0.11). */
public class TurnLoopTest {
    private static final double START = 0.11, FREE = 9;       // turn power; rad/s at full power

    /** Turns from errDeg off; the gyro's reading is late seconds old. @return {deg off at the end, deg past it, s until within 1 deg for good, deg it still swings} */
    private static double[] turn(double errDeg, double dt, double late) {
        TurnLoop loop = new TurnLoop();
        int ms = (int) Math.round(dt * 1000), back = (int) Math.round(late * 1000), n = 3000;
        double[] h = new double[n + 1], w = new double[n + 1];
        double target = Math.toRadians(errDeg), p = 0, past = 0, on = 0, lo = 9, hi = -9;
        for (int i = 0; i < n; i++) {
            if (i % ms == 0) {
                int k = Math.max(0, i - back);
                p = loop.power(target - h[k], w[k], 0, true, dt);
            }
            if (Math.abs(w[i]) < 0.02 && Math.abs(p) <= START) {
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
        return new double[]{Math.toDegrees(Math.abs(target - h[n])), past, on, hi - lo};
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
