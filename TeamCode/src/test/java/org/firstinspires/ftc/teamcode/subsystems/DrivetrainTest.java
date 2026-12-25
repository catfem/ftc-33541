package org.firstinspires.ftc.teamcode.subsystems;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

/** Which drive powers are sent to the hub. */
public class DrivetrainTest {

    @Test public void smallChangesAreNotSent() {
        assertTrue(Drivetrain.isNews(0, Double.NaN));
        assertFalse(Drivetrain.isNews(0.5, 0.5));
        assertFalse(Drivetrain.isNews(0.505, 0.5));
        assertTrue(Drivetrain.isNews(0.511, 0.5));
    }

    @Test public void stopStartFullPowerAndReversalAlwaysAre() {
        assertTrue(Drivetrain.isNews(0, 0.004));
        assertTrue(Drivetrain.isNews(0.004, 0));
        assertTrue(Drivetrain.isNews(1, 0.995));
        assertTrue(Drivetrain.isNews(-1, -0.995));
        assertTrue(Drivetrain.isNews(-0.003, 0.003));
    }

    @Test public void aStartingWheelGetsNoMoreThanItCanUse() {
        assertEquals(8 / 11.0, Drivetrain.startCap(1, 0, 11), 1e-9);
        assertEquals(-8 / 11.0, Drivetrain.startCap(-1, 0, 11), 1e-9);
        assertEquals(0.5, Drivetrain.startCap(0.5, 0, 12), 1e-9);              // less than that is not changed
        assertEquals(1, Drivetrain.startCap(1, 0.1, 12), 0);                   // all of it 0.1 s later
        assertEquals(1, Drivetrain.startCap(1, Double.NaN, 12), 0);
    }

    private static double[] mixed(double f, double s, double t, boolean idle) {
        double[] u = new double[4];
        Drivetrain.mix(f, s, t, idle, u);
        return u;
    }

    private static double forward(double[] u) { return (u[0] + u[1] + u[2] + u[3]) / 4; }
    private static double right(double[] u) { return (u[0] + u[3] - u[1] - u[2]) / 4; }
    private static double turn(double[] u) { return (u[0] + u[1] - u[2] - u[3]) / 4; }

    @Test public void theIdleWheelsTurnWithoutCostingSpeed() {
        double d = Math.sqrt(0.5);
        double[] shared = mixed(d, d, 0.4, false), idle = mixed(d, d, 0.4, true);
        assertEquals("all wheels alike: driving loses", 0.39, forward(shared), 0.01);
        assertEquals("the idle wheels turn: it doesn't", 0.5, forward(idle), 1e-9);
        assertEquals(0.5, right(idle), 1e-9);
        assertTrue("and it turns more", turn(idle) > turn(shared));
    }

    @Test public void theSameWayNeverLessAndNeverOverFullPower() {
        for (int deg = 0; deg < 360; deg += 5) for (double size : new double[]{0, 0.3, 0.7, 1}) for (double t = -1; t <= 1.001; t += 0.1) {
            double f = size * Math.cos(Math.toRadians(deg)), s = size * Math.sin(Math.toRadians(deg));
            double[] a = mixed(f, s, t, false), b = mixed(f, s, t, true);
            String what = deg + " deg, " + size + ", turn " + t;
            for (double u : b) assertTrue(what + ": " + u, Math.abs(u) <= 1 + 1e-9);
            assertEquals(what + " same way", 0, forward(b) * s - right(b) * f, 1e-9);
            assertEquals(what + " same share of turning", 0, forward(b) * t - turn(b) * f, 1e-9);
            assertTrue(what + " as much driving", Math.hypot(forward(b), right(b)) >= Math.hypot(forward(a), right(a)) - 1e-9);
            assertTrue(what + " as much turning", Math.abs(turn(b)) >= Math.abs(turn(a)) - 1e-9);
            if (Math.abs(f) + Math.abs(s) + Math.abs(t) <= 1) for (int k = 0; k < 4; k++) assertEquals(what + " enough for all: as before", a[k], b[k], 1e-9);
        }
    }

    @Test public void straightAheadAndSidewaysAreAsBefore() {
        for (double[] w : new double[][]{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}) for (double t : new double[]{-0.6, 0.2, 1}) {
            double[] a = mixed(w[0], w[1], t, false), b = mixed(w[0], w[1], t, true);
            for (int k = 0; k < 4; k++) assertEquals(a[k], b[k], 1e-9);
        }
    }
}
