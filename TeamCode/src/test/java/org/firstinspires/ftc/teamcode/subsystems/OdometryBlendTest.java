package org.firstinspires.ftc.teamcode.subsystems;

import org.junit.Test;

import java.util.Random;

import static org.junit.Assert.*;

/** The pods weighed against the motors, on a made-up robot (inches, seconds; read every 25 ms like the hub). */
public class OdometryBlendTest {
    private static final double DT = 0.025, FREE = 93.3, GRIP = 0.9 * 386;

    /** Where the robot is, and what the Pinpoint says. */
    private double x, y, h, vf, vl, px, py;
    private double wayF = 1, wayL = 1, seesF = 1, seesL = 1, motorsL = 1, wallX = 1e9;
    private OdometryBlend blend;

    private void start(boolean checked) {
        blend = new OdometryBlend(checked);
        blend.update(0, 0, 0, h, 0, 0, 12, false);
    }

    private static double towards(double v, double goal, double dt) {
        return v + Math.max(-GRIP * dt, Math.min(GRIP * dt, (goal - v) * dt / 0.22));
    }

    private void drive(double seconds, double forward, double left, double turnRate, boolean driven) {
        for (double t = 0; t < seconds - 1e-9; t += DT) {
            for (int i = 0; i < 25; i++) {
                vf = towards(vf, forward * FREE, 0.001);
                vl = towards(vl, left * FREE * motorsL, 0.001);
                h += turnRate * 0.001;
                double c = Math.cos(h), s = Math.sin(h), dx = (vf * c - vl * s) * 0.001, dy = (vf * s + vl * c) * 0.001;
                if (x + dx > wallX) { dx = 0; vf = 0; }                        // a wall stops it at once
                double f = dx * c + dy * s, l = -dx * s + dy * c;
                x += dx;
                y += dy;
                f *= wayF * seesF;
                l *= wayL * seesL;
                px += f * c - l * s;
                py += f * s + l * c;
            }
            blend.update(DT, px, py, h, forward, left, 12, driven);
        }
    }

    private double off() { return Math.hypot(blend.getX() - x, blend.getY() - y); }

    @Test public void goodPodsAreLeftAlone() {
        Random r = new Random(33541);
        wallX = 40;
        start(true);
        for (int i = 0; i < 300; i++) {
            drive(0.2 + r.nextDouble(), 2 * r.nextDouble() - 1, 2 * r.nextDouble() - 1, r.nextInt(3) - 1, r.nextInt(4) > 0);
            assertEquals(0, off(), 1e-6);
        }
        assertEquals(0, blend.getFilled(), 0);
        assertTrue(blend.isDirectionOk());
        assertEquals("", blend.describe());
    }

    @Test public void aBumpIsPutBackWhicheverPodAndHeading() {
        for (double heading : new double[]{0, 1, -2.5}) for (int pod = 0; pod < 2; pod++) for (double seconds : new double[]{0.05, 0.15, 0.4, 1}) {
            x = y = px = py = vf = vl = 0;
            h = heading;
            start(true);
            double f = pod == 0 ? 1 : 0;
            drive(0.8, f, 1 - f, 0, true);
            if (pod == 0) seesF = 0; else seesL = 0.2;
            drive(seconds, f, 1 - f, 0.3, true);
            seesF = seesL = 1;
            double missed = Math.hypot(px - x, py - y);
            drive(0.5, f, 1 - f, 0, true);
            assertTrue(missed > 2.5);
            assertTrue(pod + ", " + seconds + " s: missed " + missed + ", still off " + off(), off() < 0.12 * missed);
            assertEquals(1, blend.getGaps());
        }
    }

    @Test public void aWallIsNotABump() {
        wallX = 30;
        start(true);
        for (double pressing : new double[]{0.1, 0.3, 1, 3}) {
            drive(1.2, 1, 0, 0, true);
            drive(pressing, 1, 0, 0, true);                                    // the motors say it drives on
            drive(0.6, -1, 0, 0, true);
            assertEquals(0, off(), 1e-6);
        }
        assertEquals(0, blend.getGaps());
    }

    @Test public void nothingIsPutInWhileAHoldDrives() {
        start(true);
        drive(0.8, 1, 0, 0, false);
        seesF = 0;
        drive(0.15, 1, 0, 0, false);
        seesF = 1;
        drive(0.3, 1, 0, 0, false);
        assertEquals(px, blend.getX(), 1e-9);
    }

    @Test public void anUncheckedSetupIsCheckedInTheFirstMomentsAndTurnedRound() {
        for (int f = -1; f <= 1; f += 2) for (int l = -1; l <= 1; l += 2) {
            x = y = px = py = vf = vl = 0;
            h = 0.5;
            wayF = f;
            wayL = l;
            start(false);
            assertFalse(blend.isDirectionOk());
            drive(0.7, 0.6, 0, 0.5, true);
            assertFalse("sideways not seen yet", blend.isDirectionOk());
            assertTrue(blend.describe(), blend.describe().contains("sideways"));
            drive(0.8, 0, -0.6, -0.5, true);
            assertTrue(blend.isDirectionOk());
            assertEquals("also what came before", 0, off(), 0.05);
            drive(3, 0.7, 0.5, 1, true);
            assertEquals("after ~230 in", 0, off(), 0.5);
            assertEquals(f < 0 || l < 0, blend.describe().contains("backwards"));
        }
    }

    @Test public void withACheckedSetupOppositeMeansTheMotorsAreWrong() {
        motorsL = -1;                                                          // LF / LB and RF / RB swapped
        start(true);
        assertTrue(blend.isDirectionOk());
        drive(1, 0, 0.8, 0, true);
        assertFalse(blend.isDirectionOk());
        assertTrue(blend.describe(), blend.describe().contains("LEFT / RIGHT"));
        assertEquals("the pods are believed", 0, off(), 1e-6);
        motorsL = 1;
        drive(2, 0, 0.8, 0, true);
        assertTrue(blend.isDirectionOk());
    }
}
