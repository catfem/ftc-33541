package org.firstinspires.ftc.teamcode.subsystems;

import org.junit.Test;

import java.util.Random;

import static org.junit.Assert.*;

/** Which way the pods count, on a made-up robot (inches, seconds; read every 25 ms like the hub). */
public class PodDirectionsTest {
    private static final double DT = 0.025, FREE = 93.3, GRIP = 0.9 * 386;

    /** Where the robot is, and what the Pinpoint says. */
    private double x, y, h, vf, vl, px, py;
    private double wayF = 1, wayL = 1, seesF = 1, seesL = 1, motorsL = 1, wallX = 1e9;
    private PodDirections pods;

    private void start(boolean checked) {
        pods = new PodDirections(checked);
        pods.update(0, 0, 0, h, 0, 0, false);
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
            pods.update(DT, px, py, h, forward, left, driven);
        }
    }

    private double off() { return Math.hypot(pods.getX() - x, pods.getY() - y); }

    /** Walls, bumps, pods off the floor, motors pushing against nothing: the position stays what the pods say. */
    @Test public void thePositionIsThePodsAlone() {
        Random r = new Random(33541);
        wallX = 40;
        for (int checked = 0; checked < 2; checked++) {
            x = y = px = py = vf = vl = h = 0;
            seesF = seesL = 1;
            start(checked == 1);
            for (int i = 0; i < 300; i++) {
                drive(0.05 + r.nextDouble(), 2 * r.nextDouble() - 1, 2 * r.nextDouble() - 1, r.nextInt(3) - 1, r.nextInt(4) > 0);
                if (i > 10) {
                    seesF = r.nextInt(4) == 0 ? 0 : 1;
                    seesL = r.nextInt(4) == 0 ? 0 : 1;
                }
                assertEquals(px, pods.getX(), 0);
                assertEquals(py, pods.getY(), 0);
            }
            assertTrue(pods.isDirectionOk());
            assertEquals("", pods.describe());
        }
    }

    @Test public void aHoldDecidesNothing() {
        start(false);
        drive(3, 0.8, 0.5, 0, false);
        assertFalse(pods.isDirectionOk());
        assertEquals(px, pods.getX(), 0);
    }

    @Test public void anUncheckedSetupIsCheckedInTheFirstMomentsAndTurnedRound() {
        for (int f = -1; f <= 1; f += 2) for (int l = -1; l <= 1; l += 2) {
            x = y = px = py = vf = vl = 0;
            h = 0.5;
            wayF = f;
            wayL = l;
            start(false);
            assertFalse(pods.isDirectionOk());
            drive(0.7, 0.6, 0, 0.5, true);
            assertFalse("sideways not seen yet", pods.isDirectionOk());
            assertTrue(pods.describe(), pods.describe().contains("sideways"));
            drive(0.8, 0, -0.6, -0.5, true);
            assertTrue(pods.isDirectionOk());
            assertEquals("also what came before", 0, off(), 0.05);
            drive(3, 0.7, 0.5, 1, true);
            assertEquals("after ~230 in", 0, off(), 0.5);
            assertEquals(f < 0 || l < 0, pods.describe().contains("backwards"));
        }
    }

    @Test public void withACheckedSetupOppositeMeansTheMotorsAreWrong() {
        motorsL = -1;                                                          // LF / LB and RF / RB swapped
        start(true);
        assertTrue(pods.isDirectionOk());
        drive(1, 0, 0.8, 0, true);
        assertFalse(pods.isDirectionOk());
        assertTrue(pods.describe(), pods.describe().contains("LEFT / RIGHT"));
        assertEquals("the pods are believed", 0, off(), 1e-6);
        motorsL = 1;
        drive(2, 0, 0.8, 0, true);
        assertTrue(pods.isDirectionOk());
    }
}
