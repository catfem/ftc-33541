package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.subsystems.PodCount;
import org.firstinspires.ftc.teamcode.subsystems.PodDirections;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.Random;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.*;

/** The counter hit's measuring on a made-up robot: raw pod counts, the Pinpoint's position, and that position going wrong. */
public class HoldSpotTest {
    private static final double DT = 0.025, LEFT = 28.2, AHEAD = -151.1;
    private double left0, ahead0;

    private double x, y, h, vf, vl, w, rollF, rollL;       // the robot; inches the pods rolled
    private double leapX = 0, leapY = 0, leapH = 0;        // the Pinpoint's position is off by this
    private int signF = 1, signL = 1, restart = 0;
    private PodCount count;

    @Before public void setUp() {
        left0 = ODO_FORWARD_LEFT_MM;
        ahead0 = ODO_SIDEWAYS_AHEAD_MM;
        ODO_FORWARD_LEFT_MM = LEFT;
        ODO_SIDEWAYS_AHEAD_MM = AHEAD;
        count = new PodCount();
    }

    @After public void tearDown() {
        ODO_FORWARD_LEFT_MM = left0;
        ODO_SIDEWAYS_AHEAD_MM = ahead0;
    }

    private void read(double seconds) {
        for (int i = 0; i < 25; i++) {
            double d = seconds / 25, c = Math.cos(h + w * d / 2), s = Math.sin(h + w * d / 2);
            x += (vf * c - vl * s) * d;
            y += (vf * s + vl * c) * d;
            rollF += (vf - w * LEFT / 25.4) * d;
            rollL += (vl + w * AHEAD / 25.4) * d;
            h += w * d;
        }
        count.update(seconds, restart + (int) Math.round(signF * rollF * 25.4 * ODO_TICKS_PER_MM),
                (int) Math.round(signL * rollL * 25.4 * ODO_TICKS_PER_MM), x + leapX, y + leapY, h + leapH, w, 1, 1);
    }

    private double[] pods() { return new double[]{count.getX(), count.getY(), count.getHeading()}; }
    private double[] field() { return new double[]{x + leapX, y + leapY, h + leapH}; }
    private double off() { return Math.hypot(count.getX() - x, count.getY() - y); }

    private void drive(Random r, int moves) {
        for (int i = 0; i < moves; i++) {
            vf = 120 * r.nextDouble() - 60;
            vl = 120 * r.nextDouble() - 60;
            w = 10 * r.nextDouble() - 5;
            for (int k = 0; k < 10; k++) read(DT);
        }
        vf = vl = w = 0;
    }

    @Test public void theCountFollowsTheRobotWhicheverWayTheRawCountsGo() {
        for (int f = -1; f <= 1; f += 2) for (int l = -1; l <= 1; l += 2) {
            x = y = h = rollF = rollL = 0;
            signF = f;
            signL = l;
            count = new PodCount();
            read(DT);
            drive(new Random(33541), 100);                                       // ~1000 in, ~60 rad of turning
            assertEquals("signs " + f + " " + l, 0, off(), 1.0);
            assertEquals(h, count.getHeading(), 1e-6);
        }
    }

    @Test public void aLeapingPositionDoesNotMoveTheCount() {
        read(DT);
        drive(new Random(1), 20);
        double before = off();
        for (double[] leap : new double[][]{{27, -5, 1.9}, {0, 0, 0}, {-300, 200, -2}, {40, 0, 0}}) {
            leapX = leap[0];
            leapY = leap[1];
            leapH = leap[2];
            vf = 40;
            w = 2;
            read(DT);
            assertFalse(count.isPositionPossible());
            read(DT);
            assertTrue(count.isPositionPossible());
            assertTrue("counted on: " + Math.hypot(count.getDx(), count.getDy()), Math.hypot(count.getDx(), count.getDy()) < 1.5);
        }
        assertEquals(before, off(), 0.3);
    }

    @Test public void readsThatWereMissingAreCaughtUp() {
        read(DT);
        drive(new Random(2), 20);
        double before = off();
        vf = 45;
        read(0.6);                                                               // nothing came back for 0.6 s
        assertEquals(before, off(), 0.1);
        restart = -500000;                                                       // the counter started again: not 1000 in
        read(DT);
        assertTrue(off() < before + 1.5);
    }

    @Test public void theFieldPositionHasItsShareAndNoneWhenImpossible() {
        HoldSpot spot = new HoldSpot();
        spot.set(new double[]{5, 5, 1});
        spot.update(new double[]{5, 5, 1}, new double[]{30, -20, 0.2}, true);
        assertEquals(0, Math.hypot(spot.getForward(), spot.getLeft()), 1e-9);
        double c = Math.cos(0.2), s = Math.sin(0.2);
        spot.update(new double[]{5, 5, 1}, new double[]{30 - c, -20 - s, 0.2}, true);       // the field says 1 in too far back
        assertEquals(HOLD_FIELD_WEIGHT, spot.getForward(), 1e-9);
        assertEquals(0, spot.getLeft(), 1e-9);
        spot.update(new double[]{5, 5, 1}, new double[]{70, 0, 0.2}, true);                 // it leaped: pods only
        assertEquals(0, spot.getForward(), 1e-9);
        spot.update(new double[]{5, 5, 1}, new double[]{70 - c, -s, 0.2}, true);            // goes on from there
        assertEquals(HOLD_FIELD_WEIGHT, spot.getForward(), 1e-9);
        spot.update(new double[]{5, 5, 1}, new double[]{70 - c, -s, 0.2}, false);
        assertEquals(0, spot.getForward(), 1e-9);
        assertFalse(spot.isFieldUsed());
    }

    /** Standing, hit from every side, and the position leaps in the middle of it: back on the spot all the same. */
    @Test public void hitFromEverySideItComesBackWhateverThePositionDoes() {
        for (int side = 0; side < 8; side++) for (int trouble = 0; trouble < 3; trouble++) {
            x = y = h = rollF = rollL = vf = vl = w = leapX = leapY = leapH = 0;
            count = new PodCount();
            read(DT);
            drive(new Random(side), 4);
            HoldSpot spot = new HoldSpot();
            spot.set(pods());
            double x0 = x, y0 = y, h0 = count.getHeading(), farthest = 0;
            vf = 60 * Math.cos(side * Math.PI / 4);
            vl = 60 * Math.sin(side * Math.PI / 4);
            w = side % 2 == 0 ? 3 : -3;
            for (int k = 0; k < 160; k++) {
                read(DT);
                if (k == 8 && trouble > 0) { leapX = trouble == 1 ? 27 : -400; leapY = 11; leapH = trouble == 1 ? 1.9 : 0; }
                spot.update(pods(), field(), count.isPositionPossible());
                double ef = spot.getForward(), el = spot.getLeft(), d = Math.hypot(ef, el);
                double f = d > HOLD_DEADBAND_IN ? HOLD_KP_PER_IN * ef - HOLD_KD_PER_IPS * vf + HOLD_KS * ef / d : 0;
                double l = d > HOLD_DEADBAND_IN ? HOLD_KP_PER_IN * el - HOLD_KD_PER_IPS * vl + HOLD_KS * el / d : 0;
                double m = Math.max(1, Math.hypot(f, l)), a = DT / 0.2;
                if (k < 4) continue;                                             // shoved for 0.1 s
                vf += (f / m * 80 - vf) * a;
                vl += (l / m * 80 - vl) * a;
                w += (4 * (h0 - count.getHeading()) - w) * a;
                farthest = Math.max(farthest, Math.hypot(x - x0, y - y0));
            }
            assertTrue(farthest > 4);
            assertTrue(side + " " + trouble + ": " + farthest + " in away", farthest < 20);
            assertEquals(side + " " + trouble, 0, Math.hypot(x - x0, y - y0), 0.7);
        }
    }

    /** 22 Dec: pushed forward with a forward pod that counts nothing backward, it pushed sideways with 0.1 power. */
    @Test public void sidewaysKeepsItsPowerWhenForwardCantBeUndone() {
        PodDirections pods = new PodDirections(true);
        pods.update(0, 0, 0, 0, 0, 0, false);
        HoldSpot spot = new HoldSpot();
        spot.set(new double[]{0, 0, 0});
        spot.update(new double[]{60, 4, 0}, new double[]{60, 4, 0}, true);     // 60 in forward of the spot, 4 in to the left
        double[] both = HoldSpot.power(spot.reachable(pods), 0, 0, 1, pods);
        assertTrue("good pods: back and right", both[0] < -0.9 && both[1] < 0);

        for (int i = 0; i < 40; i++) pods.update(DT, 60, 4, 0, -1, 0, false);  // pushes back, the pod counts nothing
        double[] way = spot.reachable(pods), p = HoldSpot.power(way, 0, 0, 1, pods);
        assertEquals(0, way[0], 0);
        assertEquals("not backward any more", 0, p[0], 0);
        assertTrue("sideways at full strength: " + p[1], p[1] < -0.8);
        assertEquals("no braking that way either", 0, HoldSpot.power(way, 30, 0, 1, pods)[0], 0);
        assertTrue("the driver still sees how far off it is", spot.getForward() < -59);
    }
}
