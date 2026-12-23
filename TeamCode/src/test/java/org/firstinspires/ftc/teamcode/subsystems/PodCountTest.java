package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.Test;

/** A position that leaps: real way that came late, or nonsense? */
public class PodCountTest {

    private static final double DT = 0.025;
    private final PodCount count = new PodCount();

    private void read(double x) {
        count.update(DT, (int) Math.round(x * 25.4 * RobotConstants.ODO_TICKS_PER_MM), 0, x, 0, 0, 0, 1, 1);
    }

    private double drive(double from, double seconds) {
        for (double t = 0; t < seconds; t += DT) read(from += 40 * DT);
        return from;
    }

    @Test
    public void rollingIsPossible() {
        drive(0, 1);
        assertTrue(count.isPositionPossible());
        assertFalse(count.isCaughtUp());
        assertEquals(39, count.getX(), 1.1);
    }

    /** 23 Dec 2026, auto: one odd read before the first drive said "backwards", and the speed had the wrong sign for the whole run. */
    @Test
    public void aWrongFirstReadIsPutRight() {
        count.update(DT, 0, 0, 0, 0, 0, 0, 1, 1);
        count.update(DT, (int) Math.round(-0.25 * 25.4 * RobotConstants.ODO_TICKS_PER_MM), 0, 0.25, 0, 0, 0, 1, 1);
        double x = 0.25, raw = -0.25;
        int wrong = 0;
        for (int i = 0; i < 40; i++) {
            x += 40 * DT;
            raw += 40 * DT;
            count.update(DT, (int) Math.round(raw * 25.4 * RobotConstants.ODO_TICKS_PER_MM), 0, x, 0, 0, 0, 1, 1);
            if (count.getDx() < 0) wrong++;
        }
        assertTrue("wrong for " + wrong + " reads", wrong <= 12);
        assertEquals(1, count.getDx(), 0.01);
    }

    @Test
    public void anOldAnswerRepeatedAndThenALeapIsRealWay() {
        double x = drive(0, 1);
        for (int i = 0; i < 40; i++) read(x);                    // 1 s of the same answer
        read(x + 27);                                            // 22 Dec, 11:06 log
        assertFalse(count.isPositionPossible());
        assertTrue(count.isCaughtUp());
        read(x + 28);
        assertFalse(count.isCaughtUp());
    }

    @Test
    public void aLeapOutOfNothingIsNot() {
        double x = drive(0, 1);
        read(x + 27);
        assertFalse(count.isPositionPossible());
        assertFalse(count.isCaughtUp());
    }

    @Test
    public void aRestartIsNot() {
        double x = drive(0, 1);
        for (int i = 0; i < 40; i++) read(x);                    // it stood
        read(0);
        assertFalse(count.isPositionPossible());
        assertFalse(count.isCaughtUp());
    }
}
