package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** The intake push for the last pollen of a burst. */
public class IntakePushTest {

    private final IntakePush push = new IntakePush();
    private double t = 10;                               // the timer goes on between bursts

    /** Runs s seconds in loops of 16 ms; returns how long the intake ran (s), at which power: lastPower. */
    private double run(double s, boolean supply, int hits) {
        double on = 0;
        for (double end = t + s - 1e-9; t < end; t += 0.016) {
            double p = push.update(t, supply, hits);
            if (p > 0) { on += 0.016; lastPower = p; }
        }
        return on;
    }

    private double lastPower;

    @Test
    public void pushesAShortTimeAndOnlyWhileTheSupplyRuns() {
        push.reset();
        double on = run(0.08, true, 0);
        assertEquals("held for the next aim: no push", 0, run(0.2, false, 0), 0);
        on += run(0.112, true, 0);
        assertEquals(0, run(0.2, false, 1), 0);
        for (int hits = 1; hits <= 3; hits++) {
            on += run(0.112, true, hits);
            assertEquals(0, run(0.16, false, hits), 0);
        }
        assertEquals(INTAKE_PUSH_S, on, 0.04);
        assertEquals(INTAKE_PUSH_POWER, lastPower, 0);
    }

    @Test
    public void pushesAgainAtFullPowerWhenTheLastOneHangs() {
        push.reset();
        run(0.48, true, 1);
        run(0.16, true, 3);
        assertEquals("a normal wait for the 4th", 0, push.update(t, true, 3), 0);
        double on = run(0.5, true, 3);
        assertTrue("" + on, on > 0.3);
        assertEquals(INTAKE_POWER, lastPower, 0);
        assertEquals("all 4 out", 0, run(1, true, 4), 0);
    }

    @Test
    public void neverForLongBeforeAPollenIsOut() {
        push.reset();
        assertEquals("no 5th ball", INTAKE_PUSH_S, run(3, true, 0), 0.02);
    }

    @Test
    public void everyTriggerPressPushesAgain() {
        push.reset();
        run(1, true, 4);
        push.reset();                                    // released; the count still says 4
        assertEquals(INTAKE_PUSH_S, run(1, true, 4), 0.02);
        assertEquals("spinning up doesn't count", 0, run(1, false, 4), 0);
    }

    @Test
    public void canBeTurnedOff() {
        double was = INTAKE_PUSH_S;
        INTAKE_PUSH_S = 0;
        try {
            push.reset();
            assertEquals(0, run(2, true, 3), 0);
        } finally {
            INTAKE_PUSH_S = was;
        }
    }
}
