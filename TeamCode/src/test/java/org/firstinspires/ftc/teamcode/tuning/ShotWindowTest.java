package org.firstinspires.ftc.teamcode.tuning;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

/** The aims of the 4 pollen: all in, and soon. */
public class ShotWindowTest {

    private static final double TAU = 0.36;
    private final double weight = BURST_TIME_WEIGHT;
    private final String build = SHOT_WINDOW_BUILD;
    private ShotWindow window;

    @Before public void theReportsOf19Dec() {
        RobotConstants.SHOT_WINDOW_BUILD = ShotWindow.SEED_BUILD;
        window = new ShotWindow();
    }

    @After public void restore() {
        RobotConstants.BURST_TIME_WEIGHT = weight;
        RobotConstants.SHOT_WINDOW_BUILD = build;
    }

    private ShotWindow.Plan plan(double timeWeight, double top) {
        RobotConstants.BURST_TIME_WEIGHT = timeWeight;
        return window.planPerPollen("A", top - 150, top - 200, top, TAU);
    }

    /** Seconds the flywheel needs to win back the speed between the pollen. */
    private static double seconds(ShotWindow.Plan p, double top) {
        double s = 0;
        for (int k = 1; k < 4; k++) s += Math.max(BURST_LEAST_GAP_S,
                TAU * Math.log((top - p.speeds[k - 1] + POLLEN_TAKES_RPM) / (top - p.speeds[k])));
        return s;
    }

    private static double allIn(ShotWindow.Plan p) { return p.chance[0] * p.chance[1] * p.chance[2] * p.chance[3]; }

    @Test public void theMoreTimeCountsTheShorterTheBurst() {
        for (double top : new double[]{4700, 4900, 5200}) {
            ShotWindow.Plan best = plan(0, top), last = best;
            for (double w : new double[]{0.3, 1, 2, 4}) {
                ShotWindow.Plan p = plan(w, top);
                assertTrue(top + " rpm, weight " + w, seconds(p, top) <= seconds(last, top) + 0.01);
                assertTrue(allIn(p) <= allIn(best) + 0.01);
                last = p;
            }
            assertTrue(top + " rpm", seconds(last, top) < seconds(best, top) - 0.05);
        }
    }

    @Test public void noTimeGivesTheBestSpeedOfEach() {
        ShotWindow.Plan p = plan(0, 5200);
        for (int k = 0; k < 4; k++) assertEquals(window.bestSpeed("A", k, 5000), p.speeds[k], 0.01);
        ShotWindow.Plan q = plan(1e-6, 5200);
        assertEquals(allIn(p), allIn(q), 0.01);
    }

    @Test public void neverAimsAboveWhatTheFlywheelReaches() {
        ShotWindow.Plan p = plan(0.6, 4400);
        assertTrue(p.speeds[0] <= 4250 + 1e-6);
        for (int k = 1; k < 4; k++) assertTrue(p.speeds[k] <= 4200 + 1e-6);
    }
}
