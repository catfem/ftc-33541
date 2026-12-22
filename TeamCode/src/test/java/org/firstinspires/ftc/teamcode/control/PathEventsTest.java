package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.subsystems.ShotZone;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

/** Loading and shooting along a path: what the text means, and whole autos with the simulated robots and flywheel (PathSim). */
public class PathEventsTest {

    private static final PathSim.Trouble NONE = new PathSim.Trouble();

    @Before public void window() { PathSim.window(true); }
    @After public void restore() { PathSim.window(false); }

    @Test public void wholeAutosShootEverythingAndGetThere() {
        for (String[] a : PathSim.AUTOS) {
            PathPlan plan = PathSim.plan(a);
            assertEquals(a[0], "", plan.warning);
            for (PathSim.Robot r : PathSim.ALU) {
                PathSim.Result q = PathSim.drive(plan, r, NONE);
                String what = a[0] + ": " + q;
                assertEquals(what, PathFollower.State.DONE, q.state);
                assertEquals(what, plan.bursts(), q.bursts.size());
                assertTrue(what, q.end < 1.5 && q.worst < 3);
                assertEquals(what, plan.hasIntake(), q.loadS > 0.5);
                assertFalse(what, q.loadedIntoShooter);
                for (double[] b : q.bursts) {
                    String burst = what + " " + java.util.Arrays.toString(b);
                    assertTrue(burst, b[5] < 3);                          // aimed at the hive
                    assertTrue(burst, b[6] < 1.5);                        // where it was drawn
                    assertTrue(burst, b[7] < 60);                         // fast enough
                    assertEquals(burst, 0, b[8], 0);                      // all 4 are out before it drives on
                    assertEquals(burst, 4, b[4], 0);                      // and counted
                    assertTrue(burst, b[1] - b[0] < 1 && b[2] - b[1] < 1.4);
                }
            }
        }
    }

    @Test public void readsTheEvents() {
        PathPlan plan = PathPlan.parse("50s;40,-50,180,hi;30,-50,180,h;20,-50,180,fis", 60, -50, Math.PI);
        assertEquals(2, plan.bursts());
        assertEquals(0, plan.shots[0]);
        assertEquals(plan.n - 1, plan.shots[1]);
        assertTrue(plan.intake[0]);
        assertTrue(plan.hasIntake());
        for (int i = 0; i + 1 < plan.n; i++) assertEquals("" + plan.x[i], plan.x[i] > 40.01 || plan.x[i] < 30.01, plan.intake[i]);
        assertFalse(PathPlan.parse("50;40,-50,180,h", 60, -50, Math.PI).hasIntake());
        for (String bad : new String[]{"s50;40,-50,180,h", "50ss;40,-50,180,h", "50;40,-50,180,hsi", "50;40,-50,180,hh", "50;40,-50,180,s", "50;40,-50,180,"})
            assertNull(bad, PathPlan.parse(bad, 60, -50, Math.PI));
        assertTrue(PathPlan.isPath("50;40,-50,180,his"));
    }

    @Test public void stopsAtAShootingPoint() {
        PathPlan plan = PathPlan.parse("100;20,-55,180,hs;-20,-55,180,h", 60, -55, Math.PI);
        PathPlan through = PathPlan.parse("100;20,-55,180,h;-20,-55,180,h", 60, -55, Math.PI);
        assertEquals(0, plan.v[plan.shots[0]], 0);
        assertTrue(through.v[plan.shots[0]] > 20);
        assertTrue(plan.seconds > through.seconds + PATH_SHOT_S);
    }

    @Test public void saysWhereItCantScore() {
        assertEquals("", PathPlan.parse("50;50,-20,168,hs", 64, -13, Math.PI).warning);
        String below = PathPlan.parse("50;40,-55,180,h;10,-50,90,hs", 64, -13, Math.PI).warning;
        assertTrue(below, below.contains("can't score from x 10, y -50"));
        String far = PathPlan.parse("20;60,-60,180,h;-60,-60,180,h;60,-60,180,h;-60,-60,180,h", 64, -50, Math.PI).warning;
        assertTrue(far, far.contains("30 s"));
    }

    @Test public void redAndBlueShootAtTheirOwnHive() {
        ShotZone red = ShotZone.at(false, 60, -13, Math.PI), blue = ShotZone.at(true, -60, 13, 0);
        assertTrue(red.inZone && blue.inZone);
        assertEquals(red.distance, blue.distance, 1e-6);
        assertEquals(0, red.turn, 0.02);
        assertEquals(0, blue.turn, 0.02);
        assertFalse(ShotZone.isFarCell(false, 60));                       // the raised cell at the start of a match
        assertFalse(ShotZone.isFarCell(true, -60));
        assertTrue(ShotZone.isFarCell(false, -60));
        assertTrue(ShotZone.isFarCell(true, 60));
        assertTrue(PathPlan.parse("50;-40,50,0,h", -60, 13, 0).blue);
        assertFalse(PathPlan.parse("50;40,-50,0,h", 60, -13, 0).blue);
    }

    /** At a shooting point, without a robot: the events only. */
    private static PathEvents standing(PathFollower[] f) {
        f[0] = new PathFollower(PathPlan.parse("50s;40,-50,180,h", 60, -13, Math.PI));
        return new PathEvents(f[0].plan(), f[0]);
    }

    private static double untilOver(int[] hitsAt, double[] atS) {
        PathFollower[] f = new PathFollower[1];
        PathEvents e = standing(f);
        for (int i = 1; i <= 1000; i++) {
            double t = i * 0.01;
            int hits = 0;
            for (int k = 0; k < hitsAt.length; k++) if (t >= atS[k]) hits = hitsAt[k];
            if (e.update(0.01, true, i > 1, hits) >= 0) {
                assertEquals(PathFollower.State.DRIVING, f[0].getState());
                assertFalse(e.isFiring());
                return t;
            }
        }
        return 99;
    }

    @Test public void drivesOnWhenTheBurstIsOver() {
        assertEquals(1.5, untilOver(new int[]{1, 2, 3, 4}, new double[]{0.1, 0.4, 0.7, 1.0}), 0.03);
        assertEquals(1.7, untilOver(new int[]{1, 2, 3}, new double[]{0.1, 0.4, 0.7}), 0.03);              // one missed by the counter
        assertEquals(AUTO_FEED_TIME, untilOver(new int[]{1}, new double[]{0.1}), 0.03);
        assertEquals(AUTO_FEED_TIME, untilOver(new int[]{}, new double[]{}), 0.03);
    }

    @Test public void shootsEvenIfItCantAim() {
        PathFollower[] f = new PathFollower[1];
        PathEvents e = standing(f);
        double t = 0;
        while (!e.isFiring() && t < 5) { e.update(0.01, false, false, 0); t += 0.01; assertTrue(e.isSpinning()); }
        assertEquals(PATH_AIM_MAX_S, t, 0.03);
    }
}
