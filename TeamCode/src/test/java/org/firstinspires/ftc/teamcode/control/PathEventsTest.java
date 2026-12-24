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

    /** The camera says that the robot stands beside the auto's spot (at most LL_AUTO_IN, LL_AUTO_DEG): it drives to its path from there. */
    @Test public void autosGetThereFromAStartBesideTheSpot() {
        java.util.List<String[]> all = PathSim.ready();
        all.addAll(java.util.Arrays.asList(PathSim.AUTOS));
        for (String[] a : all) {
            PathPlan plan = PathSim.plan(a);
            for (int k = 0; k < 4; k++) {
                PathSim.Trouble beside = new PathSim.Trouble();
                beside.besideX = -Math.signum(plan.x[0]) * (k < 2 ? 10 : 5);                 // away from the wall it starts at
                beside.besideY = -Math.signum(plan.y[0]) * (k < 2 ? 6 : 10);                 // and towards the middle
                beside.besideH = Math.toRadians(k % 2 == 0 ? 14 : -14);
                PathSim.Result q = PathSim.drive(plan, PathSim.ALU[k % PathSim.ALU.length], beside);
                String what = a[0] + " " + k + ": " + q;
                assertEquals(what, PathFollower.State.DONE, q.state);
                assertEquals(what, plan.bursts(), q.bursts.size());
                if (plan.length() > 0) assertTrue(what, q.end < 1.5 && q.worst < 13);         // (no path: it shoots from where it stands)
                for (double[] b : q.bursts) assertTrue(what + " " + java.util.Arrays.toString(b), b[5] < 3 && b[4] == 4);
            }
        }
    }

    @Test public void wholeAutosShootEverythingAndGetThere() {
        java.util.List<String[]> all = PathSim.ready();
        all.addAll(java.util.Arrays.asList(PathSim.AUTOS));
        for (String[] a : all) {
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
                    // inside the window (low edge 4140); a battery pulled below 9 V can't keep the speed whatever the code does
                    assertTrue(burst, b[7] > (q.minVolts > 9 ? 4190 : 4090));
                    assertEquals(burst, 0, b[8], 0);                      // all 4 are out before it drives on
                    assertEquals(burst, 4, b[4], 0);                      // and counted
                    assertTrue(burst, b[1] - b[0] < 1.3 && b[2] - b[1] < 2.5);   // on 10-11 V under load
                }
            }
        }
    }

    @Test public void readsTheEvents() {
        PathPlan plan = PathPlan.parse("50s;40,-50,180,hi;30,-50,180,h;20,-50,180,fis", 60, -50, Math.PI);
        assertEquals(2, plan.bursts());
        assertEquals(0, plan.stops[0]);
        assertEquals(plan.n - 1, plan.stops[1]);
        assertTrue(plan.intake[0]);
        assertTrue(plan.hasIntake());
        for (int i = 0; i + 1 < plan.n; i++) assertEquals("" + plan.x[i], plan.x[i] > 40.01 || plan.x[i] < 30.01, plan.intake[i]);
        assertFalse(PathPlan.parse("50;40,-50,180,h", 60, -50, Math.PI).hasIntake());
        PathPlan more = PathPlan.parse("50;40,-50,180,hiaw3;30,-50,180,hw12;20,-50,180,hs", 60, -50, Math.PI);
        assertEquals(1, more.bursts());
        assertEquals("[3.0, 12.0, 0.0]", java.util.Arrays.toString(more.waits));
        assertEquals(2, more.nextShot(0));
        assertTrue(more.arms[0] && !more.arms[more.stops[0]]);
        for (String bad : new String[]{"s50;40,-50,180,h", "50ss;40,-50,180,h", "50;40,-50,180,hsi", "50;40,-50,180,hh", "50;40,-50,180,s", "50;40,-50,180,", "50;40,-50,180,hw", "50;40,-50,180,hw123", "50;40,-50,180,hai"})
            assertNull(bad, PathPlan.parse(bad, 60, -50, Math.PI));
        assertTrue(PathPlan.isPath("50;40,-50,180,his"));
    }

    @Test public void stopsAtAShootingPoint() {
        PathPlan plan = PathPlan.parse("100;20,-55,180,hs;-20,-55,180,h", 60, -55, Math.PI);
        PathPlan through = PathPlan.parse("100;20,-55,180,h;-20,-55,180,h", 60, -55, Math.PI);
        assertEquals(0, plan.v[plan.stops[0]], 0);
        assertTrue(through.v[plan.stops[0]] > 20);
        assertTrue(plan.seconds > through.seconds + PATH_SHOT_S);
    }

    @Test public void saysWhereItCantScore() {
        assertEquals("", PathPlan.parse("50;50,-20,168,hs", 64, -13, Math.PI).warning);
        assertTrue(PathPlan.parse("50;40,5,180,h", 64, -13, Math.PI).warning.contains("G402"));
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
            if (e.update(0.01, true, i > 1, hits, 30 - t) >= 0) {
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
        while (!e.isFiring() && t < 5) { e.update(0.01, false, false, 0, 30 - t); t += 0.01; assertTrue(e.isSpinning()); }
        assertEquals(PATH_AIM_MAX_S, t, 0.03);
    }

    @Test public void waitsBeforeTheBurstAndSpinsUpThen() {
        PathFollower f = new PathFollower(PathPlan.parse("50;60,-14,180,hsw3", 60, -13, Math.PI));
        PathEvents e = new PathEvents(f.plan(), f);
        for (double t = 0; t < 3 && f.getState() == PathFollower.State.DRIVING; t += 0.02) {       // an inch: it gets there soon
            f.update(0.02, 60, -13 - Math.min(1, t), Math.PI, 0, 0, 0, 12, new org.firstinspires.ftc.teamcode.subsystems.PodDirections(true));
            e.update(0.02, false, false, 0, 30);
        }
        assertEquals(PathFollower.State.AT_STOP, f.getState());
        double spins = 0, fires = 0;
        for (double t = 0; t < 5 && fires == 0; t += 0.01) {
            e.update(0.01, true, false, 0, 30);
            if (spins == 0 && e.isSpinning()) spins = t;
            if (e.isFiring()) fires = t;
        }
        assertEquals(3, fires, 0.1);
        assertEquals(3 - PATH_SPINUP_S, spins, 0.1);
    }

    /** The other robot stands in the way, or a wait is too long: it still gets to its end in time. */
    @Test public void leavesAStopWhenTheTimeRunsOut() {
        PathPlan plan = PathPlan.parse("100s;50,-50,180,hw40;-36,-59,180,h", 64, -13, Math.PI);
        assertTrue(plan.warning, plan.warning.contains("30 s"));
        for (PathSim.Robot r : PathSim.ALU) {
            PathSim.Trouble end = new PathSim.Trouble();
            end.stopAt = AUTO_STOP_S;
            PathSim.Result q = PathSim.drive(plan, r, end);
            assertTrue("" + q, q.cut);
            assertEquals("" + q, PathFollower.State.DONE, q.state);
            assertTrue("" + q, q.seconds > 26 && q.seconds < AUTO_STOP_S);
        }
    }
}
