package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.subsystems.PodDirections;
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
                if (plan.length() > 0) assertTrue(what, q.end < endOk(plan) && q.worst < 13);  // (no path: it shoots from where it stands)
                for (double[] b : q.bursts) assertTrue(what + " " + java.util.Arrays.toString(b), b[5] < 3 && b[4] == 4);
            }
        }
    }

    /** How far beside its last point it may end (in): a parked robot 1.5; after a burst it stops being held, and the speed followed the real distance anyway. */
    private static double endOk(PathPlan plan) { return plan.stops.length > 0 && plan.stops[plan.stops.length - 1] == plan.n - 1 ? 2.5 : 1.5; }

    @Test public void wholeAutosShootEverythingAndGetThere() {
        java.util.List<String[]> all = PathSim.ready();
        all.addAll(java.util.Arrays.asList(PathSim.AUTOS));
        for (String[] a : all) {
            PathPlan plan = PathSim.plan(a);
            assertEquals(a[0], a[0].startsWith("3 tips") ? "needs longer than the 30 s of Auto" : "", plan.warning);
            for (PathSim.Robot r : PathSim.ALU) {
                PathSim.Result q = PathSim.drive(plan, r, NONE);
                String what = a[0] + ": " + q;
                assertEquals(what, PathFollower.State.DONE, q.state);
                assertEquals(what, plan.bursts(), q.bursts.size());
                assertTrue(what, q.end < endOk(plan) && q.worst < 3);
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

    /** At a stop where it loads (3 s at most), then on to the shooting point: the events only. balls(t) = what the color sensor counts, -1 = nothing. */
    private static double[] loading(java.util.function.DoubleUnaryOperator balls) {
        PathFollower f = new PathFollower(PathPlan.parse("50;50,-13,180,hiw3;10,-54,180,hs", 60, -13, Math.PI));
        PathEvents e = new PathEvents(f.plan(), f);
        PodDirections pods = new PodDirections(true);
        double left = -1, off = -1, spins = -1;
        for (double t = 0, there = -1; t < 9 && spins < 0; t += 0.02) {
            boolean stands = f.getState() == PathFollower.State.AT_STOP;
            if (stands && there < 0) there = t;
            double way = left < 0 ? 0 : Math.min(1, (t - there - left) / 3);                    // 10 in in a second, then the rest in 3
            if (!stands) f.update(0.02, left < 0 ? 60 - 10 * Math.min(1, t) : 50 - 40 * way, -13 - 41 * way, Math.PI, 0, 0, 0, 12, pods);
            e.update(0.02, false, false, 0, 30, (int) balls.applyAsDouble(there < 0 ? 0 : t - there));
            assertFalse(e.isLoading() && e.isSpinning());
            if (there >= 0 && left < 0 && f.getState() == PathFollower.State.DRIVING) left = t - there;
            if (left >= 0 && off < 0 && !e.isLoading()) off = t - there - left;
            if (e.isSpinning()) spins = t - there - left;
        }
        return new double[]{left, off, spins};
    }

    @Test public void leavesWhenItIsFullAndLoadsOnWhenItIsNot() {
        double[] full = loading(t -> Math.min(4, Math.floor(t / 0.3)));                         // the 4th after 1.2 s
        assertEquals(1.2, full[0], 0.1);
        assertEquals(PATH_INTAKE_MORE_S, full[1], 0.1);
        double[] three = loading(t -> Math.min(3, Math.floor(t / 0.3)));
        assertEquals(3, three[0], 0.1);
        assertTrue("" + three[1], three[1] > PATH_INTAKE_MORE_S + 0.3);                         // the intake runs on ...
        assertEquals(three[1], three[2], 0.05);                                                 // ... until the flywheel must start
        assertEquals(full[2], three[2], 0.05);                                                  // and that isn't later
        double[] gaps = loading(t -> t % 0.1 < 0.03 ? -1 : Math.min(3, Math.floor(t / 0.3)));   // a reading fails now and then
        assertEquals(three[1], gaps[1], 0.05);
        double[] none = loading(t -> -1);                                                       // no sensor: as before
        assertEquals(3, none[0], 0.1);
        assertEquals(PATH_INTAKE_MORE_S, none[1], 0.1);
    }

    /** 3 tips alone: it uses up Auto. Never later than the stop, 2 tips are always done, and the third isn't promised. */
    @Test public void moreTipsWithinTheTime() {
        PathPlan two = Auto.READY.get(5).plan(), three = Auto.READY.get(6).plan();
        int third = 0;
        for (PathSim.Robot r : PathSim.ALU) {
            PathSim.Trouble end = new PathSim.Trouble();
            end.stopAt = AUTO_STOP_S - 0.3;                                                     // the OpMode's first loop comes 0.3 s after START
            PathSim.Result q = PathSim.drive(two, r, end);
            assertTrue("" + q, q.state == PathFollower.State.DONE && !q.cut && q.seconds < 23);
            q = PathSim.drive(three, r, end);
            assertTrue("" + q, q.seconds <= AUTO_STOP_S);
            assertTrue("" + q, q.bursts.size() >= 4 && q.bursts.get(1)[4] == 4 && q.bursts.get(2)[4] == 4 && q.bursts.get(2)[3] < 22);
            if (q.bursts.size() == 5 && q.trace.get(q.trace.size() - 1)[13] >= 3 || q.state == PathFollower.State.DONE) third++;
        }
        assertTrue("" + third, third >= 2);
    }

    /** Without the color sensor, and with only 3 pollen at every place: it still gets everywhere, and shoots what it has. */
    @Test public void getsThereWithoutTheSensorAndWithFewerPollen() {
        PathPlan two = Auto.READY.get(5).plan();
        for (int k = 0; k < 2; k++) {
            PathSim.Trouble less = new PathSim.Trouble();
            less.stopAt = AUTO_STOP_S - 0.3;
            if (k == 0) less.sensor = false;
            else less.there = 3;
            for (PathSim.Robot r : PathSim.ALU) {
                PathSim.Result q = PathSim.drive(two, r, less);
                String what = k + ": " + q;
                assertEquals(what, PathFollower.State.DONE, q.state);
                assertFalse(what, q.cut);
                for (double[] b : q.bursts) assertEquals(what, 0, b[8], 0);
            }
        }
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
