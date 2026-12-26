package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.subsystems.PodDirections;
import org.firstinspires.ftc.teamcode.subsystems.ShotZone;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.assertArrayEquals;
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
                for (double[] b : q.bursts) assertTrue(what + " " + java.util.Arrays.toString(b), b[5] < 3 && b[4] >= loads(plan) && b[8] == 0);
            }
        }
    }

    /** Pollen in every load: 4; 3 where it waits only 1 s at the wall (as on the robot, 25 Dec: 3 in 0.7 s). */
    private static int loads(PathPlan plan) {
        for (int k = 0; k < plan.stops.length; k++) if (plan.press[k] > 0 && plan.waits[k] < 2) return 3;
        return 4;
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
                    assertTrue(burst, b[6] < 1.7);                        // where it was drawn: 1.5, and the position is 20 ms old
                    // inside the window (low edge 4140); a battery pulled below 9 V can't keep the speed whatever the code does
                    assertTrue(burst, b[7] > (q.minVolts > 9 ? 4190 : 4090));
                    assertEquals(burst, 0, b[8], 0);                      // all 4 are out before it drives on
                    assertTrue(burst, b[4] >= loads(plan));               // and counted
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

    /** Team, 25 Dec: "auto now goes too soft on some position, not achieving it". Where it loads at a wall or a flower it pushes until it touches. */
    @Test public void pushesWhereItLoadsAtAWall() {
        PathPlan two = Auto.READY.get(5).plan(), blue = Auto.READY.get(5).forAlliance(true).plan();
        for (PathPlan plan : new PathPlan[]{two, blue}) {
            StringBuilder s = new StringBuilder();
            for (int k = 0; k < plan.stops.length; k++) if (plan.press[k] > 0) s.append(Math.round(Math.abs(plan.x[plan.stops[k]]))).append(plan.press[k] == PATH_PRESS_POWER ? " wall " : " flower ");
            assertEquals("61 wall 57 flower ", s.toString());
        }
        for (String open : new String[]{"100;40,-50,0,h;30,-50,0,hiw2", "100;50,-55,0,h;61,-55,0,hw2", "100;50,-55,0,h;61,-55,0,hi", "100;50,-55,0,h;61,-55,0,hsw2", "100;50,-55,180,h;61,-55,180,hiw2"})
            for (double p : PathPlan.parse(open, 60, -50, 0).press) assertEquals(open, 0, p, 0);      // on the floor, no intake, no wait, a burst, its back to the wall

        PathFollower f = at("61,-50,0,hiw2", 61, -50, 0);
        assertArrayEquals("no side wall near", new double[]{PATH_PRESS_POWER, 0}, f.press(62, -50, 0, false), 0);
        assertArrayEquals(new double[]{-PATH_BUMP_POWER, 0}, f.press(62, -50, 0, true), 0);
        assertNull("nothing there: it doesn't drive off", f.press(61 + PATH_PRESS_IN, -50, 0, false));
        f.goOn();
        assertNull(f.press(62, -50, 0, false));
        assertArrayEquals("a flower: only the motors off", new double[]{0, 0}, at("-57,-24,180,hiaw4", -57, -24, Math.PI).press(-57.5, -24, Math.PI, true), 0);
    }

    /** It waits at this point now. */
    private static PathFollower at(String point, double x, double y, double h) {
        PathFollower f = new PathFollower(PathPlan.parse("50;" + point, x - Math.cos(h), y, h));
        for (double t = 0; t < 9 && (f.getState() == PathFollower.State.DRIVING || f.plan().lowerS[f.getStop()] > 0); t += 0.02) {
            if (f.getState() == PathFollower.State.AT_STOP) f.goOn();                            // the flower arms are down
            f.update(0.02, x - Math.cos(h) * (1 - Math.min(1, t)), y, h, 0, 0, 0, 12, new PodDirections(true));
        }
        assertEquals(PathFollower.State.AT_STOP, f.getState());
        return f;
    }

    /** The garden's last pollen lies in the corner (25 Dec: 3 of 4 were loaded): there it pushes to the side wall too, whichever side that is. */
    @Test public void inACornerItPushesToTheSideToo() {
        assertArrayEquals("right", new double[]{PATH_PRESS_POWER, -PATH_PRESS_SIDE_POWER}, at("61,-63,0,hiw2", 61, -63, 0).press(61, -63, 0, false), 0);
        assertArrayEquals("left", new double[]{PATH_PRESS_POWER, PATH_PRESS_SIDE_POWER}, at("61,63,0,hiw2", 61, 63, 0).press(61, 63, 0, false), 0);
        assertArrayEquals("blue", new double[]{PATH_PRESS_POWER, -PATH_PRESS_SIDE_POWER}, at("-61,63,180,hiw2", -61, 63, Math.PI).press(-61, 63, Math.PI, false), 0);
        assertArrayEquals("no wall there after all: it doesn't slide away", new double[]{PATH_PRESS_POWER, 0},
                at("61,-63,0,hiw2", 61, -63, 0).press(61, -63 - PATH_PRESS_IN, 0, false), 0);
        for (double p : Auto.READY.get(5).plan().side) assertTrue("" + p, p == 0 || p == -PATH_PRESS_SIDE_POWER);
    }

    /** Pushing steadily got 1 pollen in 4 s out of a flower (25 Dec 12:18), the drivers let go in between. As long as balls come in it just pushes. */
    @Test public void letsGoAndPushesAgainWhenNoBallComes() {
        PathFollower f = at("-57,-24,180,hiaw4", -57, -24, Math.PI);
        PathEvents e = new PathEvents(f.plan(), f);
        double pushS = 0, most = 0, offS = 0;
        int off = 0;
        boolean before = false;
        for (double t = 0; t < 3.8; t += 0.02) {
            int balls = t < 1.1 ? (int) (t / 0.28) : 3;                                          // one every 0.28 s, the last at 0.84 s
            e.update(0.02, false, false, 0, 20, balls);
            if (!e.isPressing()) continue;
            boolean now = e.isLettingGo();
            if (t < 1.1) assertFalse("" + t, now);
            if (now && !before) { off++; most = Math.max(most, pushS); pushS = 0; }
            if (now) offS += 0.02; else pushS += 0.02;
            before = now;
        }
        assertEquals("a flower: shorter pushes", 5, off);
        assertEquals(5 * PATH_BUMP_S, offS, 0.12);
        assertTrue("" + most, most < 0.84 + PATH_BUMP_FLOWER_AFTER_S + 0.1);

        f = new PathFollower(PathPlan.parse("50;61,-50,0,hiw4", 49, -50, 0));
        for (double t = 0; t < 9 && f.getState() == PathFollower.State.DRIVING; t += 0.02) f.update(0.02, 49 + 12 * Math.min(1, t), -50, 0, 0, 0, 0, 12, new PodDirections(true));
        e = new PathEvents(f.plan(), f);
        for (double t = 0; t < PATH_BUMP_AFTER_S - 0.05; t += 0.02) {
            e.update(0.02, false, false, 0, 20, 0);
            assertTrue("a wall: as long as before, " + t, e.isPressing() && !e.isLettingGo());
        }
    }

    /** The Autos of 25 Dec 13:20 and 13:30 got 1 and 2 pollen in 4 s at the flower, only when a new push began: shorter pushes and up to 8 s get the load. */
    @Test public void getsTheFlowersPollenWithNewPushes() {
        double push = PATH_BUMP_FLOWER_AFTER_S;
        PathPlan two = Auto.READY.get(5).plan(), old = PathPlan.parse(Auto.READY.get(5).path.replace("hiaw8", "hiaw4"), 64, -13, Math.PI);
        for (PathSim.Robot r : PathSim.ALU) {
            PathSim.Trouble w = new PathSim.Trouble();
            w.flowerPushes = 3.3;
            w.stopAt = AUTO_STOP_S - 0.3;
            PathSim.Result now = PathSim.drive(two, r, w), before;
            try {
                PATH_BUMP_FLOWER_AFTER_S = PATH_BUMP_AFTER_S;
                before = PathSim.drive(old, r, w);
            } finally {
                PATH_BUMP_FLOWER_AFTER_S = push;
            }
            assertTrue("" + before, before.bursts.get(2)[4] >= 1 && before.bursts.get(2)[4] <= 2);
            assertEquals("" + now, 4, now.bursts.get(2)[4], 0);
            assertEquals("" + now, PathFollower.State.DONE, now.state);
        }
    }

    /** Late (a start delay, a slow robot) it stops loading early enough: what is in is shot, and it parks. */
    @Test public void keepsTheTimeToShootWhatItLoaded() {
        PathPlan two = Auto.READY.get(5).plan();
        assertEquals("nothing to shoot any more", 0, two.toShoot(two.stops.length - 1), 0);
        assertTrue("" + two.toShoot(4), two.toShoot(4) > two.driveAfter[4] + 1.5 && two.toShoot(4) < 6);
        for (double late : new double[]{2, 4, 6}) for (PathSim.Robot r : PathSim.ALU) {
            PathSim.Trouble w = new PathSim.Trouble();
            w.flowerPushes = 5;
            w.stopAt = AUTO_STOP_S - 0.3 - late;
            PathSim.Result q = PathSim.drive(two, r, w);
            double[] last = q.bursts.get(2);
            assertEquals(late + " " + q, PathFollower.State.DONE, q.state);
            assertTrue(late + " " + q + " " + last[4], last[4] >= 1 && last[8] == 0);
        }
    }

    /** The position can be 2 in wrong, either way (the camera, 25 Dec): it touches, in the garden its side too, gets 4 every time, and isn't slower. */
    @Test public void loadsEverythingEvenIfThePositionIsWrong() {
        PathPlan two = Auto.READY.get(5).plan();
        double seconds = 0, wrongSeconds = 0;
        for (double wrong : new double[]{0, 2, -2}) for (PathSim.Robot r : PathSim.ALU) {
            PathSim.Trouble w = new PathSim.Trouble();
            w.wrongX = wrong;
            w.wrongY = 0.75 * wrong;
            PathSim.Result q = PathSim.drive(two, r, w);
            String what = wrong + " in wrong: " + q + " touches " + q.touchS + " s, hits at " + q.hitIps + " in/s, " + q.besideIn + " in beside it";
            assertEquals(what, PathFollower.State.DONE, q.state);
            assertTrue(what, q.touchS > 2 && q.hitIps < 32 && q.besideIn < w.cornerIn);
            for (double[] b : q.bursts) assertEquals(what, 4, b[4], 0);
            if (wrong == 0) seconds += q.seconds;
            else wrongSeconds += q.seconds / 2;
        }
        assertTrue(seconds + " " + wrongSeconds, seconds / PathSim.ALU.length < 21 && wrongSeconds < seconds + 1.5 * PathSim.ALU.length);
    }

    /** Without the push (as on 25 Dec 11:42, with the way of that day) it stops short of the wall, and the balls stay out. */
    @Test public void withoutThePushItStopsShort() {
        double wall = PATH_PRESS_POWER, flower = PATH_PRESS_FLOWER_POWER, side = PATH_PRESS_SIDE_POWER, bump = PATH_BUMP_S;
        try {
            PATH_PRESS_SIDE_POWER = PATH_BUMP_S = 0;
            PATH_PRESS_POWER = PATH_PRESS_FLOWER_POWER = 1e-9;                                 // (the simulator still waits for the touch)
            int missing = 0;
            PathPlan old = PathPlan.parse(Auto.READY.get(5).path.replace("48,-57,0,h;61,-63,", "48,-55,0,h;61,-62,"), 64, -13, Math.PI);
            for (PathSim.Robot r : PathSim.ALU) for (double[] b : PathSim.drive(old, r, NONE).bursts) missing += b[4] < 4 ? 1 : 0;
            assertTrue("" + missing, missing >= 3);
        } finally {
            PATH_PRESS_POWER = wall;
            PATH_PRESS_FLOWER_POWER = flower;
            PATH_PRESS_SIDE_POWER = side;
            PATH_BUMP_S = bump;
        }
    }

    /** Inches between the four flowers and the robot, if it reaches this far to the front ({t, x, y, heading (deg)}). */
    private static double toFlower(double[] q, double front) {
        double c = Math.cos(Math.toRadians(q[3])), s = Math.sin(Math.toRadians(q[3])), least = 99;
        for (double[] f : PathPlan.things()) for (int k = 0; f[2] == f[3] && k < 9; k++) {
            double dx = f[0] + (k % 3 - 1) * f[2] - q[1], dy = f[1] + (k / 3 - 1) * f[3] - q[2], ahead = dx * c + dy * s, left = -dx * s + dy * c;
            least = Math.min(least, Math.hypot(Math.max(0, Math.max(ahead - front, -ROBOT_BACK_IN - ahead)), Math.max(0, Math.abs(left) - ROBOT_LEFT_IN)));
        }
        return least;
    }

    /** Team, 25 Dec: a distance, arms down, then in, get the balls, out, arms up. {visits, least room on the way down, on the way up, most degrees off the flower} */
    private static double[] flowers(PathSim.Result q) {
        double downAt = -1, upAt = -99, roomDown = 99, roomUp = 99, crooked = 0;
        int visits = 0;
        for (double[] t : q.trace) {
            boolean down = t[14] > 0;
            if (down && downAt < 0) downAt = t[0];
            if (!down && downAt >= 0) { downAt = -1; upAt = t[0]; visits++; }
            if (down && t[0] - downAt < FLOWER_DOWN_S) roomDown = Math.min(roomDown, toFlower(t, ROBOT_FRONT_SWING_IN));
            if (!down && t[0] - upAt < FLOWER_RELEASE_S) roomUp = Math.min(roomUp, toFlower(t, ROBOT_FRONT_SWING_IN));
            if (down && toFlower(t, ROBOT_FRONT_ARMS_IN) < 0.5) crooked = Math.max(crooked, Math.abs(PathPlan.wrap(Math.toRadians(t[3]) * 2)) / 2);   // from the next 180 degrees
        }
        return new double[]{visits, roomDown, roomUp, Math.toDegrees(crooked)};
    }

    @Test public void atAFlowerTheArmsGoDownFirstAndUpLast() {
        // turns right before the flower and forgets to drive back out straight: it still stops, and lifts them only when it is clear
        PathPlan drawn = PathPlan.parse("100s;-48,-22,16,h,12,-40,-30,-58;-46,-24,180,h;-57,-24,180,hiaw3;-46,-24,180,h;-40,-40,180,h", 64, -13, Math.PI);
        PathPlan two = Auto.READY.get(5).plan(), twoBlue = Auto.READY.get(5).forAlliance(true).plan();
        // straight at it: it stands there until they are down
        PathPlan straight = PathPlan.parse("100;-30,-40,180,h,20,-50;-45,-24,180,h;-57,-24,180,hiaw3;-40,-24,180,h", 64, -50, Math.PI);
        for (PathPlan plan : new PathPlan[]{drawn, straight, two, twoBlue}) for (PathSim.Robot r : PathSim.ALU) {
            PathSim.Result q = PathSim.drive(plan, r, NONE);
            double[] f = flowers(q);
            String what = q + " " + java.util.Arrays.toString(f);
            assertEquals(what, 1, f[0], 0);
            assertTrue(what, f[1] > 1.5 && f[2] > (plan == two || plan == twoBlue ? 1.5 : 0.7) && f[3] < 10);
            assertTrue(what, q.doing.contains("ARMS DOWN") || plan != straight);
        }
    }

    @Test public void stopsBeforeAFlowerUntilTheArmsAreDown() {
        PathPlan plan = PathPlan.parse("50;-46,-24,180,h;-57,-24,180,hiaw3;-30,-24,180,h", -20, -40, Math.PI);
        assertEquals(2, plan.stops.length);                                                     // before the flower, and at it
        assertTrue(plan.lowerS[0] > 0.3 && plan.lowerS[0] <= FLOWER_DOWN_S && plan.waits[0] == 0 && plan.lowerS[1] == 0);
        double away = plan.x[plan.stops[0]] + 69.25;
        assertTrue("" + away, away > ROBOT_FRONT_SWING_IN + 2.75 + 2 && away < 22.5);
        int up = plan.stops[1];
        while (plan.arms[up]) up++;
        assertTrue("" + plan.x[up], plan.x[up] + 69.25 > ROBOT_FRONT_SWING_IN + 2.75);          // they stay down until there is room
        assertTrue(plan.warning, plan.warning.isEmpty());
        // no room: too near when they go down; or it would turn with them into the flower
        String near = PathPlan.parse("50;-52,-24,180,h;-57,-24,180,hiaw3", -30, -40, Math.PI).warning;
        assertTrue(near, near.contains("no room to lower the flower arms"));
        String turns = PathPlan.parse("50;-44,-24,90,h;-57,-24,180,hiaw3", -30, -40, Math.PI).warning;
        assertTrue(turns, turns.contains("flower"));
        // arms down away from the flowers: nothing to stop for
        assertEquals(0, PathPlan.parse("50;0,-50,180,ha;-20,-50,180,h", 40, -50, Math.PI).stops.length);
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
        assertTrue("" + third, third >= 1);                                                     // the stops before the flowers cost it 1.2 s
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
                assertEquals(what, 3, q.bursts.size());             // the slowest robot ends 0.05 s around the time guard: it may be "cut", but nothing is left out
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
