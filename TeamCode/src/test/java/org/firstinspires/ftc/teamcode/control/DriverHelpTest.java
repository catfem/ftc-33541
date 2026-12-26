package org.firstinspires.ftc.teamcode.control;

import org.junit.After;
import org.junit.Test;

import java.util.Random;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.*;

/** Soft walls, past the hives' legs, flat to the wall while loading, and the driver keeps the control (team, 26 Dec 2026). */
public class DriverHelpTest {

    @After public void normal() {
        HelpSim.on = HelpSim.walls = HelpSim.things = true;
        HelpSim.wrongX = HelpSim.wrongY = HelpSim.wrongH = 0;
    }

    private static final HelpSim.Stick TO_WALL = (t, x, y) -> new double[]{1, 0};

    private static HelpSim.Run with(PathSim.Robot r, double x, double y, double deg, double s, boolean loads, HelpSim.Stick stick) { return drive(true, r, x, y, deg, s, loads, stick); }
    private static HelpSim.Run without(PathSim.Robot r, double x, double y, double deg, double s, boolean loads, HelpSim.Stick stick) { return drive(false, r, x, y, deg, s, loads, stick); }
    private static HelpSim.Run drive(boolean on, PathSim.Robot r, double x, double y, double deg, double s, boolean loads, HelpSim.Stick stick) {
        HelpSim.on = on;
        return HelpSim.drive(r, x, y, deg, s, loads, stick);
    }

    /** The furthest it got to +x (in). */
    private static double furthest(HelpSim.Run r) {
        double most = -99;
        for (double[] q : r.trace) most = Math.max(most, q[1]);
        return most;
    }

    @Test public void fullStickAtAWallOnlyTouchesIt() {
        for (double from : new double[]{45, 20, 0}) for (double deg : new double[]{0, 30, 90, 180}) {
            double bang = 0, before = 0, later = 0;
            for (PathSim.Robot r : PathSim.ALU) {
                HelpSim.Run a = with(r, from, 5, deg, 2.4, false, TO_WALL), b = without(r, from, 5, deg, 2.4, false, TO_WALL);
                String what = from + ", " + deg + " deg, robot " + r.seed + ": ";
                assertTrue(what + a.wallIps, a.wallIps < 23);
                assertTrue(what + "it gets there", furthest(a) > furthest(b) - 0.4);
                double[] end = a.last();
                assertTrue(what + "and stays there: no bouncing", end[1] > furthest(a) - 0.6 && Math.abs(end[4]) < 1.5);
                assertTrue(what + "pushing still works: " + end[8] + " " + end[9], Math.abs(end[8]) + Math.abs(end[9]) > 0.4);
                bang += a.wallIps / 6;
                before += b.wallIps / 6;
                later += (a.when(1, furthest(a) - 0.6) - b.when(1, furthest(b) - 0.6)) / 6;
            }
            assertTrue(from + ", " + deg + ": " + bang + " instead of " + before, bang < 18 && bang < 0.5 * before);
            assertTrue(from + ", " + deg + ": " + later + " s later", later < 0.25);
        }
    }

    @Test public void aWallTwoInchesNearerThanItThinksIsStillSofter() {
        HelpSim.wrongX = -2;
        for (PathSim.Robot r : PathSim.ALU) {
            double a = with(r, 20, 5, 0, 2, false, TO_WALL).wallIps, b = without(r, 20, 5, 0, 2, false, TO_WALL).wallIps;
            assertTrue(a + " / " + b, a < 0.65 * b);
        }
    }

    /** Along a wall, away from it, in the open and under the hives the robot does exactly what the stick says. */
    @Test public void nothingElseChanges() {
        double[][] drives = {{62, 5, 0, -1, 0}, {-60, 0, 0, 1, 0}, {-60, 14.5, 0, 1, 0}, {60, -20, 30, -0.2, 0.9}, {57, -30, 90, 0, 1}};
        for (double[] d : drives) for (PathSim.Robot r : new PathSim.Robot[]{PathSim.ALU[0], PathSim.ALU[4]}) {
            HelpSim.Stick stick = (t, x, y) -> new double[]{d[3], d[4]};
            HelpSim.Run a = with(r, d[0], d[1], d[2], 1.2, false, stick), b = without(r, d[0], d[1], d[2], 1.2, false, stick);
            for (int k = 1; k < 4; k++) assertEquals(d[0] + ", " + d[1], b.last()[k], a.last()[k], 1e-9);
        }
        for (PathSim.Robot r : PathSim.ALU) {
            HelpSim.Stick slanted = (t, x, y) -> new double[]{Math.sqrt(0.5), Math.sqrt(0.5)};
            double a = with(r, 40, -45, 0, 2, false, slanted).last()[2], b = without(r, 40, -45, 0, 2, false, slanted).last()[2];
            assertTrue("slanted into the wall it goes along it at least as far: " + a + " / " + b, a > b - 0.5);
        }
    }

    @Test public void goesPastTheHivesLegs() {
        int hits = 0, before = 0, all = 0;
        double after = 0, afterWithout = 0;
        for (double deg : new double[]{0, 20, 45, 90}) for (double over : new double[]{1, 3, 5, 7}) for (PathSim.Robot r : PathSim.ALU) {
            double g = Math.toRadians(deg), out = Math.max(ROBOT_FRONT_IN * Math.sin(g), -ROBOT_BACK_IN * Math.sin(g)) + ROBOT_LEFT_IN * Math.cos(g);
            double y = 24.73 - 0.75 + over - out;
            HelpSim.Run a = with(r, -53, y, deg, 2.4, false, TO_WALL), b = without(r, -53, y, deg, 2.4, false, TO_WALL);
            String what = deg + " deg, " + over + " in over, robot " + r.seed;
            assertTrue(what + ": " + a.thingIps, a.thingIps < 27);
            // beside the way it drives with nothing there (not straight along x: DRIVE_STRAIGHT_DEG)
            HelpSim.things = false;
            HelpSim.Run open = without(r, -53, y, deg, 2.4, false, TO_WALL);
            HelpSim.things = true;
            double aside = 0;
            int k = 0;
            for (double[] q : a.trace) {
                if (q[1] >= 5) break;
                while (k < open.trace.size() - 1 && open.trace.get(k)[1] < q[1]) k++;
                aside = Math.max(aside, Math.abs(q[2] - open.trace.get(k)[2]));
            }
            assertTrue(what + ": goes aside " + aside, aside < over + HELP_LEG_CLEAR_IN + 12);
            if (a.thingIps > 5) hits++;
            if (b.thingIps > 5) before++;
            double ta = a.when(1, 5), tb = b.when(1, 5);
            after += Double.isNaN(ta) ? 2.4 : ta;
            afterWithout += Double.isNaN(tb) ? 2.4 : tb;
            all++;
        }
        assertTrue(hits + " hits of " + all + ", without help " + before, hits <= all / 8 && before > all / 2);
        assertTrue(after / all + " s, without help " + afterWithout / all, after < 0.85 * afterWithout);
    }

    @Test public void roundAFlowerWhileLoadingAlongTheWall() {
        for (double over : new double[]{1, 2.5, 3.8}) for (PathSim.Robot r : PathSim.ALU) {
            HelpSim.Run a = with(r, -60, 66.5 + over - ROBOT_LEFT_IN, 0, 2.2, true, TO_WALL);
            assertTrue(over + ", robot " + r.seed + ": " + a.thingIps + ", wall " + a.wallIps, a.thingIps < 20 && a.wallIps < 20);
            assertFalse("past it", Double.isNaN(a.when(1, -8)));
        }
    }

    /** With the stick straight at a flower the driver wants to go there; with the arms down it isn't in the way at all. */
    @Test public void straightAtAFlowerIsTheDriversWish() {
        DriverHelp help = new DriverHelp();
        for (double beside : new double[]{-3, 0, 3}) {
            double[] p = help.power(0.02, -24 + beside, 40, Math.PI / 2, 0, 30, 0, 1, 0, 12.5, false);
            assertEquals("not bent", 0, p[1], 1e-9);
            p = help.power(0.02, -24 + beside, 48, Math.PI / 2, 0, 15, 0, 0.6, 0, 12.5, true);
            assertArrayEquals("arms down", new double[]{0.6, 0}, p, 1e-9);
        }
        for (PathSim.Robot r : PathSim.ALU) assertTrue("soft", with(r, -24, 36, 90, 2, false, (t, x, y) -> new double[]{0, 1}).thingIps < 23);
    }

    @Test public void aSlowStickGoesWhereItSays() {
        DriverHelp help = new DriverHelp();
        double[] p = help.power(0.02, -33, 21, 0, 10, 0, 0, 0.45, 0, 12.5, false);
        assertArrayEquals(new double[]{0.45, 0}, p, 1e-9);
        p = help.power(0.02, -33, 21, 0, 10, 0, 0, 0.9, 0, 12.5, false);
        assertTrue("half stick and more: past the leg", p[1] < -0.2 && help.isBent());
        assertEquals("as fast as before", 0.9, Math.hypot(p[0], p[1]), 1e-9);
        p = new DriverHelp().power(0.02, -50, 21, 0, 40, 0, 0, 0.9, 0, 12.5, false);
        assertArrayEquals("still far away: the driver may steer", new double[]{0.9, 0}, p, 1e-9);
    }

    /** The robot isn't where it thinks: it is slowed once for a moment, then the driver drives on. */
    @Test public void neverStopsTheDriver() {
        HelpSim.walls = HelpSim.things = false;
        for (double wrong : new double[]{10, 20, 30}) for (PathSim.Robot r : PathSim.ALU) {
            HelpSim.wrongX = wrong;
            HelpSim.Run a = with(r, 20, 5, 0, 3, false, TO_WALL), b = without(r, 20, 5, 0, 3, false, TO_WALL);
            double slow = 0;
            for (int i = 1; i < a.trace.size(); i++) if (a.trace.get(i)[10] == 1) slow += a.trace.get(i)[0] - a.trace.get(i - 1)[0];
            assertTrue(wrong + " in wrong: held back for " + slow + " s", slow < 0.9);
            assertTrue("x " + a.last()[1] + " / " + b.last()[1], a.last()[1] > b.last()[1] - 60);
            assertEquals("full power again", 1, a.last()[8], 1e-9);
        }
    }

    @Test public void loadingItStandsFlatToTheWall() {
        for (double off : new double[]{-28, -12, 10, 25}) for (PathSim.Robot r : PathSim.ALU) {
            HelpSim.Run a = with(r, 45, 5, off, 1.6, true, (t, x, y) -> new double[]{0.8, 0});
            assertTrue(off + " deg: " + a.last()[3], Math.abs(a.last()[3]) < 2.5);
            for (double[] q : a.trace) if (q[1] >= furthest(a) - 0.7) { assertTrue(off + " deg, touches with " + q[3], Math.abs(q[3]) < 5); break; }
            assertTrue(a.wallIps < 23);
        }
        HelpSim.Run a = with(PathSim.ALU[0], 45, 5, 40, 1.6, true, (t, x, y) -> new double[]{0.8, 0});
        assertEquals("into a corner or slanted on purpose: left alone", 40, a.last()[3], 5);
    }

    @Test public void theRightStickHasTheLastWord() {
        DriverHelp help = new DriverHelp();
        double twenty = Math.toRadians(20), eight = Math.toRadians(8);
        assertEquals(-20, Math.toDegrees(help.turn(56, 0, twenty, 0, 0, true, false)), 1e-6);
        assertTrue("not loading", Double.isNaN(help.turn(56, 0, twenty, 0, 0, false, false)));
        assertTrue("not near a wall", Double.isNaN(help.turn(20, 0, twenty, 0, 0, true, false)));
        assertEquals("there soon", -20, Math.toDegrees(help.turn(44, 0, twenty, 40, 0, true, false)), 1e-6);
        assertTrue("turning", Double.isNaN(help.turn(56, 0, twenty, 0, 0, true, true)));
        assertTrue("turned by hand: it stays", Double.isNaN(help.turn(56, 0, twenty, 0, 0, true, false)));
        assertEquals("nearly flat by hand", -8, Math.toDegrees(help.turn(56, 0, eight, 0, 0, true, false)), 1e-6);
        help.turn(56, 0, twenty, 0, 0, false, false);
        assertEquals("the next loading", -20, Math.toDegrees(help.turn(56, 0, twenty, 0, 0, true, false)), 1e-6);
        assertEquals("its side at the wall", 15, Math.toDegrees(help.turn(56, 0, Math.toRadians(75), 0, 0, true, false)), 1e-6);
    }

    /** Anywhere on the field: a robot that stands is never moved by the help, no stick = no power, and never more power than asked for. */
    @Test public void itNeverDrivesByItself() {
        Random random = new Random(33541);
        DriverHelp help = new DriverHelp();
        for (int i = 0; i < 20000; i++) {
            double x = 144 * random.nextDouble() - 72, y = 144 * random.nextDouble() - 72, h = 2 * Math.PI * random.nextDouble();
            assertArrayEquals(new double[]{0, 0}, help.power(0.02, x, y, h, 0, 0, 0, 0, 0, 12.5, false), 1e-12);
            double a = 2 * Math.PI * random.nextDouble(), size = random.nextDouble(), f = size * Math.cos(a), l = size * Math.sin(a);
            double[] p = help.power(0.02, x, y, h, 0, 0, 0, f, l, 12.5, false);
            assertTrue("not against the stick: " + p[0] + " " + p[1], p[0] * f + p[1] * l >= -1e-9);
            assertTrue(Math.hypot(p[0], p[1]) <= size + 1e-9);
            double vx = 120 * random.nextDouble() - 60, vy = 120 * random.nextDouble() - 60;
            p = help.power(0.02, x, y, h, vx, vy, 4 * random.nextDouble() - 2, f, l, 10 + 3 * random.nextDouble(), random.nextBoolean());
            assertFalse(Double.isNaN(p[0]) || Double.isNaN(p[1]) || Math.abs(p[0]) > 1.5 || Math.abs(p[1]) > 1.5);
        }
    }
}
