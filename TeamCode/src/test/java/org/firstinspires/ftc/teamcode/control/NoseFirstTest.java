package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.junit.Test;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.firstinspires.ftc.teamcode.control.PathSim.IN;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

/** On a long drive at full stick the nearest end turns the way it drives (NoseFirst), and nothing else changes. */
public class NoseFirstTest {

    /** Full stick `way` deg from the driver's forward (+ = left), the robot at `heading` deg, held for `s` seconds: deg left to turn. */
    private static double after(NoseFirst n, double way, double heading, double size, boolean turning, boolean may, double from, double s) {
        double left = Double.NaN, a = Math.toRadians(way);
        for (double t = from; t <= from + s; t += 0.02) left = n.update(t, size * Math.cos(a), -size * Math.sin(a), turning, Math.toRadians(heading), may);
        return Math.toDegrees(left);
    }

    private static double hold(double way, double heading, double size, double s) { return after(new NoseFirst(), way, heading, size, false, true, 0, s); }

    @Test public void theNearestEndTurnsThatWay() {
        assertEquals("front, to the left", 40, hold(40, 0, 1, 0.6), 1e-6);
        assertEquals("front, to the right", -40, hold(-40, 0, 1, 0.6), 1e-6);
        assertEquals("back", -30, hold(150, 0, 1, 0.6), 1e-6);
        assertEquals("back, the other side", 30, hold(-150, 0, 1, 0.6), 1e-6);
        assertEquals("over 180 deg", 30, hold(-170, 160, 1, 0.6), 1e-6);
    }

    @Test public void shortDrivesSlowDrivesAndStraightOnesAreLeftAlone() {
        assertTrue("too short", Double.isNaN(hold(40, 0, 1, NOSE_AFTER_S - 0.05)));
        assertTrue("not full", Double.isNaN(hold(40, 0, 0.8, 2)));
        assertTrue("almost straight", Double.isNaN(hold(8, 0, 1, 2)));
        assertTrue("sideways", Double.isNaN(hold(90, 0, 1, 2)));
        assertTrue("nearly sideways", Double.isNaN(hold(75, 0, 1, 2)));
        assertTrue("something else needs the heading", Double.isNaN(after(new NoseFirst(), 40, 0, 1, false, false, 0, 2)));
    }

    @Test public void theRightStickStopsItUntilTheLeftOneIsLetGo() {
        NoseFirst n = new NoseFirst();
        assertEquals(40, after(n, 40, 0, 1, false, true, 0, 0.6), 1e-6);
        assertTrue(Double.isNaN(after(n, 40, 0, 1, true, true, 0.7, 0.1)));
        assertTrue("still held full", Double.isNaN(after(n, 40, 20, 1, false, true, 0.9, 2)));
        after(n, 40, 20, 0, false, true, 3, 0.05);
        assertEquals("a new drive", 20, after(n, 40, 20, 1, false, true, 3.1, 0.6), 1e-6);
    }

    @Test public void lettingGoOrLoadingStopsItAndItIsDoneWhenItFaces() {
        NoseFirst n = new NoseFirst();
        after(n, 40, 0, 1, false, true, 0, 0.6);
        assertTrue("let go", Double.isNaN(after(n, 40, 10, 0.5, false, true, 0.7, 0)));
        assertTrue("it waits again", Double.isNaN(after(n, 40, 10, 1, false, true, 0.8, 0.2)));
        assertEquals(30, after(n, 40, 10, 1, false, true, 0.8, 0.6), 1e-6);
        assertTrue("faces it", Double.isNaN(after(n, 40, 38, 1, false, true, 1.5, 0)));
        assertTrue("a few degrees off don't start it again", Double.isNaN(after(n, 40, 32, 1, false, true, 1.6, 1)));
        assertEquals("the driver steers on", 20, after(n, 60, 40, 1, false, true, 2.7, 0), 1e-6);
    }

    /** One drive of 2.4 s at full stick across the field: {in along the way, in beside it, deg off at the end, fastest turn (rad/s), deg turned in the first 0.45 s}. */
    private static double[] drive(PathSim.Robot r, double off, boolean on) {
        NoseFirst nose = new NoseFirst();
        TurnLoop turnLoop = new TurnLoop();
        double way = Math.PI / 4, start = way - Math.toRadians(off), keep = start, volts = r.voc, next = 0, fastest = 0, early = 0;
        double[] b = {-48 * IN, -48 * IN, start, 0, 0, 0}, ww = new double[4], u = new double[4];
        for (double t = 0; t < 2.4; t += 0.0005) {
            if (t >= next) {
                next += r.loop;
                double left = nose.update(t, Math.cos(way), -Math.sin(way), false, b[2], on);
                if (!Double.isNaN(left)) keep = b[2] + left;
                double turn = -turnLoop.power(PathPlan.wrap(keep - b[2]), b[5], 0, true, false, Double.isNaN(left) ? TURN_MAX : NOSE_RATE, r.loop);
                double f = Math.cos(way - b[2]), s = -Math.sin(way - b[2]);
                if (Double.isNaN(left)) { double[] p = DriveAssist.straighten(f, s, Math.toRadians(DRIVE_STRAIGHT_DEG)); f = p[0]; s = p[1]; }
                turn -= DRIVE_YAW_FF * s / Math.max(1, Math.abs(f) + Math.abs(s) + Math.abs(turn));
                Drivetrain.mix(f, s, turn, DRIVE_IDLE_TURN, u);
            }
            volts = PathSim.battery(r, u, ww, volts, null);
            PathSim.step(r, b, ww, u, volts, 0, 0);
            fastest = Math.max(fastest, Math.abs(b[5]));
            if (t < NOSE_AFTER_S) early = Math.max(early, Math.abs(Math.toDegrees(b[2] - start)));
        }
        double x = b[0] / IN + 48, y = b[1] / IN + 48, left = Math.toDegrees(PathPlan.wrap(way - b[2]));
        return new double[]{(x + y) / Math.sqrt(2), Math.abs(y - x) / Math.sqrt(2), Math.min(Math.abs(left), 180 - Math.abs(left)), fastest, early};
    }

    @Test public void aLongDriveGetsFurther() {
        for (double off : new double[]{-150, -45, 30, 45, 60, 135}) {
            double with = 0, without = 0;
            for (PathSim.Robot r : PathSim.ALU) {
                double[] a = drive(r, off, true), b = drive(r, off, false);
                String what = off + " deg, robot " + r.seed + ": ";
                assertTrue(what + "faces the way it drives, off " + a[2], a[2] < 6);
                assertTrue(what + "turned " + a[3] + " rad/s", a[3] < NOSE_RATE + 1.2);
                assertTrue(what + "turned early " + a[4], a[4] < 8);
                assertTrue(what + a[1] + " in beside the way", a[1] < Math.max(8, b[1] + 2));
                assertTrue(what + a[0] + " in, without it " + b[0], a[0] > b[0]);
                with += a[0];
                without += b[0];
            }
            assertTrue(off + " deg: " + with + " / " + without, with > 1.03 * without);
        }
    }
}
