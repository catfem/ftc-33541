package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.control.FlywheelModel;
import org.firstinspires.ftc.teamcode.tuning.BallReport;
import org.firstinspires.ftc.teamcode.tuning.BurstController;
import org.firstinspires.ftc.teamcode.tuning.ShooterGainStore;
import org.firstinspires.ftc.teamcode.tuning.ShotWindow;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.io.File;
import java.io.PrintWriter;
import java.util.Arrays;

import static org.firstinspires.ftc.teamcode.tuning.ShotWindow.HIGH;
import static org.firstinspires.ftc.teamcode.tuning.ShotWindow.IN;
import static org.firstinspires.ftc.teamcode.tuning.ShotWindow.LOW;
import static org.junit.Assert.*;

public class DistanceSpeedTest {
    private static final double WALL = SimShotDatabase.WALL_RANGE_IN;
    private boolean persist;
    private double now;

    @Before public void aWindowLearnedAtTheWall() throws Exception {
        persist = ShooterGainStore.persist;
        ShooterGainStore.persist = false;
        org.firstinspires.ftc.teamcode.tuning.AutoAdjust.forget();
        RobotConstants.SHOT_SPEED_BY_DISTANCE = true;
        window(0);
        BurstController.simClock = () -> now;
    }

    /** A saved scoring window, moved by this many rpm. */
    private static void window(int moved) throws Exception {
        File file = File.createTempFile("window", ".txt");
        file.deleteOnExit();
        try (PrintWriter w = new PrintWriter(file)) {
            for (int k = 0; k < 4; k++) for (int v = 4040; v <= 4760; v += 40)
                w.printf("obs A %s %d %d%n", v < 4140 ? "LOW" : v > 4660 ? "HIGH" : "IN", v + moved, k);
        }
        ShotWindow.simLoadFile = file;
    }

    @After public void restore() {
        ShooterGainStore.persist = persist;
        ShotWindow.simLoadFile = null;
        BurstController.simClock = null;
        RobotConstants.SHOT_SPEED_BY_DISTANCE = true;
    }

    @Test public void theWallKeepsItsTunedSpeedAndTheRestChangesSmoothly() {
        DistanceSpeed d = new DistanceSpeed();
        assertEquals(0, d.rpm(WALL, 0), 3);
        assertTrue(d.rpm(28, 0) > 100);                  // steep shot: faster up close
        assertTrue(d.rpm(40, 0) < -40);                  // slowest in the middle
        assertTrue(d.rpm(64, 45) > 150);                 // and faster again far out
        for (double bearing = -90; bearing <= 90; bearing += 5) for (double r = 10; r < 90; r += 0.5) {
            assertTrue(Math.abs(d.rpm(r, bearing)) <= 450);
            assertTrue(Math.abs(d.narrower(r, bearing)) <= 160);
            if (Math.abs(bearing) >= 80 || r <= 18 || r >= 74) assertEquals(0, d.rpm(r, bearing), 0);   // no shot from there: the wall's speeds
            assertEquals(d.rpm(r, bearing), d.rpm(r + 0.5, bearing), 40);
        }
        assertEquals(0, d.rpm(77, 86), 0);               // 23 Dec: INIT in the middle of the field, +294 rpm for 9 bursts
        assertEquals(0, d.rpm(40, 120), 0);              // behind the cell: nothing to follow
        assertEquals(0, d.narrower(WALL, 0), 3);
        assertTrue(d.narrower(34, 0) < -30);             // straight on and close the opening looks taller
        assertTrue(d.narrower(32, 60) > 60);             // from the side its roof comes down
        assertEquals(0, d.rpm(Double.NaN, 0), 0);
    }

    @Test public void aReportTeachesItsOwnDistanceAndNeverTheWall() {
        DistanceSpeed d = new DistanceSpeed();
        double at30 = d.rpm(30, 0), at34 = d.rpm(34, 0), at44 = d.rpm(44, 0), wall = d.rpm(WALL, 0);
        assertTrue(d.learn(30, 0, new int[]{LOW, LOW, LOW, LOW}) > 50);
        assertTrue(d.rpm(30, 0) > at30 + 50);
        assertTrue(d.rpm(34, 0) > at34);
        assertEquals(at44, d.rpm(44, 0), 0);
        d.undoLast();
        assertEquals(at30, d.rpm(30, 0), 0);
        d.learn(30, 0, new int[]{HIGH, HIGH, IN, IN});
        assertTrue(d.rpm(30, 0) < at30);
        d.undoLast();
        assertEquals(0, d.learn(30, 0, new int[]{IN, IN, IN, IN}), 0);
        assertEquals(0, d.learn(30, 0, new int[]{Integer.MIN_VALUE, Integer.MIN_VALUE, Integer.MIN_VALUE, Integer.MIN_VALUE}), 0);
        for (double r = 24; r <= 72; r += 1) for (int n = 0; n < 40; n++) d.learn(r, 0, new int[]{LOW, LOW, LOW, LOW});
        assertEquals(wall, d.rpm(WALL, 0), 25);          // only what the neighbours' line adds beside it
        assertTrue(d.rpm(30, 0) <= at30 + 600);
    }

    /** 48-52 in is the wall's distance, but from the side it is not the wall. */
    @Test public void aShotFromTheSideAtTheWallsDistanceLearnsToo() {
        DistanceSpeed d = new DistanceSpeed();
        double side = d.rpm(50, 35), other = d.rpm(50, -35), wall = d.rpm(WALL, 0), nearly = d.rpm(WALL, 9);
        assertTrue(d.learn(50, 35, new int[]{LOW, LOW, LOW, LOW}) > 60);
        assertTrue(d.rpm(50, 35) > side + 60);
        assertTrue(d.rpm(50, -35) > other + 60);
        assertEquals(wall, d.rpm(WALL, 0), 0);           // straight on nothing changes
        assertEquals(nearly, d.rpm(WALL, 9), 0);
        for (double b = 0; b < 40; b += 1) assertEquals(d.rpm(50, b), d.rpm(50, b + 1), 25);
        d.undoLast();
        assertEquals(side, d.rpm(50, 35), 0);
    }

    /** The speed is the scoring window's, moved by the distance: when reports move the window, it moves everywhere. */
    @Test public void theSpeedFollowsTheWindowAtEveryDistance() throws Exception {
        double[][] spots = {{Double.NaN, Double.NaN}, {WALL, 0}, {30, 0}, {40, -30}, {56, 45}};
        double[][] before = new double[spots.length][];
        for (int i = 0; i < spots.length; i++) before[i] = burst(spots[i][0], spots[i][1], false, null).getAims();
        window(-120);
        for (int i = 0; i < spots.length; i++) {
            double[] after = burst(spots[i][0], spots[i][1], false, null).getAims();
            for (int k = 0; k < 4; k++) assertEquals("spot " + i + " pollen " + (k + 1), before[i][k] - 120, after[k], 10);
        }
    }

    @Test public void everyPollensAimFollowsTheDistanceAndOnlyWhenItShould() {
        double[] wall = burst(WALL, 0, false, null).getAims(), off = burst(Double.NaN, Double.NaN, false, null).getAims();
        assertArrayEquals(off, wall, 3);                 // at the wall: exactly today's burst
        for (double[] spot : new double[][]{{30, 0}, {36, 20}, {40, -30}, {44, 0}, {56, 45}}) {
            double add = new DistanceSpeed().rpm(spot[0], spot[1]);
            double[] aims = burst(spot[0], spot[1], false, null).getAims();
            for (int k = 0; k < 4; k++) assertEquals(off[k] + add, aims[k], 1);
        }
        double[] y = burst(Double.NaN, Double.NaN, true, null).getAims();
        assertArrayEquals(y, burst(30, 0, true, null).getAims(), 0);
        RobotConstants.SHOT_SPEED_BY_DISTANCE = false;
        assertArrayEquals(off, burst(30, 0, false, null).getAims(), 0);
    }

    @Test public void reportsFromElsewhereLeaveTheWallWindowAlone() {
        BallReport.Status[] low = new BallReport.Status[4], high = new BallReport.Status[4];
        Arrays.fill(low, BallReport.Status.LOW);
        Arrays.fill(high, BallReport.Status.HIGH);
        BurstController b = burst(32, 0, false, low);
        String window = b.describeWindow(5000);
        double after = b.getDistanceRpm();
        assertTrue(after > new DistanceSpeed().rpm(32, 0) + 50);
        assertTrue(b.getLastAction(), b.getLastAction().contains("wall speeds unchanged"));
        b.applyReport(high);                             // a second report of the burst replaces the first
        assertTrue(b.getDistanceRpm() < new DistanceSpeed().rpm(32, 0));
        b.undoReport();
        assertEquals(new DistanceSpeed().rpm(32, 0), b.getDistanceRpm(), 1e-9);
        assertEquals(window, b.describeWindow(5000));

        BurstController w = burst(WALL, 0, false, low);  // from the wall: the window learns, the distance doesn't
        assertNotEquals(window, w.describeWindow(5000));
        w.setSpot(32, 0);
        assertEquals(new DistanceSpeed().rpm(32, 0), w.getDistanceRpm(), 1e-9);
        w.undoReport();
        assertEquals(window, w.describeWindow(5000));
    }

    /** The wall's speeds from somewhere else, or from nobody knows where: that says nothing about the wall. */
    @Test public void aBurstThatWasNotAtTheWallNeverTeachesTheWall() {
        BallReport.Status[] low = new BallReport.Status[4];
        Arrays.fill(low, BallReport.Status.LOW);
        RobotConstants.SHOT_SPEED_BY_DISTANCE = false;
        String window = new BurstController().describeWindow(5000);
        for (double[] spot : new double[][]{{65, 0}, {WALL, 60}, {Double.NaN, Double.NaN}}) {
            BurstController b = burst(spot[0], spot[1], false, null);
            String before = b.describeWindow(5000);
            b.applyReport(low);
            assertEquals(before, b.describeWindow(5000));
            assertTrue(b.getLastAction(), b.getLastAction().contains("NOT learned"));
            b.undoReport();
            assertEquals(before, b.describeWindow(5000));
            b.setSpot(65, 0);
            RobotConstants.SHOT_SPEED_BY_DISTANCE = true;
            assertEquals(new DistanceSpeed().rpm(65, 0), b.getDistanceRpm(), 1e-9);
            RobotConstants.SHOT_SPEED_BY_DISTANCE = false;
        }
        assertEquals(window, new BurstController().describeWindow(5000));
        BurstController w = burst(WALL, 0, false, null);     // at the wall it still learns with speed by distance off
        String before = w.describeWindow(5000);
        w.applyReport(low);
        assertNotEquals(before, w.describeWindow(5000));
    }

    /** On the robot the fit runs beside the drive loop; the loop goes on with the old window until the new one is there. */
    @Test public void aReportIsLearnedBesideTheDriveLoop() throws Exception {
        BallReport.Status[] low = new BallReport.Status[4], high = new BallReport.Status[4];
        Arrays.fill(low, BallReport.Status.LOW);
        Arrays.fill(high, BallReport.Status.HIGH);
        BurstController b = burst(WALL, 0, false, null);
        String before = b.describeWindow(5000);
        b.applyReport(high);                                 // the simulator's way: at once
        String after = b.describeWindow(5000);
        assertNotEquals(before, after);
        b.undoReport();
        assertEquals(before, b.describeWindow(5000));
        BurstController.simClock = null;                     // the robot's way
        long t0 = System.nanoTime();
        b.applyReport(low);
        b.applyReport(high);                                 // replaces it, perhaps before the first is learned
        double ms = (System.nanoTime() - t0) / 1e6;
        assertTrue("the loop waited " + ms + " ms", ms < 5);
        assertTrue(b.isLearning());
        assertEquals(before, b.describeWindow(5000));
        waitFor(b);
        assertEquals(after, b.describeWindow(5000));
        assertTrue(b.getLastAction(), b.getLastAction().contains("next aims"));
        b.undoReport();
        waitFor(b);
        assertEquals(before, b.describeWindow(5000));
        assertEquals("Undid the last report", b.getLastAction());
    }

    private static void waitFor(BurstController b) throws InterruptedException {
        for (int i = 0; i < 500 && b.isLearning(); i++) {
            Thread.sleep(10);
            b.update(200 + i, false, 0, 0, 0, 13, new FlywheelModel(), false, false);
        }
        assertFalse(b.isLearning());
    }

    /** Gamepad 1 dpad up four times: +200 on every pollen, not only on the screen. */
    @Test public void theDriversChangeGoesOntoEveryPollen() {
        double[] tuned = burst(WALL, 0, false, null).getAims();
        more = -150;
        double[] slower = burst(WALL, 0, false, null).getAims();
        for (int k = 0; k < 4; k++) assertEquals(tuned[k] - 150, slower[k], 1);
        more = 100;
        double[] faster = burst(WALL, 0, false, null).getAims();
        for (int k = 0; k < 4; k++) assertEquals(tuned[k] + 100, faster[k], 1);
    }
    private double more = 0;

    @Test public void aWeakBatteryTurnsTheLightRedWhereItCantReachTheSpeed() {
        ShotLight light = new ShotLight();
        double x = SimShotDatabase.CELL_OFFSET_IN + 30, y = SimShotDatabase.RED_INIT_Y;
        light.updateAnySpeed(4520, 0, x, y, Math.PI, true, null);
        assertTrue(light.describe(), light.isGreen());
        assertTrue(light.describe().contains("4520 rpm for here"));
        light.updateAnySpeed(4520, 200, x, y, Math.PI, true, null);
        assertFalse(light.isGreen());
        assertTrue(light.describe().contains("200 rpm short"));
    }

    @Test public void theLightIsGreenFromCloseInOutToTheWallForBothCellsAndAlliances() {
        for (int blue = 0; blue < 2; blue++) {
            ShotLight light = new ShotLight();
            if (blue == 1) light.toggleAlliance();
            for (int cell = 0; cell < 2; cell++) {
                double side = (blue == 1 ? -1 : 1) * (cell == 0 ? 1 : -1);
                double y = (blue == 1 ? -1 : 1) * SimShotDatabase.RED_INIT_Y;
                for (double r = 20; r <= WALL + 1; r += 0.25) {
                    double x = side * (SimShotDatabase.CELL_OFFSET_IN + r);
                    double[] spot = light.spot(x, y);
                    assertEquals(r, spot[0], 1e-9);
                    assertEquals(0, spot[1], 1e-9);
                    light.updateAnySpeed(4400, 0, x, y, 0, true, null);
                    if (r < 29.4) assertFalse(r + " in", light.isGreen());
                    if (r > 29.6) assertTrue(r + " in", light.isGreen());
                }
                // 30 in out at 40 deg counter-clockwise from the way the opening faces
                double a = Math.toRadians(40) + (side > 0 ? 0 : Math.PI);
                double[] spot = light.spot(side * SimShotDatabase.CELL_OFFSET_IN + 30 * Math.cos(a), y + 30 * Math.sin(a));
                assertEquals(30, spot[0], 1e-9);
                assertEquals(40, spot[1], 1e-9);
                light.nextCell();
            }
        }
    }

    /** One 4-pollen burst from this spot on a simulated flywheel, reported if st isn't null. */
    private BurstController burst(double range, double bearing, boolean far, BallReport.Status[] st) {
        now = 100;
        BurstController b = new BurstController();
        b.setPreset(far);
        b.setSpot(range, bearing);
        FlywheelModel model = new FlywheelModel();
        double rpm = 4000, power = 0, volts = 13, target = (far ? 4200 : 5000) + more, released = Double.NaN;
        boolean feeding = false;
        double[] recent = new double[4];
        Arrays.fill(recent, rpm);
        int out = 0;
        double lastOut = 1e9;
        for (int i = 0; i < 600 && b.getBurstsDone() == 0; i++) {
            now += 0.01;
            boolean held = now > 102 && now < lastOut + 0.4;     // the driver lets go after pollen 4
            if (now > lastOut + 0.4) feeding = false;
            if (held && b.startReady(now - 102, target)) feeding = true;
            boolean supply = feeding && !b.holdSupply();
            if (!supply) released = Double.NaN;
            else if (Double.isNaN(released)) released = now;
            rpm = model.predict(rpm, power, 0.01, volts);
            if (supply && now - released >= 0.09 && out < 4) {   // this pollen takes its speed
                rpm -= 330;
                if (++out == 4) lastOut = now;
                released = Double.NaN;
            }
            System.arraycopy(recent, 1, recent, 0, 3);           // the hub's speed is an average too
            recent[3] = rpm;
            double p = b.update(now, true, target, Arrays.stream(recent).average().orElse(rpm), power, volts, model, feeding, held);
            power = Double.isNaN(p) ? 0.9 : p;
        }
        assertEquals("the burst finished: " + b.getLastAction() + ", pollen out " + out + ", rpm " + rpm + ", feeding " + feeding, 1, b.getBurstsDone());
        if (st != null) b.applyReport(st);
        return b;
    }
}
