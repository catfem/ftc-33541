package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.control.FlywheelModel;
import org.firstinspires.ftc.teamcode.tuning.AutoAdjust;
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

/** Bursts shot while driving learn for themselves (team, 25 Dec 2026). */
public class DrivingSpeedTest {
    private boolean persist;
    private double now;

    @Before public void aWindowLearnedAtTheWall() throws Exception {
        persist = ShooterGainStore.persist;
        ShooterGainStore.persist = false;
        AutoAdjust.forget();
        RobotConstants.SHOT_SPEED_BY_DISTANCE = true;
        File file = File.createTempFile("window", ".txt");
        file.deleteOnExit();
        try (PrintWriter w = new PrintWriter(file)) {
            for (int k = 0; k < 4; k++) for (int v = 4040; v <= 4760; v += 40) w.printf("obs A %s %d %d%n", v < 4140 ? "LOW" : v > 4660 ? "HIGH" : "IN", v, k);
        }
        ShotWindow.simLoadFile = file;
        BurstController.simClock = () -> now;
    }

    @After public void restore() {
        ShooterGainStore.persist = persist;
        ShotWindow.simLoadFile = null;
        BurstController.simClock = null;
    }

    private static ShotWindow window() {
        ShotWindow w = new ShotWindow();
        w.load();
        return w;
    }

    /** One burst from there at that speed, every pollen this much off the window's middle, reported like this. */
    private static void report(DrivingSpeed d, double range, double to, double left, double off, int code) {
        double[][] spots = new double[4][];
        double[] exits = new double[4];
        int[] codes = new int[4];
        Arrays.fill(spots, new double[]{range, 0, to, left});
        Arrays.fill(exits, 4400 + new DistanceSpeed().rpm(range, 0) + DrivingShot.rpm(range, to) + off);
        Arrays.fill(codes, code);
        assertEquals(DrivingSpeed.drove(to, left) ? 4 : 0, d.learn(spots, codes, exits));
        d.fit(window(), new DistanceSpeed());
    }

    @Test public void standingItIsNothingAndWithoutReportsToo() {
        DrivingSpeed d = new DrivingSpeed();
        assertEquals(0, d.rpm(40, 16, 0), 0);
        for (int i = 0; i < 3; i++) report(d, 40, 0, 7, 0, LOW);
        assertEquals(0, d.rpm(40, 0, 0), 0);
        assertEquals(0, d.rpm(Double.NaN, 5, 5), 0);
        assertTrue("half the lead, half of this: " + d.rpm(40, 0, 2) + " " + d.rpm(40, 0, 4), Math.abs(d.rpm(40, 0, 2) - d.rpm(40, 0, 4) / 2) < 1e-9);
    }

    @Test public void lowMakesItFasterHighSlowerAndInKeepsIt() {
        for (double[] way : new double[][]{{0, 7}, {0, -7}, {7, 0}, {-7, 0}, {5, -5}}) {
            DrivingSpeed low = new DrivingSpeed(), high = new DrivingSpeed(), in = new DrivingSpeed();
            for (int i = 0; i < 2; i++) {
                report(low, 36, way[0], way[1], 0, LOW);
                report(high, 36, way[0], way[1], 0, HIGH);
                report(in, 36, way[0], way[1], 0, IN);
            }
            String what = way[0] + ", " + way[1] + ": " + low.rpm(36, way[0], way[1]) + " " + high.rpm(36, way[0], way[1]) + " " + in.rpm(36, way[0], way[1]);
            assertTrue(what, low.rpm(36, way[0], way[1]) > 60);
            assertTrue(what, high.rpm(36, way[0], way[1]) < -20);
            assertEquals(what, 0, in.rpm(36, way[0], way[1]), 25);
        }
    }

    /** At the hive too low and away from it too high: that is ALONG, and sideways stays right. */
    @Test public void atTheHiveAndAwayFromItAreOpposites() {
        DrivingSpeed d = new DrivingSpeed();
        for (int i = 0; i < 4; i++) {
            report(d, 36, 8, 0, -150, LOW);
            report(d, 36, -8, 0, 150, HIGH);
            report(d, 36, 0, 8, 0, IN);
        }
        assertTrue("" + d.rpm(36, 8, 0), d.rpm(36, 8, 0) > 30);
        assertTrue("" + d.rpm(36, -8, 0), d.rpm(36, -8, 0) < -30);
        assertEquals(0, d.rpm(36, 0, 8), 40);
        assertTrue("less from further off: " + d.rpm(60, 8, 0) + " " + d.rpm(36, 8, 0), Math.abs(d.rpm(60, 8, 0)) < 0.9 * d.rpm(36, 8, 0));
    }

    @Test public void aNewGripMakesTheOldReportsCountLess() {
        DrivingSpeed d = new DrivingSpeed();
        for (int i = 0; i < 2; i++) report(d, 36, 0, 7, 0, LOW);
        double was = d.rpm(36, 0, 7);
        d.fade(1);
        d.fit(window(), new DistanceSpeed());
        assertTrue(d.rpm(36, 0, 7) < 0.8 * was);
    }

    @Test public void theFileBringsItBack() {
        DrivingSpeed d = new DrivingSpeed(), e = new DrivingSpeed();
        report(d, 36, 6.5, -2.5, 0, LOW);
        report(d, 44, -6, 3, 0, IN);
        for (String line : (d.text() + "drive 1 2 x\ndrive 40 0 5 5 IN NaN 1 1\ndrive 40 0 5 5 NO 4000 1 1\n").split("\n")) e.read(line);
        e.fit(window(), new DistanceSpeed());
        assertEquals(8, e.count());
        assertEquals(d.rpm(36, 6.5, -2.5), e.rpm(36, 6.5, -2.5), 3);
        for (int i = 0; i < 40; i++) report(d, 36, 0, 7, 0, IN);
        assertEquals("only the newest 20 bursts", 80, d.count());
    }

    // ---- the whole way through the burst controller

    private BurstController burst() {
        now = 100;
        BurstController b = new BurstController();
        b.setPreset(false);
        return b;
    }

    /** 4 pollen while it drives like this (in/s at the hive, to the left; NaN: it stands). */
    private void shoot(BurstController b, double range, double to, double left) {
        double t0 = now;
        int done = b.getBurstsDone(), out = 0;
        FlywheelModel model = new FlywheelModel();
        double rpm = 4000, power = 0, released = Double.NaN, lastOut = 1e9;
        double[] recent = new double[4];
        Arrays.fill(recent, rpm);
        boolean feeding = false;
        for (int i = 0; i < 600 && (b.getBurstsDone() == done || now < lastOut + 0.8); i++) {
            now += 0.01;
            b.setSpot(new double[]{range, 0, DrivingShot.rpm(range, to), to, left});
            boolean held = now > t0 + 2 && now < lastOut + 0.4;
            if (now > lastOut + 0.4) feeding = false;
            if (held && b.startReady(now - t0 - 2, 5000)) feeding = true;
            boolean supply = feeding && !b.holdSupply();
            if (!supply) released = Double.NaN;
            else if (Double.isNaN(released)) released = now;
            rpm = model.predict(rpm, power, 0.01, 13);
            if (supply && now - released >= 0.09 && out < 4) {
                rpm -= 330;
                if (++out == 4) lastOut = now;
                released = Double.NaN;
            }
            System.arraycopy(recent, 1, recent, 0, 3);
            recent[3] = rpm;
            double p = b.update(now, true, 5000, Arrays.stream(recent).average().orElse(rpm), power, 13, model, feeding, held);
            power = Double.isNaN(p) ? 0.9 : p;
        }
        assertEquals(b.getLastAction(), done + 1, b.getBurstsDone());
    }

    private static double rpm(BurstController b, double range, double to, double left) {
        b.setSpot(new double[]{range, 0, DrivingShot.rpm(range, to), to, left});
        return b.getDistanceRpm();
    }

    private static String learned(BurstController b) { return b.describeWindow(5000).replaceAll(" [|] aims.*", ""); }

    @Test public void aDrivingBurstTeachesOnlyDrivingAndAStandingOneOnlyStanding() {
        BallReport.Status[] low = new BallReport.Status[4];
        Arrays.fill(low, BallReport.Status.LOW);
        BurstController b = burst();
        for (double range : new double[]{SimShotDatabase.WALL_RANGE_IN, 32}) {               // the wall's window, and a place
            String window = learned(b);
            double stands = rpm(b, range, 0, 0), drives = rpm(b, range, 0, 7);
            shoot(b, range, 0, 7);
            b.applyReport(low);
            assertTrue(b.getLastAction(), b.getLastAction().contains("WHILE DRIVING"));
            assertEquals(window, learned(b));
            assertEquals(stands, rpm(b, range, 0, 0), 1e-6);
            assertTrue(rpm(b, range, 0, 7) > drives + 30);
            b.undoReport();
            assertEquals(drives, rpm(b, range, 0, 7), 1e-6);
        }
        double alone = rpm(b, 32, 0, 7) - rpm(b, 32, 0, 0);
        double was = rpm(b, 32, 0, 0);
        shoot(b, 32, 0, 0);
        b.applyReport(low);
        assertTrue(rpm(b, 32, 0, 0) > was + 30);
        assertEquals(alone, rpm(b, 32, 0, 7) - rpm(b, 32, 0, 0), 1e-6);
    }

    /** At what our robot really drives with a burst asked for (5-7 in/s) the calculated part must be there. */
    @Test public void theLeadCountsAtTheSpeedItReallyDrives() {
        double x = SimShotDatabase.CELL_OFFSET_IN, y = SimShotDatabase.RED_INIT_Y;
        DrivingShot at = new DrivingShot(x + 29, y, -6.5, 0, x, y), across = new DrivingShot(x + 40, y, 0, 6.5, x, y), held = new DrivingShot(x + 40, y, 1, 1, x, y);
        assertEquals(6.5, at.to, 0.01);
        assertTrue("" + at.rpm, at.rpm > 90);
        assertTrue("" + Math.toDegrees(across.lead), Math.abs(Math.toDegrees(across.lead)) > 4);
        assertFalse(held.driving);                       // the hold's small corrections
        assertEquals(0, held.to, 0);
    }
}
