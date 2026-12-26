package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.control.FlywheelModel;
import org.firstinspires.ftc.teamcode.tuning.BallReport;
import org.firstinspires.ftc.teamcode.tuning.BurstController;
import org.firstinspires.ftc.teamcode.tuning.SafeFile;
import org.firstinspires.ftc.teamcode.tuning.ShooterGainStore;
import org.firstinspires.ftc.teamcode.tuning.ShotWindow;
import org.junit.After;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.File;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

import static org.firstinspires.ftc.teamcode.tuning.ShotWindow.HIGH;
import static org.firstinspires.ftc.teamcode.tuning.ShotWindow.IN;
import static org.firstinspires.ftc.teamcode.tuning.ShotWindow.LOW;
import static org.junit.Assert.*;

public class DistanceSpeedTest {
    private static final double WALL = SimShotDatabase.WALL_RANGE_IN;
    private boolean persist;
    private double now;
    @Rule public final TemporaryFolder folder = new TemporaryFolder();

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
        assertTrue(d.rpm(28, 0) < -100);                 // 25 Dec: "the non-wall shot overshot", it was +300 here
        assertTrue(d.rpm(34, 0) < -180);                 // slowest here
        assertTrue(d.rpm(40, 0) < -120);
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
        for (double r = 26; r < 46; r += 2) assertEquals(0, d.narrower(r, 5), 0);   // the table says wider here, the team's reports don't
        assertTrue(d.narrower(26, 60) > 60);             // from the side its roof comes down: close in that cuts the window
        assertEquals(0, d.rpm(Double.NaN, 0), 0);
    }

    /** One report of 4 pollen that left with the speed the robot would shoot with from there. */
    private static void report(DistanceSpeed d, ShotWindow w, double range, double bearing, int... codes) {
        double[] exits = new double[4];
        for (int k = 0; k < 4; k++) exits[k] = 4400 + d.rpm(range, bearing);
        d.learn(range, bearing, codes, exits);
        d.fit(w);
    }
    private static ShotWindow wallWindow() {
        ShotWindow w = new ShotWindow();
        w.load();
        return w;
    }

    @Test public void aReportTeachesThePlaceItWasShotFromAndNeverTheWall() {
        ShotWindow w = wallWindow();
        DistanceSpeed table = new DistanceSpeed(), d = new DistanceSpeed();
        d.fit(w);
        for (double r = 24; r <= 72; r += 4) assertEquals(table.rpm(r, 0), d.rpm(r, 0), 1e-6);    // no reports: the table
        report(d, w, 30, 0, LOW, LOW, LOW, LOW);
        assertTrue(d.rpm(30, 0) > table.rpm(30, 0) + 100);       // the table is only a guess there: a big step
        assertTrue(d.rpm(34, 0) > table.rpm(34, 0) + 30);
        assertTrue(d.rpm(30, 0) - table.rpm(30, 0) > d.rpm(34, 0) - table.rpm(34, 0));
        assertEquals(table.rpm(WALL, 0), d.rpm(WALL, 0), 3);
        d = new DistanceSpeed();
        report(d, w, 30, 0, LOW, IN, LOW, IN);
        DistanceSpeed good = new DistanceSpeed();
        report(good, w, 44, 0, LOW, IN, LOW, IN);
        double at30 = d.rpm(30, 0) - table.rpm(30, 0), at44 = good.rpm(44, 0) - table.rpm(44, 0);
        assertTrue(at30 + " " + at44, at44 > 10 && at44 < 0.7 * at30);   // the table is good there: a small one
        d = new DistanceSpeed();
        report(d, w, 30, 0, HIGH, HIGH, HIGH, HIGH);
        assertTrue(d.rpm(30, 0) < table.rpm(30, 0) - 60);
        d = new DistanceSpeed();
        report(d, w, 36, 0, IN, IN, IN, IN);
        assertEquals(table.rpm(36, 0), d.rpm(36, 0), 30);        // right as it is
        for (int n = 0; n < 40; n++) for (double r = 26; r <= 68; r += 6) report(d, w, r, 0, LOW, LOW, LOW, LOW);
        assertEquals(table.rpm(WALL, 0), d.rpm(WALL, 0), 45);    // only what the line to 52 in (+600 there) adds
        for (double r = 24; r < 72; r += 0.5) assertTrue(Math.abs(d.rpm(r, 0) - table.rpm(r, 0)) <= 600);
    }

    /** A new table must not move what was reported: the file holds the speeds the pollen really left with. */
    @Test public void theFileHoldsTheRealSpeeds() {
        ShotWindow w = wallWindow();
        DistanceSpeed d = new DistanceSpeed(), again = new DistanceSpeed();
        report(d, w, 36, 10, LOW, IN, IN, HIGH);
        for (String line : d.text().split("\n")) again.read(line);
        again.fit(w);
        assertEquals(d.text(), again.text());
        assertEquals(d.rpm(36, 10), again.rpm(36, 10), 1);
        // A line of before 25 Dec: 4400 rpm at the wall's scale, 28 in straight on, where the table of then added 300.
        DistanceSpeed old = new DistanceSpeed();
        old.read("shot 28.0 0 HIGH 4400 2 0.500");
        assertTrue(old.text(), old.text().contains("exit 28.0 0 HIGH 4700 2 0.500"));
        for (String broken : new String[]{"", "# x", "exit 28 0 IN 4400", "exit a 0 IN 4400 0 1", "exit 28 0 MISS 4400 0 1", "exit 28 0 IN 4400 7 1"}) old.read(broken);
        assertEquals(2, old.text().split("\n").length);
    }

    /** 25 Dec: three bursts from 36 in, all HIGH, moved 28 in by -540 rpm and 36 in by -406. Nowhere may it move more than there. */
    @Test public void aReportMovesNoOtherPlaceMoreThanItsOwn() {
        ShotWindow w = wallWindow();
        DistanceSpeed table = new DistanceSpeed();
        for (int code : new int[]{LOW, HIGH}) for (double at : new double[]{28, 34, 36, 40, 60}) {
            DistanceSpeed d = new DistanceSpeed();
            // Once for LOW: still LOW 400 rpm faster would mean it was too fast all along (ShotWindow, FALLS BACK).
            for (int n = 0; n < (code == HIGH ? 3 : 1); n++) report(d, w, at, 0, code, code, code, code);
            double own = Math.abs(d.rpm(at, 0) - table.rpm(at, 0));
            assertTrue(at + " in: " + own, own > 60);
            for (double r = 26; r <= 66; r += 1) for (double b = 0; b <= 60; b += 15) {
                double there = Math.abs(d.rpm(r, b) - table.rpm(r, b));
                assertTrue(String.format("from %.0f in: %.0f rpm at %.0f in %.0f deg, own %.0f", at, there, r, b, own), there <= 1.2 * own + 5);
                if (Math.abs(r - at) >= 8) assertTrue(r + " in, from " + at, there <= 0.4 * own + 5);
            }
        }
    }

    /** The same with good reports from further out, which hold 36 in back: 32 in must not run ahead of it either. */
    @Test public void neighboursThatAreRightHoldTheOthersBackToo() {
        ShotWindow w = wallWindow();
        DistanceSpeed d = new DistanceSpeed();
        for (int n = 0; n < 4; n++) report(d, w, 40 + n, 0, IN, IN, IN, IN);
        double[] before = new double[70];
        for (int r = 26; r < 70; r++) before[r] = d.rpm(r, 0);
        for (int n = 0; n < 3; n++) report(d, w, 36, 0, HIGH, HIGH, HIGH, HIGH);
        double own = before[36] - d.rpm(36, 0);
        assertTrue("" + own, own > 100);
        for (int r = 26; r < 70; r++) assertTrue(r + " in: " + (before[r] - d.rpm(r, 0)) + ", own " + own, Math.abs(before[r] - d.rpm(r, 0)) <= 1.1 * own + 5);
    }

    /** What was reported from a place itself counts there, whatever comes from its neighbours. */
    @Test public void aPlaceKeepsItsOwnReports() {
        ShotWindow w = wallWindow();
        DistanceSpeed d = new DistanceSpeed();
        for (int n = 0; n < 2; n++) report(d, w, 28, 0, IN, IN, IN, IN);
        double right = d.rpm(28, 0);
        for (int n = 0; n < 3; n++) report(d, w, 36, 0, HIGH, HIGH, HIGH, HIGH);
        assertEquals(right, d.rpm(28, 0), 90);
    }

    /** An IN is worth something too: what was right stays, one odd pollen doesn't throw it off. */
    @Test public void aPlaceThatIsRightStaysThatWay() {
        ShotWindow w = wallWindow();
        DistanceSpeed d = new DistanceSpeed();
        report(d, w, 32, 20, LOW, LOW, LOW, LOW);
        double fixed = d.rpm(32, 20);
        for (int n = 0; n < 6; n++) report(d, w, 32, 20, IN, IN, IN, IN);
        assertEquals(fixed, d.rpm(32, 20), 60);
        double right = d.rpm(32, 20);
        report(d, w, 32, 20, IN, IN, IN, LOW);
        assertEquals(right, d.rpm(32, 20), 25);
    }

    /** 48-52 in is the wall's distance, but from the side it is not the wall. Left and right are the same shot. */
    @Test public void aShotFromTheSideLearnsForBothSides() {
        ShotWindow w = wallWindow();
        DistanceSpeed table = new DistanceSpeed(), d = new DistanceSpeed();
        report(d, w, 50, 40, LOW, LOW, LOW, LOW);
        assertTrue(d.rpm(50, 40) > table.rpm(50, 40) + 20);
        assertEquals(d.rpm(50, 40) - table.rpm(50, 40), d.rpm(50, -40) - table.rpm(50, -40), 1e-6);
        assertEquals(table.rpm(WALL, 0), d.rpm(WALL, 0), 3);
        for (double b = -60; b < 60; b += 1) assertEquals(d.rpm(50, b), d.rpm(50, b + 1), 25);
        assertEquals(1, DistanceSpeed.wallShare(WALL, 0), 1e-9);
        assertTrue(DistanceSpeed.wallShare(45.5, 19) > 0.5 && DistanceSpeed.wallShare(45.5, 19) < 0.9);
        assertEquals(0, DistanceSpeed.wallShare(50, 40), 0);
        assertEquals(0, DistanceSpeed.wallShare(36, 0), 0);
        assertEquals(0, DistanceSpeed.wallShare(Double.NaN, 0), 0);
    }

    /** The shot changed (a new grip layer): what was reported before counts less, there and wherever it is the same shot. */
    @Test public void olderReportsFadeWhenTheShotChanged() {
        ShotWindow w = wallWindow();
        DistanceSpeed kept = new DistanceSpeed(), faded = new DistanceSpeed();
        for (int n = 0; n < 5; n++) { report(kept, w, 32, 0, IN, IN, IN, IN); report(faded, w, 32, 0, IN, IN, IN, IN); }
        faded.fade(32, 0, 0, 1);
        double was = kept.rpm(32, 0);
        report(kept, w, 32, 0, LOW, LOW, LOW, LOW);
        report(faded, w, 32, 0, LOW, LOW, LOW, LOW);
        assertTrue(faded.rpm(32, 0) - was > 1.5 * (kept.rpm(32, 0) - was));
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
        assertEquals(new DistanceSpeed().rpm(32, 0), b.getDistanceRpm(), 1e-6);
        assertEquals(window, b.describeWindow(5000));

        BurstController w = burst(WALL, 0, false, low);  // from the wall: the window learns, no place does
        assertNotEquals(window, w.describeWindow(5000));
        w.setSpot(32, 0);
        assertEquals(new DistanceSpeed().rpm(32, 0), w.getDistanceRpm(), 1e-6);
        w.undoReport();
        assertEquals(window, w.describeWindow(5000));
    }

    /** 23 Dec: burst 20 from 45 in, -6 deg went IN / LOW / LOW / LOW and only the wall's window learned: the next was as low. */
    @Test public void aBurstFromCloseToTheWallTeachesBoth() {
        BallReport.Status[] st = {BallReport.Status.IN, BallReport.Status.LOW, BallReport.Status.LOW, BallReport.Status.LOW};
        BurstController b = burst(45, -6, false, null);
        String window = b.describeWindow(5000);
        double was = b.getDistanceRpm();
        b.applyReport(st);
        assertTrue(b.getDistanceRpm() > was);
        assertNotEquals(window, b.describeWindow(5000));
        assertTrue(b.getLastAction(), b.getLastAction().contains("for 45 in, -6 deg"));
        b.undoReport();
        assertEquals(was, b.getDistanceRpm(), 1e-6);
        assertEquals(window, b.describeWindow(5000));
    }

    /** The window without the aims (they follow the battery), what AutoAdjust learned from pollen. */
    private static String learned(BurstController b) { return b.describeWindow(5000).replaceAll(" [|] aims.*", ""); }
    private static String adjusted(BurstController b) { return b.getAdjust().describe().replaceAll("flywheel push[^|]*", ""); }

    /** Team, 23 Dec: "not to adjust or learn anything when its not full". */
    @Test public void onlyAFullBurstAdjustsOrTeaches() {
        BallReport.Status in = BallReport.Status.IN, low = BallReport.Status.LOW, none = BallReport.Status.NONE;
        takes = 420;                                         // a new grip layer: something to adjust to
        String adjusted = null;
        for (int pollen = 1; pollen <= 4; pollen++) {
            org.firstinspires.ftc.teamcode.tuning.AutoAdjust.forget();
            loaded = pollen;
            BurstController b = new BurstController();
            b.setPreset(false);
            String normal = adjusted(b), window = learned(b);
            shoot(b, WALL, 0, false);
            adjusted = adjusted(b);
            BallReport.Status[] st = {low, pollen > 1 ? low : none, pollen > 2 ? low : none, pollen > 3 ? low : none};
            b.applyReport(st);
            if (pollen < 4) {
                assertEquals(pollen + " pollen", normal, adjusted);
                assertEquals(pollen + " pollen", window, learned(b));
                assertTrue(b.getLastAction(), b.getLastAction().contains("NOT learned: not a full burst"));
                b.applyReport(new BallReport.Status[]{low, low, low, low});      // 4 reported, but it didn't count 4
                assertEquals(window, learned(b));
            } else {
                assertNotEquals(normal, adjusted);
                assertNotEquals(window, learned(b));
                b.applyReport(new BallReport.Status[]{in, in, in, none});        // corrected: one didn't come
                assertEquals(window, learned(b));
            }
        }
    }

    /** One loop with the right bumper down and one with it up again. */
    private static String rightBumper(BallReport r, Gamepad g, BurstController b) {
        g.right_bumper = true;
        String said = r.update(g, b);
        g.right_bumper = false;
        r.update(g, b);
        return said;
    }

    /** Team, 25 Dec 2026: "make it consistent learning". The most common report is one press, and it never replaces another one. */
    @Test public void theRightBumperAloneSaysAllFourIn() {
        now = 100;
        BurstController b = new BurstController();
        b.setPreset(false);
        BallReport r = new BallReport();
        Gamepad g = new Gamepad();
        r.update(g, b);
        assertNull("no burst yet", rightBumper(r, g, b));

        shoot(b, WALL, 0, false);
        r.update(g, b);
        String before = learned(b);
        assertEquals("REPORT_burst1_IN/IN/IN/IN", rightBumper(r, g, b));
        String after = learned(b);
        assertNotEquals(before, after);
        assertEquals(1, b.getLearnedReports());
        assertNull("pressed twice", rightBumper(r, g, b));
        assertEquals(after, learned(b));

        shoot(b, WALL, 0, false);                            // pollen 1 too low, marked one by one
        r.update(g, b);
        for (int k = 0; k < 4; k++) {
            g.x = k == 0;
            g.a = k > 0;
            r.update(g, b);
            g.x = g.a = false;
            r.update(g, b);
        }
        assertEquals("REPORT_burst2_LOW/IN/IN/IN", rightBumper(r, g, b));
        after = learned(b);
        assertNull("a second press doesn't make it 4 in", rightBumper(r, g, b));
        assertEquals(after, learned(b));
        assertEquals(2, b.getLearnedReports());
        b.undoReport();
        assertEquals(1, b.getLearnedReports());

        loaded = 3;
        shoot(b, WALL, 0, false);
        r.update(g, b);
        before = learned(b);
        assertEquals("only 3 came: written down, not learned", "REPORT_burst3_IN/IN/IN/---", rightBumper(r, g, b));
        assertEquals(before, learned(b));
        assertEquals(1, b.getLearnedReports());
    }

    /** Pressed while the robot still counts (~0.7 s after the last pollen left): that report is for this burst, not for the one before. */
    @Test public void anEarlyReportIsKeptForItsBurst() {
        now = 100;
        BurstController b = new BurstController();
        b.setPreset(false);
        BallReport r = new BallReport();
        Gamepad g = new Gamepad();
        List<String> said = new ArrayList<>();
        int[] at = {0};                                      // loops since the 4th left
        Runnable listen = () -> {
            String s = r.update(g, b);
            if (s != null) said.add(s);
        };
        shoot(b, WALL, 0, false);                            // no report for this one
        listen.run();

        eachLoop = () -> {                                   // only RB
            if (b.getLiveCount() == 4) at[0]++;
            g.right_bumper = at[0] == 2;
            listen.run();
        };
        shoot(b, WALL, 0, false);
        assertTrue("pressed before the burst was over", at[0] > 2);
        assertEquals(Collections.singletonList("REPORT_burst2_IN/IN/IN/IN"), said);
        assertEquals(1, b.getLearnedReports());

        said.clear();
        at[0] = 0;
        eachLoop = () -> {                                   // low, in, in, in, RB: one press every second loop
            if (b.getLiveCount() == 4 || at[0] > 0) at[0]++;
            g.x = at[0] == 2;
            g.a = at[0] == 4 || at[0] == 6 || at[0] == 8;
            g.right_bumper = at[0] == 10;
            listen.run();
        };
        shoot(b, WALL, 0, false);
        while (at[0] < 12) eachLoop.run();
        assertEquals(Collections.singletonList("REPORT_burst3_LOW/IN/IN/IN"), said);
        assertEquals(2, b.getLearnedReports());

        said.clear();
        at[0] = 0;
        String before = learned(b);
        eachLoop = () -> {                                   // RB, and taken back at once: nothing of the burst before is undone
            if (b.getLiveCount() == 4) at[0]++;
            g.right_bumper = at[0] == 2;
            g.share = at[0] == 4;
            listen.run();
        };
        shoot(b, WALL, 0, false);
        eachLoop = null;
        assertTrue(said.isEmpty());
        assertEquals(before, learned(b));
        assertEquals(2, b.getLearnedReports());
    }

    /** The same with 1 to 3 pollen: RB and the marks are for the burst that is still being counted, not for the 4 before it that nobody reported. */
    @Test public void anEarlyReportOfAShortBurstIsKeptToo() {
        for (int pollen = 1; pollen < 4; pollen++) {
            for (int marks = 0; marks <= pollen; marks += pollen) {
                now = 100;
                BurstController b = new BurstController();
                b.setPreset(false);
                BallReport r = new BallReport();
                Gamepad g = new Gamepad();
                List<String> said = new ArrayList<>();
                loaded = 4;
                shoot(b, WALL, 0, false);                    // two of them too low, but no report
                r.update(g, b);
                String before = learned(b);

                loaded = pollen;
                int[] at = {0};                              // loops since the last one left
                int last = marks;
                eachLoop = () -> {
                    if (b.getLiveCount() == loaded) at[0]++;
                    int press = at[0] % 2 == 0 ? at[0] / 2 - 2 : -1;
                    g.x = press >= 0 && press < last;
                    g.right_bumper = press == last;
                    String s = r.update(g, b);
                    if (s != null) said.add(s);
                };
                shoot(b, WALL, 0, false);
                eachLoop = null;
                String each = marks == 0 ? "IN" : "LOW";
                assertEquals(Collections.singletonList("REPORT_burst2_" + each + (pollen > 1 ? "/" + each : "/---") + (pollen > 2 ? "/" + each : "/---") + "/---"), said);
                assertEquals("not a full burst: nothing learned, for the one before neither", before, learned(b));
                assertEquals(0, b.getLearnedReports());
                assertEquals("REPORT_burst2_LOW/IN/IN/IN", corrected(r, g, b));
            }
        }
    }

    /** Marks made before the next burst stay with the burst before, also when RB comes during the next one. */
    @Test public void marksForTheBurstBeforeStayWithIt() {
        now = 100;
        BurstController b = new BurstController();
        b.setPreset(false);
        BallReport r = new BallReport();
        Gamepad g = new Gamepad();
        List<String> said = new ArrayList<>();
        shoot(b, WALL, 0, false);
        r.update(g, b);
        mark(r, g, b, 1);
        int[] at = {0};
        eachLoop = () -> {
            if (b.getLiveCount() == 2) at[0]++;
            g.right_bumper = at[0] == 2;
            String s = r.update(g, b);
            if (s != null) said.add(s);
        };
        shoot(b, WALL, 0, false);
        eachLoop = null;
        assertEquals(Collections.singletonList("REPORT_burst1_LOW/IN/IN/IN"), said);
        assertEquals(1, b.getLearnedReports());
    }

    /** One press each: this many too low, the rest in. */
    private static void mark(BallReport r, Gamepad g, BurstController b, int low) {
        for (int k = 0; k < 4; k++) {
            g.x = k < low;
            g.a = k >= low;
            r.update(g, b);
            g.x = g.a = false;
            r.update(g, b);
        }
    }

    private static String corrected(BallReport r, Gamepad g, BurstController b) {
        mark(r, g, b, 1);
        return rightBumper(r, g, b);
    }

    /** Every full burst saves what the shooter measured, and taking it back saves that too. */
    @Test public void aFullBurstSavesWhatTheShooterMeasured() throws Exception {
        File file = new File(folder.getRoot(), "33541_shooter_adjust.txt");
        SafeFile.folder = folder.getRoot();
        ShooterGainStore.persist = true;
        try {
            now = 100;
            takes = 420;
            BurstController b = new BurstController();
            b.setPreset(false);
            loaded = 3;
            shoot(b, WALL, 0, false);
            assertFalse("not full", file.exists());
            loaded = 4;
            shoot(b, WALL, 0, false);
            String first = SafeFile.read(file);
            assertTrue(first, first.contains("pollen4="));
            shoot(b, WALL, 0, false);
            String second = SafeFile.read(file);
            assertNotEquals(first, second);
            b.undoReport();                                  // no report: what the last burst adjusted
            assertNotEquals(second, SafeFile.read(file));
        } finally {
            SafeFile.folder = null;
            ShooterGainStore.persist = false;
        }
    }

    /** Gamepad 2 SHARE: one learned report back with every press, with what AutoAdjust took since. */
    @Test public void undoGoesBackStepByStep() {
        BallReport.Status[] low = new BallReport.Status[4];
        Arrays.fill(low, BallReport.Status.LOW);
        now = 100;
        BurstController b = new BurstController();
        b.setPreset(false);
        takes = 420;
        double[][] spots = {{WALL, 0}, {32, 0}, {45, -6}};
        String[] window = new String[4], adjust = new String[4];
        double[] at32 = new double[4];
        for (int i = 0; i < 3; i++) {
            window[i] = learned(b);
            adjust[i] = adjusted(b);
            b.setSpot(32, 0);
            at32[i] = b.getDistanceRpm();
            shoot(b, spots[i][0], spots[i][1], false);
            b.applyReport(low);
        }
        loaded = 3;
        shoot(b, WALL, 0, false);                            // changes nothing, so it is no step
        for (int i = 2; i >= 0; i--) {
            b.undoReport();
            assertTrue(b.getLastAction(), b.getLastAction().startsWith("UNDONE: everything as it was before burst " + (i + 1)));
            assertEquals("step " + i, window[i], learned(b));
            assertEquals("step " + i, adjust[i], adjusted(b));
            b.setSpot(32, 0);
            assertEquals("step " + i, at32[i], b.getDistanceRpm(), 1e-6);
        }
        b.undoReport();                                      // no more steps: it stays there
        assertTrue(b.getLastAction(), b.getLastAction().startsWith("No learned report to undo"));
        assertEquals(adjust[0], adjusted(b));

        loaded = 4;                                          // nobody reports: back to before the last burst
        shoot(b, WALL, 0, false);
        String one = adjusted(b);
        assertNotEquals(adjust[0], one);
        takes = 480;
        shoot(b, WALL, 0, false);
        assertNotEquals(one, adjusted(b));
        b.undoReport();
        assertEquals(one, adjusted(b));
    }

    /** Driving away from the hive while shooting: the later pollen get the speed for where the robot is by then. */
    @Test public void theAimsFollowARobotThatDrivesOn() {
        BallReport.Status[] low = new BallReport.Status[4];
        Arrays.fill(low, BallReport.Status.LOW);
        double[] standing = burst(48, 0, false, null).getAims();
        drives = 15;                                         // 48 to 66 in: farther out the shooting area ends
        BurstController b = burst(48, 0, false, null);
        double[] driving = b.getAims();
        String what = Arrays.toString(standing) + " standing, driving " + Arrays.toString(driving) + ", " + b.getLastBurstS() + " s";
        assertTrue(what, driving[3] - standing[3] > 60);
        assertTrue(what, driving[3] - standing[3] > driving[1] - standing[1]);
        String window = b.describeWindow(5000);
        b.applyReport(low);
        assertEquals(window, b.describeWindow(5000));
        assertTrue(b.getLastAction(), b.getLastAction().contains("the robot moved while it shot"));
    }

    /** From nobody knows where, or from where nothing goes in: that says nothing about the wall, nor about that place. */
    @Test public void aBurstFromAnUnknownPlaceTeachesNothing() {
        BallReport.Status[] low = new BallReport.Status[4];
        Arrays.fill(low, BallReport.Status.LOW);
        for (double[] spot : new double[][]{{Double.NaN, Double.NaN}, {77, 86}, {40, 120}}) {
            BurstController b = burst(spot[0], spot[1], false, null);
            String before = b.describeWindow(5000);
            b.applyReport(low);
            assertEquals(before, b.describeWindow(5000));
            assertTrue(b.getLastAction(), b.getLastAction().contains("NOT learned"));
            b.undoReport();
            assertTrue(b.getLastAction(), b.getLastAction().startsWith("No learned report to undo"));
            assertEquals(before, b.describeWindow(5000));
        }
        RobotConstants.SHOT_SPEED_BY_DISTANCE = false;       // with speed by distance off it still knows how fast they left
        BurstController w = burst(WALL, 0, false, null);
        String before = w.describeWindow(5000);
        w.applyReport(low);
        assertNotEquals(before, w.describeWindow(5000));
        BurstController far = burst(64, 0, false, null);
        far.applyReport(low);
        assertEquals(before, far.describeWindow(5000));
        assertTrue(far.getLastAction(), far.getLastAction().contains("learned for 64 in"));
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
        assertTrue(b.getLastAction(), b.getLastAction().contains("nothing more to undo"));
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
                    if (r < 25.4) assertFalse(r + " in", light.isGreen());
                    if (r > 25.6) assertTrue(r + " in", light.isGreen());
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
        shoot(b, range, bearing, far);
        if (st != null) b.applyReport(st);
        return b;
    }

    /** This many pollen are in the robot; it drives this fast (in/s) away from the hive while it shoots. */
    private int loaded = 4;
    private double drives = 0, takes = 330;
    /** Runs after every loop of shoot(). */
    private Runnable eachLoop = null;

    private void shoot(BurstController b, double range, double bearing, boolean far) {
        double t0 = now, r = range;
        int done = b.getBurstsDone();
        b.setSpot(range, bearing);
        FlywheelModel model = new FlywheelModel();
        double rpm = 4000, power = 0, volts = 13, target = (far ? 4200 : 5000) + more, released = Double.NaN;
        boolean feeding = false;
        double[] recent = new double[4];
        Arrays.fill(recent, rpm);
        int out = 0;
        double lastOut = 1e9;
        for (int i = 0; i < 600 && (b.getBurstsDone() == done || now < lastOut + 0.8); i++) {   // until the last hit is over
            now += 0.01;
            if (feeding && drives != 0) b.setSpot(r += drives * 0.01, bearing);
            boolean held = now > t0 + 2 && now < lastOut + 0.4;  // the driver lets go after the last pollen
            if (now > lastOut + 0.4) feeding = false;
            if (held && b.startReady(now - t0 - 2, target)) feeding = true;
            boolean supply = feeding && !b.holdSupply();
            if (!supply) released = Double.NaN;
            else if (Double.isNaN(released)) released = now;
            rpm = model.predict(rpm, power, 0.01, volts);
            if (supply && now - released >= 0.09 && out < loaded) {   // this pollen takes its speed
                rpm -= takes;
                if (++out == loaded) lastOut = now;
                released = Double.NaN;
            }
            System.arraycopy(recent, 1, recent, 0, 3);           // the hub's speed is an average too
            recent[3] = rpm;
            double p = b.update(now, true, target, Arrays.stream(recent).average().orElse(rpm), power, volts, model, feeding, held);
            power = Double.isNaN(p) ? 0.9 : p;
            if (eachLoop != null) eachLoop.run();
        }
        assertEquals("the burst finished: " + b.getLastAction() + ", pollen out " + out + ", rpm " + rpm + ", feeding " + feeding, done + 1, b.getBurstsDone());
    }
}
