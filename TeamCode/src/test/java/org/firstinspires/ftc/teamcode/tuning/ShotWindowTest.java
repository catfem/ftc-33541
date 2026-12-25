package org.firstinspires.ftc.teamcode.tuning;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.io.File;
import java.io.PrintWriter;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

/** The aims of the 4 pollen: all in, and soon. */
public class ShotWindowTest {

    private static final double TAU = 0.36, FEED_S = 0.11, FEED_LOSS = 200;
    private final double giveUp = BURST_GIVE_UP;
    private final String build = SHOT_WINDOW_BUILD;
    private ShotWindow window;

    @Before public void theReportsOf19Dec() {
        RobotConstants.SHOT_WINDOW_BUILD = ShotWindow.SEED_BUILD;
        window = new ShotWindow();
    }

    @After public void restore() {
        RobotConstants.BURST_GIVE_UP = giveUp;
        RobotConstants.SHOT_WINDOW_BUILD = build;
    }

    private ShotWindow.Plan plan(double share, double top) {
        RobotConstants.BURST_GIVE_UP = share;
        return window.planPerPollen("A", top - 150, top - 200, top, TAU, top - FEED_LOSS, FEED_S, 0);
    }

    /** Seconds the flywheel needs to win back the speed between the pollen. */
    private static double seconds(ShotWindow.Plan p, double top) {
        double s = 0;
        for (int k = 1; k < 4; k++) {                    // there when the supply starts: it gains next to nothing after that
            double there = p.speeds[k] + (p.speeds[k] - top + FEED_LOSS) * (Math.exp(FEED_S / TAU) - 1);
            s += FEED_S + Math.max(0, TAU * Math.log((top - p.speeds[k - 1] + POLLEN_TAKES_RPM) / (top - there)));
        }
        return s;
    }

    private static double allIn(ShotWindow.Plan p) { return p.chance[0] * p.chance[1] * p.chance[2] * p.chance[3]; }

    /** The more chance a burst may give up, the shorter it gets; and it never gives up more than that. */
    @Test public void theFastestBurstThatIsStillSure() {
        for (double top : new double[]{4700, 4900, 5200}) {
            ShotWindow.Plan best = plan(1e-6, top), last = best;
            for (double share : new double[]{0.005, 0.02, 0.1, 0.3}) {
                ShotWindow.Plan p = plan(share, top);
                String what = top + " rpm, " + share + ": " + allIn(p) + " of " + allIn(best) + " in " + seconds(p, top) + " s";
                assertTrue(what, seconds(p, top) <= seconds(last, top) + 0.01);
                assertTrue(what, allIn(p) >= (1 - share) * allIn(best) - 1e-4);
                last = p;
            }
            assertTrue(top + " rpm", seconds(last, top) < seconds(best, top) - 0.05);
        }
    }

    /** The build of 25 Dec starts from the team's reports with the right distances, and new ones are learned on top of them. */
    @Test public void theNewBuildStartsFromTheCorrectedReports() {
        RobotConstants.SHOT_WINDOW_BUILD = ShotWindow.START_BUILD;
        ShotWindow w = new ShotWindow();
        assertEquals(0, w.count("A"));
        w.start();
        assertEquals(120, w.count("A"));
        assertEquals(120, w.ownCount("A"));
        assertEquals(4091, w.lo("A"), 15);                   // the logs of that day, replayed (4109-4510 with SHIFT_PRIOR 100)
        assertEquals(4490, w.hi("A"), 15);
        w.learn("A", new int[]{ShotWindow.IN, ShotWindow.IN, ShotWindow.IN, ShotWindow.LOW}, new double[]{4380, 4350, 4340, 4300}, 1);
        assertEquals(120, w.ownCount("A"));                  // the oldest go
        RobotConstants.SHOT_WINDOW_BUILD = "dec19b";
        ShotWindow old = new ShotWindow();
        old.start();
        assertEquals(0, old.count("A"));
    }

    @Test public void noTimeGivesTheBestSpeedOfEach() {
        ShotWindow.Plan p = plan(0, 5400);
        for (int k = 0; k < 4; k++) assertEquals(window.bestSpeed("A", k, 5000), p.speeds[k], 0.01);
        ShotWindow.Plan q = plan(1e-6, 5400);
        assertEquals(allIn(p), allIn(q), 0.01);
    }

    @Test public void neverAimsAboveWhatTheFlywheelReaches() {
        ShotWindow.Plan p = plan(0.02, 4400);
        assertTrue(p.speeds[0] <= 4250 + 1e-6);
        for (int k = 1; k < 4; k++) assertTrue(p.speeds[k] <= 4200 + 1e-6);
    }

    private static ShotWindow reports(String... lines) throws Exception {
        File file = File.createTempFile("window", ".txt");
        file.deleteOnExit();
        try (PrintWriter w = new PrintWriter(file)) { for (String l : lines) w.println(l); }
        ShotWindow.simLoadFile = file;
        RobotConstants.SHOT_WINDOW_BUILD = "test";
        try {
            ShotWindow w = new ShotWindow();
            w.load();
            return w;
        } finally { ShotWindow.simLoadFile = null; }
    }

    /** "speed: LOW x a, IN x b, HIGH x c" for one pollen. */
    private static void add(java.util.List<String> to, int pollen, int rpm, int low, int in, int high) {
        for (int i = 0; i < low; i++) to.add("obs A LOW " + rpm + " " + pollen);
        for (int i = 0; i < in; i++) to.add("obs A IN " + rpm + " " + pollen);
        for (int i = 0; i < high; i++) to.add("obs A HIGH " + rpm + " " + pollen);
    }

    /** Pollen 4 LOW just as often at every speed: more speed would only cost time. LOW only when slow: it gets more. */
    @Test public void aPollenThatFallsShortAtAnySpeedIsNotAimedHigher() throws Exception {
        java.util.List<String> any = new java.util.ArrayList<>(), slow = new java.util.ArrayList<>();
        for (java.util.List<String> l : java.util.Arrays.asList(any, slow)) for (int k = 0; k < 3; k++) {
            add(l, k, 4040, 5, 1, 0);
            add(l, k, 4200, 1, 5, 0);
            for (int v = 4280; v <= 4440; v += 40) add(l, k, v, 0, 5, 0);
            add(l, k, 4640, 0, 1, 5);
        }
        for (int v = 4240; v <= 4440; v += 40) add(any, 3, v, 2, 4, 0);
        for (int v = 4240; v <= 4440; v += 40) add(slow, 3, v, v < 4340 ? 6 : 0, v < 4340 ? 0 : 6, 0);
        ShotWindow a = reports(any.toArray(new String[0])), b = reports(slow.toArray(new String[0]));
        assertEquals(0.3, a.shortShare("A", 3), 0.1);
        assertEquals(0, a.shift("A", 3), 50);
        assertTrue("shift " + b.shift("A", 3), b.shift("A", 3) < -90);
        assertTrue(b.shortShare("A", 3) < 0.1);
        RobotConstants.BURST_GIVE_UP = giveUp;
        double top = 4900;
        double[] pa = a.planPerPollen("A", top - 150, top - 200, top, TAU, top - FEED_LOSS, FEED_S, 0).speeds;
        double[] pb = b.planPerPollen("A", top - 150, top - 200, top, TAU, top - FEED_LOSS, FEED_S, 0).speeds;
        assertEquals(pa[2], pa[3], 50);
        assertTrue(pb[3] + " after " + pb[2], pb[3] > pb[2] + 60);
    }

    /** The chance is flat inside the window and falls off where the reports say; one bad pollen in the middle changes little. */
    @Test public void theWholeWindowCountsAndAFewStraysDoNotNarrowIt() throws Exception {
        java.util.List<String> l = new java.util.ArrayList<>();
        for (int k = 0; k < 4; k++) {
            add(l, k, 4040, 6, 0, 0);
            for (int v = 4160; v <= 4480; v += 40) add(l, k, v, 0, 3, 0);
            add(l, k, 4640, 0, 0, 6);
        }
        ShotWindow w = reports(l.toArray(new String[0]));
        assertEquals(4100, w.lo("A"), 40);
        assertEquals(4570, w.hi("A"), 40);
        for (int v = 4250; v <= 4450; v += 50) assertEquals(w.chanceIn("A", 4350, 1), w.chanceIn("A", v, 1), 0.06);
        double lo = w.lo("A"), hi = w.hi("A");
        add(l, 0, 4360, 1, 0, 0);
        add(l, 2, 4320, 0, 0, 1);
        ShotWindow x = reports(l.toArray(new String[0]));
        assertEquals(lo, x.lo("A"), 15);
        assertEquals(hi, x.hi("A"), 15);
    }

    /**
     * 25 Dec: a pollen a little too fast hits the cell's top edge and half of them drop in front of it: reported LOW. At the wall 6 of 10
     * above 4300 rpm were LOW with the good ones at 4180-4270, and each of them pushed the speed up, further off.
     */
    @Test public void aLowAboveTheGoodSpeedsDoesNotPushTheSpeedUp() throws Exception {
        java.util.List<String> l = new java.util.ArrayList<>();
        for (int k = 0; k < 4; k++) {
            add(l, k, 3960, 4, 0, 0);
            for (int v = 4120; v <= 4280; v += 40) add(l, k, v, 0, 3, 0);
            add(l, k, 4560, 0, 0, 3);
        }
        double before = reports(l.toArray(new String[0])).bestSpeed("A", 1, 9999);
        for (int k = 0; k < 4; k++) add(l, k, 4400, 2, 0, 1);
        double after = reports(l.toArray(new String[0])).bestSpeed("A", 1, 9999);
        assertTrue(after + " rpm, before " + before, after <= before + 5);
    }

    /** From the side the opening is narrower: the aims move to its middle, and pollen 1 may start less early. */
    @Test public void aNarrowerWindowKeepsTheAimsAwayFromItsEdges() {
        double top = 4900;
        ShotWindow.Plan wide = plan(0.05, top), narrow = window.planPerPollen("A", top - 150, top - 200, top, TAU, top - FEED_LOSS, FEED_S, 60);
        assertTrue(narrow.speeds[0] - narrow.speeds[1] < wide.speeds[0] - wide.speeds[1] + 1);
        assertTrue(narrow.most[1] - narrow.speeds[1] < wide.most[1] - wide.speeds[1] + 1);
        assertTrue(allIn(narrow) < allIn(wide));
        assertTrue(wide.least <= wide.speeds[0] && narrow.least <= narrow.speeds[0]);
    }
}
