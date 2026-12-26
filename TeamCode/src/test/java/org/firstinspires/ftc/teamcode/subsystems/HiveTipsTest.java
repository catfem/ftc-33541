package org.firstinspires.ftc.teamcode.subsystems;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.Assert.*;

/** How often the hive tips, and how many balls go in (team, 26 Dec 2026). */
public class HiveTipsTest {

    private HiveTips tips = new HiveTips();
    private double t = 0;
    private int picture = 0, shot = 0;

    @Before @After public void forget() { HiveTips.forget(); }

    /** The camera sees the red hive so for this long, 20 pictures a second. */
    private void see(int up, double seconds) {
        for (double end = t + seconds; t < end; t += 0.05) tips.update(t, ++picture, up, 0, shot, 4);
    }

    @Test public void theTagsSayWhichCellIsUp() {
        for (int first = HiveTags.FIRST; first <= HiveTags.LAST; first += 4) for (boolean raised : new boolean[]{true, false}) {
            HiveTags tags = new HiveTags();
            for (int id = first; id < first + 4; id++) tags.add(id, 40, id - first, HiveTags.place(id, raised)[2] + 1.5);
            tags.solve();
            boolean blue = first >= 38;
            assertEquals(first + (raised ? " up" : " down"), raised == HiveTags.isAudience(first) ? 1 : -1, tags.getUp(blue));
            assertEquals("the other hive isn't in the picture", 0, tags.getUp(!blue));
            tags.clear();
            for (int id = first; id < first + 4; id++) tags.add(id, 40, id - first, HiveTags.place(id, 0)[2]);
            tags.solve();
            assertEquals("on its way over it is neither", 0, tags.getUp(blue));
        }
    }

    @Test public void countedOnceItIsSurelySeen() {
        see(1, 1);
        assertEquals(0, tips.getTips(false));
        assertEquals(1, tips.getUp(false));
        see(-1, 0.1);
        see(1, 0.5);
        assertEquals("two pictures are not enough", 0, tips.getTips(false));
        see(0, 20);
        for (int i = 0; i < 50; i++) tips.update(t += 0.02, picture, -1, 0, shot, 4);
        assertEquals("the same picture again says nothing new", 0, tips.getTips(false));
        see(-1, 0.4);
        assertEquals(1, tips.getTips(false));
        assertEquals(-1, tips.getUp(false));
        see(1, 0.4);
        assertEquals(2, tips.getTips(false));
        assertEquals("nobody looked at the blue one", 0, tips.getTips(true) + tips.getUp(true));
    }

    @Test public void theHitRateOfOneRun() {
        see(1, 1);
        shot = 4;
        see(-1, 1);
        assertNull("nobody knows what was in the cell before", tips.getRate(false));
        assertTrue(tips.describe(false), tips.describe(false).contains("1 tip, hit rate: after the next tip"));
        shot = 16;
        see(1, 1);
        double[] one = tips.getRate(false);
        assertEquals(0.67, one[0], 0.05);
        assertTrue("one tip says little", one[1] > 0.1);
        shot = 20;
        see(-1, 1);
        assertEquals("4 balls can't tip it: somebody helped, not for the rate", one[0], tips.getRate(false)[0], 1e-9);
        assertEquals(3, tips.getTips(false));
        for (int i = 0; i < 6; i++) {
            shot += 12;
            see(i % 2 == 0 ? 1 : -1, 1);
        }
        assertTrue("more tips, surer", tips.getRate(false)[1] < 0.6 * one[1]);
        tips.keep(false, 0);
        assertTrue(HiveTips.describeBefore(), HiveTips.describeBefore().startsWith("Last run: 9 tips, about 6"));
    }

    /** Bursts of 4 or 3 balls, each going in with the same chance, the hive tips with the 7th: on average it finds that chance. */
    @Test public void rightOnAverage() {
        Random random = new Random(33541);
        for (double p : new double[]{0.4, 0.55, 0.67, 0.8, 0.9}) {
            double sum = 0, inside = 0;
            for (int run = 0; run < 400; run++) {
                List<int[]> rounds = new ArrayList<>();
                for (int k = 0; k < 4; k++) {
                    int n = 0, in = 0, b = 0;
                    while (in < 7) {
                        n += b = random.nextDouble() < 0.85 ? 4 : 3;
                        for (int i = 0; i < b; i++) if (random.nextDouble() < p) in++;
                    }
                    rounds.add(new int[]{n, b});
                }
                double[] r = HiveTips.rate(rounds);
                sum += r[0] / 400;
                if (Math.abs(r[0] - p) <= r[1]) inside++;
            }
            assertEquals(p, sum, 0.035);
            assertEquals("its +- is honest (about 68 %)", 0.68, inside / 400, 0.1);
        }
    }

    /** The balls between two tips in the logs of 24 to 26 Dec 2026 (how many balls, how often). */
    @Test public void theRealTips() {
        int[][] real = {{7, 1}, {8, 16}, {10, 2}, {11, 7}, {12, 31}, {13, 2}, {14, 1}, {16, 12}, {17, 1}, {19, 2}, {20, 4}, {22, 1}};
        List<int[]> rounds = new ArrayList<>();
        for (int[] r : real) for (int i = 0; i < r[1]; i++) rounds.add(new int[]{r[0], 4});
        double[] rate = HiveTips.rate(rounds);
        assertEquals(0.64, rate[0], 0.01);
        assertEquals(0.02, rate[1], 0.006);
    }

    @Test public void autoGoesOnInTeleOp() {
        see(1, 1);
        shot = 4;
        see(-1, 1);
        tips.keep(false, 0);
        HiveTips next = HiveTips.goOn(true, 20_000_000_000L);
        assertEquals(1, next.getTips(false));
        assertEquals(-1, next.getUp(false));
        tips = next;
        picture = 0;
        shot = 8;                                            // 4 more in Auto would have been seen; here all in TeleOp
        see(1, 1);
        assertEquals(2, next.getTips(false));
        assertEquals("8 balls from tip to tip", HiveTips.rate(java.util.Collections.singletonList(new int[]{8, 4}))[0], next.getRate(false)[0], 1e-9);
        next.keep(false, 0);
        assertEquals("put somewhere else: a new count", 0, HiveTips.goOn(false, 1).getTips(false));
        next.keep(false, 0);
        assertEquals("much later: a new count", 0, HiveTips.goOn(true, 100_000_000_000L).getTips(false));
    }
}
