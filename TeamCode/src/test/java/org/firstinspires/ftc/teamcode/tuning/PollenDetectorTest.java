package org.firstinspires.ftc.teamcode.tuning;

import org.firstinspires.ftc.teamcode.control.FlywheelModel;
import org.junit.Test;

import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.util.ArrayDeque;
import java.util.Random;

import static org.firstinspires.ftc.teamcode.RobotConstants.SHOT_FEED_WINDOW;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

/** The pollen counter at the loop times of the robot: 5 ms alone, ~25 ms with the drive. */
public class PollenDetectorTest {

    private static final FlywheelModel MODEL = new FlywheelModel(13272.8, 2781.9, 104.6);
    private static final double[] LOOPS = {0.005, 0.010, 0.015, 0.020, 0.025, 0.030};

    /** A flywheel at full power that pollen hit at these times (s); what the hub reads is a 50 ms average in 42.9 rpm steps. */
    private static int count(double loop, long seed, double drop, double seconds, double from, double... hits) {
        Random rnd = new Random(seed);
        PollenDetector detector = new PollenDetector();
        ArrayDeque<double[]> last = new ArrayDeque<>();
        double rpm = from, next = 0.06 + loop * rnd.nextDouble();
        int counted = 0;
        for (double t = 0; t < seconds; t += 0.0005) {
            rpm = MODEL.predict(rpm, 1, 0.0005, 12);
            for (double hit : hits) if (t >= hit && t < hit + 0.03) rpm -= drop * 0.0005 / 0.03;
            last.addLast(new double[]{t, rpm});
            while (last.peekFirst()[0] < t - 0.05) last.removeFirst();
            if (t < next) continue;
            next = t + loop * (0.8 + 0.4 * rnd.nextDouble());
            double sum = 0;
            for (double[] r : last) sum += r[1];
            counted += detector.update(t, Math.round(sum / last.size() / 42.857) * 42.857, 1, 12, MODEL, true);
        }
        return counted;
    }

    @Test public void countsEachPollenOnceAtEveryLoopTime() {
        for (double loop : LOOPS) for (long seed = 0; seed < 20; seed++) for (double drop : new double[]{260, 340, 400}) {
            String what = loop + " s, " + drop + " rpm, seed " + seed;
            assertEquals(what, 1, count(loop, seed, drop, 0.8, 4400, 0.3));
            assertEquals(what, 4, count(loop, seed, drop, 1.6, 4400, 0.3, 0.55, 0.8, 1.05));
        }
    }

    @Test public void countsTwoRightBehindEachOther() {
        int right = 0, all = 0;
        for (double loop : LOOPS) for (long seed = 0; seed < 50; seed++) {
            all++;
            if (count(loop, seed, 320, 0.9, 4400, 0.3, 0.39) == 2) right++;
        }
        assertTrue(right + " of " + all, right >= 0.95 * all);
    }

    @Test public void countsNothingWithoutPollen() {
        for (double loop : LOOPS) for (long seed = 0; seed < 20; seed++) {
            assertEquals(0, count(loop, seed, 0, 2, 4400));
            assertEquals(0, count(loop, seed, 0, 2, 2500));              // spinning up
        }
    }

    /** Real bursts of 4 at ~25 ms per loop, of which the counter before 22 Dec saw 1 or 2. */
    @Test public void countsTheRealBursts() throws Exception {
        int bursts = 0, was = 0, counted = 0, burst = 0;
        PollenDetector detector = null;
        double fed = -9;
        assertNotNull(getClass().getResource("/pollen_bursts_21dec.csv"));
        try (BufferedReader in = new BufferedReader(new InputStreamReader(getClass().getResourceAsStream("/pollen_bursts_21dec.csv")))) {
            in.readLine();
            in.readLine();
            for (String line; (line = in.readLine()) != null; ) {
                String[] p = line.split(",");
                if (Integer.parseInt(p[0]) != burst) {
                    if (burst > 0) assertEquals("burst " + burst, 4, counted);
                    burst = Integer.parseInt(p[0]);
                    bursts++;
                    was += Integer.parseInt(p[1]);
                    counted = 0;
                    detector = new PollenDetector();
                    fed = -9;
                }
                double t = Double.parseDouble(p[2]);
                if (p[6].equals("1") && !p[7].equals("0")) fed = t;
                counted += detector.update(t, Double.parseDouble(p[5]), Double.parseDouble(p[3]), Double.parseDouble(p[4]), MODEL, t - fed < SHOT_FEED_WINDOW);
            }
        }
        assertEquals("burst " + burst, 4, counted);
        assertEquals(6, bursts);
        assertTrue("" + was, was <= 12);
    }
}
