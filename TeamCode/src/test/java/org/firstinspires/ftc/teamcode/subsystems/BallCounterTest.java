package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.subsystems.BallCounter.Ball;
import org.junit.Test;

import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.util.Random;
import java.util.zip.GZIPInputStream;

/** Simulated balls rolling past the color sensor at the intake: every one counted once, nothing else counted. */
public class BallCounterTest {

    private static final double[] YELLOW = {0.361, 0.524, 0.113}, RED = {0.561, 0.232, 0.114}, BLUE = {0.143, 0.427, 0.429};
    private static final double[] ROOM = {0.25, 0.475, 0.275};

    /** A ball: where its middle is along the path (in, 0 = in front of the sensor), its size and color. */
    private static class Rolling {
        double x, radius = 1.4, stop = 99, wobble = 0, hz = 6;     // stop: no further than this; there the intake wheel shakes it by this much (in)
        double[] color = YELLOW;
        double dentAt = 0, dentWide = 0, dent = 1;             // a spot that reflects less (real log, 23 Dec: one ball dips to 0.52-0.83 of its peak)
        Rolling(double x) { this.x = x; }
    }

    /**
     * The sensor (a 25 degree cone; the reflection measured every psMs, the color as the mean light of 25 ms) and the
     * thread that reads it every COLOR_PERIOD_S, sometimes late.
     */
    private static class Sim {
        final Random rnd;
        final BallCounter counter = new BallCounter();
        double gap = 0.6, off = 0, room = 40, shade = 0, psMs = 6.25, readMs = COLOR_PERIOD_S * 1000;    // gap: sensor to the ball's side; shade: how much of the room light a ball keeps out
        double t = 0, psT, lsT, readT, near = 27;
        double[] light = new double[3];
        int lightN = 0;
        final int[] rgb = new int[3];
        Rolling[] balls = {};
        int direction = 1;

        Sim(long seed) {
            rnd = new Random(seed);
            psT = rnd.nextDouble() * 0.006;
            lsT = rnd.nextDouble() * 0.025;
        }

        /** Moves everything on by v (in/s, + = into the robot) for s seconds. */
        void run(double s, double v) {
            for (double end = t + s; t < end; t += 0.0005) {
                for (Rolling b : balls) {
                    b.x += v * 0.0005;
                    if (b.x > b.stop) b.x = b.stop;
                }
                double raw = 0;
                for (int k = -2; k <= 2; k++) {
                    double slope = Math.tan(Math.toRadians(6 * k)), best = 12;
                    double[] color = null;
                    double dent = 1;
                    for (Rolling b : balls) {
                        double d = hit(b, slope);
                        if (d < best) { best = d; color = b.color; dent = Math.abs(b.x - b.dentAt) < b.dentWide / 2 ? b.dent : 1; }
                    }
                    raw += (best < 6 ? 27 + dent * (BallCounter.rawAt(Math.max(0.35, best)) - 27) : 27) / 5;
                    for (int c = 0; c < 3; c++)
                        light[c] += (room * (color == null ? 1 : 1 - shade) * ROOM[c] + (color == null ? 0 : 900 / Math.pow(best + 0.4, 2) * color[c])) / 5;
                }
                lightN++;
                if (t >= psT) { psT += psMs / 1000; near = Math.min(2047, raw * (1 + 0.03 * rnd.nextGaussian())); }
                if (t >= lsT) {
                    lsT += 0.025;
                    for (int c = 0; c < 3; c++) {
                        rgb[c] = (int) Math.max(0, light[c] / lightN + 3 * rnd.nextGaussian());
                        light[c] = 0;
                    }
                    lightN = 0;
                }
                if (t >= readT) {
                    readT = t + readMs / 1000 + (rnd.nextInt(10) == 0 ? 0.012 * rnd.nextDouble() : 0.002 * rnd.nextDouble());
                    counter.update(t, (int) near, rgb[0], rgb[1], rgb[2], direction);
                }
            }
        }

        /** Distance along one ray to the ball's side (in), 99 = past it. The ball rolls off by `off` above the sensor. */
        private double hit(Rolling b, double slope) {
            double x = b.x < b.stop || direction == 0 ? b.x : b.x + b.wobble * Math.sin(2 * Math.PI * b.hz * t);
            double r = Math.sqrt(Math.max(0.01, b.radius * b.radius - off * off)), y = gap + b.radius;
            double a = 1 + slope * slope, h = y + slope * x, c = y * y + x * x - r * r, q = h * h - a * c;
            return q < 0 ? 99 : (h - Math.sqrt(q)) / a * Math.sqrt(a);
        }
    }

    /** Share of loads of 4 pollen counted as exactly 4: speed (in/s), sensor gap (in), space between the balls (in). */
    private static double right(double v, double gap, double space, double psMs, double readMs) {
        int n = 200;
        return java.util.stream.IntStream.range(0, n).parallel().filter(i -> {
            Sim sim = new Sim(1000 * i + 7);
            sim.gap = gap;
            sim.off = 0.7 * sim.rnd.nextDouble();
            sim.room = 20 + 150 * sim.rnd.nextDouble();
            sim.shade = sim.rnd.nextDouble();
            sim.psMs = psMs;
            sim.readMs = readMs;
            sim.balls = new Rolling[4];
            double x = -6;
            for (int k = 0; k < 4; k++) {
                sim.balls[k] = new Rolling(x);
                x -= 2.8 + space * (space < 0.5 ? 1 : 0.5 + sim.rnd.nextDouble());
            }
            sim.run((12 - x) / v, v);
            sim.run(0.1, 0);
            return sim.counter.size() == 4;
        }).count() / (double) n;
    }

    @Test
    public void countsFourPollenRollingIn() {
        for (double gap : new double[]{0.3, 0.8, 1.3})
            for (double ms : new double[]{0.5, 1, 2})
                assertTrue("gap " + gap + ", " + ms + " m/s", right(ms * 39.37, gap, 4, 6.25, 8) >= 0.98);
        for (double gap : new double[]{0.3, 0.5, 0.65})      // the real ones: 0.45-0.75 in at their nearest (logs of 22 and 23 Dec)
            assertTrue("touching each other, gap " + gap, right(39.37, gap, 0, 6.25, 8) >= 0.98);
        assertTrue("the SDK's 100 ms, once per loop: why BallSensor does it itself", right(39.37, 0.8, 4, 100, 26) < 0.5);
    }

    private static Sim sim(double[]... colors) {
        Sim sim = new Sim(5);
        sim.balls = new Rolling[colors.length];
        for (int i = 0; i < colors.length; i++) {
            sim.balls[i] = new Rolling(-5 - 6 * i);
            sim.balls[i].color = colors[i];
            if (colors[i] != YELLOW) sim.balls[i].radius = 1.8;
        }
        return sim;
    }

    @Test
    public void knowsNectarAndSpitsTheLastOneOut() {
        Sim sim = sim(YELLOW, RED, BLUE);
        sim.run(0.7, 40);
        assertEquals("pollen RED BLUE", sim.counter.list());
        sim.direction = -1;
        while (sim.balls[2].x > -4) sim.run(0.01, -40);
        sim.run(0.05, 0);
        assertEquals("pollen RED", sim.counter.list());
        assertEquals(Ball.BLUE, sim.counter.getLast());
        assertTrue(!sim.counter.has(Ball.BLUE));
    }

    @Test
    public void aBallStandingInFrontCountsOnceAndNotAfterItIsSpitOut() {
        Sim sim = sim(YELLOW);
        while (sim.balls[0].x < -0.3) sim.run(0.005, 40);
        sim.run(0.2, 0);                                     // longer with the intake pulling: full
        assertEquals("in while it stands there", 1, sim.counter.size());
        sim.direction = 0;
        sim.run(1, 0);
        sim.direction = 1;
        sim.run(0.05, 0);
        sim.run(0.3, 40);
        assertEquals("and only once", 1, sim.counter.size());

        sim = sim(YELLOW);
        while (sim.balls[0].x < -0.3) sim.run(0.005, 40);
        sim.run(0.2, 0);
        sim.direction = -1;
        sim.run(0.3, -40);
        assertEquals(0, sim.counter.size());
        sim.direction = 1;
        sim.run(0.5, 0);
        assertEquals(0, sim.counter.size());
    }

    /** Loads of `n` balls lining up from the gate, the last one standing about at the sensor if there are 4. {counted right, FULL right}. */
    private static double[] linedUp(int n, double v, double space, double wobble, double hold) {
        int runs = 200;
        int[] ok = java.util.stream.IntStream.range(0, runs).parallel().map(i -> {
            Sim sim = new Sim(77 * i + 3);
            sim.gap = 0.25 + 0.35 * sim.rnd.nextDouble();
            sim.off = 0.6 * sim.rnd.nextDouble();
            sim.room = 20 + 150 * sim.rnd.nextDouble();
            sim.shade = sim.rnd.nextDouble();
            sim.balls = new Rolling[n];
            double at = 1.6 * sim.rnd.nextDouble() - 0.8;                 // where the 4th one comes to stand
            for (int k = 0; k < n; k++) {
                sim.balls[k] = new Rolling(-6 - k * (2.8 + space));
                sim.balls[k].stop = at + 2.9 * (3 - k);
                sim.balls[k].wobble = wobble;
                sim.balls[k].hz = 3 + 9 * sim.rnd.nextDouble();
            }
            sim.run((6 + at + (n - 1) * (2.8 + space) + 2.9 * (4 - n)) / v + hold, v);
            return (sim.counter.size() == n ? 1 : 0) + (sim.counter.isFull() == (n == 4) ? 2 : 0);
        }).toArray();
        return new double[]{java.util.Arrays.stream(ok).filter(k -> (k & 1) > 0).count() / (double) runs,
                java.util.Arrays.stream(ok).filter(k -> (k & 2) > 0).count() / (double) runs};
    }

    @Test
    public void aBallThatStaysAtTheSensorMeansFull() {
        for (double v : new double[]{5, 10, 20, 40, 80})
            for (double space : new double[]{0, 1, 4}) {
                String s = v + " in/s, " + space + " in apart ";
                double[] still = linedUp(4, v, space, 0, 1), shaken = linedUp(4, v, space, 0.3, 1.7), three = linedUp(3, v, space, 0.2, 1);
                assertTrue(s + "4 of 4 " + still[0] + " " + still[1], still[0] >= 0.99 && still[1] >= 0.99);
                assertTrue(s + "shaken " + shaken[0] + " " + shaken[1], shaken[0] >= 0.99 && shaken[1] >= 0.99);
                assertTrue(s + "3 are not full " + three[1], three[1] >= 0.99);
            }
    }

    @Test
    public void fullWhateverWasCountedAndNeverFive() {
        Sim sim = sim(RED);                                  // three were put in by hand
        sim.balls[0].stop = 0.2;
        sim.run(1, 40);
        assertEquals("pollen pollen pollen RED", sim.counter.list());
        assertTrue(sim.counter.isFull());
        assertEquals("4 of 4 FULL", sim.counter.toString());
        sim.run(5, 40);                                      // the intake goes on pulling at it
        sim.balls[0].wobble = 1.5;
        sim.run(5, 40);
        assertEquals("pollen pollen pollen RED", sim.counter.list());
        sim.direction = -1;
        sim.balls[0].stop = 99;
        sim.run(0.3, -40);
        assertEquals("spat out", "pollen pollen pollen", sim.counter.list());
        assertTrue(!sim.counter.isFull());

        sim = sim(YELLOW);
        sim.balls[0].stop = 0;
        sim.run(1, 40);
        sim.counter.setFired(1);
        assertEquals("one shot", 3, sim.counter.size());
        assertTrue(!sim.counter.isFull());
        for (int k = 2; k <= 4; k++) sim.counter.setFired(k);
        assertEquals(0, sim.counter.size());

        sim = sim(YELLOW, YELLOW, YELLOW, YELLOW, YELLOW, YELLOW);
        sim.run(1.5, 40);
        assertEquals("never more than 4: no room", 4, sim.counter.size());
        sim = sim(YELLOW, YELLOW, YELLOW, YELLOW, BLUE);
        sim.run(1.5, 40);
        assertEquals("the last color stays", "pollen pollen pollen BLUE", sim.counter.list());
    }

    @Test
    public void notFullWhenItRollsOnOrTheIntakeIsOff() {
        Sim sim = sim(YELLOW);
        sim.balls[0].stop = 0;
        sim.run(1, 40);
        assertEquals(4, sim.counter.size());
        sim.balls[0].stop = 99;                              // it was only held up
        sim.run(0.6, 40);
        assertEquals("there was room after all", 1, sim.counter.size());
        assertTrue(!sim.counter.isFull());

        sim = sim(YELLOW);
        while (sim.balls[0].x < 0) sim.run(0.005, 40);
        sim.direction = 0;                                   // trigger let go with the ball in front
        sim.run(5, 0);
        assertTrue("standing because nothing pulls says nothing", !sim.counter.isFull());
    }

    /** Every Auto of 24 and 25 Dec: the 4th preloaded ball stood at the sensor at INIT and was shot; with the first reading after that it counted as a new one. */
    @Test
    public void aBallThatWasShotDoesNotComeInWhenTheSensorIsReadAgain() {
        for (int seed = 0; seed < 60; seed++) for (boolean fired : new boolean[]{false, true}) for (int n = 0; n <= 4; n++) {
            Sim sim = new Sim(seed);
            sim.balls = new Rolling[]{new Rolling(0.6 * sim.rnd.nextDouble() - 0.3)};
            sim.direction = 0;
            sim.run(seed % 3 == 0 ? 0.001 : 0.1, 0);         // INIT: one reading, or a few
            assertEquals(0, sim.counter.size());
            if (fired) for (int k = 1; k <= 4; k++) sim.counter.setFired(k);
            sim.balls = new Rolling[n];
            for (int k = 0; k < n; k++) {
                sim.balls[k] = new Rolling(-8 - 6 * k);
                sim.balls[k].stop = 2.9 * (3 - k);
            }
            sim.t = sim.readT = sim.psT = sim.lsT = 5;
            sim.near = 27;
            sim.counter.setFired(0);
            sim.direction = 1;
            sim.run(0.1, 0);
            assertEquals("nothing came yet", 0, sim.counter.size());
            sim.run(1.6, 40);
            assertEquals("then exactly what came", n, sim.counter.size());
        }
    }

    /** ... and one that still stands there when the intake pulls again was never counted: it comes in now. */
    @Test
    public void aBallThatStillStandsThereCountsWhenItIsPulledIn() {
        Sim sim = sim(YELLOW);
        sim.balls[0].x = -0.2;
        sim.direction = 0;
        sim.run(0.1, 0);
        sim.t = sim.readT = sim.psT = sim.lsT = 5;
        sim.direction = 1;
        sim.run(0.02, 0);
        sim.run(0.5, 40);
        assertEquals(1, sim.counter.size());
    }

    /** Driving with the intake only holding the balls: what comes into view is one of them, not a new one. */
    @Test
    public void aBallThatComesIntoViewWhileDrivingIsNotANewOne() {
        Sim sim = sim(YELLOW, YELLOW, YELLOW);
        sim.run(0.8, 40);
        assertEquals(3, sim.counter.size());
        sim.counter.setKeeping(true);
        sim.readMs = COLOR_KEEP_PERIOD_S * 1000;
        sim.run(0.5, 0);
        sim.balls = new Rolling[]{new Rolling(3)};
        while (sim.balls[0].x > 0.3) sim.run(0.005, -15);
        sim.run(0.5, 0);
        sim.run(0.5, 20);
        assertEquals("rolled back in", 3, sim.counter.size());
        sim.counter.setKeeping(false);
        sim.readMs = COLOR_PERIOD_S * 1000;
        sim.balls = new Rolling[]{new Rolling(-5)};
        sim.run(0.3, 40);
        assertEquals("loading again: the 4th", 4, sim.counter.size());
    }

    @Test
    public void the4thOneThatIsLostOnTheWayIsNotCountedAnyLonger() {
        for (int seed = 0; seed < 40; seed++) for (boolean lost : new boolean[]{false, true}) {
            Sim sim = new Sim(seed);
            sim.balls = new Rolling[4];
            for (int k = 0; k < 4; k++) {
                sim.balls[k] = new Rolling(-5 - 6 * k);
                sim.balls[k].stop = 2.9 * (3 - k);
            }
            sim.run(1.6, 40);
            assertEquals("4 of 4 FULL", sim.counter.toString());
            sim.direction = 0;
            sim.run(0.5, 0);
            sim.direction = 1;
            sim.counter.setKeeping(true);
            sim.readMs = COLOR_KEEP_PERIOD_S * 1000;
            sim.balls[3].wobble = 0.5;
            sim.run(3, 20);
            assertEquals("held", "4 of 4 FULL", sim.counter.toString());
            sim.balls = new Rolling[]{sim.balls[3]};             // only the last one rolls
            while (sim.balls[0].x > -4) sim.run(0.005, -30);
            assertEquals("not given up yet", 4, sim.counter.size());
            if (lost) sim.balls = new Rolling[0];
            sim.run(1, 20);
            assertEquals(lost ? "3 of 4" : "4 of 4 FULL", sim.counter.toString());
        }
    }

    /** Every reading of a Color Sensor Test on the robot, played back; the count and "F" for full at these times (s). */
    static String replay(String log, double... at) throws Exception {
        BallCounter counter = new BallCounter();
        StringBuilder s = new StringBuilder();
        try (BufferedReader in = new BufferedReader(new InputStreamReader(new GZIPInputStream(BallCounterTest.class.getResourceAsStream("/color/" + log + ".csv.gz"))))) {
            in.readLine();
            double t0 = Double.NaN;
            int k = 0;
            for (String line; (line = in.readLine()) != null; ) {
                String[] v = line.split(",");
                double t = Double.parseDouble(v[0]);
                if (Double.isNaN(t0)) t0 = t;
                for (; k < at.length && t - t0 > at[k]; k++) s.append(counter.size()).append(counter.isFull() ? "F " : " ");
                counter.update(t, Integer.parseInt(v[1]), Integer.parseInt(v[2]), Integer.parseInt(v[3]), Integer.parseInt(v[4]), Integer.parseInt(v[5]));
            }
        }
        return s.toString().trim();
    }

    @Test
    public void countsTheRealLogsRight() throws Exception {
        assertEquals("1 2 3 4", replay("22dec_1516", 8, 12, 15, 19.9));
        assertEquals("3 loaded, not 4", "1 2 3 3", replay("23dec_1340", 8, 10, 12, 19));
        assertEquals("the standing 4th goes out first", "3 4F 0", replay("23dec_1340", 99, 112.5, 114.6));
        // the sensor turned another way: 4 loads of 4 pollen, each spat out again
        assertEquals("1 2 3 4F 0", replay("23dec_1350_turned", 8, 9, 13.1, 14.5, 23));
        assertEquals("the 4th stood lower than half its peak: out it counts too", "1 2 3 4F 0", replay("23dec_1350_turned", 26, 26.6, 27.5, 28.6, 31));
        assertEquals("trigger released 0.3 s after it stood: 4, not FULL yet", "1 2 3 4 0", replay("23dec_1350_turned", 39, 40, 41.3, 42.34, 44.4));
        assertEquals("1 2 3 4F 0", replay("23dec_1350_turned", 47, 48, 49.3, 50.8, 53));
    }

    /** Real log 33541_color_20261223_134058, 11.44 s: one pollen, 79 ms, one reading of 327 between 543 and 459. It counted as two. */
    @Test
    public void aDipInOneBallIsNotASecondBall() {
        int[][] real = {{63, 28, 53, 29}, {60, 29, 56, 30}, {68, 29, 56, 30}, {76, 29, 56, 30}, {137, 66, 119, 44}, {190, 66, 119, 44}, {433, 269, 455, 118},
                {543, 269, 455, 118}, {327, 269, 455, 118}, {459, 524, 882, 208}, {293, 524, 882, 208}, {200, 373, 627, 149}, {91, 373, 627, 149},
                {80, 373, 627, 149}, {60, 78, 137, 47}, {65, 78, 137, 47}, {60, 30, 57, 30}, {61, 30, 57, 30}, {59, 28, 53, 29}, {59, 28, 53, 29}};
        int[] ms = {12, 11, 9, 9, 10, 10, 11, 9, 13, 11, 11, 10, 9, 8, 9, 12, 10, 10, 10, 10};
        BallCounter counter = new BallCounter();
        double t = 100;
        for (int i = 0; i < real.length; i++) {
            counter.update(t, real[i][0], real[i][1], real[i][2], real[i][3], 1);
            t += ms[i] / 1000.0;
        }
        assertEquals(1, counter.size());

        for (double v : new double[]{15, 40, 80}) {              // and simulated ones, each with a darker spot somewhere
            long ok = java.util.stream.IntStream.range(0, 300).filter(i -> {
                Sim sim = new Sim(91 * i + 11);
                sim.gap = 0.25 + 0.35 * sim.rnd.nextDouble();
                sim.balls = new Rolling[3];
                for (int k = 0; k < 3; k++) {
                    sim.balls[k] = new Rolling(-5 - 6 * k);
                    sim.balls[k].dentAt = 1.6 * sim.rnd.nextDouble() - 0.8;
                    sim.balls[k].dentWide = 0.4 + 0.6 * sim.rnd.nextDouble();
                    sim.balls[k].dent = 0.5 + 0.35 * sim.rnd.nextDouble();
                }
                sim.run(28 / v, v);
                return sim.counter.size() == 3;
            }).count();
            assertTrue(v + " in/s: 3 of 3 in " + ok + " of 300", ok >= 294);
        }
    }

    @Test
    public void rollersHandsAndWallsAreNoBalls() {
        for (double[] color : new double[][]{ROOM, {0.362, 0.388, 0.25}, {0.33, 0.42, 0.25}, {0.22, 0.52, 0.26}}) {
            Sim sim = sim(color, color, color, color, color);
            for (Rolling b : sim.balls) b.radius = 0.5;
            sim.run(2, 40);
            assertEquals(0, sim.counter.size());
        }
    }

    @Test
    public void aBurstTakesThemOut() {
        Sim sim = sim(YELLOW, YELLOW, YELLOW);
        sim.run(0.8, 40);
        assertEquals(3, sim.counter.size());
        sim.counter.setFired(1);
        sim.counter.setFired(1);
        sim.counter.setFired(2);
        assertEquals(1, sim.counter.size());
        sim.counter.setFired(0);                         // the next burst
        assertEquals(1, sim.counter.size());
        for (int k = 1; k <= 4; k++) sim.counter.setFired(k);
        assertEquals(0, sim.counter.size());
        sim.counter.setFired(4);
    }

    @Test
    public void readsTheRegisters() {
        byte[] d = new byte[15];
        assertEquals("no answer", null, BallSensor.values(d));
        d[1] = (byte) 0xF0; d[2] = 0x0A;                     // 0x2F0 and the overflow bit
        d[6] = (byte) 0x80; d[7] = 0x01;                     // green 0x180
        d[9] = 5; d[10] = (byte) 0x90;                       // blue 0x9005
        d[12] = 7; d[14] = 0x01;                             // red 0x10007
        org.junit.Assert.assertArrayEquals(new int[]{0x2F0, 0x10007, 0x180, 0x9005}, BallSensor.values(d));
        assertEquals(6, BallCounter.inches(20), 0);
        assertEquals(2, BallCounter.inches((int) Math.round(BallCounter.rawAt(2))), 0.02);
    }

    @Test
    public void theLightBreathesThroughAllItsColors() {
        assertEquals(LIGHT_RED, StatusLight.breath(0), 1e-9);
        assertEquals(LIGHT_VIOLET, StatusLight.breath(LIGHT_BREATH_S / 2), 1e-9);
        assertEquals(LIGHT_RED, StatusLight.breath(LIGHT_BREATH_S), 1e-9);
        for (double t = 0; t < LIGHT_BREATH_S; t += 0.02)
            assertTrue("smooth", Math.abs(StatusLight.breath(t + 0.02) - StatusLight.breath(t)) < 0.006);
    }
}
