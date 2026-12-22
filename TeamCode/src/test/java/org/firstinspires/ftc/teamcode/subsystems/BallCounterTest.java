package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.subsystems.BallCounter.Ball;
import org.junit.Test;

import java.util.Random;

/** Simulated balls rolling past the color sensor at the intake: every one counted once, nothing else counted. */
public class BallCounterTest {

    private static final double[] YELLOW = {0.361, 0.524, 0.113}, RED = {0.561, 0.232, 0.114}, BLUE = {0.143, 0.427, 0.429};
    private static final double[] ROOM = {0.25, 0.475, 0.275};

    /** A ball: where its middle is along the path (in, 0 = in front of the sensor), its size and color. */
    private static class Rolling {
        double x, radius = 1.4;
        double[] color = YELLOW;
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
                for (Rolling b : balls) b.x += v * 0.0005;
                double raw = 0;
                for (int k = -2; k <= 2; k++) {
                    double slope = Math.tan(Math.toRadians(6 * k)), best = 12;
                    double[] color = null;
                    for (Rolling b : balls) {
                        double d = hit(b, slope);
                        if (d < best) { best = d; color = b.color; }
                    }
                    raw += (best < 6 ? BallCounter.rawAt(Math.max(0.35, best)) : 27) / 5;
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
            double r = Math.sqrt(Math.max(0.01, b.radius * b.radius - off * off)), y = gap + b.radius;
            double a = 1 + slope * slope, h = y + slope * b.x, c = y * y + b.x * b.x - r * r, q = h * h - a * c;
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
        assertTrue("touching each other", right(39.37, 0.8, 0, 6.25, 8) >= 0.98);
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
        sim.run(1, 0);
        assertEquals("in while it stands there", 1, sim.counter.size());
        sim.direction = 0;
        sim.run(1, 0);
        sim.direction = 1;
        sim.run(0.05, 0);
        sim.run(0.3, 40);
        assertEquals("and only once", 1, sim.counter.size());

        sim = sim(YELLOW);
        while (sim.balls[0].x < -0.3) sim.run(0.005, 40);
        sim.run(1, 0);
        sim.direction = -1;
        sim.run(0.3, -40);
        assertEquals(0, sim.counter.size());
        sim.direction = 1;
        sim.run(0.5, 0);
        assertEquals(0, sim.counter.size());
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
