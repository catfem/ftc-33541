package org.firstinspires.ftc.teamcode.subsystems;

import java.util.function.DoubleSupplier;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Reads the Pinpoint in a thread of its own (23 Dec 2026), so the loop never waits for it.
 *
 * One read takes ~10 ms (robot logs, 21-22 Dec: the loop took ~20 ms with the Pinpoint and ~10 without), and longer while
 * the color sensor is read on the same hub. The loop used to wait for that every time. Now it takes the newest reading,
 * and the position is carried on from when that was measured.
 *
 * Every ODO_PERIOD_S. A Pinpoint that doesn't answer is asked again at once, but after 5 misses only once a second:
 * hammering a silent one hung the hub (19 Dec). The thread ends by itself when no loop asks any more (OpMode over).
 */
class PinpointReader {

    /** One answer, or a miss (ok = false). Never changed after it is made: both threads may look at it. */
    static final class Reading {
        /** Counts up with every answer and miss. */
        int number;
        boolean ok, ready;
        String status = "";
        /** When it was measured (s, the clock given to the reader). */
        double t;
        /** Position (in), heading (rad), and their speeds, as the Pinpoint works them out. */
        double x, y, h, vx, vy, w;
        /** The pods' own counts. */
        int forward, sideways;
    }

    /** Asks the Pinpoint once and fills in the reading; ok stays false when nothing came back. */
    interface Source { void read(Reading into); }

    static final int MISSES = 5;
    /** The thread ends when nobody asked for this long (s). */
    private static final double FORGOTTEN_S = 0.5;
    /** When, during a read, the values are taken: soon after its start. The rest is waiting for the hub's answer. */
    private static final double TAKEN_AT = 0.3;

    private final Source source;
    private final DoubleSupplier clock;
    private volatile Reading newest;
    private volatile double askedT;
    private volatile boolean stopped = false;
    private volatile int misses = 0, allMisses = 0;
    private Thread thread;
    private int number = 0;

    PinpointReader(Source source, DoubleSupplier clock) {
        this.source = source;
        this.clock = clock;
    }

    /** Every loop: the newest reading (null: none yet), and the thread goes on reading. */
    Reading get() {
        askedT = clock.getAsDouble();
        stopped = false;
        if (thread == null || !thread.isAlive()) {
            thread = new Thread(this::run, "33541 Pinpoint");
            thread.setDaemon(true);
            thread.start();
        }
        return newest;
    }

    /** Misses in a row. */
    int getMisses() { return misses; }
    int getAllMisses() { return allMisses; }

    /** Nothing is read any more once this returns (a read takes ~10 ms), until the next get(). */
    void stop() {
        stopped = true;
        if (thread == null) return;
        try {
            thread.join(50);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    private void run() {
        while (!stopped && clock.getAsDouble() - askedT < FORGOTTEN_S) {
            double start = clock.getAsDouble();
            readOnce();
            double wait = misses >= MISSES ? 1 : ODO_PERIOD_S - (clock.getAsDouble() - start);
            try {
                Thread.sleep(Math.max(1, Math.round(wait * 1000)));      // at least 1 ms: the loop's own commands get their turn
            } catch (InterruptedException e) {
                return;
            }
        }
    }

    /** One read, now. */
    void readOnce() {
        Reading r = new Reading();
        double start = clock.getAsDouble();
        try {
            source.read(r);
        } catch (RuntimeException e) {
            r.ok = false;
        }
        if (Double.isNaN(r.x) || Double.isNaN(r.y) || Double.isNaN(r.h)) r.ok = false;
        r.t = start + TAKEN_AT * (clock.getAsDouble() - start);
        r.number = ++number;
        misses = r.ok ? 0 : misses + 1;
        if (!r.ok) allMisses++;
        newest = r;
    }
}
