package org.firstinspires.ftc.teamcode.subsystems;

import java.util.ArrayDeque;
import java.util.Iterator;
import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Which balls are in the robot, from what the color sensor at the intake sees (BallSensor reads it). Plain Java,
 * tried out on simulated balls in BallCounterTest.
 *
 *  - A ball comes into view when the reflection rises, and has passed when it has dropped to COLOR_GONE of its peak.
 *    So balls that touch each other count one by one.
 *  - It only counts with a ball's color: pollen yellow, nectar red or blue. Rollers, hands and walls don't count.
 *  - Intake forward: a ball that passes is in. Reverse: it is out. A ball that stops in front of the sensor is in
 *    after COLOR_STAY_S, and out again if the intake then spits it out.
 */
public class BallCounter {

    public enum Ball { NONE, POLLEN, RED, BLUE }

    /** The sensor's share of red, green and blue for each (REV's own values for the Color Sensor V3); the rest is no ball. */
    private static final double[][] SHARES = {
            {0.361, 0.524, 0.113}, {0.561, 0.232, 0.114}, {0.143, 0.427, 0.429},
            {0.250, 0.475, 0.275}, {0.362, 0.388, 0.250}, {0.197, 0.561, 0.240}};    // ambient light, white, green
    private static final Ball[] KINDS = {Ball.POLLEN, Ball.RED, Ball.BLUE, Ball.NONE, Ball.NONE, Ball.NONE};
    /** What the sensor reads with nothing in front of it. */
    private static final double EMPTY = 27;

    /** First = next to the shooter, last = at the intake. */
    private final ArrayDeque<Ball> inside = new ArrayDeque<>();
    private boolean front = false, frontIsIn = false, inward = true;
    private double peak, valley = EMPTY, frontT;
    // the best color match of the ball in view, and of one that just left before its color was measured
    private double match = 9, lateUntil = -1;
    private Ball kind = Ball.NONE, last = Ball.NONE;
    // the light with no ball in view, taken off so that a bright room doesn't wash the color out
    private double roomR = Double.NaN, roomG, roomB;
    private int fired = 0;

    /** One reading: time (s), reflection (0 to 2047), red / green / blue, and which way the intake runs (+1 in, -1 out, 0 off). */
    public void update(double t, int near, int r, int g, int b, int direction) {
        if (direction != 0) inward = direction > 0;
        double level = near - EMPTY;
        if (!front) {
            valley = Math.min(valley, level);
            if (near >= rawAt(COLOR_BALL_IN) && level >= COLOR_RISE * valley) {
                front = true;
                frontIsIn = !inward;                         // spitting out: it comes from inside
                frontT = t;
                peak = level;
                if (lateUntil < 0) forgetColor();
            }
        } else {
            peak = Math.max(peak, level);
        }

        if (front || lateUntil >= 0) {
            look(r, g, b);
            if (!Double.isNaN(roomR)) look(Math.max(0, r - roomR), Math.max(0, g - roomG), Math.max(0, b - roomB));
        } else {
            double k = Double.isNaN(roomR) ? 1 : 0.1;
            if (k == 1) roomR = roomG = roomB = 0;
            roomR += k * (r - roomR);
            roomG += k * (g - roomG);
            roomB += k * (b - roomB);
        }
        if (lateUntil >= 0) {
            if (kind != Ball.NONE) {
                crossed(!inward);
                lateUntil = -1;
            } else if (t > lateUntil) {
                lateUntil = -1;                              // no ball's color: something else
            }
        }
        if (!front) return;
        if (inward && !frontIsIn && kind != Ball.NONE && t - frontT >= COLOR_STAY_S) {
            crossed(false);
            frontIsIn = true;
        }
        if (level <= COLOR_GONE * peak) {
            front = false;
            valley = level;
            if (frontIsIn == inward) forgetColor();          // back where it came from
            else if (kind != Ball.NONE) { crossed(frontIsIn); forgetColor(); }
            else lateUntil = t + COLOR_LATE_S;               // the color is measured up to 25 ms after the distance
        }
    }

    private void crossed(boolean out) {
        last = kind;
        if (!out) inside.addLast(kind);
        else inside.pollLast();
    }

    private void forgetColor() {
        kind = Ball.NONE;
        match = 9;
    }

    private void look(double r, double g, double b) {
        double sum = r + g + b;
        if (sum < COLOR_MIN_LIGHT) return;
        int best = 0;
        double d = 9;
        for (int i = 0; i < SHARES.length; i++) {
            double di = Math.hypot(Math.hypot(r / sum - SHARES[i][0], g / sum - SHARES[i][1]), b / sum - SHARES[i][2]);
            if (di < d) { d = di; best = i; }
        }
        if (KINDS[best] != Ball.NONE && d < match) {
            match = d;
            kind = KINDS[best];
        }
    }

    /** How many pollen this burst has shot so far (0 to 4): they are not in the robot any more. */
    public void setFired(int hits) {
        for (int i = fired; i < hits; i++) inside.pollFirst();
        if (hits >= MAX_BALLS && fired < hits) inside.clear();   // a full burst empties it, whatever was counted
        fired = hits;
    }

    public int size() { return inside.size(); }
    public boolean has(Ball ball) { return inside.contains(ball); }
    /** The last one that went in or out. */
    public Ball getLast() { return last; }
    public boolean isInFront() { return front; }

    /** "pollen pollen RED", the next one to be shot first. */
    public String list() {
        StringBuilder s = new StringBuilder();
        for (Iterator<Ball> i = inside.iterator(); i.hasNext(); ) {
            Ball ball = i.next();
            s.append(ball == Ball.POLLEN ? "pollen" : ball.name()).append(i.hasNext() ? " " : "");
        }
        return s.toString();
    }

    /** The SDK's formula for this sensor: reflection to inches (6 = nothing in range), measured with white card. */
    public static double inches(int near) {
        return near <= EMPTY ? 6 : Math.min(6, Math.pow((near - 26.98) / 325.961, -0.75934));
    }

    static double rawAt(double inches) { return 26.98 + 325.961 * Math.pow(inches, -1 / 0.75934); }

    @Override
    public String toString() { return String.format(Locale.US, "%d of %d", size(), MAX_BALLS); }
}
