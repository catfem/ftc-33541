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
 *    So balls that touch each other count one by one. One ball alone dips a little in the middle: that is not a second one.
 *  - It only counts with a ball's color: pollen yellow, nectar red or blue. Rollers, hands and walls don't count.
 *  - Intake forward: a ball that passes is in. Reverse: it is out. A ball that stops in front of the sensor is in
 *    after COLOR_STAY_S, and out again if the intake then spits it out.
 *  - FULL (team, 23 Dec 2026): the balls line up from the gate at the end of the supply, so the one that stays at the sensor
 *    while the intake pulls is the 4th: 4 of 4, whatever was counted. A ball passing by, however slowly, changes the reading
 *    all the time; one that stands there doesn't. Never more than 4: there is no room, it was one ball seen twice.
 *  - A ball that stood here when the reading stopped (INIT, a burst) and is gone when it starts again went while nobody looked: it was shot, it
 *    didn't come in. Until 25 Dec it counted as one more: every Auto with 4 preloaded thought it had 1 ball before it loaded, and drove on with 3.
 *  - KEEPING (team, 25 Dec 2026; IntakeHold): the robot drives with balls in and the intake only holds them. What comes into view then is one of
 *    them, not a new one; and a 4th one that goes out of view and doesn't come back is lost: 3 balls.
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
    // a ball at the sensor while the intake pulls: since when, since when its reading is steady, and its best color
    private boolean full = false;
    private double hereT = Double.NaN, steadyT, smooth, low, high, seenT, readT, hereMatch;
    private Ball here = Ball.NONE;
    private int assumed = 0;                             // balls that were not counted, but full says they are in
    private boolean keeping = false;

    /** One reading: time (s), reflection (0 to 2047), red / green / blue, and which way the intake runs (+1 in, -1 out, 0 off). */
    public void update(double t, int near, int r, int g, int b, int direction) {
        if (front && t - readT > COLOR_PAUSE_S) {            // before the watchers: they set readT
            peak = near - EMPTY;
            frontT = t;
            forgetColor();
            lateUntil = -1;
            if (near < rawAt(COLOR_BALL_IN)) {
                front = false;
                valley = peak;
            }
        }
        if (keeping) watchKept(t, near, r, g, b);
        else watchFull(t, near, r, g, b, direction > 0);
        double level = near - EMPTY;
        if (direction != 0 && inward != direction > 0) {
            // The ball that passed last and still stands there comes back: it counts again on its way.
            if (!front && near >= rawAt(COLOR_BALL_IN)) {
                front = true;
                frontIsIn = inward;
                frontT = t;
                peak = level;
                if (lateUntil < 0) forgetColor();
            }
            inward = direction > 0;
        }
        if (!front) {
            valley = Math.min(valley, level);
            if (near >= rawAt(COLOR_BALL_IN) && level >= COLOR_RISE * valley) {
                front = true;
                frontIsIn = !inward || full || keeping;      // spitting out, slipping out, or the 4th one wobbling: it comes from inside
                frontT = t;
                peak = level;
                if (lateUntil < 0) forgetColor();
            }
        } else {
            peak = Math.max(peak, level);
        }

        if (front || lateUntil >= 0) {
            double[] seen = ballColor(r, g, b);
            if (seen != null && seen[1] < match) {
                match = seen[1];
                kind = KINDS[(int) seen[0]];
            }
        } else if (near < rawAt(COLOR_BALL_IN)) {        // not from a ball that still stands there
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
        if (out) {
            inside.pollLast();
            notFull();
        } else if (!full) {                              // full: it is the 4th one, moving a little
            inside.addLast(kind);
            atMostFour();
        }
    }

    /** Is a ball standing at the sensor while the intake pulls? Then the robot is full. */
    private void watchFull(double t, int near, int r, int g, int b, boolean pulling) {
        boolean resumed = t - readT > 0.1;               // the sensor is not read while the intake is off
        readT = t;
        double[] seen = near >= rawAt(COLOR_BALL_IN) ? ballColor(r, g, b) : null;
        if (seen == null) {
            hereT = Double.NaN;
            if (!pulling || resumed) seenT = t;          // it can't roll on by itself
            else if (full && t - seenT > COLOR_EMPTY_S) {
                for (; assumed > 0; assumed--) inside.pollFirst();       // it rolled on: there was room
                full = false;
            }
            return;
        }
        seenT = t;
        if (!pulling || full) {
            hereT = Double.NaN;
            return;
        }
        if (Double.isNaN(hereT)) {
            hereT = steadyT = t;
            hereMatch = 9;
            smooth = low = high = near;
        }
        smooth += 0.3 * (near - smooth);                 // the sensor's noise off (~20 ms)
        if (seen[1] < hereMatch) { hereMatch = seen[1]; here = KINDS[(int) seen[0]]; }
        low = Math.min(low, smooth);
        high = Math.max(high, smooth);
        if (high > COLOR_STEADY * low) {                 // it still moves: from here on again
            steadyT = t;
            low = high = smooth;
        }
        if (t - steadyT < COLOR_FULL_S && t - hereT < COLOR_FULL_ANY_S) return;
        full = frontIsIn = true;
        if (inside.isEmpty() || inside.peekLast() != here) inside.addLast(here);       // it was not counted
        atMostFour();
        for (; inside.size() < MAX_BALLS; assumed++) inside.addFirst(Ball.POLLEN);
    }

    /** The intake only holds the balls while the robot drives (true), or it loads, spits out or stands (false). */
    public void setKeeping(boolean keeping) {
        if (keeping && !this.keeping) hereT = Double.NaN;
        this.keeping = keeping;
    }

    /** The robot was full: is the 4th one still at the sensor? */
    private void watchKept(double t, int near, int r, int g, int b) {
        boolean resumed = t - readT > 0.25;
        readT = t;
        if (resumed || near >= rawAt(COLOR_BALL_IN) && ballColor(r, g, b) != null) {
            seenT = t;
        } else if (full && t - seenT > COLOR_LOST_S) {
            last = inside.pollLast();
            notFull();
        }
    }

    private void notFull() {
        full = false;
        assumed = 0;
    }

    /** One too many: the last one was seen twice, or else (another color) one before it. */
    private void atMostFour() {
        while (inside.size() > MAX_BALLS) {
            Ball newest = inside.pollLast();
            if (inside.peekLast() != newest) {
                inside.addLast(newest);
                inside.pollFirst();
            }
        }
    }

    private void forgetColor() {
        kind = Ball.NONE;
        match = 9;
    }

    /** {which of SHARES this light looks like, how far off}, as it is or without the room's light; null = no ball's color. */
    private double[] ballColor(double r, double g, double b) {
        double[] asItIs = closest(r, g, b);
        double[] ball = Double.isNaN(roomR) ? null : closest(Math.max(0, r - roomR), Math.max(0, g - roomG), Math.max(0, b - roomB));
        return ball == null || asItIs != null && asItIs[1] <= ball[1] ? asItIs : ball;
    }

    /** The ball with this color; NONE = no ball's color, or too dark. */
    public static Ball kindOf(double red, double green, double blue) {
        double[] c = closest(red, green, blue);
        return c == null ? Ball.NONE : KINDS[(int) c[0]];
    }

    private static double[] closest(double r, double g, double b) {
        double sum = r + g + b;
        if (sum < COLOR_MIN_LIGHT) return null;
        int best = 0;
        double d = 9;
        for (int i = 0; i < SHARES.length; i++) {
            double di = Math.hypot(Math.hypot(r / sum - SHARES[i][0], g / sum - SHARES[i][1]), b / sum - SHARES[i][2]);
            if (di < d) { d = di; best = i; }
        }
        return KINDS[best] == Ball.NONE ? null : new double[]{best, d};
    }

    /** How many pollen this burst has shot so far (0 to 4): they are not in the robot any more. */
    public void setFired(int hits) {
        for (int i = fired; i < hits; i++) inside.pollFirst();
        if (hits >= MAX_BALLS && fired < hits) {         // a full burst empties it, whatever was counted, and the one at the sensor went too
            inside.clear();
            front = false;
            valley = EMPTY;
            forgetColor();
            lateUntil = -1;
        }
        if (hits > fired) notFull();
        fired = hits;
    }

    public int size() { return inside.size(); }
    public boolean has(Ball ball) { return inside.contains(ball); }
    /** The last one that went in or out. */
    public Ball getLast() { return last; }
    public boolean isInFront() { return front; }
    /** A ball stands at the sensor: the supply is full up to the gate. */
    public boolean isFull() { return full; }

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

    /** ... and back. */
    public static double reflection(double inches) { return rawAt(inches); }

    static double rawAt(double inches) { return 26.98 + 325.961 * Math.pow(inches, -1 / 0.75934); }

    @Override
    public String toString() { return String.format(Locale.US, "%d of %d%s", size(), MAX_BALLS, full ? " FULL" : ""); }
}
