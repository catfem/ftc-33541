package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * How far the robot moved, from what the two pods counted and nothing else (team, 22 Dec 2026: the counter hit
 * measures with this, not with the position on the field).
 *
 * Every Pinpoint read brings the pods' raw counts besides the position the Pinpoint works out. This adds up the
 * counts itself, in a frame of its own: a position that leaps (a bad read, a Pinpoint that restarted, a Limelight
 * fix) can't move it. The turn since the last read comes from the gyro; when the heading leaps too, from its rate.
 *
 * It also says whether the Pinpoint's position is possible: a robot can't go faster than TOP_IPS or turn faster
 * than TOP_RADPS. Two kinds of leap: the Pinpoint repeated an old answer for a while (22 Dec logs: 0.2-1 s) and then
 * caught up, that way is real; anything else (it restarted, a bad read) is not.
 *
 * Which way a raw count goes for each pod is compared with the position in the first few mm (they come from the
 * same counts); until then the position's own steps are used.
 *
 * No hardware in here: the PC tests run it. Inches, seconds, radians, + = forward, left, counter-clockwise.
 */
public class PodCount {

    /** The drive reaches ~93 in/s and ~8 rad/s; with room for being hit. */
    static final double TOP_IPS = 130, TOP_RADPS = 14;

    /** One pod's raw counts. */
    private static class Pod {
        private int last;
        private double same = 0, size = 0;
        private int sign = 0;                       // 0 = not known yet

        /** @return inches rolled, or NaN: not known yet or impossible */
        double rolled(int raw, double expected, boolean learn, double limit) {
            double in = ((long) raw - last) / ODO_TICKS_PER_MM / 25.4;
            last = raw;
            if (Math.abs(in) > limit) return Double.NaN;         // the counter restarted
            if (sign == 0 && learn) {
                same += in * expected;
                size += expected * expected;
                if (size > 0.04) sign = same < 0 ? -1 : 1;
            }
            return sign == 0 ? Double.NaN : sign * in;
        }
    }

    private final Pod forwardPod = new Pod(), sidewaysPod = new Pod();
    private boolean started = false, possible = true, caughtUp = false;
    private double lastX, lastY, lastH, sameS = 0;           // sameS: the same answer for this long
    private double x = 0, y = 0, heading = 0, dx = 0, dy = 0;

    /**
     * Every good Pinpoint read.
     * @param dt         seconds since the last one    @param rawForward, rawSideways  the pods' raw counts
     * @param px, py, h  the Pinpoint's pose           @param omega  its gyro's turn rate
     * @param wayForward, waySideways  -1: PodDirections found this pod counting backwards in the saved setup
     */
    public void update(double dt, int rawForward, int rawSideways, double px, double py, double h, double omega,
                       int wayForward, int waySideways) {
        dx = dy = 0;
        if (!started) {
            started = true;
            forwardPod.last = rawForward;
            sidewaysPod.last = rawSideways;
            lastX = px; lastY = py; lastH = h;
            return;
        }
        double limit = TOP_IPS * Math.max(dt, 0.02) + 1, dh = h - lastH, mx = px - lastX, my = py - lastY;
        possible = Math.hypot(mx, my) <= limit && Math.abs(dh) <= TOP_RADPS * Math.max(dt, 0.02) + 0.1;
        double mid = possible ? (h + lastH) / 2 : h - omega * dt / 2;
        caughtUp = !possible && sameS > 0.1 && Math.hypot(mx, my) <= TOP_IPS * (sameS + dt) + 1
                && Math.hypot(px, py) > 1;                       // (0, 0) = it restarted
        sameS = mx == 0 && my == 0 && dh == 0 ? Math.min(sameS + dt, 3) : 0;
        if (!possible) dh = omega * dt;
        lastX = px; lastY = py; lastH = h;

        double c = Math.cos(mid), s = Math.sin(mid);
        double f = mx * c + my * s, l = -mx * s + my * c;        // the position's step; a turn alone rolls a pod too:
        double byTurnF = -ODO_FORWARD_LEFT_MM / 25.4 * dh, byTurnL = ODO_SIDEWAYS_AHEAD_MM / 25.4 * dh;
        double rf = forwardPod.rolled(rawForward, f + byTurnF, possible, limit);
        double rl = sidewaysPod.rolled(rawSideways, l + byTurnL, possible, limit);
        f = !Double.isNaN(rf) ? rf - byTurnF : possible ? f : 0;
        l = !Double.isNaN(rl) ? rl - byTurnL : possible ? l : 0;
        f *= wayForward;
        l *= waySideways;

        dx = f * c - l * s;
        dy = f * s + l * c;
        heading += dh;
        double own = heading - dh / 2, co = Math.cos(own), so = Math.sin(own);
        x += f * co - l * so;
        y += f * so + l * co;
    }

    /** Counted so far, in its own frame. */
    public double getX() { return x; }
    public double getY() { return y; }
    public double getHeading() { return heading; }
    /** Counted in the last read, in the Pinpoint's frame (for the speeds). */
    public double getDx() { return dx; }
    public double getDy() { return dy; }
    /** The Pinpoint's last step was one a robot can make. */
    public boolean isPositionPossible() { return possible; }
    /** It wasn't, but only because the Pinpoint had repeated an old answer: the way is real. */
    public boolean isCaughtUp() { return caughtUp; }
}
