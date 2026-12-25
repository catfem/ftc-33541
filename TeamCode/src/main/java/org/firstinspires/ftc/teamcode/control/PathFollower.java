package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import org.firstinspires.ftc.teamcode.subsystems.PodDirections;

import java.util.Locale;

/**
 * Drives a PathPlan. Every loop: where on the path is the robot, how fast may it be there, and which power gives that.
 *
 *  1. Place: the nearest one on the path, from where the robot will be when the power arrives (PATH_DELAY_S). It only goes on
 *     along the path, and past a corner only once the robot got there. No clock: held up, it goes on from where it is.
 *  2. Speed: along the path as fast as the plan allows, speeding up by PATH_ACCEL_IPS2 at most, plus back to the path
 *     (PATH_KP per second and inch).
 *  3. Power: what the drive needs for that speed and its change (the numbers fitted to the real drives of 22 Dec,
 *     ODO_PREDICT_*), corrected by how much too slow or too fast the robot is (PATH_KV).
 *  4. Heading: TurnLoop, like the heading hold and the auto aim. It gets its power first.
 *  5. The last inches: like the counter hit goes back to its spot (HoldSpot.power).
 *  6. At a stop (a burst, a wait) it stops the same way (AT_STOP) and waits for goOn(). PathEvents and the OpMode shoot.
 *     Loading at a wall or a flower it pushes on until it touches (press).
 *
 * It can't get on (something is in the way): motors off for REST_S, don't press on it, then it tries again; after TRIES
 * times it gives up (BLOCKED). Far off the path (the position leaped, or the robot was carried away) it stops at once (LOST).
 *
 * No hardware in here: the PC tests run it. Inches, seconds, radians; powers + = forward, left, turning left.
 */
public class PathFollower {

    public enum State { DRIVING, AT_STOP, DONE, BLOCKED, LOST }

    private static final double END_IN = 2.5, END_OK_IN = 0.6, END_OK_RAD = Math.toRadians(1.5), END_STILL_IPS = 2, END_MAX_S = 1.5;
    /** Near enough to a shooting point: the aiming holds the rest of it, and the speed follows the distance. */
    private static final double SHOT_OK_IN = 1.5, SHOT_OK_IPS = 6;
    /** Where it only waits or loads nothing aims it: the turn must be over (a flower belongs between the arms, not under them). */
    private static final double STOP_OK_RAD = Math.toRadians(5), STOP_OK_RADPS = 0.5;
    private static final double BLOCKED_S = 1.0, REST_S = 0.7, LOST_IN = 18;
    private static final int TRIES = 5;

    private final PathPlan plan;
    private final TurnLoop turnLoop = new TurnLoop();
    private State state = State.DRIVING;
    private int at = 0;                          // the place in the plan it has reached ...
    private double s = 0;                        // ... and the exact distance
    private double wanted = 0;                   // the speed along the path that is asked for now
    private int stop = 0;                        // the next stop (or the one it is at)
    private int end;                             // the place where it stops next: that one, else the path's end
    private boolean ending = false;
    private double endS = 0, okS = 0, stuckS = 0, restS = 0, off = 0;
    private int tried = 0;                       // how often something was in the way since it last got on
    private double targetX, targetY, targetH;

    public PathFollower(PathPlan plan) {
        this.plan = plan;
        targetX = plan.x[0];
        targetY = plan.y[0];
        targetH = plan.h[0];
        end = nextEnd();
        if (end == 0) state = plan.stops.length > 0 ? State.AT_STOP : State.DONE;
    }

    private int nextEnd() { return stop < plan.stops.length ? plan.stops[stop] : plan.n - 1; }

    /** The burst or the wait is over: on to the next point. */
    public void goOn() {
        if (state != State.AT_STOP) return;
        at = end;
        s = plan.s[at];
        stop++;
        end = nextEnd();
        ending = false;
        endS = okS = 0;
        paused();
        state = at == plan.n - 1 ? State.DONE : State.DRIVING;
    }

    /**
     * Once per loop.
     * @param x, y, h   the robot on the field       @param vf, vl, w  its speed: forward, left, turning
     * @param volts     the battery                  @param pods  which ways they count (the last inches)
     * @return power {forward, left, turning left}, together at most 1
     */
    public double[] update(double dt, double x, double y, double h, double vf, double vl, double w, double volts, PodDirections pods) {
        if (state != State.DRIVING) return new double[]{0, 0, 0};
        if (restS > 0) {                                                   // something was in the way: let it go
            restS -= dt;
            if (restS <= 0) paused();
            return new double[]{0, 0, 0};
        }
        // 1. where it is when this power arrives
        double c = Math.cos(h), sn = Math.sin(h), vx = vf * c - vl * sn, vy = vf * sn + vl * c;
        double nx = x + vx * PATH_DELAY_S, ny = y + vy * PATH_DELAY_S;
        advance(nx, ny);
        int i = at;
        double d = s - plan.s[i];
        targetX = plan.x[i] + plan.ux[i] * d;
        targetY = plan.y[i] + plan.uy[i] * d;
        targetH = plan.h[i] + plan.hRate[i] * d;
        double ex = targetX - nx, ey = targetY - ny;
        off = Math.hypot(targetX - x, targetY - y);
        if (off > LOST_IN) return stop(State.LOST);
        double turnErr = PathPlan.wrap(targetH - h);

        double[] out;
        double along = vx * plan.ux[i] + vy * plan.uy[i], turnRate = 0;
        if (!ending && plan.s[end] - s <= END_IN && Math.hypot(vx, vy) < 0.5 * END_IN / 0.1) ending = true;
        if (ending) {
            // 5. the last inches
            targetX = plan.x[end];
            targetY = plan.y[end];
            targetH = plan.h[end];
            turnErr = PathPlan.wrap(targetH - h);
            double tx = targetX - x, ty = targetY - y;
            off = Math.hypot(tx, ty);
            out = HoldSpot.power(new double[]{tx * c + ty * sn, -tx * sn + ty * c}, vf, vl, 1, pods);
            endS += dt;
            if (stop < plan.stops.length && (off < SHOT_OK_IN && Math.hypot(vf, vl) < SHOT_OK_IPS && (plan.shoots[stop] || Math.abs(turnErr) < STOP_OK_RAD && Math.abs(w) < STOP_OK_RADPS)
                    || endS >= (plan.lowerS[stop] > 0 ? 2 : 1) * END_MAX_S)) return stop(State.AT_STOP);     // before a flower the turn may take longer
            okS = off < END_OK_IN && Math.abs(turnErr) < END_OK_RAD && Math.hypot(vf, vl) < END_STILL_IPS ? okS + dt : 0;
            if (okS >= 0.1 || endS >= END_MAX_S) return stop(State.DONE);
        } else {
            // 2. how fast, and how that changes
            double most = speedAt(i, d), before = wanted;
            wanted = Math.min(most, Math.min(Math.max(wanted, along), along + PATH_AHEAD_IPS) + PATH_ACCEL_IPS2 * dt);
            wanted = Math.max(Math.min(most, PATH_CREEP_IPS), wanted);
            double change = wanted < most ? PATH_ACCEL_IPS2 : slope(i, d) * wanted;
            double bend = bend(i) * wanted * wanted;                       // speeding up sideways: it follows the curve
            turnRate = plan.hRate[i] * wanted;
            double back = Math.min(1, PATH_BACK_MAX_IPS / Math.max(1e-6, PATH_KP * Math.hypot(ex, ey)));
            double wx = wanted * plan.ux[i] + back * PATH_KP * ex, wy = wanted * plan.uy[i] + back * PATH_KP * ey;
            double ax = change * plan.ux[i] - bend * plan.uy[i], ay = change * plan.uy[i] + bend * plan.ux[i];
            // 3. power for it, on the robot's own axes
            double wf = wx * c + wy * sn, wl = -wx * sn + wy * c, af = ax * c + ay * sn, al = -ax * sn + ay * c;
            double k = 12 / Math.max(8, volts);
            out = new double[]{
                    k * axis(wf, af, vf, ODO_PREDICT_FORWARD_IPS, ODO_PREDICT_FORWARD_LAG_S, ODO_PREDICT_FORWARD_FRICTION),
                    k * axis(wl, al, vl, ODO_PREDICT_LEFT_IPS, ODO_PREDICT_LEFT_LAG_S, ODO_PREDICT_LEFT_FRICTION)};
            stuckS = wanted > PATH_CREEP_IPS / 2 && Math.hypot(vf, vl) < 1.5 ? stuckS + dt : 0;
            if (stuckS >= BLOCKED_S) {
                if (++tried >= TRIES) return stop(State.BLOCKED);
                restS = REST_S;
                return new double[]{0, 0, 0};
            }
            if (Math.hypot(vf, vl) > 15) tried = 0;
        }
        // 4. the heading first, the way gets the rest
        double turn = turnLoop.power(turnErr, w, turnRate, true, dt);
        double room = Math.max(0.5, 1 - Math.abs(turn)), sum = Math.abs(out[0]) + Math.abs(out[1]), share = sum > room ? room / sum : 1;
        return new double[]{out[0] * share, out[1] * share, turn};
    }

    /**
     * It loads at this stop (PathEvents.isPressing): power {forward, left} against what is there, and no further than PATH_PRESS_IN past the point.
     * @param letGo  not now (PathEvents.isLettingGo): off a wall a little, at a flower just nothing
     * @return null: nothing to push against, stand still
     */
    public double[] press(double x, double y, double h, boolean letGo) {
        if (state != State.AT_STOP || plan.press[stop] == 0) return null;
        double c = Math.cos(h), sn = Math.sin(h), dx = x - plan.x[end], dy = y - plan.y[end], side = plan.side[stop];
        if (dx * c + dy * sn >= PATH_PRESS_IN) return null;
        boolean flower = end > 0 && plan.arms[end - 1];
        return new double[]{!letGo ? plan.press[stop] : flower ? 0 : -PATH_BUMP_POWER,
                (dy * c - dx * sn) * Math.signum(side) < PATH_PRESS_IN ? side : 0};
    }

    /** Power for this speed (in/s) and its change (in/s2), from the speed it has. */
    private static double axis(double want, double change, double has, double free, double lag, double friction) {
        double start = friction * Math.max(-1, Math.min(1, want / 4));     // friction, without a jump around 0
        return (want + PATH_LEAD * lag * change + PATH_KV * (want - has)) / free + start;
    }

    /** On along the path to the nearest place. */
    private void advance(double x, double y) {
        double best = Double.MAX_VALUE, bestS = s, limit = s + 12;
        int bestAt = at;
        for (int i = at; i < end && plan.s[i] <= limit; i++) {
            if (i > at && plan.corner[i] && (x - plan.x[i]) * plan.ux[i - 1] + (y - plan.y[i]) * plan.uy[i - 1] < -1.5 * PATH_CUT_IN) break;   // not there yet
            double len = plan.s[i + 1] - plan.s[i];
            double d = Math.max(0, Math.min(len, (x - plan.x[i]) * plan.ux[i] + (y - plan.y[i]) * plan.uy[i]));
            double away = Math.hypot(plan.x[i] + plan.ux[i] * d - x, plan.y[i] + plan.uy[i] * d - y);
            // past a corner it got to: go on, even if the way before it is as near
            if (away < best - 1e-9 || i > at && plan.corner[i]) {
                best = away;
                bestAt = i;
                bestS = plan.s[i] + d;
            }
        }
        if (bestS >= s) {
            s = bestS;
            at = bestAt;
        }
    }

    private double speedAt(int i, double d) {
        // from a stop: speeding up is the follower's part (PATH_ACCEL_IPS2)
        double len = plan.s[i + 1] - plan.s[i], b = plan.v[i + 1], a = stop > 0 && i == plan.stops[stop - 1] ? b : plan.v[i];
        return Math.sqrt(Math.max(0, a * a + (b * b - a * a) * d / len));
    }

    /** Change of the fastest speed per inch (1/s), from here to where it is a moment later. */
    private double slope(int i, double d) {
        double now = speedAt(i, d), on = s + Math.max(0.5, now * 0.05);
        int j = i;
        while (j < end - 1 && plan.s[j + 1] < on) j++;
        double then = speedAt(j, Math.min(on, plan.s[j + 1]) - plan.s[j]);
        return Math.max(-PATH_BRAKE_IPS2 / Math.max(1, now), Math.min(PATH_ACCEL_IPS2 / Math.max(1, now), (then - now) / (on - s)));
    }

    /** How much the path bends here (rad per inch, + = left), over the next inches and not around a corner. */
    private double bend(int i) {
        int j = i;
        double sum = 0;
        while (j < end - 1 && plan.s[j] - plan.s[i] < 1.5 && !plan.corner[j + 1]) {
            sum += Math.atan2(plan.ux[j] * plan.uy[j + 1] - plan.uy[j] * plan.ux[j + 1], plan.ux[j] * plan.ux[j + 1] + plan.uy[j] * plan.uy[j + 1]);
            j++;
        }
        return j > i ? sum / (plan.s[j] - plan.s[i]) : 0;
    }

    private double[] stop(State why) {
        state = why;
        return new double[]{0, 0, 0};
    }

    /** No position for a moment: the motors were off, so it speeds up again from the speed it has. */
    public void paused() {
        wanted = 0;
        stuckS = restS = 0;
        turnLoop.reset();
    }

    public State getState() { return state; }
    /** Share of the path that is done, 0-1. */
    public double getDone() { return plan.length() == 0 ? 1 : (ending ? plan.s[end] : s) / plan.length(); }
    PathPlan plan() { return plan; }
    /** The place in the plan it has reached. */
    int getAt() { return at; }
    /** The next stop, or the one it is at (0 = the first). */
    public int getStop() { return stop; }
    /** Inches between the robot and where it should be on the path. */
    public double getOff() { return off; }
    public double getWantedIps() { return wanted; }
    /** Where the robot should be now: {x, y, heading}. */
    public double[] getTarget() { return new double[]{targetX, targetY, targetH}; }

    public String describe() {
        switch (state) {
            case AT_STOP: return String.format(Locale.US, "path %.0f %%, at stop %d of %d", 100 * getDone(), stop + 1, plan.stops.length);
            case DONE:    return plan.length() == 0 ? "done" : String.format(Locale.US, "path done, %.1f in off the last point", off);
            case BLOCKED: return String.format(Locale.US, "STOPPED at %.0f %%: something is in the way", 100 * getDone());
            case LOST:    return String.format(Locale.US, "STOPPED at %.0f %%: %.0f in off the path", 100 * getDone(), off);
            default:      return String.format(Locale.US, restS > 0 ? "path %.0f %%, SOMETHING IS IN THE WAY, trying again" : "path %.0f %%, %.1f in off it", 100 * getDone(), off);
        }
    }
}
