package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * What the intake, the supply and the shooter do along a path (team, 22 Dec 2026: "integrate shooter and supply event to auto").
 *
 *  - Intake on the way to a point: intake and supply load, like gamepad 1's right trigger with the shooter off, until
 *    PATH_INTAKE_MORE_S after that point (after the wait there, if it waits).
 *  - Arms down on the way to a point: the flower arms, like gamepad 1's X; up again when it drives on from that point.
 *  - Wait at a point: it stands there that long, before the burst if it shoots there.
 *  - Shoot at a point: the flywheel starts PATH_SPINUP_S before the robot gets there (not while it loads: the shooter opens the
 *    ball gate). There the robot turns to the hive; once it is aimed, or after PATH_AIM_MAX_S, the burst goes off like with the
 *    right trigger held. When the burst is over the robot drives on: 4 pollen counted and AFTER_LAST_S more, 3 counted and none for
 *    PATH_LAST_GAP_S (in case the counter misses one), or AUTO_FEED_TIME of feeding.
 *  - Time guard: when the rest of the way needs all the time that is left (and SPARE_S), it stops waiting or shooting and
 *    drives on, so that it still leaves the wall and parks.
 *
 * It only says what should be on now; the OpMode does it. No hardware in here: the PC tests run it.
 */
public class PathEvents {

    /** After the 4th pollen is counted, feed on this long (s): a pollen counted twice still goes out. */
    private static final double AFTER_LAST_S = 0.5;
    private static final double SPARE_S = 0.7;

    private final PathPlan plan;
    private final PathFollower follower;
    private boolean loading = false, spinning = false, firing = false, armsDown = false;
    private double moreS = 0, aimS = 0, feedS = -1, gapS = 0, waitS = 0;
    private int counted = 0;
    private boolean cut = false;

    public PathEvents(PathPlan plan, PathFollower follower) {
        this.plan = plan;
        this.follower = follower;
    }

    /**
     * Once per loop, after the follower.
     * @param aimed    the robot stands and points at the hive
     * @param feeding  the supply feeds the burst (it waits for the flywheel first)
     * @param hits     pollen counted in this burst so far
     * @param left     seconds until the robot must stand still
     * @return a burst just ended: the pollen counted in it, else -1
     */
    public int update(double dt, boolean aimed, boolean feeding, int hits, double left) {
        int ended = -1, stop = follower.getStop();
        if (follower.getState() == PathFollower.State.AT_STOP && plan.driveAfter[stop] > 0 && left < plan.driveAfter[stop] + SPARE_S) {
            if (firing) ended = hits;
            firing = false;
            cut = true;
            follower.goOn();
        }
        if (firing && (feeding || feedS >= 0)) {
            feedS = Math.max(feedS, 0) + dt;
            gapS = hits > counted ? 0 : gapS + dt;
            counted = hits;
            if (hits >= BALLS_PER_BURST && gapS >= AFTER_LAST_S || hits == BALLS_PER_BURST - 1 && gapS >= PATH_LAST_GAP_S || feedS >= AUTO_FEED_TIME) {
                ended = hits;
                firing = false;
                follower.goOn();
            }
        }
        if (!firing) {
            feedS = -1;
            gapS = counted = 0;
        }
        PathFollower.State state = follower.getState();
        boolean there = state == PathFollower.State.AT_STOP, driving = state == PathFollower.State.DRIVING;
        if (stop != follower.getStop()) waitS = 0;
        stop = follower.getStop();
        int at = follower.getAt(), shot = plan.nextShot(stop), next = shot < 0 ? -1 : plan.stops[shot];
        boolean waiting = there && waitS < plan.waits[stop];
        if (waiting) waitS += dt;

        moreS = driving && plan.intake[at] || waiting && at > 0 && plan.intake[at - 1] ? PATH_INTAKE_MORE_S : moreS - dt;
        loading = (there || driving) && moreS > 0;
        armsDown = driving && plan.arms[at] || there && at > 0 && plan.arms[at - 1];
        there &= !waiting;
        // t[at + 1]: without the burst it may just have shot at this place
        spinning = !loading && (there && plan.shoots[stop] || waiting && plan.shoots[stop] && plan.waits[stop] - waitS <= PATH_SPINUP_S
                || driving && next > at && !plan.loadsBetween(at, next) && plan.t[next] - plan.t[at + 1] <= PATH_SPINUP_S);
        if (there && !plan.shoots[stop]) {                                 // it only waited here
            follower.goOn();
        } else if (!there) {
            firing = false;
            aimS = 0;
        } else if (!firing && !loading) {
            aimS += dt;
            firing = aimed || aimS >= PATH_AIM_MAX_S;
        }
        return ended;
    }

    /** The flower arms. */
    public boolean isArmsDown() { return armsDown; }
    /** The time ran out: it left a stop early to get to the end. */
    public boolean isCut() { return cut; }
    /** It stands and waits. */
    public boolean isWaiting() { return follower.getState() == PathFollower.State.AT_STOP && waitS < plan.waits[follower.getStop()]; }
    /** Intake and supply on, shooter off. */
    public boolean isLoading() { return loading; }
    /** The flywheel is on. */
    public boolean isSpinning() { return spinning; }
    /** The burst: as if the right trigger were held. */
    public boolean isFiring() { return firing; }

    /** For the Driver Station, the page and the log. */
    public String describe() {
        return firing ? "SHOOTING" : follower.getState() == PathFollower.State.AT_STOP ? loading ? "INTAKE" : isWaiting() ? "WAITING" : "AIMING"
                : loading ? "INTAKE" : spinning ? "SPIN UP" : "DRIVE";
    }
}
