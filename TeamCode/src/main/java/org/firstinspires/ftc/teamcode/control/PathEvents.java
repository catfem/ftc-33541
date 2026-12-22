package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * What the intake, the supply and the shooter do along a path (team, 22 Dec 2026: "integrate shooter and supply event to auto").
 *
 *  - Intake on the way to a point: intake and supply load, like gamepad 1's right trigger with the shooter off, until
 *    PATH_INTAKE_MORE_S after that point.
 *  - Shoot at a point: the flywheel starts PATH_SPINUP_S before the robot gets there (not while it loads: the shooter opens the
 *    ball gate). There the robot turns to the hive; once it is aimed, or after PATH_AIM_MAX_S, the burst goes off like with the
 *    right trigger held. When the burst is over the robot drives on: 4 pollen counted and AFTER_LAST_S more, 3 counted and none for
 *    PATH_LAST_GAP_S (the counter misses one now and then), or AUTO_FEED_TIME of feeding.
 *
 * It only says what should be on now; the OpMode does it. No hardware in here: the PC tests run it.
 */
public class PathEvents {

    /** After the 4th pollen is counted, feed on this long (s): a pollen counted twice still goes out. */
    private static final double AFTER_LAST_S = 0.5;

    private final PathPlan plan;
    private final PathFollower follower;
    private boolean loading = false, spinning = false, firing = false;
    private double moreS = 0, aimS = 0, feedS = -1, gapS = 0;
    private int counted = 0;

    public PathEvents(PathPlan plan, PathFollower follower) {
        this.plan = plan;
        this.follower = follower;
    }

    /**
     * Once per loop, after the follower.
     * @param aimed    the robot stands and points at the hive
     * @param feeding  the supply feeds the burst (it waits for the flywheel first)
     * @param hits     pollen counted in this burst so far
     * @return a burst just ended: the pollen counted in it, else -1
     */
    public int update(double dt, boolean aimed, boolean feeding, int hits) {
        int ended = -1;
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
        boolean there = state == PathFollower.State.AT_SHOT, driving = state == PathFollower.State.DRIVING;
        int at = follower.getAt(), next = follower.getShotAt();

        moreS = driving && plan.intake[at] ? PATH_INTAKE_MORE_S : moreS - dt;
        loading = (there || driving) && moreS > 0;
        // t[at + 1]: without the burst it may just have shot at this place
        spinning = !loading && (there || driving && next > at && !plan.loadsBetween(at, next) && plan.t[next] - plan.t[at + 1] <= PATH_SPINUP_S);
        if (!there) {
            firing = false;
            aimS = 0;
        } else if (!firing && !loading) {
            aimS += dt;
            firing = aimed || aimS >= PATH_AIM_MAX_S;
        }
        return ended;
    }

    /** Intake and supply on, shooter off. */
    public boolean isLoading() { return loading; }
    /** The flywheel is on. */
    public boolean isSpinning() { return spinning; }
    /** The burst: as if the right trigger were held. */
    public boolean isFiring() { return firing; }

    /** For the Driver Station, the page and the log. */
    public String describe() {
        return firing ? "SHOOTING" : follower.getState() == PathFollower.State.AT_SHOT ? loading ? "INTAKE" : "AIMING"
                : loading ? "INTAKE" : spinning ? "SPIN UP" : "DRIVE";
    }
}
