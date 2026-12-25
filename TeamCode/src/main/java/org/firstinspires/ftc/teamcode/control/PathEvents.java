package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * What the intake, the supply and the shooter do along a path (team, 22 Dec 2026: "integrate shooter and supply event to auto").
 *
 *  - Intake on the way to a point: intake and supply load, like gamepad 1's right trigger with the shooter off, until
 *    PATH_INTAKE_MORE_S after that point (after the wait there, if it waits).
 *    The color sensor (25 Dec 2026): 4 balls in = it doesn't wait there any longer. Fewer = the intake runs on while it drives, until the
 *    flywheel must start: of 3 loaded only 2 came out, 3 times of 3 on 24 Dec, the last one was still at the intake.
 *    Loading at a wall or a flower the robot pushes against it (PATH_PRESS_POWER, isPressing). No new ball for PATH_BUMP_AFTER_S (a flower:
 *    PATH_BUMP_FLOWER_AFTER_S): it lets go for a moment and pushes again, as the drivers do (isLettingGo).
 *    With balls in it stops loading in time to shoot them too (PathPlan.toShoot): a late start or a slow robot loads less, but nothing is loaded in vain.
 *  - Arms down on the way to a point: the flower arms, like gamepad 1's X. They need FLOWER_DOWN_S; where the plan stops for them before a
 *    flower, it drives in once they had that time. Up again when it drives on from that point and they have room (PathPlan).
 *  - Wait at a point: it stands there that long, before the burst if it shoots there.
 *  - Shoot at a point: the flywheel starts PATH_SPINUP_S before the robot gets there (not while it loads: the shooter opens the
 *    ball gate). There the robot turns to the hive; once it is aimed, or after PATH_AIM_MAX_S, the burst goes off like with the
 *    right trigger held. When the burst is over the robot drives on: 4 pollen counted and AFTER_LAST_S more (AFTER_FULL_S if the color
 *    sensor had counted 4 in), all but one counted and none for PATH_LAST_GAP_S (in case the counter misses one), or AUTO_FEED_TIME of feeding.
 *    All = what the color sensor counted while loading; the preload isn't counted, that is 4.
 *  - Time guard: when the rest of the way needs all the time that is left (and SPARE_S), it stops waiting or shooting and
 *    drives on, so that it still leaves the wall and parks.
 *
 * It only says what should be on now; the OpMode does it. No hardware in here: the PC tests run it.
 */
public class PathEvents {

    /** After the 4th pollen is counted, feed on this long (s): a pollen counted twice still goes out. */
    private static final double AFTER_LAST_S = 0.5;
    /** ... and if the color sensor said 4: 4 in and 4 out. (Real bursts of 24-25 Dec: with 4 in, 4 came out 108 times of 117.) */
    private static final double AFTER_FULL_S = 0.2;
    private static final double SPARE_S = 0.7;

    private final PathPlan plan;
    private final PathFollower follower;
    private boolean loading = false, spinning = false, firing = false, armsDown = false, pressing = false, lettingGo = false;
    private double moreS = 0, aimS = 0, feedS = -1, gapS = 0, waitS = 0;
    /** Pushing to load, and no new ball for so long (s). */
    private double quietS = 0;
    /** How long the flower arms had to get down (s). */
    private double downS = 0;
    private int counted = 0;
    /** Balls the color sensor counted in since the last burst, -1 = unknown (the preload, or no sensor). */
    private int loaded = -1;
    private boolean cut = false;

    public PathEvents(PathPlan plan, PathFollower follower) {
        this.plan = plan;
        this.follower = follower;
    }

    /** Without a color sensor. */
    public int update(double dt, boolean aimed, boolean feeding, int hits, double left) { return update(dt, aimed, feeding, hits, left, -1); }

    /**
     * Once per loop, after the follower.
     * @param aimed    the robot stands and points at the hive
     * @param feeding  the supply feeds the burst (it waits for the flywheel first)
     * @param hits     pollen counted in this burst so far
     * @param left     seconds until the robot must stand still
     * @param balls    in the robot, by the color sensor; -1 = it isn't read
     * @return a burst just ended: the pollen counted in it, else -1
     */
    public int update(double dt, boolean aimed, boolean feeding, int hits, double left, int balls) {
        int ended = -1, stop = follower.getStop();
        if (follower.getState() == PathFollower.State.AT_STOP && !armsComing(stop) && plan.driveAfter[stop] > 0 && left < plan.driveAfter[stop] + SPARE_S) {
            if (firing) ended = hits;
            firing = false;
            cut = true;
            follower.goOn();
        }
        if (firing && (feeding || feedS >= 0)) {
            feedS = Math.max(feedS, 0) + dt;
            gapS = hits > counted ? 0 : gapS + dt;
            counted = hits;
            int all = loaded > 0 ? Math.min(loaded, BALLS_PER_BURST) : BALLS_PER_BURST;
            boolean empty = hits >= BALLS_PER_BURST ? gapS >= (loaded >= BALLS_PER_BURST ? AFTER_FULL_S : AFTER_LAST_S)
                    : hits >= Math.max(1, all - 1) && gapS >= PATH_LAST_GAP_S;
            if (empty || feedS >= AUTO_FEED_TIME) {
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
        if (there && at > 0 && plan.intake[at - 1] && loaded >= BALLS_PER_BURST) waitS = Math.max(waitS, plan.waits[stop]);      // full: go on
        if (there && at > 0 && plan.intake[at - 1] && !plan.shoots[stop] && loaded != 0 && left < plan.toShoot(stop) + SPARE_S) waitS = Math.max(waitS, plan.waits[stop]);   // no more: shoot these
        boolean waiting = there && (waitS < plan.waits[stop] || armsComing(stop));
        if (waiting) waitS += dt;

        boolean newBall = balls > loaded;
        if (ended >= 0) loaded = -1;
        else if (loading && balls >= 0) loaded = balls;                    // (a reading that fails now and then doesn't matter)
        moreS = driving && plan.intake[at] || waiting && at > 0 && plan.intake[at - 1] ? PATH_INTAKE_MORE_S : moreS - dt;
        // t[at + 1]: without the burst it may just have shot at this place
        boolean spinUp = driving && next > at && !plan.loadsBetween(at, next) && plan.t[next] - plan.t[at + 1] <= PATH_SPINUP_S;
        boolean notFull = driving && !spinUp && next > at && loaded >= 0 && loaded < BALLS_PER_BURST;
        loading = (there || driving) && (moreS > 0 || notFull);
        pressing = waiting && loading && !armsComing(stop) && plan.press[stop] > 0;
        quietS = pressing && !newBall ? quietS + dt : 0;
        double pushS = at > 0 && plan.arms[at - 1] ? PATH_BUMP_FLOWER_AFTER_S : PATH_BUMP_AFTER_S;
        lettingGo = PATH_BUMP_S > 0 && quietS % (pushS + PATH_BUMP_S) > pushS;
        armsDown = driving && plan.arms[at] || there && at > 0 && plan.arms[at - 1];
        downS = armsDown ? downS + dt : 0;
        there &= !waiting;
        spinning = !loading && (there && plan.shoots[stop] || waiting && plan.shoots[stop] && plan.waits[stop] - waitS <= PATH_SPINUP_S || spinUp);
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

    /** At this stop it stands until the flower arms are down, and they aren't yet. */
    private boolean armsComing(int stop) { return plan.lowerS[stop] > 0 && downS < FLOWER_DOWN_S; }

    /** The flower arms. */
    public boolean isArmsDown() { return armsDown; }
    /** The time ran out: it left a stop early to get to the end. */
    public boolean isCut() { return cut; }
    /** It stands and waits. */
    public boolean isWaiting() {
        int stop = follower.getStop();
        return follower.getState() == PathFollower.State.AT_STOP && (waitS < plan.waits[stop] || armsComing(stop));
    }
    /** It loads at a wall or a flower: push against it (PathFollower.press). */
    public boolean isPressing() { return pressing; }
    /** ... but not at this moment: no new ball came, so it lets go and pushes again. */
    public boolean isLettingGo() { return lettingGo; }
    /** Intake and supply on, shooter off. */
    public boolean isLoading() { return loading; }
    /** The flywheel is on. */
    public boolean isSpinning() { return spinning; }
    /** The burst: as if the right trigger were held. */
    public boolean isFiring() { return firing; }

    /** For the Driver Station, the page and the log. */
    public String describe() {
        boolean there = follower.getState() == PathFollower.State.AT_STOP;
        return firing ? "SHOOTING" : there && armsComing(follower.getStop()) ? "ARMS DOWN" : there ? loading ? "INTAKE" : isWaiting() ? "WAITING" : "AIMING"
                : loading ? "INTAKE" : spinning ? "SPIN UP" : "DRIVE";
    }
}
