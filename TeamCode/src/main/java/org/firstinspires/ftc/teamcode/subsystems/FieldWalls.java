package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.control.PathPlan;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * The field's four walls correct the position (22 Dec 2026). The pods can only add up, so every small error stays; a
 * wall is where it is. Four ways:
 *
 *  - OUTSIDE: the robot can't be beyond a wall. A position that is, is moved back onto it. If the robot keeps on going
 *    THROUGH a wall (WALL_GONE_IN) there is none: it didn't start where it says it did, or there is no field here
 *    (workshop). Then the walls are off for this run and their corrections are taken back.
 *  - PUSHING: the driver pushes against a wall, square to it, and the robot stands still for WALL_PUSH_S. Then it
 *    touches the wall. Used when the position is about there anyway (2 in + what the pods may be off by now, at most
 *    WALL_REACH_IN); a robot or a pollen in between is further away or changes little. Not where a flower may be in
 *    between: it stands 4 in into the field, right beside the far shooting place.
 *  - The driver says so (gamepad 2, left trigger and left stick held down 0.5 s, robot standing): the same without that limit.
 *  - FROM WALL TO WALL (23 Dec 2026): in all 12 long logs of 22-23 Dec the pods counted 144-149 in from one wall to the
 *    other, not 141, so every crossing ended 4-6 in beyond the wall. Which of the two is right only a tape can say; the
 *    walls and the hive are where the position needs them either way. So the crossings of this run say how much too far the
 *    pods count (at most STRETCH_MAX; never too little: a robot that turned back before the wall looks like that).
 *
 * Only the coordinate towards the wall changes, never the heading. While the camera sees the hive's tags they place the robot and the
 * walls only count along (setFrame): the shots go to the hive, not to the wall.
 *
 * Frames: "field" = FTC coordinates, middle 0; the robot starts with its back on the wall, WALL start in Localizer.
 * No hardware in here: the PC tests run it. Inches, seconds, radians.
 */
public class FieldWalls {

    private static final double WALL_PUSH_S = 0.3, WALL_PUSH_POWER = 0.25, WALL_STILL_IPS = 1.5, WALL_SQUARE_RAD = Math.toRadians(6);
    private static final double WALL_REACH_IN = 24, WALL_GONE_IN = 24, OUTSIDE_TOL_IN = 1.0, TOUCH_TOL_IN = 0.75;
    private static final double SAY_REACH_IN = 60, SAY_SQUARE_RAD = Math.toRadians(12);
    /** What the pods may be off: this share of the way since the last wall (23 Dec logs: 3 in a crossing once the stretch is known). */
    private static final double UNSURE_SHARE = 0.03;
    /** ... for a push never more than this (in): without it a robot 20 in from a wall was taken for the wall after a long drive. */
    private static final double UNSURE_MAX_IN = 6;
    /** ... and this much (in) once it was put back onto a wall: it is about there. */
    private static final double UNSURE_AT_WALL_IN = 2;
    /** Twice as much, at most this (in), is added to WALL_GONE_IN: with 12 the walls of a real field went off in the replayed logs (24 did not). */
    private static final double GONE_MORE_IN = 36;
    /** A flower may be in the way if the robot comes this near to it along the wall (in), and with what it may be off along it, at most. */
    private static final double FLOWER_NEAR_IN = 1.5, FLOWER_UNSURE_IN = 4;
    /** From wall to wall: seen from this share of the field on; crossings this close together (in) belong together; two are needed. */
    private static final double CROSSED = 0.75, SAME_IN = 2.5, STRETCH_MAX = 1.08, STRETCH_DOUBT = 4;

    private double startX, startY, startH;                   // field pose of the odometry frame's origin
    private double countX, countY, countH;                   // ... that the crossings are counted in: the camera's corrections are not the pods'
    private boolean cameraSees = false;
    private boolean off = false;
    private double addX = 0, addY = 0;                       // odometry frame
    private final double[] pushS = new double[4], through = new double[4], unsure = {0, 0}, gone = {0, 0};     // last two: field x, y
    private int fixes = 0;
    private boolean frontBusy = false;
    private String info = "";
    private final Crossings[] crossings = {new Crossings(), new Crossings()};      // field x, y
    private double stretch = 1;

    /** How far it is from wall to wall as the pods count it, along one direction of the field. */
    private static class Crossings {
        private final double[] widths = new double[24];
        private int n = 0;
        private double growing = 0;
        private int towards = 0;                             // the side it reaches out to now: +1, -1 (0: not known yet)
        private double most = 0, last = Double.NaN;          // furthest there, and furthest at the other side before that

        /** The robot reaches from here to there now (pods alone, in). @return a crossing was measured or grew */
        boolean reaches(double from, double to) {
            if (towards == 0) { towards = 1; most = to; }
            boolean grew = false;
            double now = towards > 0 ? to : from;
            if ((now - most) * towards > 0) {
                most = now;
                double w = Double.isNaN(last) ? 0 : Math.abs(most - last);
                if (w > CROSSED * FIELD_SIZE_IN) {
                    growing = w;
                }
            }
            double back = towards > 0 ? from : to;           // far enough from there: now it goes to the other side
            if (Math.abs(most - back) > CROSSED * FIELD_SIZE_IN && (most - back) * towards > 0) {
                if (growing > 0) { widths[n++ % widths.length] = growing; growing = 0; grew = true; }
                last = most;
                towards = -towards;
                most = back;
            }
            return grew;
        }
    }

    /**
     * The pods count this many times too far: where most of the crossings that are at least as long as the field lie. (Many
     * crossings end before the wall; those are all different.)
     */
    private double stretch() {
        double best = 0, sum = 0;
        for (Crossings a : crossings) for (double w : a.widths) {
            if (w < FIELD_SIZE_IN || w > STRETCH_MAX * FIELD_SIZE_IN) continue;
            double count = 0, all = 0;
            for (Crossings b : crossings) for (double v : b.widths)
                if (v >= FIELD_SIZE_IN && Math.abs(v - w) <= SAME_IN) { count++; all += v; }
            if (count > best || count == best && all > sum) { best = count; sum = all; }
        }
        return best < 2 ? 1 : (STRETCH_DOUBT + sum / FIELD_SIZE_IN) / (STRETCH_DOUBT + best);
    }

    /** A flower may be between the robot and wall i: it stands on the floor there, 5.5 in wide. */
    private boolean flowerNear(int i, double fieldX, double fieldY, double fieldH) {
        double along = i < 2 ? fieldY : fieldX, off = Math.min(FLOWER_UNSURE_IN, unsure[i < 2 ? 1 : 0]);
        for (int k = 2; k < PathPlan.things().length; k++) {
            double[] f = PathPlan.things()[k];
            double out = i == 0 ? f[0] : i == 1 ? -f[0] : i == 2 ? f[1] : -f[1], at = i < 2 ? f[1] : f[0], half = i < 2 ? f[3] : f[2];
            if (out < FIELD_SIZE_IN / 4) continue;           // at another wall
            double side = at > along ? 1 : -1, dir = (i < 2 ? Math.PI / 2 : 0) + (side > 0 ? 0 : Math.PI) - fieldH;
            if (Math.abs(at - along) < half + reach(dir) + FLOWER_NEAR_IN + off) return true;
        }
        return false;
    }

    public FieldWalls(double startX, double startY, double startH) {
        this.startX = countX = startX;
        this.startY = countY = startY;
        this.startH = countH = startH;
    }

    /** The hive's tags say the odometry frame lies there on the field; sees = the camera sees them now. */
    public void setFrame(double x, double y, double h, boolean sees) {
        if (Math.hypot(x - startX, y - startY) > 8 || Math.abs(Math.IEEEremainder(h - startH, 2 * Math.PI)) > 0.14) {
            for (int k = 0; k < 2; k++) {                    // it is somewhere else than it thought: all it knew of the walls was wrong
                crossings[k] = new Crossings();
                unsure[k] = gone[k] = 0;
            }
            for (int i = 0; i < 4; i++) through[i] = pushS[i] = 0;
            stretch = 1;
            off = false;
            info = "";
            countX = x;
            countY = y;
            countH = h;
        }
        startX = x;
        startY = y;
        startH = h;
        cameraSees = sees;
    }

    /** The flower arms are down: what the front touches then is a flower or the arms' tips, not the front on a wall. */
    public void setFrontBusy(boolean busy) { frontBusy = busy; }

    /** How far the robot reaches from its turning point in this direction (rad, from its front, + = left). */
    static double reach(double dir) {
        double f = Math.cos(dir), l = Math.sin(dir);
        return Math.abs(f) * (f > 0 ? ROBOT_FRONT_IN : ROBOT_BACK_IN) + Math.abs(l) * (l > 0 ? ROBOT_LEFT_IN : ROBOT_RIGHT_IN);
    }

    /**
     * Distance from the robot's side to wall i (+x, -x, +y, -y of the field), - = through it. 0 if it is smaller than what the
     * robot's size may be wrong (not for its back): only what is surely wrong is corrected.
     */
    private double gap(int i, double fieldX, double fieldY, double fieldH) {
        double dir = (i == 0 ? 0 : i == 1 ? Math.PI : i == 2 ? Math.PI / 2 : -Math.PI / 2) - fieldH;
        double g = FIELD_SIZE_IN / 2 - reach(dir) - (i == 0 ? fieldX : i == 1 ? -fieldX : i == 2 ? fieldY : -fieldY);
        double slack = Math.cos(dir) < -0.95 ? 0 : ROBOT_SIZE_UNSURE_IN;
        return Math.signum(g) * Math.max(0, Math.abs(g) - slack);
    }

    /**
     * Every good Pinpoint read, after PositionBlend.
     * @param x, y, h      the position without this class's corrections (odometry frame)
     * @param stepX, stepY the last read's motion       @param predicted  inches of it that no pod counted
     * @param doubt        inches that may be missing because a pod looks blind
     * @param powerForward, powerLeft  the drive's power     @param pods  which way they count
     * @param quiet        the other pod and the gyro stand still too (counts for a push where the pod is blind)
     * @param driven       the driver's stick moves it    @param said  the driver says: against the wall NOW
     * @return true: the driver said so and it was used
     */
    public boolean update(double dt, double x, double y, double h, double stepX, double stepY, double predicted, double doubt,
                          double powerForward, double powerLeft, PodDirections pods, boolean quiet, boolean driven, boolean said) {
        if (!WALL_FIX || off || dt <= 0) return false;
        double c = Math.cos(startH), s = Math.sin(startH), fh = h + startH, path = Math.hypot(stepX, stepY);
        for (int k = 0; k < 2; k++) {
            double more = UNSURE_SHARE * path + 0.3 * predicted;
            unsure[k] = Math.min(UNSURE_MAX_IN, unsure[k] + more);
            gone[k] = Math.min(GONE_MORE_IN, gone[k] + 2 * more);
        }
        double cc = Math.cos(countH), cs = Math.sin(countH), ch = h + countH;
        double ux = countX + x * cc - y * cs, uy = countY + x * cs + y * cc;                    // the pods alone, on the field
        boolean grew = crossings[0].reaches(ux - reach(Math.PI - ch), ux + reach(-ch));
        grew |= crossings[1].reaches(uy - reach(-Math.PI / 2 - ch), uy + reach(Math.PI / 2 - ch));
        if (grew) stretch = stretch();
        addX += (1 / stretch - 1) * stepX;
        addY += (1 / stretch - 1) * stepY;
        if (cameraSees) {
            for (int k = 0; k < 2; k++) unsure[k] = gone[k] = 0;
            if (said) info = "the camera sees the hive: that places the robot, not the wall";
            return false;
        }
        double vx = (stepX * c - stepY * s) / dt, vy = (stepX * s + stepY * c) / dt;            // field
        double cp = Math.cos(fh), sp = Math.sin(fh);
        double px = powerForward * cp - powerLeft * sp, py = powerForward * sp + powerLeft * cp;
        double square = Math.abs(Math.IEEEremainder(fh, Math.PI / 2));
        int saidWall = -1;
        boolean saidFront = false;
        double saidGap = 0, saidBest = Double.MAX_VALUE;
        for (int i = 0; i < 4; i++) {
            double sign = i % 2 == 0 ? 1 : -1, fx = fieldX(x, y), fy = fieldY(x, y), g = gap(i, fx, fy, fh);
            double push = sign * (i < 2 ? px : py), v = sign * (i < 2 ? vx : vy);
            // through it?
            if (g < -OUTSIDE_TOL_IN) {
                through[i] -= g;
                move(i, g);
                g = 0;
                if (through[i] > WALL_GONE_IN + gone[i / 2] + 2 * doubt) {
                    off = true;
                    addX = addY = 0;
                    info = "no walls where they should be (did it start with its back on the wall?): walls off for this run";
                    return false;
                }
                unsure[i / 2] = Math.min(unsure[i / 2], UNSURE_AT_WALL_IN);
            } else if (g > 8) {
                through[i] = 0;
            }
            // pushing against it?
            double robotDir = (i == 0 ? 0 : i == 1 ? Math.PI : i == 2 ? Math.PI / 2 : -Math.PI / 2) - fh;
            double rf = Math.cos(robotDir), rl = Math.sin(robotDir);
            boolean sees = Math.abs(rf) > Math.abs(rl) ? pods.canSeeForward(rf) : pods.canSeeLeft(rl);
            boolean touches = !frontBusy || rf < 0.5;
            boolean pushes = touches && driven && push > WALL_PUSH_POWER && push > 1.5 * Math.abs(i < 2 ? py : px) && Math.abs(v) < WALL_STILL_IPS
                    && square < WALL_SQUARE_RAD && (sees || quiet) && !flowerNear(i, fx, fy, fh);
            pushS[i] = pushes ? pushS[i] + dt : 0;
            if (pushS[i] >= WALL_PUSH_S && Math.abs(g) <= Math.min(WALL_REACH_IN, 2 + unsure[i / 2] + doubt)) {
                if (Math.abs(g) > TOUCH_TOL_IN) {
                    move(i, g);
                    note(i, g, "pushed");
                }
                unsure[i / 2] = gone[i / 2] = 0;
            }
            if (said && square < SAY_SQUARE_RAD) {
                double cost = Math.abs(g) - (push > 0.1 ? 200 * push : 0);                      // the way it pushes, else the nearest
                if (cost < saidBest) { saidBest = cost; saidWall = i; saidGap = g; saidFront = !touches; }
            }
        }
        if (!said) return false;
        if (path > WALL_STILL_IPS * dt) {
            info = "stand still against the wall, then hold the stick down";
            return false;
        }
        if (saidWall >= 0 && saidFront) {
            info = "the flower arms are in front of it: lift them first";
            return false;
        }
        if (saidWall < 0 || Math.abs(saidGap) > SAY_REACH_IN) {
            info = saidWall < 0 ? "not square to a wall: turn the robot flat against it" : "no wall near here";
            return false;
        }
        move(saidWall, saidGap);
        unsure[saidWall / 2] = gone[saidWall / 2] = 0;
        note(saidWall, saidGap, "by the driver");
        return true;
    }

    /** Towards wall i (field) by this many inches. */
    private void move(int i, double in) {
        double fx = i == 0 ? in : i == 1 ? -in : 0, fy = i == 2 ? in : i == 3 ? -in : 0;
        double c = Math.cos(startH), s = Math.sin(startH);
        addX += fx * c + fy * s;
        addY += -fx * s + fy * c;
    }

    private void note(int i, double in, String how) {
        fixes++;
        info = String.format(java.util.Locale.US, "%d fixed by walls, last %+.1f in (%s)", fixes, in, how);
    }

    private double fieldX(double x, double y) { return startX + (x + addX) * Math.cos(startH) - (y + addY) * Math.sin(startH); }
    private double fieldY(double x, double y) { return startY + (x + addX) * Math.sin(startH) + (y + addY) * Math.cos(startH); }

    /** To add to the position (odometry frame, in). */
    public double getAddX() { return addX; }
    public double getAddY() { return addY; }
    public boolean isOff() { return off; }
    public int getFixes() { return fixes; }
    /** So many times too far do the pods count, from wall to wall (1 = right, or not known yet). */
    public double getStretch() { return stretch; }
    /** For the Driver Station, "" = nothing yet. */
    public String describe() {
        return stretch < 1.005 ? info : info + (info.isEmpty() ? "" : " | ")
                + String.format(java.util.Locale.US, "the pods count %.1f%% too far from wall to wall: taken off", 100 * (stretch - 1));
    }
}
