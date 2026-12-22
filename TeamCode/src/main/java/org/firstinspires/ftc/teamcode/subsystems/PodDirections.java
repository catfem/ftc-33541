package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Which way does each odometry pod count? The position itself is the pods' alone: nothing in here adds, removes
 * or estimates distance (a motor estimate that filled in for a pod was tried and taken out again, 22 Dec 2026).
 *
 * While the driver drives, the robot must go the way the motors push it. This is what lets TeleOp use an old or
 * a rough Odometry Setup:
 *  - setup not checked: the first ODO_CHECK_S of clear driving on an axis decides. Opposite: that pod is turned
 *    round for this run (its offset with it), and what it counted so far too. Nothing is saved.
 *  - setup checked: opposite means the MOTORS are wired wrong (LF / LB or RF / RB): the counter hit would run
 *    away, so it stays off until they agree.
 *
 * And it notices a pod that is BLIND in one direction (22 Dec 2026: the forward pod counted nothing going backward).
 * A hold that has to go that way would never see itself arrive and drive on and on, so it must not push that way.
 * Noticed while driving: the pod counted at least BLIND_ROOM_IN one way, so there is room to go back; the motors push
 * back for BLIND_S and it counts nothing. Twice in a row = blind; a wall or a robot just behind is not enough.
 * A direction the pod has not counted in at all this run gets no such patience: a hold that pushes that way for
 * HOLD_BLIND_S while the pod stands still stops, until the pod has counted that way (drive there once). A pod that
 * counts the OTHER way meanwhile is no reason: another robot is shoving ours (with that taken for blind, a hold gave up
 * in every direction not driven yet). Both numbers: tools/physim/drivesim2d.py, `python drivesim2d.py hold`.
 * As soon as it counts that way again it is trusted again.
 *
 * No hardware in here: the PC tests run it. Inches, seconds, radians, + = forward, left, counter-clockwise.
 */
public class PodDirections {

    private static final double BLIND_ROOM_IN = 12, BLIND_S = 0.4, HOLD_BLIND_S = 0.15;

    /** One pod. */
    private static class Axis {
        double push = 0;                     // the motors' power, followed slowly: the robot needs time to turn back
        double pathX = 0, pathY = 0;         // the pod's own way so far (odometry frame)
        int way = 1;
        boolean agreed = false, against = false;
        double score = 0;

        // blind in a direction: [0] = +, [1] = -
        final double[] room = {0, 0};        // inches it counted the other way, less what it counted back
        final int[] strikes = {0, 0};
        final boolean[] seen = {false, false};       // it has counted that way this run
        double pushedS = 0, countedS = 0;    // this push

        void checkBlind(double dt, double power, double speed, boolean driven) {
            for (int d = 0; d < 2; d++) {
                double v = d == 0 ? speed : -speed;
                room[d] = Math.max(0, Math.min(100, room[d] - v * dt));
            }
            if (power * push <= 0 || Math.abs(push) < 0.3) {
                pushedS = countedS = 0;
                return;
            }
            int d = push > 0 ? 0 : 1;
            double part = speed * Math.signum(push) / (Math.abs(push) * 93);      // of the wheels' free speed
            if (part > 0.2) {
                countedS += dt;
                if (countedS >= 0.1) {
                    strikes[d] = 0;
                    seen[d] = true;
                }
            } else if (!driven) {
                if (Math.abs(part) < 0.07) pushedS += dt;
                if (!seen[d] && pushedS >= HOLD_BLIND_S) strikes[d] = 2;          // a hold, and it never counted that way
            } else if (part < 0.07 && room[d] >= BLIND_ROOM_IN) {
                pushedS += dt;
                if (pushedS >= BLIND_S) {
                    strikes[d]++;
                    room[d] = 0;                                                  // only once per way back
                    pushedS = 0;
                }
            }
        }

        void check(double dt, double power, double speed, boolean checkedSetup) {
            if (agreed || power * push <= 0 || Math.abs(push) < 0.16 || Math.abs(speed) < 8) return;
            score = Math.max(-ODO_CHECK_S, score + (push * speed > 0 ? dt : -dt));
            if (score >= ODO_CHECK_S) {
                agreed = true;
                against = false;
            } else if (score <= -ODO_CHECK_S) {
                if (checkedSetup) {
                    against = true;          // may still come right: keep looking
                } else {
                    agreed = true;
                    way = -1;
                }
            }
        }
    }

    private final boolean checkedSetup;
    private final Axis forward = new Axis(), left = new Axis();
    private boolean started = false;
    private double lastX, lastY, lastH;      // the Pinpoint's pose at the last read
    private double x, y, dx, dy, roomH;

    /** @param checkedSetup the Odometry Setup made sure which way the pods count */
    public PodDirections(boolean checkedSetup) { this.checkedSetup = checkedSetup; }

    /**
     * Every Pinpoint read.
     * @param dt            seconds since the last one    @param px, py, h  the Pinpoint's pose
     * @param powerForward  the drive's power since then, forward and to the left (-1 to 1)
     * @param driven        the driver's stick moves the robot (not a hold)
     */
    public void update(double dt, double px, double py, double h, double powerForward, double powerLeft, boolean driven) {
        if (!started) {
            started = true;
            lastX = px; lastY = py; lastH = h;
            x = px; y = py;
            return;
        }
        double mid = (h + lastH) / 2, c = Math.cos(mid), s = Math.sin(mid);
        double mx = px - lastX, my = py - lastY;
        lastX = px; lastY = py; lastH = h;
        double f = mx * c + my * s, l = -mx * s + my * c;                                  // as the pods count
        forward.pathX += f * c;  forward.pathY += f * s;
        left.pathX -= l * s;     left.pathY += l * c;
        if (dt > 1e-3 && dt < 0.2) {
            double follow = 1 - Math.exp(-dt / 0.2);
            forward.push += (powerForward - forward.push) * follow;
            left.push += (powerLeft - left.push) * follow;
        }
        if (driven && dt > 1e-3 && dt < 0.2) {
            forward.check(dt, powerForward, f / dt, checkedSetup);
            left.check(dt, powerLeft, l / dt, checkedSetup);
        }
        if (dt > 1e-3 && dt < 0.2) {
            if (Math.abs(h - roomH) > 0.6) {                                               // turned: other things behind it
                roomH = h;
                forward.room[0] = forward.room[1] = left.room[0] = left.room[1] = 0;
            }
            forward.checkBlind(dt, powerForward, forward.way * f / dt, driven);
            left.checkBlind(dt, powerLeft, left.way * l / dt, driven);
        }
        x = px;                                                                            // exactly the pods' position,
        y = py;
        dx = mx;
        dy = my;
        if (forward.way < 0) {                                                             // unless one counts backwards
            x -= 2 * forward.pathX;  y -= 2 * forward.pathY;
            dx -= 2 * f * c;         dy -= 2 * f * s;
        }
        if (left.way < 0) {
            x -= 2 * left.pathX;     y -= 2 * left.pathY;
            dx += 2 * l * s;         dy -= 2 * l * c;
        }
    }

    /** The pods' position (odometry frame). */
    public double getX() { return x; }
    public double getY() { return y; }
    /** The pods' motion in the last read, for the speeds: turning a pod round is not a motion. */
    public double getDx() { return dx; }
    public double getDy() { return dy; }

    /** The counter hit may use the position: driving towards a point makes the pods count towards it. */
    public boolean isDirectionOk() {
        return checkedSetup ? !forward.against && !left.against : forward.agreed && left.agreed;
    }

    /** -1: this pod counts backwards in the saved setup and is turned round. */
    public int getWayForward() { return forward.way; }
    public int getWayLeft() { return left.way; }

    /** The pods count this way (power: + = forward / left): a hold may push there. */
    public boolean canSeeForward(double power) { return forward.strikes[power >= 0 ? 0 : 1] < 2; }
    public boolean canSeeLeft(double power) { return left.strikes[power >= 0 ? 0 : 1] < 2; }

    /** For the Driver Station, "" = nothing to say. */
    public String describe() {
        String blind = (canSeeForward(-1) ? "" : " BACKWARD") + (canSeeForward(1) ? "" : " FORWARD")
                + (canSeeLeft(1) ? "" : " LEFT") + (canSeeLeft(-1) ? "" : " RIGHT");
        if (!blind.isEmpty())
            return "!! The " + (canSeeForward(-1) && canSeeForward(1) ? "sideways" : "forward") + " pod counts nothing going" + blind
                    + ": check the pod and its cable. The counter hit doesn't push that way";
        if (checkedSetup && !isDirectionOk())
            return "!! The robot goes " + (left.against ? "LEFT / RIGHT" : "FORWARD / BACK") + " the other way than its motors are told:"
                    + " check the drive motors' plugs and names (33541: Hardware Check). Counter hit OFF";
        if (!isDirectionOk())
            return "checking which way they count: drive " + (forward.agreed ? "" : "forward / back")
                    + (forward.agreed || left.agreed ? "" : " and ") + (left.agreed ? "" : "sideways") + " a moment (counter hit waits)";
        if (forward.way < 0 || left.way < 0)
            return (forward.way < 0 && left.way < 0 ? "both pods count" : forward.way < 0 ? "the forward pod counts" : "the sideways pod counts")
                    + " backwards in the saved setup: turned round for this run";
        return "";
    }
}
