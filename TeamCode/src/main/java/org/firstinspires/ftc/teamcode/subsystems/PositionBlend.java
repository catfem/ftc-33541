package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * The pods weighed against where the robot should be (team idea, 22 Dec 2026: "predict the expected position the bot
 * should be and weigh with it", for a field that is not flat).
 *
 * The prediction, for forward and for left: the speed runs after (power x battery - friction) x free speed with a lag
 * (ODO_PREDICT_*), from the speed the robot had. Those numbers are fitted to the real drives of 22 Dec: 7 % off over
 * 0.2 s, 10 % over 0.4 s, 15-20 % over 1 s. The first try (22 Dec, 10:55) took the motor's data sheet instead, went
 * 50-90 % too far and was taken out again.
 *
 * The weight is not a fixed number: a pod that rolls is far better than any prediction, and a robot that pushes on a
 * wall doesn't move at all. So the pods count 100 %, except where a pod can't be right:
 *
 *  - BUMP: the pod stops faster than the tiles could stop the robot, and starts again faster than the motors could
 *    speed it up. It was off the floor. The way it missed is put back when it comes back, all of it from the
 *    prediction. (A robot that hit something can't come back up like that: nothing is put back.)
 *  - BLIND: the pod counts nothing one way (our forward pod going backward since 22 Dec). Noticed after two signs: the
 *    motors should have moved the robot BLIND_PUSH_IN that way, the pod counted nothing, and the other pod or the
 *    gyro shook (they do whenever our robot moves, and are dead still when it stands: real logs). A sign counts
 *    half if the robot didn't come from there (something may be in the way). Then the prediction counts 100 % that
 *    way, and what was missed before it was noticed is put back too. Once it counts that way: trusted
 *    again (after TRUST_AGAIN_IN in one go; before that one sign is enough). A pod that has rolled TRUST_AGAIN_IN that
 *    way in this run needs PROVEN_SIGNS: pushing and sliding along another robot gives the same signs (23 Dec log: 17 in
 *    were put back that the robot never drove).
 *
 * Its strength follows the robot: while a pod rolls well, prediction and pod are compared, and the free speed is
 * corrected slowly (wood or aluminium, full or empty, any battery). Per run only, nothing is saved.
 *
 * No hardware in here: the PC tests run it. Inches, seconds, radians, + = forward, left, counter-clockwise.
 */
public class PositionBlend {

    /** The motors can't speed the robot up faster than this many g (grip 0.5). */
    private static final double BACK_G = 0.6;
    private static final double GAP_MAX_S = 0.7;
    /** A sign of a blind pod: the motors should have moved the robot this far (in) and the pod counted nothing ... */
    private static final double BLIND_PUSH_IN = 4;
    /** ... after it had rolled as far the other way, or had turned this far (rad): pushing on, or sliding along, one wall is no sign. */
    private static final double BLIND_TURNED_RAD = 1;

    /** A pod that was blind and counts that way now and then: one sign is enough, until it rolled this far in one go (in). */
    private static final double TRUST_AGAIN_IN = 24;
    /** Signs that make a pod blind: normally, and one that rolled TRUST_AGAIN_IN that way in one go before. */
    private static final double BLIND_SIGNS = 2, PROVEN_SIGNS = 5;

    /** One direction: forward or left. */
    private static class Axis {
        final double free, lag, friction;
        double strength = 1, speed = 0;                      // the prediction's free speed x this; the speed now
        double put = 0, putAll = 0;                          // added by the last read, its way; all of it, + and - (in)
        double lateX = 0, lateY = 0;                         // put back from before (odometry frame)

        private boolean gap = false;                         // the pod stopped faster than the robot can
        private double gapS, gapSpeed, owed, last, before, lastDt;
        private final double[] missX = {0, 0}, missY = {0, 0};   // while it isn't sure yet that the pod is blind: + way, - way (odometry frame)
        private final double[] counted = {0, 0};
        private double ifBlind = 0;                          // the speed it would have then
        private final double[] push = {0, 0}, signs = {0, 0}, signH = {0, 0}, room = {0, 0};
        private final boolean[] wasBlind = {false, false}, proven = {false, false};
        private double okS = 0, okPod = 0, okGuess = 0, guess = 0;

        Axis(double free, double lag, double friction) {
            this.free = free;
            this.lag = lag;
            this.friction = friction;
        }

        /** Where the motors take this speed in dt, power = power x battery / 12 V. */
        double predict(double from, double power, double dt, double turned) {
            double want = Math.signum(power) * free * strength * Math.max(0, Math.abs(power) - friction);
            return from + (want - from) * (1 - Math.exp(-dt / lag)) + turned;
        }

        /**
         * @param pod     inches the pod counted     @param turned  speed that comes from the other direction by turning
         * @param moves   something shakes: it isn't standing        @param heading, turnRate  from the gyro
         */
        double step(double dt, double pod, double power, double turned, boolean moves, boolean driven,
                    double heading, double turnRate, double ux, double uy) {
            put = lateX = lateY = 0;
            double from = gap ? gapSpeed : speed, next = predict(from, power, dt, turned), way = (from + next) / 2 * dt;
            double v = pod / dt, dir = Math.signum(next);
            int d = next >= 0 ? 0 : 1;
            boolean nothing = v * dir < 0.15 * Math.abs(next) && v * dir > -3;
            compare(dt, v, power, turned);

            if (isBlind(d) && nothing && Math.abs(next) > 2) {                       // blind this way
                wasBlind[d] = true;
                proven[d] = false;                           // one sign is enough again, until it rolls well again
                lateX = missX[d];
                lateY = missY[d];
                putAll += Math.hypot(lateX, lateY);
                missX[d] = missY[d] = 0;
                if (moves) put += way - pod;
                speed = moves ? next : v;
                gap = false;
                return done(pod);
            }
            // In case it turns out to be: what would it have missed? A pod that counts that way again clears it.
            double b = predict(ifBlind, power, dt, turned);
            room[0] = Math.max(0, room[0] - pod);
            room[1] = Math.max(0, room[1] + pod);
            for (int e = 0; e < 2; e++) {
                double on = e == 0 ? pod : -pod;
                boolean drives = on > 5 * dt && power * (e == 0 ? 1 : -1) > 0.1 && on < 110 * dt && Math.abs(turnRate) < 1.5;
                counted[e] = drives ? counted[e] + on : 0;                    // a turn rolls the pods too, a leap isn't rolling
                if (counted[e] > 2.5) {                                       // it counts that way (again)
                    missX[e] = missY[e] = push[e] = 0;
                    signs[e] = signs[e] >= 1 && wasBlind[e] && counted[e] < TRUST_AGAIN_IN ? 1 : 0;
                    if (signs[e] == 0) wasBlind[e] = false;
                    if (counted[e] >= TRUST_AGAIN_IN) proven[e] = true;
                }
            }
            if (v * b > 0 && Math.abs(v) > 0.15 * Math.abs(b) || Math.abs(v) > 8 || !moves || Math.abs(b) < 1) {
                ifBlind = v;
                push[0] = push[1] = 0;
            } else {
                int e = b > 0 ? 0 : 1;
                double in = (ifBlind + b) / 2 * dt;
                missX[e] += (in - pod) * ux;
                missY[e] += (in - pod) * uy;
                if (driven && Math.abs(power) > 0.25) push[e] += Math.abs(in);
                ifBlind = b;
                boolean came = room[e] >= BLIND_PUSH_IN;                       // it came from there: it can go back
                if (push[e] >= BLIND_PUSH_IN && (came || Math.abs(heading - signH[e]) > BLIND_TURNED_RAD)) {
                    signs[e] += came ? 1 : 0.5;
                    signH[e] = heading;
                    room[e] = push[e] = 0;
                }
            }
            if (!gap) {
                if (Math.abs(next) > 6 && (next - v) * dir > Math.max(5, 0.35 * Math.abs(next)) && v * dir > -3) {
                    gap = true;                              // far behind the prediction: off the floor, or stopped?
                    gapS = dt;
                    gapSpeed = next;
                    owed = way - pod;
                }
            } else {
                double g = Math.signum(gapSpeed);
                gapS += dt;
                owed += way - pod;
                gapSpeed = next;
                if (v * g > 0.7 * Math.abs(next)) {          // it counts again. No robot speeds up like that: it was off the floor
                    double most = BACK_G * 386;
                    if ((v - last) * g > most * dt + 3 || (v - before) * g > most * (dt + lastDt) + 3) put += owed;
                    gap = false;
                } else if (gapS > GAP_MAX_S || v * g < -6 || next * g < 4) {
                    gap = false;                             // it really stopped
                }
            }
            speed = v;
            before = last;
            lastDt = dt;
            last = v;
            return done(pod);
        }

        private double done(double pod) {
            putAll += Math.abs(put);
            return pod + put;
        }

        /** While the pod rolls: how strong is the drive really? */
        private void compare(double dt, double v, double power, double turned) {
            boolean rolls = !gap && Math.abs(power) > 0.3 && v * power > 0 && Math.abs(v) > 8 && Math.abs(v - speed) < BACK_G * 386 * dt + 5;
            if (!rolls) {
                okS = 0;
                return;
            }
            if (okS == 0) { guess = v; okPod = okGuess = 0; }
            guess = predict(guess, power, dt, turned);
            okS += dt;
            okPod += v * dt;
            okGuess += guess * dt;
            if (okS >= 0.4) {
                double r = okPod / okGuess;
                if (r > 0.5 && r < 2) strength = Math.max(0.6, Math.min(1.7, strength * (1 + 0.15 * (r - 1))));
                okS = 0;
            }
        }

        /** It counts nothing that way: 0 = forward / left, 1 = backward / right. */
        boolean isBlind(int d) { return signs[d] >= (proven[d] ? PROVEN_SIGNS : BLIND_SIGNS); }

        /** Up to this many inches in this direction (odometry frame) were found another way. @return how many of them were waiting here */
        double found(int d, double ux, double uy, double in) {
            double here = Math.max(0, Math.min(in, missX[d] * ux + missY[d] * uy));
            missX[d] -= here * ux;
            missY[d] -= here * uy;
            return here;
        }

        double doubt() {
            return Math.max(signs[0] > 0 ? Math.hypot(missX[0], missY[0]) : 0, signs[1] > 0 ? Math.hypot(missX[1], missY[1]) : 0);
        }

        void turnedAway() { room[0] = room[1] = 0; }

        void lost() {
            gap = false;
            okS = 0;
            missX[0] = missX[1] = missY[0] = missY[1] = push[0] = push[1] = ifBlind = 0;
            put = lateX = lateY = 0;
        }
    }

    private final Axis forward = new Axis(ODO_PREDICT_FORWARD_IPS, ODO_PREDICT_FORWARD_LAG_S, ODO_PREDICT_FORWARD_FRICTION);
    private final Axis left = new Axis(ODO_PREDICT_LEFT_IPS, ODO_PREDICT_LEFT_LAG_S, ODO_PREDICT_LEFT_FRICTION);
    private double stillS = 0, roomH = 0, addX = 0, addY = 0, stepX, stepY;

    /**
     * Every good Pinpoint read, with the pods the right way round (PodDirections).
     * @param dt   seconds since the last one       @param dx, dy  the pods' motion since then (odometry frame)
     * @param h    heading now                      @param dh      turned since then
     * @param powerForward, powerLeft  the drive's power since then (-1 to 1)      @param volts  the battery
     * @param driven  the driver's stick moves it, not a hold
     */
    public void update(double dt, double dx, double dy, double h, double dh, double powerForward, double powerLeft,
                       double volts, boolean driven) {
        double mid = h - dh / 2, c = Math.cos(mid), s = Math.sin(mid);
        double f = dx * c + dy * s, l = -dx * s + dy * c;
        stepX = dx;
        stepY = dy;
        if (Math.abs(h - roomH) > 0.6) {                      // turned: other things behind it
            roomH = h;
            forward.turnedAway();
            left.turnedAway();
        }
        if (!ODO_PREDICT || dt < 1e-3 || dt > 0.12 || Math.hypot(dx, dy) > 140 * dt + 1) {     // reads were missing
            forward.lost();
            left.lost();
            if (dt > 1e-3) { forward.speed = dt > 0.12 ? 0 : f / dt; left.speed = dt > 0.12 ? 0 : l / dt; }
            return;
        }
        double w = dh / dt, k = volts / 12, vf = forward.speed, vl = left.speed;
        boolean turns = Math.abs(w) > ODO_SHAKE_RADPS;
        stillS = turns || Math.abs(f / dt) > ODO_SHAKE_IPS || Math.abs(l / dt) > ODO_SHAKE_IPS ? 0 : stillS + dt;
        double f1 = step(forward, dt, f, powerForward * k, w * vl * dt, turns || Math.abs(l / dt) > ODO_SHAKE_IPS, driven, h, w, c, s);
        double l1 = step(left, dt, l, powerLeft * k, -w * vf * dt, turns || Math.abs(f / dt) > ODO_SHAKE_IPS, driven, h, w, -s, c);
        double af = f1 - f, al = l1 - l, nowX = af * c - al * s, nowY = af * s + al * c;
        addX += nowX + forward.lateX + left.lateX;
        addY += nowY + forward.lateY + left.lateY;
        stepX = dx + nowX;
        stepY = dy + nowY;
    }

    private final double[] quietS = {0, 0};

    private double step(Axis a, double dt, double pod, double power, double turned, boolean shakes, boolean driven, double h, double w, double ux, double uy) {
        int i = a == forward ? 0 : 1;
        quietS[i] = shakes ? 0 : quietS[i] + dt;              // one still read is chance, 0.12 s of them are not
        return a.step(dt, pod, power, turned, quietS[i] < 0.12, driven, h, w, ux, uy);
    }

    /** Something else (a wall) moved the position by this much: what is still waiting to be put back is less by that. */
    public void corrected(double dx, double dy) {
        double in = Math.hypot(dx, dy);
        if (in < 1e-6) return;
        for (Axis a : new Axis[]{forward, left})
            for (int d = 0; d < 2 && in > 0; d++) in -= a.found(d, dx / Math.hypot(dx, dy), dy / Math.hypot(dx, dy), in);
    }
    /** Inches that may still be missing: a pod looks blind, but it isn't sure yet. */
    public double getDoubt() { return Math.max(forward.doubt(), left.doubt()); }

    /** What the pods missed so far, to add to their position (odometry frame, in). */
    public double getAddX() { return addX; }
    public double getAddY() { return addY; }
    /** The last read's motion with it, for the wall fix. */
    public double getStepX() { return stepX; }
    public double getStepY() { return stepY; }
    /** Neither pod nor the gyro has moved for this long (s). */
    public double getStillS() { return stillS; }
    /** Inches the prediction added this run. */
    public double getPredicted() { return forward.putAll + left.putAll; }
    /** For the Driver Station: the ways a pod counts nothing, "" = none. */
    public String blindWays() {
        return (forward.isBlind(0) ? " FORWARD" : "") + (forward.isBlind(1) ? " BACKWARD" : "")
                + (left.isBlind(0) ? " LEFT" : "") + (left.isBlind(1) ? " RIGHT" : "");
    }
    /** The drive's strength forward against the numbers in RobotConstants (1 = the same). */
    public double getStrengthForward() { return forward.strength; }
}
