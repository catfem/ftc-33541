package org.firstinspires.ftc.teamcode.calib;

import org.firstinspires.ftc.teamcode.control.TurnLoop;

import java.util.ArrayList;
import java.util.List;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * The robot measures its odometry by itself: it starts with its back flat on a wall of the field, and that wall is all it needs.
 *
 *   still                   how fast the gyro drifts
 *   out, turn left, back    CAL_TURNS whole turns, then flat on the wall again: it really turned exactly that many, so what the gyro says
 *   out, turn right, back   more or less is its scale (drift cancels between left and right). What the pods roll meanwhile = where they sit.
 *                           Out and back must count the same: a pod that sticks one way doesn't.
 *   each side to the wall   left (twice), front, right, then the back again: where each side touches = how far it reaches. Sideways: which
 *                           way the sideways pod counts, and that it counts the same both ways
 *
 * The wall also replaces the eyes of the "Odometry Setup": a motor or a pod that is the wrong way round never finds the wall where it
 * must be. Only one thing the wall can't tell: motors AND gyro mirrored left to right. That is asked at the end.
 *
 * Let go = it stops; held again = it goes on from there (what is pushed by hand meanwhile is counted).
 */
public final class DriveCalibration extends Part {

    /** The Pinpoint and the drivetrain. */
    public interface Floor {
        /** Reads the Pinpoint. @return it answered */
        boolean read();
        /** The pods' raw counts. */
        int getForwardCount();
        int getSidewaysCount();
        /** The gyro: rad, + = left, not wrapped; and rad/s. */
        double getHeading();
        double getTurnRate();
        /** + = forward, right, clockwise. */
        void drive(double forward, double right, double clockwise);
    }

    private enum Do { PRESS, STILL, OUT, SPIN, TURN, TOUCH }

    private static final class Leg {
        final Do what;
        final double way;
        final String says;

        Leg(Do what, double way, String says) { this.what = what; this.way = way; this.says = says; }
    }

    private static final Leg PRESS = new Leg(Do.PRESS, 0, "presses its back flat on the wall"), OUT = new Leg(Do.OUT, 0, "drives away from the wall");
    private static final Leg[] ALL = {
            PRESS, new Leg(Do.STILL, 0, "stands still: does the gyro drift?"),
            OUT, new Leg(Do.SPIN, 1, "turns LEFT on the spot"), new Leg(Do.TOUCH, 0, "drives back to the wall"), PRESS,
            OUT, new Leg(Do.SPIN, -1, "turns RIGHT on the spot"), new Leg(Do.TOUCH, 0, "drives back to the wall"), PRESS,
            OUT, new Leg(Do.TURN, 90, "turns"), new Leg(Do.TOUCH, 1, "goes to the wall with its left side"), OUT, new Leg(Do.TOUCH, 1, "... and once more"), OUT,
            new Leg(Do.TURN, 180, "turns"), new Leg(Do.TOUCH, 2, "goes to the wall with its front"), OUT,
            new Leg(Do.TURN, 270, "turns"), new Leg(Do.TOUCH, 3, "goes to the wall with its right side"), OUT,
            new Leg(Do.TURN, 360, "turns"), new Leg(Do.TOUCH, 0, "drives back to the wall")};
    private static final Leg[] TAPE = {PRESS, OUT};

    /** Turning (rad/s, rad/s2), the most turn power, and how close to the wall it slows down (in). */
    private static final double SPIN_RATE = 2.5, SPIN_ACCEL = 5, TURN_POWER = 0.5, SLOW_IN = 7;
    private static final double REST_S = 0.4, STOPPED_IPS = 0.8, STALL_S = 0.3, LONGEST_LEG_S = 30;

    private final Floor floor;
    private final Leg[] legs;
    private final double outIn;

    private int at = 0;
    private boolean paused = true;                       // the leg (again) starts with the next held loop
    private double legT = 0, goT = 0, boost = 0, stallS = 0, restS = -1, lastT = Double.NaN, silentS = 0;
    private int markX, markY;                            // where this leg began
    private double markH, legFrom, spunX, spunY, spunH;

    private int x, y;
    private double h, w;
    private final double[] pastT = new double[6], pastX = new double[6], pastY = new double[6], pastH = new double[6];
    private int past = 0;

    /** The gyro with the back flat on the wall (rad), and where the robot faces from there. */
    private double wallH, face = 0, setpoint, rate;
    private boolean holds;                               // the gyro counts the way the motors turn: it may keep the heading
    /** On the field, from the wall (in): away = outward, along = to the left seen from the wall. sideA/B: the sideways pod's part, its sign not known yet. */
    private double away = 0, along = 0, sideAway = 0, sideAlong = 0;
    private int lastX, lastY;
    private double lastH;

    private final double[] pressH = new double[3], pressT = new double[3];
    private int presses = 0;
    /** Every step of the way until it knows both pods: {counts, counts, rad, heading, which time out}. */
    private final List<double[]> way = new ArrayList<>();
    private final double[] turns = new double[2], perRadX = new double[2], perRadY = new double[2];
    private final double[] touch = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    private double stillT, stillH, driftRadS = 0;
    private double commandF, commandS, commandT;

    // ------------------------------------------------------------------ what it measured
    /** Which way the pods count, and counts per rad of left turn. */
    double forwardSign = 0, sidewaysSign = 0, forwardPerRad, sidewaysPerRad;
    /** What the gyro says for a whole turn, 1 = exactly that; and by how much left and right disagree. */
    double gyroSays = 1, gyroUnsure = 0, driftDegMin = 0;
    /** How much further out than the back the left side / front / right side touch (in), and how far off it was back at the wall. */
    double left, front, right, closed, gap;
    /** Tape: how far the forward pod counted (counts). */
    double outCounts;

    public DriveCalibration(Floor floor) { this(floor, ALL, CAL_OUT_IN, false); }

    /** Only out from the wall, in a straight line: for the tape measure. The gyro must be known to count the right way. */
    static DriveCalibration forTape(Floor floor) { return new DriveCalibration(floor, TAPE, CAL_TAPE_IN, true); }

    private DriveCalibration(Floor floor, Leg[] legs, double outIn, boolean holds) {
        super("Odometry", "");
        this.floor = floor;
        this.legs = legs;
        this.outIn = outIn;
        this.holds = holds;
    }

    public double getProgress() { return at / (double) legs.length; }

    // ------------------------------------------------------------------ loop

    private final TurnLoop turnLoop = new TurnLoop();

    @Override protected void rest(double t) {
        floor.drive(0, 0, 0);
        if (!paused && at < legs.length && legs[at].what == Do.SPIN) addSpun();
        read(t);
        lastT = t;
        paused = true;
    }

    @Override protected boolean run(double t) {
        double dt = Double.isNaN(lastT) ? 0 : Math.max(0, Math.min(t - lastT, 0.1));
        lastT = t;
        commandF = commandS = commandT = 0;
        boolean over = false;
        if (read(t)) {
            silentS = 0;
            over = leg(t, dt);
        } else {
            silentS += dt;
            if (silentS > 1) over = fail("the Pinpoint doesn't answer: look at its cable");
        }
        if (over) commandF = commandS = commandT = 0;
        floor.drive(commandF, commandS, commandT);
        return over;
    }

    private boolean read(double t) {
        if (!floor.read()) return false;
        x = floor.getForwardCount();
        y = floor.getSidewaysCount();
        h = floor.getHeading();
        w = floor.getTurnRate();
        if (past > 0) {
            double dh = h - lastH, mid = (h + lastH) / 2 - wallH;
            double f = forwardSign * ((x - lastX) - forwardPerRad * dh) / ODO_TICKS_PER_MM / 25.4, l = ((y - lastY) - sidewaysPerRad * dh) / ODO_TICKS_PER_MM / 25.4;
            if (presses > 0 && presses < 3) way.add(new double[]{x - lastX, y - lastY, dh, mid, presses});
            away += f * Math.cos(mid);
            along += f * Math.sin(mid);
            sideAway -= l * Math.sin(mid);
            sideAlong += l * Math.cos(mid);
        }
        lastX = x;
        lastY = y;
        lastH = h;
        int i = past++ % pastT.length;
        pastT[i] = t; pastX[i] = x; pastY[i] = y; pastH[i] = h;
        return true;
    }

    private double away() { return away + sidewaysSign * sideAway; }
    private double along() { return along + sidewaysSign * sideAlong; }

    /** How fast the pod in the driving direction rolls now (in/s), without what turning rolls it. */
    private double speed(boolean sideways) {
        if (past < pastT.length) return 0;
        int now = (past - 1) % pastT.length, old = past % pastT.length;
        double dt = pastT[now] - pastT[old], dh = pastH[now] - pastH[old];
        double counts = sideways ? pastY[now] - pastY[old] - sidewaysPerRad * dh : pastX[now] - pastX[old] - forwardPerRad * dh;
        return dt < 1e-3 ? 0 : Math.abs(counts) / ODO_TICKS_PER_MM / 25.4 / dt;
    }

    /** How far that pod rolled in this leg (in). */
    private double moved(boolean sideways) {
        return Math.abs(sideways ? y - markY - sidewaysPerRad * (h - markH) : x - markX - forwardPerRad * (h - markH)) / ODO_TICKS_PER_MM / 25.4;
    }

    private boolean leg(double t, double dt) {
        Leg leg = legs[at];
        if (paused) {
            paused = false;
            if (legT == 0 || leg.what == Do.PRESS || leg.what == Do.STILL) begin(leg, t);
            else if (leg.what == Do.SPIN || leg.what == Do.TURN) mark();
            boost = stallS = goT = 0;
            turnLoop.reset();
        }
        legT += dt;
        goT += dt;
        show(leg.says);
        if (legT > LONGEST_LEG_S) return fail(leg.says + ": not done after " + (int) LONGEST_LEG_S + " s");
        if (restS >= 0) {                                 // brakes, then the next one
            restS += dt;
            if (restS < REST_S || Math.abs(w) > 0.05 && restS < 2) return false;
            return finish(leg, t) || next();
        }
        switch (leg.what) {
            case PRESS: return press();
            case STILL: return still(leg, t);
            case OUT: return out();
            case TOUCH: return touch((int) leg.way);
            default: return turn(leg, dt);
        }
    }

    private void begin(Leg leg, double t) {
        legT = 0;
        restS = -1;
        mark();
        legFrom = away();
        spunX = spunY = spunH = 0;
        if (leg.what == Do.STILL) { stillT = t; stillH = h; }
        if (leg.what == Do.TURN) face = Math.toRadians(leg.way);
        if (leg.what == Do.SPIN) face = leg.way * 2 * Math.PI * CAL_TURNS;
    }

    private void mark() {
        markX = x;
        markY = y;
        markH = h;
        setpoint = h;
        rate = 0;
    }

    /** What was turned since mark(): without the time nobody held the trigger, the robot may be pushed then. */
    private void addSpun() {
        spunX += x - markX;
        spunY += y - markY;
        spunH += h - markH;
    }

    private boolean next() {
        restS = -1;
        legT = 0;
        paused = true;                                    // begins with the next loop
        return ++at == legs.length && finished();
    }

    private void stop() { restS = 0; }

    // ------------------------------------------------------------------ the legs

    private boolean press() {
        if (moved(false) > 3 && legT < CAL_PRESS_S) return fail(presses == 0
                ? "told to go back, it moved: put its back flat on the wall. Was it there? Then the drive motors run backwards"
                : "it was not at the wall yet: something in the way, or the forward pod doesn't count when it drives back");
        if (legT >= CAL_PRESS_S) stop();
        else commandF = -CAL_PRESS * Math.min(1, legT / 0.2);   // no turn power: the wall turns it square
        return false;
    }

    private boolean still(Leg leg, double t) {
        show(say("%s %.0f s", leg.says, Math.max(0, CAL_STILL_S - legT)));
        if (legT < CAL_STILL_S) return false;
        driftRadS = (h - stillH) / (t - stillT);
        driftDegMin = Math.toDegrees(driftRadS) * 60;
        if (Math.abs(driftDegMin) > 60) return fail(say("standing still the gyro turns %.0f deg a minute: was the robot moved? Else INIT again", driftDegMin));
        return next();
    }

    private boolean out() {
        boolean side = isSide();
        double m = moved(side);
        if (m >= outIn) {
            stop();
            return false;
        }
        move(CAL_IPS * Math.min(1, 0.35 + (outIn - m) / 8), side, true);
        if (stallS > 0.6) return fail(m < 2 ? "it doesn't get away from the wall: something in the way, a motor without power, or the forward pod doesn't turn"
                : "something is in the way " + Math.round(m) + " in from the wall");
        if (forwardSign == 0 && m < 6 && moved(true) > 4) return fail("the pods' plugs are swapped on the Pinpoint: driving forward turns the sideways pod");
        return false;
    }

    private boolean touch(int side) {
        boolean sideways = side % 2 == 1;
        double m = moved(sideways), reach = side == 0 ? 0 : (side == 1 ? ROBOT_LEFT_IN : side == 2 ? ROBOT_FRONT_IN : ROBOT_RIGHT_IN) - ROBOT_BACK_IN;
        double all = legFrom - reach, togo = all - m;
        if (sideways && sidewaysSign == 0 && m > 2) sidewaysSign = Math.signum((y - markY) - sidewaysPerRad * (h - markH));      // it was told to go left
        move(-Math.min(CAL_IPS, Math.max(CAL_WALL_IPS, CAL_WALL_IPS + (togo - SLOW_IN) * 1.5)), sideways, togo > 3);
        if (togo < -6) return fail(sideways && side == 1
                ? "told to go left to the wall, it isn't there: front and back drive motors are swapped (LF <-> LB, RF <-> RB)"
                : "the wall isn't where it must be: it doesn't stand square to it (the gyro's scale is far off?), or a pod counts too much");
        if (stallS < STALL_S || Math.max(Math.abs(commandF), Math.abs(commandS)) < 0.8 * CAL_PRESS) return false;
        if (togo > 5) return fail(say("it stopped %.0f in before the wall: something in the way, or the %s pod doesn't count in that direction", togo, sideways ? "sideways" : "forward"));
        double was = touch[side];
        touch[side] = side == 0 && presses < 3 ? Double.NaN : away();
        if (side == 1 && Math.abs(touch[1] - was) > 0.05 * CAL_OUT_IN) return fail(say("to the right the sideways pod counts %.0f%% %s than to the left: does its wheel turn freely both ways and press on the floor?",
                100 * Math.abs(touch[1] - was) / CAL_OUT_IN, touch[1] < was ? "less" : "more"));
        commandF = commandS = commandT = 0;
        return next();
    }

    private boolean turn(Leg leg, double dt) {
        double goal = wallH + face, to = goal - setpoint, way = Math.signum(to);
        rate = Math.min(Math.min(SPIN_RATE, rate + SPIN_ACCEL * dt), Math.sqrt(2 * SPIN_ACCEL * Math.abs(to)));
        double step = Math.min(rate * dt, Math.abs(to));
        setpoint += way * step;
        boolean there = Math.abs(goal - setpoint) < 1e-6;
        if (leg.what == Do.SPIN) show(say("%s: %.1f of %.0f", leg.says, Math.abs(h - wallH) / 2 / Math.PI, Math.abs(face) / 2 / Math.PI));
        if (!holds) {                                     // the first turn of all: does the gyro follow the motors?
            commandT = -leg.way * Math.min(0.3, 0.1 + 0.6 * goT);
            setpoint = h;
            rate = Math.min(SPIN_RATE, Math.abs(w));
            if (goT < 0.8) return false;
            double turned = leg.way * (h - markH);
            if (turned < -0.3) return fail("told to turn LEFT, the gyro went the other way: the Pinpoint is upside down, or left and right drive motors are swapped");
            if (turned < 0.3) return fail("told to turn, it doesn't: do all 4 drive motors run?");
            holds = true;
            return false;
        }
        double err = setpoint - h;
        commandT = -clip(turnLoop.power(err, w, there ? 0 : way * rate, true, there, dt), TURN_POWER);
        // near enough: what it turned is read once it stands, and the next leg keeps the heading
        if (there && Math.abs(err) < Math.toRadians(2) && Math.abs(w) < 0.5) stallS += dt;
        else stallS = 0;
        if (stallS > 0.15) stop();
        return false;
    }

    /** Drives straight out from the wall (+) or to it (-), keeps the heading and stays on its line. */
    private void move(double ips, boolean sideways, boolean straight) {
        double dt = Math.min(0.1, past < 2 ? 0 : pastT[(past - 1) % pastT.length] - pastT[(past - 2) % pastT.length]);
        double is = speed(sideways), want = Math.abs(ips), friction = sideways ? ODO_PREDICT_LEFT_FRICTION : ODO_PREDICT_FORWARD_FRICTION;
        double base = friction + want / (sideways ? ODO_PREDICT_LEFT_IPS : ODO_PREDICT_FORWARD_IPS) * (1 - friction);
        boolean stands = is < STOPPED_IPS && goT > 0.3;
        stallS = stands ? stallS + dt : 0;
        boost += dt * (stands ? 0.6 : 0.09 * (want - is));
        boost = Math.max(-0.7 * base, Math.min(CAL_POWER - base, boost));
        double p = Math.signum(ips) * (base + boost), c = Math.cos(face), s = Math.sin(face);
        // back to its line along the wall, when it knows both pods
        double line = straight && presses >= 3 && sidewaysSign != 0 ? clip(-0.012 * along(), 0.06) : 0;
        commandF = p * c + line * s;
        commandS = p * s - line * c;                      // left = -p sin + line cos; the drivetrain takes + = right
        if (!holds) return;
        commandT = -clip(turnLoop.power(wallH + face - h, w, 0, true, false, dt), 0.3);
    }

    private boolean isSide() { return Math.abs(Math.sin(face)) > 0.7; }

    private static double clip(double v, double most) { return Math.max(-most, Math.min(most, v)); }

    // ------------------------------------------------------------------ what a leg showed

    private boolean finish(Leg leg, double t) {
        if (leg.what == Do.PRESS) {
            int k = Math.min(presses, 2);
            pressH[k] = h;
            pressT[k] = t;
            wallH = h;
            face = 0;
            presses++;
            away = along = sideAway = sideAlong = 0;
            if (k > 0) return whole(k);
        } else if (leg.what == Do.OUT) {
            outCounts = Math.abs(x - markX - forwardPerRad * (h - markH));
            if (forwardSign == 0) {
                forwardSign = Math.signum(x - markX);
                away = moved(false);
            }
            if (!isSide() && moved(true) > 0.2 * outIn) return fail(say("driving straight out it slides %.0f in to the side: a drive motor without power, or a wheel in the wrong place (33541: Pit Check)", moved(true)));
        } else if (leg.what == Do.SPIN) {
            int k = leg.way > 0 ? 0 : 1;
            addSpun();
            perRadX[k] = spunX / spunH;
            perRadY[k] = spunY / spunH;
            forwardPerRad = k == 0 ? perRadX[0] : (perRadX[0] + perRadX[1]) / 2;
            sidewaysPerRad = k == 0 ? perRadY[0] : (perRadY[0] + perRadY[1]) / 2;
            if (Math.abs(forwardPerRad) > 2 * Math.abs(sidewaysPerRad) && Math.abs(forwardPerRad) > 20 * ODO_TICKS_PER_MM)
                return fail("the pods' plugs are swapped on the Pinpoint (forward pod -> X, sideways pod -> Y)");
            if (k == 1 && Math.abs(perRadY[0] - perRadY[1]) > 0.3 * Math.max(Math.abs(perRadY[0]), Math.abs(perRadY[1])))
                return fail(say("turning left the sideways pod counts %.0f mm a radian, turning right %.0f: does its wheel turn freely both ways and press on the floor?",
                        Math.abs(perRadY[0]) / ODO_TICKS_PER_MM, Math.abs(perRadY[1]) / ODO_TICKS_PER_MM));
            away = CAL_OUT_IN;                            // turned on the spot
            along = sideAway = sideAlong = 0;
        }
        return false;
    }

    /** Flat on the wall again after whole turns: k = 1 after the left ones, 2 after the right ones. */
    private boolean whole(int k) {
        double by = pressH[k] - pressH[k - 1] - driftRadS * (pressT[k] - pressT[k - 1]);
        turns[k - 1] = by / 2 / Math.PI;
        double off = Math.toDegrees(Math.abs(by - 2 * Math.PI * Math.rint(turns[k - 1])));
        if (Math.abs(Math.rint(turns[k - 1])) < CAL_TURNS || off > 15)
            return fail(say("back at the wall the gyro is %.0f deg off: the robot doesn't stand flat on it, or the gyro's scale is far off", off));
        if (k == 1) return false;
        double n1 = Math.rint(turns[0]), n2 = Math.rint(turns[1]);
        gyroSays = (turns[0] - turns[1]) / (n1 - n2);
        gyroUnsure = Math.abs(turns[0] / n1 - turns[1] / n2) / 2;
        return false;
    }

    /**
     * Out from the wall, whole turns, and back to it: with both pods known now, how far off is that (in, one way out and back)? Where the pods
     * sit doesn't matter for it, whole turns cancel that: only a pod that counts less one way than the other.
     */
    private double gap() {
        double sum = 0;
        for (double[] d : way) sum += (forwardSign * (d[0] - forwardPerRad * d[2]) * Math.cos(d[3]) - sidewaysSign * (d[1] - sidewaysPerRad * d[2]) * Math.sin(d[3])) / ODO_TICKS_PER_MM / 25.4;
        return sum / 2;
    }

    private boolean finished() {
        if (legs == TAPE) return done(say("%.1f in by the pod", outCounts / ODO_TICKS_PER_MM / 25.4));
        gap = gap();
        if (Math.abs(gap) > 0.05 * CAL_OUT_IN) return fail(say("driving back the forward pod counts %.0f%% %s than driving out: does its wheel turn freely both ways and press on the floor?",
                100 * Math.abs(gap) / CAL_OUT_IN, gap > 0 ? "less" : "more"));
        left = touch[1];
        front = touch[2];
        right = touch[3];
        closed = touch[0];
        return done(say("measured. Back at the wall it is %.1f in off", Math.abs(closed)));
    }
}
