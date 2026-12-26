package org.firstinspires.ftc.teamcode.control;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;
import org.firstinspires.ftc.teamcode.web.FieldView;

import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Swerve-style driving on the mecanum: field-centric left stick, heading hold, position hold.
 *
 *  - Field-centric (FIELD_CENTRIC, Pinpoint gyro, no setup needed): the left stick moves the robot on the field,
 *    "forward" = away from the driver (the way the robot faced at the start, or at the helper's
 *    back). The stick's size is kept, so a full stick is full speed in any direction the
 *    mecanum can go (45 deg off the robot's axes the mecanum itself is 1/sqrt(2) as fast).
 *  - Full speed sideways (23 Dec 2026): the 4 motors share |forward| + |sideways| + |turn| <= 1, so whatever is not
 *    along the way driven costs speed. Near full stick a few degrees off the robot's own axes are left out
 *    (straighten, DRIVE_STRAIGHT_DEG), and the drivetrain counters the turn that driving sideways causes on our robot
 *    before the gyro sees it (DRIVE_YAW_FF).
 *  - Heading hold (HEADING_HOLD, Pinpoint gyro): right stick turns; released, the robot first
 *    brakes the turn (HEADING_BRAKE_KD) and locks the heading only once it has stopped turning
 *    (HEADING_LOCK_RATE), so it never swings back to where the stick was let go; then it keeps
 *    that heading (bumps, uneven wheels, shots and hits can't turn it). It controls the turning speed the gyro
 *    reports (TurnLoop).
 *  - Nose first (NoseFirst, TeleOp): on a long drive at full stick the nearest end turns the way it drives, for more speed.
 *  - Auto aim (by itself for the right trigger; gamepad 2 left trigger + right bumper): the heading hold's target is the hive cell instead of where
 *    the right stick was let go, every loop, so it also stays on it while the left stick drives
 *    (the turn rate that takes is fed forward). The right stick takes over at once.
 *  - Position hold, the "counter hit" (POSITION_HOLD, pods + gyro, needs the setup): sticks released and the robot
 *    stopped -> its spot and heading are locked; hit from any side (front, back, sides,
 *    corners) it drives back to the spot and turns back to the heading. An off-centre hit also
 *    turns it: the heading hold then gets the power it needs first, the position hold the rest
 *    but at least HOLD_MIN_SHARE. How far off the spot it is, it measures with what the pods counted; the
 *    position on the field only has a share in that, and none while it is impossible (HoldSpot).
 *    While a burst is shooting the position hold may use only HOLD_MAX_POWER_SHOOTING, so the
 *    flywheel's battery is not pulled down. A push harder than the tiles' grip (~100 N on a
 *    14 kg robot) slides it anyway; it comes back when the push stops.
 *  - Pin guard (PIN_GUARD, rule G421): the counter hit must not press on a robot braced in its way
 *    (that's OUR pin), but must fight a robot pushing or pinning OURS. Pushing without getting
 *    back -> it pushes nothing a moment (pushed away: a robot pushes ours, fight on), then backs
 *    off gently (it gets away: it was pressing on something, let go - the spot is here now; it
 *    can't: pinned on a wall, fight on). See RobotConstants PIN_GUARD.
 *    A direction a pod counts nothing in is left out (PodDirections), the other one keeps its full power.
 *  Gains: tools/physim/drivesim2d.py (2-D mecanum + Pinpoint + these holds; robots that drive like ours in
 *  the logs of 22 Dec, and lighter / heavier ones; standing hits from every side, while shooting too).
 * Driving is the driver's: any stick input takes over at once, no hold pulls the robot back to a
 * spot or a line, and the driver's commands are never scaled down (the heading hold only keeps
 * the way the robot points while the right stick is released).
 *
 * Backwards-heading guard (only WITHOUT the setup: the setup checks the gyro's direction, so a
 * set-up robot never needs it): nobody has checked that the Pinpoint is the right way up. Upside
 * down, its heading runs backwards and the heading hold would turn the robot further and further
 * the wrong way. So: if the hold pushes hard one way (RUNAWAY_CMD) while the gyro says the robot
 * turns fast the OTHER way (RUNAWAY_OMEGA) for RUNAWAY_S without slowing down (below 80 % of the
 * fastest turn in that push - the hold braking a hit or a fast turn slows it within a few
 * hundredths of a second), the heading may be backwards. First time: heading hold and
 * field-centric pause RUNAWAY_PAUSE_S (a long shove from another robot looks the same). Second
 * time: off for the rest of the run, and telemetry says so. Simulated (drivesim2d.py): set up,
 * no false trips; no setup, hard hits never trip it, a 0.5 s shove pauses it; an upside-down
 * Pinpoint is caught after the robot has turned ~100 deg the wrong way.
 */
public class DriveAssist {

    private static final double RUNAWAY_CMD = 0.4, RUNAWAY_OMEGA = 1.5, RUNAWAY_S = 0.2, RUNAWAY_PAUSE_S = 2.0;

    private boolean headingLocked = false, posLocked = false;
    /** Auto aim: what is left to turn (rad, NaN: not aiming). */
    private double aimError = Double.NaN;
    private double headingTarget = 0;
    private final NoseFirst nose = new NoseFirst();
    private boolean noseMay = false, nosing = false;
    private final DriverHelp help = new DriverHelp();
    private double[] helpPlace = null;           // where the robot is on the field (x, y, heading), null = no help
    private boolean helpLoads = false, helpArms = false;
    private final TurnLoop turnLoop = new TurnLoop();
    private double holdOff = 0;                 // how far the counter hit was off its spot in the last loop (in)
    private final HoldSpot spot = new HoldSpot();
    private final ElapsedTime turnIdle = new ElapsedTime();
    private final ElapsedTime loopClock = new ElapsedTime();
    private boolean headingBackwards = false;   // the guard tripped: no heading use for this run
    private double runawayS = 0, runawayPeak = 0, pauseLeftS = 0;
    private int runawayStrikes = 0;
    private String state = "driver";
    private double[] press = null;              // Auto loads at a wall: pushes with this power {forward, left}, no position hold
    // pin guard: 0 = holding, 1 = pushing nothing, 2 = backing off
    private int pinStage = 0;
    private double clockS = 0, pinStillS = 0, pinT0 = 0, pinD0 = 0, pinNextS = 0, pinNoteUntilS = 0;
    private String pinNote = "";

    public void reset() {
        headingLocked = false;
        posLocked = false;
        pinStage = 0;
        pinStillS = 0;
    }

    /** Nose first: nothing else needs the robot's heading now (TeleOp, every loop; false until it is said). */
    public void allowNose(boolean may) { noseMay = may; }

    /**
     * Soft walls, leg help and wall help (DriverHelp) for the next drive() (TeleOp, every loop; off until it is said).
     * @param place  {x, y, heading} on the field, null = not known: no help     @param loads  the driver loads
     */
    public void help(double[] place, boolean loads, boolean armsDown) {
        helpPlace = place;
        helpLoads = loads;
        helpArms = armsDown;
    }

    /** Auto loads at a wall or a flower: pushes against it with this power {forward, left} and keeps its heading; aim as in drive(). */
    public void press(double[] power, double[] aim, Localizer loc, Drivetrain drive) {
        press = power;
        drive(0, 0, 0, false, aim, loc, drive);
        press = null;
    }

    /**
     * @param forward  driver's left stick, + = forward (away from the driver when field-centric)
     * @param strafe   + = right
     * @param turn     right stick, + = clockwise
     * @param shooting a burst is running (position hold gentle)
     * @param aim      auto aim: {turn left to do (rad, + = left), its rate (rad/s)} (ShotLight.aim), or null
     */
    public void drive(double forward, double strafe, double turn, boolean shooting, double[] aim,
                      Localizer loc, Drivetrain drive) {
        double dt = Math.min(loopClock.seconds(), 0.1);
        loopClock.reset();
        clockS += dt;
        pauseLeftS = Math.max(0, pauseLeftS - dt);
        boolean headingOk = loc.hasHeading() && !headingBackwards && pauseLeftS <= 0;
        boolean moving = forward != 0 || strafe != 0;
        boolean turning = turn != 0;
        loc.setDriven(moving || press != null);

        // ---------------- heading hold
        double turnOut = turn, targetRate = 0;
        if (aim == null && !Double.isNaN(aimError) && !isAimed()) {
            headingLocked = false;                        // switched off in mid-turn: stop here, don't finish it
            turnIdle.reset();
        }
        aimError = Double.NaN;
        if (aim != null && !turning && headingOk) {
            headingLocked = true;                         // auto aim: the target is the hive, every loop
            headingTarget = loc.getOdomHeading() + aim[0];
            aimError = aim[0];
            targetRate = aim[1];
        }
        double[] at = press == null && loc.hasPose() ? helpPlace : null;
        double hc = 0, hs = 0, fieldVx = 0, fieldVy = 0, toWall = Double.NaN;
        if (at != null) {
            hc = Math.cos(at[2]);
            hs = Math.sin(at[2]);
            fieldVx = loc.getVx() * hc - loc.getVy() * hs;
            fieldVy = loc.getVx() * hs + loc.getVy() * hc;
            toWall = help.turn(at[0], at[1], at[2], fieldVx, fieldVy, helpLoads && moving && aim == null && HEADING_HOLD && headingOk, turning);
        }
        double toNose = nose.update(clockS, forward, strafe, turning, loc.getDriverHeading(),
                noseMay && !(at != null && help.isBent()) && aim == null && FIELD_CENTRIC && HEADING_HOLD && headingOk);
        boolean flat = Double.isNaN(toNose) && !Double.isNaN(toWall);
        if (flat) toNose = toWall;
        if (!Double.isNaN(toNose)) {
            headingLocked = true;
            headingTarget = loc.getOdomHeading() + toNose;
        } else if (nosing && aim == null && Math.abs(Localizer.wrap(headingTarget - loc.getOdomHeading())) > Math.toRadians(NOSE_DONE_DEG + 2)) {
            headingLocked = false;                        // the left stick let go in mid-turn: stop here, don't finish it
            turnIdle.reset();
        }
        nosing = !Double.isNaN(toNose) && !(flat && Math.abs(toWall) <= Math.toRadians(NOSE_DONE_DEG));
        if (turning || !(HEADING_HOLD || aim != null) || !headingOk) {
            headingLocked = false;
            turnLoop.reset();
            turnIdle.reset();
        } else {
            boolean braking = false;
            if (!headingLocked) {
                if (Math.abs(loc.getOmega()) < HEADING_LOCK_RATE || turnIdle.seconds() >= HEADING_LOCK_MAX_S) {
                    headingLocked = true;                 // stopped turning: keep THIS heading
                    headingTarget = loc.getOdomHeading();
                } else {
                    braking = true;                       // still turning: brake it first
                    turnOut = Math.max(-1, Math.min(1, HEADING_BRAKE_KD * loc.getOmega()));   // + = clockwise
                }
            }
            if (headingLocked) {
                double err = Localizer.wrap(headingTarget - loc.getOdomHeading());   // + = must turn left
                // no growing push while the counter hit pushes: pressing on a robot, it would turn against it (pin guard)
                // ... and it rests only when it is not driven and back on its spot
                boolean onSpot = press == null && (!posLocked || holdOff <= PIN_MIN_IN);
                turnOut = -turnLoop.power(err, loc.getOmega(), targetRate, onSpot, onSpot && !moving, nosing ? NOSE_RATE : TURN_MAX, dt);   // + = clockwise
            } else {
                turnLoop.reset();
            }
            if ((braking || headingLocked) && !loc.isSetUp()) {
                // guard: pushing hard one way, gyro says turning fast the other way, not slowing
                double cmdCcw = -turnOut, w = Math.abs(loc.getOmega());
                if (Math.abs(cmdCcw) >= RUNAWAY_CMD && loc.getOmega() * Math.signum(cmdCcw) <= -RUNAWAY_OMEGA) {
                    if (runawayS == 0) runawayPeak = w;
                    runawayPeak = Math.max(runawayPeak, w);
                    runawayS += dt;
                    if (w < 0.8 * runawayPeak) {
                        runawayS = 0;                  // slowing down: the hold is working
                    } else if (runawayS >= RUNAWAY_S) {
                        runawayStrikes++;
                        runawayS = 0;
                        headingLocked = false;
                        turnOut = 0;
                        if (runawayStrikes >= 2) headingBackwards = true;
                        else pauseLeftS = RUNAWAY_PAUSE_S;
                        RobotLog.ww("33541", "Heading hold pushed %+.2f but the gyro turned %+.1f rad/s the other way"
                                + " for %.2f s (no setup): heading backwards (Pinpoint upside down?) or a long shove. %s",
                                cmdCcw, loc.getOmega(), RUNAWAY_S, headingBackwards
                                        ? "Second time: heading hold and field-centric OFF for this run."
                                        : "Heading hold and field-centric paused " + RUNAWAY_PAUSE_S + " s.");
                    }
                } else {
                    runawayS = 0;
                }
            }
        }

        // ---------------- field-centric
        double f = forward, s = strafe;
        if (FIELD_CENTRIC && headingOk && moving) {
            double th = loc.getDriverHeading();      // robot's heading from the driver's forward, CCW +
            double c = Math.cos(th), sn = Math.sin(th);
            f = forward * c - strafe * sn;
            s = forward * sn + strafe * c;
        }
        boolean aiming = !Double.isNaN(aimError) && !isAimed();
        if (moving && !turning && headingLocked && !aiming && !nosing) {
            double[] way = straighten(f, s, Math.toRadians(DRIVE_STRAIGHT_DEG));
            f = way[0];
            s = way[1];
        }

        if (at != null) {                             // softer next to walls, past the hive's legs
            double[] p = help.power(dt, at[0], at[1], at[2], fieldVx, fieldVy, loc.getOmega(), f, -s, drive.getVolts(), helpArms);
            f = p[0];
            s = -p[1];
        }

        // ---------------- position hold (counter hit)
        if (moving || turning || press != null || !POSITION_HOLD || !loc.hasPose() || !loc.isDirectionOk() || headingBackwards) {
            posLocked = false;
            pinStage = 0;                            // the driver's: a check stops
            pinStillS = 0;
        } else if (!posLocked && loc.getSpeed() < HOLD_ENGAGE_SPEED_IPS) {
            posLocked = true;
            spot.set(loc.getPodPose());
        }
        if (posLocked) {
            spot.update(loc.getPodPose(), loc.getFieldPose(), loc.isFieldPosePossible());
            double max = shooting ? HOLD_MAX_POWER_SHOOTING : HOLD_MAX_POWER;
            double[] way = spot.reachable(loc.getPods()), p = HoldSpot.power(way, loc.getVx(), loc.getVy(), max, loc.getPods());
            double exr = way[0], eyr = way[1], dist = Math.hypot(exr, eyr);    // robot frame (fwd, left)
            holdOff = dist;
            double fwd = p[0], left = p[1], off = Math.hypot(spot.getForward(), spot.getLeft());
            boolean blind = exr != spot.getForward() || eyr != spot.getLeft();
            if (PIN_GUARD) {
                double[] g = pinGuard(dt, exr, eyr, dist, fwd, left, max, loc);
                fwd = g[0];
                left = g[1];
            } else {
                pinStage = 0;
            }
            if (!loc.canSeeForward(fwd)) fwd = 0;                              // the pin guard's backing off too
            if (!loc.canSeeLeft(left)) left = 0;
            // the heading hold first: the drivetrain shares |f|+|s|+|t| <= 1, so the position
            // hold gets what the turn leaves, but at least HOLD_MIN_SHARE (a hit that turned the
            // robot is turned back first; 1 = shared out equally, as before)
            double room = Math.max(HOLD_MIN_SHARE, 1 - Math.abs(turnOut)), sum = Math.abs(fwd) + Math.abs(left);
            if (sum > room) { fwd *= room / sum; left *= room / sum; }
            f = fwd;
            s = -left;
            long tenths = Math.round(10 * off);                // every loop, also for the log: without String.format, which is slow
            state = "HOLDING spot (" + tenths / 10 + "." + tenths % 10 + " in off" + (shooting ? ", gentle: shooting" : "")
                    + (spot.isFieldUsed() ? "" : ", pods only") + ")" + (blind ? " | can't push back: a pod counts nothing that way (see Pods)"
                            : pinStage == 1 ? " | pressing on something? check 1: push nothing"
                            : pinStage == 2 ? " | pressing on something? check 2: back off" : "");
        } else {
            state = moving || turning ? "driver" : (headingLocked ? "holding heading" : "settling");
        }

        if (press != null) {
            f = press[0];
            s = -press[1];
            state = "pushing to load";
        }
        if (nosing && !flat) state += " | nose first";
        if (at != null && !posLocked && !help.describe().isEmpty()) state += " | " + help.describe();
        if (!Double.isNaN(aimError)) state += isAimed() ? " | AIMED" : " | turning to aim";
        if (clockS < pinNoteUntilS) state += " | " + pinNote;
        drive.driveRobotCentric(f, s, turnOut, DRIVE_IDLE_TURN && moving && aim == null);     // aiming is tuned without it
    }

    /**
     * The stick within `snap` (rad) of the robot's own axes drives exactly along them; further off it is stretched, so
     * nothing jumps, and 45 deg stays 45 deg. Only near full stick (from 70 % on): slow driving goes exactly where the stick says.
     * @return {forward, sideways}, as long as before
     */
    static double[] straighten(double f, double s, double snap) {
        double a = Math.abs(f), b = Math.abs(s), quarter = Math.PI / 4;
        snap *= Math.max(0, Math.min(1, (a + b - 0.7) / 0.3));
        if (snap <= 0) return new double[]{f, s};
        double size = Math.hypot(a, b), off = Math.atan2(Math.min(a, b), Math.max(a, b));
        off = Math.max(0, off - snap) * quarter / (quarter - snap);
        double main = size * Math.cos(off), other = size * Math.sin(off);
        return a >= b ? new double[]{Math.copySign(main, f), Math.copySign(other, s)}
                : new double[]{Math.copySign(other, f), Math.copySign(main, s)};
    }

    /** The Odometry Setup's steering (the holds: TurnLoop). Turn power (+ = left): error and turn rate in rad and rad/s, + = left; targetRate = how fast the target turns. */
    public static double headingPower(double err, double omega, double targetRate) {
        double freeTurn = DRIVE_FREE_RPM * 2 * Math.PI / 60 * DRIVE_WHEEL_RADIUS_MM / DRIVE_TURN_ARM_MM;   // rad/s at full power
        double power = targetRate / freeTurn - HEADING_KD * (omega - targetRate);
        if (Math.abs(err) >= HEADING_DEADBAND_RAD) power += HEADING_KP * err + HEADING_KS * Math.signum(err);
        return Math.max(-1, Math.min(1, power));
    }

    /** Auto aim is on the hive (within AIM_DONE_DEG). */
    public boolean isAimed() { return Math.abs(aimError) <= Math.toRadians(AIM_DONE_DEG); }

    /**
     * Pin guard. The counter hit pushes but doesn't get back to its spot: is it pressing on
     * something that doesn't push back (a robot braced on a wall: OUR pin -> let go) or does
     * something push it (fight on)? Mirrors drivesim2d.py Robot.pin_guard.
     * @return {forward, left} power, robot frame
     */
    private double[] pinGuard(double dt, double exr, double eyr, double dist, double fwd, double left,
                              double max, Localizer loc) {
        double vTo = dist > 1e-6 ? (loc.getVx() * exr + loc.getVy() * eyr) / dist : 0;   // in/s towards the spot
        if (pinStage == 0) {
            if (dist > PIN_MIN_IN && Math.abs(vTo) < PIN_STILL_IPS && Math.hypot(fwd, left) >= PIN_PUSH * max)
                pinStillS += dt;
            else
                pinStillS = 0;
            if (pinStillS >= PIN_STALL_S && clockS >= pinNextS) {
                pinStage = 1;
                pinT0 = clockS;
                pinD0 = dist;
            }
        }
        if (pinStage == 1) {                        // 1) push nothing: does something push ours?
            if (dist - pinD0 >= PIN_PUSHED_IN)
                return fightOn(fwd, left, "pushed away while pushing nothing: a robot pushes ours", dist);
            if (clockS - pinT0 < PIN_EASE_S) return new double[]{0, 0};
            pinStage = 2;
            pinT0 = clockS;
            pinD0 = dist;
        }
        if (pinStage == 2) {                        // 2) back off gently: can it?
            if (dist - pinD0 >= PIN_FREE_IN && -vTo >= PIN_FREE_IPS && Math.abs(loc.getOmega()) < PIN_FREE_TURN) {
                spot.set(loc.getPodPose());         // nothing behind: it pressed on something
                pinStage = 0;
                pinStillS = 0;
                note("LET GO: was pressing on something (pin rule G421), the spot is here now");
                RobotLog.ii("33541", "Pin guard: the counter hit pressed on something %.1f in from its spot without"
                        + " getting back and could back away: let go (rule G421), new spot here.", pinD0);
                return new double[]{0, 0};
            }
            if (clockS - pinT0 >= PIN_BACK_S)
                return fightOn(fwd, left, "can't back off: pinned on something, fighting on", dist);
            double k = PIN_BACK_POWER / Math.max(dist, 1e-6);
            return new double[]{-exr * k, -eyr * k};
        }
        return new double[]{fwd, left};
    }

    private double[] fightOn(double fwd, double left, String why, double dist) {
        pinStage = 0;
        pinStillS = 0;
        pinNextS = clockS + PIN_REPROBE_S;
        note(why);
        RobotLog.ii("33541", "Pin guard: %s (%.1f in from its spot).", why, dist);
        return new double[]{fwd, left};
    }

    private void note(String text) {
        pinNote = text;
        pinNoteUntilS = clockS + 3.0;
    }

    public String getState() { return state; }

    /** Hand what the holds hold to the live field views (FieldView), in the field frame. */
    public void publishView(Localizer loc) {
        double c = Math.cos(loc.getHeading()), s = Math.sin(loc.getHeading()), f = spot.getForward(), l = spot.getLeft();
        FieldView.setHold(posLocked, loc.getX() + f * c - l * s, loc.getY() + f * s + l * c,
                headingLocked, loc.toFieldHeading(headingTarget));
    }

    private boolean headingOk(Localizer loc) { return loc.hasHeading() && !headingBackwards && pauseLeftS <= 0; }

    public void addTelemetry(Telemetry t, Localizer loc, Drivetrain drive) {
        t.addData("Drive mode", "%s%s | heading hold %s | counter hit %s",
                FIELD_CENTRIC && headingOk(loc) ? "FIELD-centric" : "robot-centric",
                FIELD_CENTRIC && !headingOk(loc) ? (headingBackwards ? " (heading runs BACKWARDS)"
                        : pauseLeftS > 0 ? " (heading hold paused: turned the wrong way)" : " (no heading: Pinpoint not answering)") : "",
                HEADING_HOLD && headingOk(loc) ? "on" : "off",
                POSITION_HOLD && loc.hasPose() && loc.isDirectionOk() && !headingBackwards ? "on"
                        : !POSITION_HOLD || headingBackwards ? "off" : !loc.hasPose() ? "off (no position: run the setup)" : "waits (see Pods)");
        if (headingBackwards)
            t.addLine("!! HEADING RUNS BACKWARDS: the hold turned the robot one way, the gyro said the other."
                    + " Is the Pinpoint upside down? Heading hold, field-centric, counter hit OFF. Run 33541 Odometry Setup.");
        t.addData("  now", "%s%s", state, drive.getCapped() > 0
                ? String.format(Locale.US, " | reversal cap on %d motor%s", drive.getCapped(), drive.getCapped() == 1 ? "" : "s") : "");
    }
}
