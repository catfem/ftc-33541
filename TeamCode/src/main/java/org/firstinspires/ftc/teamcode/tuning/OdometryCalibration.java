package org.firstinspires.ftc.teamcode.tuning;

import org.firstinspires.ftc.teamcode.control.DriveAssist;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;

import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * The measuring in "33541 Odometry Setup" (22 Dec 2026): the drive motors move the robot, the driver
 * only holds a button. No hardware in here, so the PC tests run it against a made-up robot.
 *
 *   SPIN_LEFT, SPIN_RIGHT  SPIN_TURNS turns each way on the spot. How far a pod rolls per radian = how far
 *                          it sits from the point the robot turns about, which becomes the point whose
 *                          position the robot knows. Motors that pull the same: exactly the middle of the
 *                          wheels. One 20 % weaker: 10-20 mm beside it, a little different each way, so
 *                          the average is used. The odometry is right for any such point.
 *   FORWARD, LEFT          MOVE_MM straight, the gyro keeps the heading: which way each pod counts. (A turn
 *                          alone can't tell "left of the middle, counting forwards" from "right of it,
 *                          counting backwards".)
 *   CONFIRM_*              the driver says if it really went the way it was told. Motors and pods that are
 *                          both the wrong way round look right to the robot; only eyes can tell.
 *
 * An uneven floor doesn't stop it (team, 22 Dec): pods that miss counts give a warning, not a stop. A drive
 * where it isn't clear which way a pod went can be done again or used as it is (useAsIs): TeleOp then finds
 * out while driving (PodDirections). Only wiring mistakes stop it: they would make the robot run away.
 *
 * Every movement runs only while the button is held and stops by itself at the end. The sticks move
 * the robot in between (to make room); in the middle of a movement that starts the movement over.
 */
public class OdometryCalibration {

    public enum Step { SPIN_LEFT, SPIN_RIGHT, CONFIRM_TURN, FORWARD, CONFIRM_FORWARD, LEFT, CONFIRM_LEFT, DONE, FAILED }

    public static final int SPIN_TURNS = 3;
    static final double SPIN_POWER = 0.3, FORWARD_POWER = 0.25, LEFT_POWER = 0.35, STICK_SCALE = 0.35;
    static final double MOVE_MM = 400;
    private static final double SETTLE_S = 0.5, MOVE_TIMEOUT_S = 3, SPIN_CHECK_S = 1.5, SPIN_TIMEOUT_S = 30;
    private static final double GOOD_MM = 100, CLEAR_MM = 50;

    /** What the drivetrain must do now (robot-centric: + = forward, right, clockwise). */
    public double forward, strafe, turn;
    /** The setup, valid at DONE. */
    public double forwardSign = 1, sidewaysSign = 1, leftMm, aheadMm;
    public String result = "", warn = "";
    /** Both drives showed clearly which way the pods count. */
    public boolean directionsChecked = true;

    private Step step = Step.SPIN_LEFT;
    private boolean armed = false;         // the button was let go since this step came up
    private boolean marked = false;        // this step's movement has begun
    private int x0, y0;
    private double h0, lastT = Double.NaN, driveS = 0, settleS = -1, progress = 0;
    private double rx, ry;                 // mm each pod rolls per radian of left turn, as counted
    private double rxLeft, ryLeft;         // ... from the left turns alone
    private double movedX, movedY;         // counts of the last straight move
    private boolean unclear = false;       // it didn't show which way the pod counts

    public Step getStep() { return step; }
    /** The last drive didn't show which way the pod counts: again (hold A), or useAsIs(). */
    public boolean isUnclear() { return unclear; }

    /** Take the unclear drive as it is. The pod's direction is a guess then: TeleOp checks it while driving. */
    public void useAsIs() {
        if (!unclear) return;
        unclear = false;
        directionsChecked = false;
        warn = "Used as it is: TeleOp finds out which way this pod counts in the first moments of driving.";
        go(step == Step.FORWARD ? Step.CONFIRM_FORWARD : Step.CONFIRM_LEFT, true);
    }

    /** 0-1: how much of this movement is done. */
    public double getProgress() { return progress; }

    /**
     * Once per loop.
     * @param x, y      the pods' raw counts      @param h, omega  the Pinpoint's angle and turn rate (rad, + = left)
     * @param hold      the go button is down     @param yes, no   pressed just now: "it went that way" / "it didn't"
     * @param stickF, stickS, stickT  the driver's sticks (+ = forward, right, clockwise)
     */
    public void update(double t, int x, int y, double h, double omega, boolean hold, boolean yes, boolean no,
                       double stickF, double stickS, double stickT) {
        double dt = Double.isNaN(lastT) ? 0 : Math.min(t - lastT, 0.1);
        lastT = t;
        forward = strafe = turn = 0;
        if (!hold) armed = true;
        boolean sticks = stickF != 0 || stickS != 0 || stickT != 0;
        boolean asking = step == Step.CONFIRM_TURN || step == Step.CONFIRM_FORWARD || step == Step.CONFIRM_LEFT;

        if (settleS >= 0) {                                    // at the end of a movement: brake, then read
            settleS += dt;
            if (settleS >= SETTLE_S && Math.abs(omega) < 0.05 || settleS > 3) {
                settleS = -1;
                finish(x, y, h);
            }
            return;
        }
        if (asking) {
            if (yes) confirmed();
            else if (no) fail(step == Step.CONFIRM_LEFT
                    ? "Told to go LEFT, it went the OTHER way: the front and back drive motors are swapped on each side"
                      + " (LF <-> LB, RF <-> RB). Swap the plugs (or their names in the configuration), then run this again."
                    : step == Step.CONFIRM_FORWARD
                    ? "Told to go FORWARD, it went the OTHER way: check the drive motors' plugs and REVERSE_LEFT_DRIVE /"
                      + " REVERSE_RIGHT_DRIVE, then run this again."
                    : "It turned the OTHER way, but the Pinpoint's angle agreed with the motors: the Pinpoint is upside down"
                      + " (flip it) and the left and right drive motors are swapped (LF <-> RF, LB <-> RB). Fix both, run this again.");
            return;
        }
        if (sticks && !(hold && armed)) {
            forward = STICK_SCALE * stickF;
            strafe = STICK_SCALE * stickS;
            turn = STICK_SCALE * stickT;
            if (marked) {                                      // moved by hand in the middle of it: start it over
                if (step == Step.SPIN_RIGHT) step = Step.SPIN_LEFT;
                marked = false;
                progress = 0;
            }
            return;
        }
        if (!hold || !armed || step == Step.DONE || step == Step.FAILED) return;

        if (!marked) mark(x, y, h);
        driveS += dt;
        double turned = h - h0;
        switch (step) {
            case SPIN_LEFT:
            case SPIN_RIGHT: {
                double way = step == Step.SPIN_LEFT ? 1 : -1, goal = SPIN_TURNS * 2 * Math.PI;
                progress = way * turned / goal;
                if (driveS > SPIN_CHECK_S && way * turned < 0.5) {
                    fail(way * turned < -0.5
                            ? "Told to turn " + (way > 0 ? "LEFT" : "RIGHT") + ", the Pinpoint's angle went the other way. If the robot"
                              + " really turned that way, the Pinpoint is upside down: flip it. If not, the drive motors are"
                              + " reversed (REVERSE_LEFT_DRIVE / REVERSE_RIGHT_DRIVE)."
                            : "The robot doesn't turn. Do all 4 drive motors run, and the right way (33541 Hardware Check)?");
                } else if (way * turned >= goal || driveS > SPIN_TIMEOUT_S) {
                    settleS = 0;
                } else {
                    turn = -way * SPIN_POWER;                  // + = clockwise
                }
                break;
            }
            default: {
                double dx = x - x0 - rx * ODO_TICKS_PER_MM * turned, dy = y - y0 - ry * ODO_TICKS_PER_MM * turned;
                double mm = Math.abs(step == Step.FORWARD ? dx : dy) / ODO_TICKS_PER_MM;
                progress = mm / MOVE_MM;
                if (mm >= MOVE_MM || driveS > MOVE_TIMEOUT_S) {
                    settleS = 0;
                } else {
                    if (step == Step.FORWARD) forward = FORWARD_POWER;
                    else strafe = -LEFT_POWER;                 // + = right
                    turn = -Math.max(-0.3, Math.min(0.3, DriveAssist.headingPower(-turned, omega, 0)));
                }
            }
        }
    }

    private void mark(int x, int y, double h) {
        x0 = x;
        y0 = y;
        h0 = h;
        marked = true;
        unclear = false;
        driveS = 0;
        progress = 0;
        warn = "";
    }

    private void go(Step next, boolean letGoFirst) {
        step = next;
        marked = false;
        progress = 0;
        if (letGoFirst) armed = false;
    }

    private void fail(String why) {
        forward = strafe = turn = 0;
        warn = why;
        go(Step.FAILED, true);
    }

    /** The robot stands after a movement: what did the pods count? */
    private void finish(int x, int y, double h) {
        double turned = h - h0;
        if (step == Step.SPIN_LEFT) {
            rxLeft = (x - x0) / ODO_TICKS_PER_MM / turned;
            ryLeft = (y - y0) / ODO_TICKS_PER_MM / turned;
            go(Step.SPIN_RIGHT, false);                        // still held: straight on, the other way
            return;
        }
        if (step == Step.SPIN_RIGHT) {
            double rxRight = (x - x0) / ODO_TICKS_PER_MM / turned, ryRight = (y - y0) / ODO_TICKS_PER_MM / turned;
            rx = (rxLeft + rxRight) / 2;
            ry = (ryLeft + ryRight) / 2;
            if (Math.abs(rx) > 2 * Math.abs(ry)) {              // swapped plugs: ~6 times; a bad floor: never
                fail(String.format(Locale.US, "The X pod rolled %.0f mm per radian, the Y pod %.0f: the pod plugs are swapped on"
                        + " the Pinpoint (forward pod -> X, sideways pod -> Y). Swap them.", Math.abs(rx), Math.abs(ry)));
                return;
            }
            double apart = Math.hypot(rxLeft - rxRight, ryLeft - ryRight);
            result = String.format(Locale.US, "Turned %d left + %d right: gyro OK. Forward pod %.1f mm, sideways pod %.1f mm from"
                    + " where it turns (CAD 53 / 142.5; left and right differ by %.1f mm).", SPIN_TURNS, SPIN_TURNS, Math.abs(rx), Math.abs(ry), apart);
            if (Math.abs(rx) < 5 && Math.abs(rxLeft) < 5)
                warn = "The forward (X) pod hardly rolled while the robot turned: is it touching the floor? You can go on.";
            else if (Math.abs(rx) > Math.abs(ry))
                warn = "The sideways (Y) pod rolled less than the forward (X) pod: is it touching the floor? You can go on.";
            else if (apart > 25) warn = String.format(Locale.US, "The left and right turns differ by %.0f mm: a drive motor is weak,"
                    + " a wheel slips or a pod lifts off? The average is used. You can go on, or B = again on flatter tiles.", apart);
            go(Step.CONFIRM_TURN, true);
            return;
        }
        boolean isForward = step == Step.FORWARD;
        movedX = x - x0 - rx * ODO_TICKS_PER_MM * turned;      // without what the pods rolled from turning
        movedY = y - y0 - ry * ODO_TICKS_PER_MM * turned;
        double along = Math.abs(isForward ? movedX : movedY), across = Math.abs(isForward ? movedY : movedX);
        String what = String.format(Locale.US, "Driving %s, the X pod counted %.0f mm and the Y pod %.0f mm",
                isForward ? "forward" : "left", movedX / ODO_TICKS_PER_MM, movedY / ODO_TICKS_PER_MM);
        if (along < CLEAR_MM * ODO_TICKS_PER_MM || along < across) {
            warn = what + ": not clear which way " + (isForward ? "X" : "Y") + " counts. Is it touching the floor, was the way"
                    + " free? HOLD A = try again, or Y = use it as it is (TeleOp finds out while driving).";
            unclear = true;
            go(step, true);
            return;
        }
        if (along < GOOD_MM * ODO_TICKS_PER_MM || along < 3 * across)
            warn = what + ": rough (uneven floor?), but clear enough. Going on.";
        go(isForward ? Step.CONFIRM_FORWARD : Step.CONFIRM_LEFT, true);
    }

    /** The driver saw it go the way it was told. */
    private void confirmed() {
        if (step == Step.CONFIRM_TURN) {
            go(Step.FORWARD, true);
        } else if (step == Step.CONFIRM_FORWARD) {
            forwardSign = movedX < 0 ? -1 : 1;
            leftMm = -forwardSign * rx;                        // turning left, a pod on the LEFT rolls backwards
            result += String.format(Locale.US, "\nForward pod: %.1f mm %s of the middle, %s.", Math.abs(leftMm),
                    leftMm > 0 ? "LEFT" : "RIGHT", forwardSign > 0 ? "counts the normal way" : "counts backwards (fixed)");
            go(Step.LEFT, true);
        } else {
            sidewaysSign = movedY < 0 ? -1 : 1;                // + = counts up going LEFT
            aheadMm = sidewaysSign * ry;                       // turning left, a pod AHEAD rolls left (+)
            result += String.format(Locale.US, "\nSideways pod: %.1f mm %s of the middle, %s.", Math.abs(aheadMm),
                    aheadMm > 0 ? "AHEAD" : "BEHIND", sidewaysSign > 0 ? "counts the normal way" : "counts backwards (fixed)");
            go(Step.DONE, true);
        }
    }
}
