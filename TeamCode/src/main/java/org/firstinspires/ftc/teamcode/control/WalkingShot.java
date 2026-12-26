package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * AIMING BY ITSELF FOR A BURST.
 *
 * The one button (right trigger; team, 26 Dec 2026: "make auto aim passive, when holding RT it will enable automatically, and at the same time with
 * shooter enabling"): from the press on the robot turns to the hive while the flywheel spins up, standing or driving. Standing, the supply
 * starts once it is within SHOT_AIM_DEG, SHOT_AIM_WAIT_S after the press at the latest.
 *
 * SHOOTING WHILE DRIVING (team, 23 Dec 2026: "Allow walking-shot"). A burst wanted (right trigger, or the left one with the shooter on) while the left stick
 * drives: the robot turns to the hive by itself (ShotLight.aim, ahead of the pollen's drift), and the supply starts once it is
 * aimed and the shot can go in from there at this speed. The left stick stays the driver's, but until the last pollen is out it
 * drives at most SHOT_WALK_MAX_IPS (share). The left stick let go: it stays aimed, and waits SHOT_WALK_WAIT_S more at most (a wrong position
 * must not stop the burst).
 *
 *  - The left trigger, standing: nothing changes. No turning by itself, no waiting.
 *  - The right stick takes the turning back until the trigger is let go; then the burst doesn't wait either. Still pushed from before the
 *    trigger, it turns the robot until it is let go, and then the robot aims.
 *
 * No hardware in here: the PC tests run it.
 */
public class WalkingShot {

    /** So much of the stick only keeps the wheels turning (25 Dec 2026 logs: 0.7 of the stick, 11.3 V: 52-56 in/s). */
    private static final double FRICTION = 0.1;

    private boolean on = false, aiming = false, byHand = false, asked = false, turnsStill = false;
    private double standsS = 0;
    private String waitsFor = "";

    /** The left trigger, or Auto: standing it doesn't aim. */
    public void update(double dt, boolean burst, boolean drives, boolean turns, double speed) { update(dt, burst, false, drives, turns, speed); }

    /**
     * Once per loop, before the drive.
     * @param burst   a burst is wanted, and the speed follows the distance
     * @param button  the one button is held and not used up: it aims standing too
     * @param drives  the left stick is used    @param turns  the right stick is used    @param speed  the robot's (in/s)
     */
    public void update(double dt, boolean burst, boolean button, boolean drives, boolean turns, double speed) {
        if (!burst && !button) {
            on = aiming = byHand = asked = false;
            standsS = 0;
            return;
        }
        if (!asked) turnsStill = turns;
        asked = true;
        if (!turns) turnsStill = false;
        else if (!turnsStill) byHand = true;
        standsS = drives ? 0 : standsS + dt;
        on = !byHand && burst && (on || drives && speed > SHOT_LEAD_FROM_IPS);
        aiming = !byHand && !turns && (on || button);
    }

    /**
     * How much of the left stick counts while a burst is asked for and pollen are left: all of it up to SHOT_WALK_MAX_IPS (on a weak
     * battery SHOT_WALK_MAX_WEAK_IPS). The way it points stays the driver's.
     * @param push  how far the stick is pushed (0 to 1)    @param volts  the battery's    @param strength  BurstController.strength
     */
    public static double share(double push, double volts, double strength) {
        double ips = SHOT_WALK_MAX_WEAK_IPS + strength * (SHOT_WALK_MAX_IPS - SHOT_WALK_MAX_WEAK_IPS);
        double free = DRIVE_FREE_RPM / 60 * 2 * Math.PI * DRIVE_WHEEL_RADIUS_MM / 25.4 * volts / 12;     // in/s at full power
        double most = ips / free + FRICTION;
        return ips <= 0 || push <= most ? 1 : most / push;
    }

    /** A burst while driving runs, or is wanted. */
    public boolean isOn() { return on; }
    /** The robot turns to the hive by itself now. */
    public boolean isAiming() { return aiming; }

    /**
     * The next pollen must wait. Once per loop.
     * @param runs      the burst runs already: a little further off is good enough
     * @param aim       ShotLight.aim, null: no position (then it can't wait for anything)
     * @param possible  a shot from here, at this speed, can go in
     */
    public boolean waits(boolean runs, double[] aim, boolean possible) {
        double near = on ? runs ? SHOT_WALK_ON_DEG : SHOT_WALK_DEG : runs ? 360 : SHOT_AIM_DEG;      // standing, a burst that runs is never stopped for it
        waitsFor = !aiming || aim == null || standsS >= (on ? SHOT_WALK_WAIT_S : SHOT_AIM_WAIT_S) ? ""
                : on && !possible ? "no shot from here at this speed"
                : Math.abs(aim[0]) > Math.toRadians(near) ? "turning to the hive" : "";
        return !waitsFor.isEmpty();
    }

    /** What the burst waits for, "" when it doesn't. */
    public String waitsFor() { return waitsFor; }
}
