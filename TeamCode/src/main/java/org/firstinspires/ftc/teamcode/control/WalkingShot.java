package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * SHOOTING WHILE DRIVING (team, 23 Dec 2026: "Allow walking-shot"). A burst wanted (right trigger, or the left one with the shooter on) while the left stick
 * drives: the robot turns to the hive by itself (ShotLight.aim, ahead of the pollen's drift), and the supply starts once it is
 * aimed and the shot can go in from there at this speed. The left stick stays the driver's, but until the last pollen is out it
 * drives at most SHOT_WALK_MAX_IPS (share).
 *
 *  - Standing: nothing changes. No turning by itself, no waiting.
 *  - The right stick takes the turning back until the trigger is let go; then the burst doesn't wait either.
 *  - The left stick let go: it stays aimed, and waits SHOT_WALK_WAIT_S more at most (a wrong position must not stop the burst).
 *
 * No hardware in here: the PC tests run it.
 */
public class WalkingShot {

    /** So much of the stick only keeps the wheels turning (25 Dec 2026 logs: 0.7 of the stick, 11.3 V: 52-56 in/s). */
    private static final double FRICTION = 0.1;

    private boolean on = false, byHand = false;
    private double standsS = 0;
    private String waitsFor = "";

    /**
     * Once per loop, before the drive.
     * @param burst   a burst is wanted, and the speed follows the distance
     * @param drives  the left stick is used    @param turns  the right stick is used    @param speed  the robot's (in/s)
     */
    public void update(double dt, boolean burst, boolean drives, boolean turns, double speed) {
        if (!burst) {
            on = byHand = false;
            return;
        }
        if (turns) byHand = true;
        standsS = drives ? 0 : standsS + dt;
        on = !byHand && (on || drives && speed > SHOT_LEAD_FROM_IPS);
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

    /** The robot turns to the hive by itself now. */
    public boolean isOn() { return on; }

    /**
     * The next pollen must wait. Once per loop.
     * @param runs      the burst runs already: a little further off is good enough
     * @param aim       ShotLight.aim, null: no position (then it can't wait for anything)
     * @param possible  a shot from here, at this speed, can go in
     */
    public boolean waits(boolean runs, double[] aim, boolean possible) {
        waitsFor = !on || aim == null || standsS >= SHOT_WALK_WAIT_S ? ""
                : !possible ? "no shot from here at this speed"
                : Math.abs(aim[0]) > Math.toRadians(runs ? SHOT_WALK_ON_DEG : SHOT_WALK_DEG) ? "turning to the hive" : "";
        return !waitsFor.isEmpty();
    }

    /** What the burst waits for, "" when it doesn't. */
    public String waitsFor() { return waitsFor; }
}
