package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * SHOOTING WHILE DRIVING (team, 23 Dec 2026: "Allow walking-shot"). The right trigger held with the shooter on while the left stick
 * drives: the robot turns to the hive by itself (ShotLight.aim, ahead of the pollen's drift), and the supply starts once it is
 * aimed and the shot can go in from there at this speed. The left stick stays the driver's, nothing slows it down.
 *
 *  - Standing: nothing changes. No turning by itself, no waiting.
 *  - The right stick takes the turning back until the trigger is let go; then the burst doesn't wait either.
 *  - The left stick let go: it stays aimed, and waits SHOT_WALK_WAIT_S more at most (a wrong position must not stop the burst).
 *
 * No hardware in here: the PC tests run it.
 */
public class WalkingShot {

    private boolean on = false, byHand = false;
    private double standsS = 0;
    private String waitsFor = "";

    /**
     * Once per loop, before the drive.
     * @param burst   right trigger held, shooter on, and the speed follows the distance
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
