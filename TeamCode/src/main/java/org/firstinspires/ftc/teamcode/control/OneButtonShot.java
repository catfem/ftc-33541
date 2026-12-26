package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.RobotConstants.SHOT_EMPTY_S;
import static org.firstinspires.ftc.teamcode.RobotConstants.SHOT_NOTHING_S;

/**
 * THE SHOOTER ON ONE BUTTON (team, 26 Dec 2026: "RT to one-buttoned shooter, and allow to shot 1-4 ball"). Held, it turns the shooter on if
 * it is off (the A speed), asks for a burst, and turns the shooter off when everything that was in is out: 1, 2, 3 or 4 balls. Let go earlier,
 * it stops there. Either way the shooter is off afterwards and the next press starts fresh.
 *
 * "Everything is out": the burst counted 4, or the supply ran SHOT_EMPTY_S without another ball. The time the supply stands and
 * waits for the flywheel doesn't count. It goes by the flywheel's drops, not by the color sensor, which miscounts now and then.
 */
public class OneButtonShot {

    private boolean active = false, used = false, ending = false, turnsOn = false, turnsOff = false, byItself = false;
    private int shot = 0, burstsBefore = 0;
    private double ran = 0, last = Double.NaN;
    private String ended = "";

    /**
     * Once per loop, before the feed.
     * @param now        s
     * @param held       the button
     * @param shooterOn  the shooter is on now
     * @param supplyRan  in the last loop the supply was feeding
     * @param out        balls that have left in the running burst (0 = none runs)
     * @param burstsDone bursts finished in this run
     * @return a burst is wanted now
     */
    public boolean update(double now, boolean held, boolean shooterOn, boolean supplyRan, int out, int burstsDone) {
        double dt = Double.isNaN(last) ? 0 : Math.min(0.1, now - last);
        last = now;
        turnsOff = ending;                                   // one loop after the burst: it is counted only while the shooter is on
        ending = turnsOn = byItself = false;
        if (!held) used = false;
        if (active) {
            if (out != shot) {
                shot = out;
                ran = 0;
            } else if (supplyRan) ran += dt;
            if (!shooterOn) stop("switched off", false);     // B
            else if (burstsDone != burstsBefore) stop("4 balls out", true);
            else if (!held) stop("let go after " + shot, true);
            else if (ran >= (shot == 0 || shot >= 4 ? SHOT_NOTHING_S : SHOT_EMPTY_S)) stop(shot == 0 ? "NO BALL CAME" : shot + " out, empty", true);
            byItself = !active && held && shooterOn;
        } else if (held && !used && !turnsOff) {
            active = used = true;
            turnsOn = !shooterOn;
            shot = 0;
            ran = 0;
            burstsBefore = burstsDone;
        }
        return active;
    }

    private void stop(String why, boolean shooterToo) {
        active = false;
        ending = shooterToo;
        ended = why;
    }

    /** Held like this it asks for a burst, or will in this loop: the robot can aim from the very first moment. */
    public boolean wants(boolean held) { return active || held && !used && !ending && !turnsOff; }

    /** From the press until the shooter is off again. */
    public boolean isBusy() { return active || ending || turnsOff; }
    /** This loop: the shooter has to go on (A speed) / off. */
    public boolean turnsOn() { return turnsOn; }
    public boolean turnsOff() { return turnsOff; }
    /** This loop: it is over while the button is still held, so the driver can let go. */
    public boolean isOverByItself() { return byItself; }
    /** How the last one ended, for the driver ("" = none yet). */
    public String getEnded() { return ended; }
}
