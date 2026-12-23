package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * The short intake push in a burst (team, 23 Dec 2026): the last pollen sits between the intake and the supply, where
 * neither moves it on, and sometimes stayed there (log of 14:03: only 3 shot in 6 of 14 bursts of 4).
 *
 *  - The intake runs along with the supply for the burst's first INTAKE_PUSH_S of supply running, at INTAKE_PUSH_POWER.
 *    That closes the gap while the pollen before it move on, mostly before the first shot: the flywheel needs the battery
 *    after it.
 *  - Never while the supply holds a pollen back: the push would shove the line into the flywheel before its aim.
 *  - Again, at full power, when the supply then runs INTAKE_PUSH_AGAIN_S without a hit: the last one still hangs. Only
 *    once a pollen is out, so that this doesn't bring in a 5th ball (G407).
 *
 * Plain Java: the simulators run it too.
 */
public class IntakePush {

    private double ran, sinceHit, last;                  // s of supply running: in this burst, since the last hit
    private boolean running;
    private int hits;

    /** No burst: the next one starts from zero. */
    public void reset() {
        ran = sinceHit = 0;
        running = false;
        hits = 0;
    }

    /** Every loop of a burst. now: s; supplyRuns: from now on; hits: pollen shot so far. Returns the intake's power. */
    public double update(double now, boolean supplyRuns, int hits) {
        if (running) {
            ran += now - last;
            sinceHit += now - last;
        }
        last = now;
        running = supplyRuns;
        if (hits != this.hits) {
            this.hits = hits;
            sinceHit = 0;
        }
        if (!supplyRuns || INTAKE_PUSH_S <= 0) return 0;
        if (hits > 0 && hits < MAX_BALLS && sinceHit >= INTAKE_PUSH_AGAIN_S) return INTAKE_POWER;
        return ran < INTAKE_PUSH_S ? INTAKE_PUSH_POWER : 0;
    }
}
