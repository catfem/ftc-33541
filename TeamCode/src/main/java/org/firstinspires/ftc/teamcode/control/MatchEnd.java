package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * THE END OF THE MATCH IS FELT (team, 26 Dec 2026: "implement rumble near the end of the match"). Both gamepads, once each:
 *
 *   END_LAST_ROUND_S left   two long rumbles: one more round (find 4 balls, bring them back, shoot) and parking just fit
 *   END_PARK_S left         left, right, left, right ... quickly: shoot what is in, then park
 *
 * Nothing else feels like these two, and nothing else rumbles over them (isSpeaking). The robot doesn't know the field's clock: it counts
 * from START, so START pressed late = these come late by as much.
 */
public class MatchEnd {

    private static final int LONG_MS = 700, PAUSE_MS = 250, QUICK_MS = 150, QUICK = 8;

    private int said = 0;
    private double left = Double.POSITIVE_INFINITY, now = 0, speaksUntil = -1;

    /** Once per loop. @param t  seconds since START */
    public void update(double t, Gamepad... pads) {
        now = t;
        left = MATCH_TELEOP_S - t;
        if (said < 1 && left <= END_LAST_ROUND_S) {
            said = 1;
            if (left > END_PARK_S) say(new Gamepad.RumbleEffect.Builder().addStep(1, 1, LONG_MS).addStep(0, 0, PAUSE_MS).addStep(1, 1, LONG_MS), 2 * LONG_MS + PAUSE_MS, pads);
        }
        if (said < 2 && left <= END_PARK_S) {
            said = 2;
            Gamepad.RumbleEffect.Builder quick = new Gamepad.RumbleEffect.Builder();
            for (int i = 0; i < QUICK; i++) quick.addStep(1 - i % 2, i % 2, QUICK_MS);
            say(quick, QUICK * QUICK_MS, pads);
        }
    }

    private void say(Gamepad.RumbleEffect.Builder effect, int ms, Gamepad[] pads) {
        for (Gamepad g : pads) g.runRumbleEffect(effect.build());
        speaksUntil = now + ms / 1000.0;
    }

    /** It rumbles now: anything else would cut it short. */
    public boolean isSpeaking() { return now < speaksUntil; }

    /** For the Driver Station, "" = not near the end (or practice, long after it). */
    public String describe() {
        if (said == 0 || left < -5) return "";
        if (left <= 0) return "THE 2 MINUTES ARE OVER";
        return (left > END_PARK_S ? "LAST ROUND: " : "SHOOT AND PARK: ") + (int) Math.ceil(left) + " s left";
    }
}
