package org.firstinspires.ftc.teamcode.control;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.*;

/** The end of the match is felt twice, on both gamepads (team, 26 Dec 2026). */
public class MatchEndTest {

    /** Keeps what it was asked to do. */
    private static final class Pad extends Gamepad {
        final List<RumbleEffect> felt = new ArrayList<>();
        @Override public void runRumbleEffect(RumbleEffect effect) { felt.add(effect); }
    }

    private static int ms(Gamepad.RumbleEffect e) {
        int sum = 0;
        for (Gamepad.RumbleEffect.Step s : e.steps) sum += s.duration;
        return sum;
    }

    @Test public void onceEachOnBoth() {
        MatchEnd end = new MatchEnd();
        Pad one = new Pad(), two = new Pad();
        double first = Double.NaN, second = Double.NaN, quiet = 0;
        for (double t = 0; t < 300; t += 0.01) {
            int before = one.felt.size();
            end.update(t, one, two);
            if (one.felt.size() > before) {
                if (Double.isNaN(first)) first = t; else second = t;
                assertTrue(end.isSpeaking());
                quiet = t + ms(one.felt.get(before)) / 1000.0;
            }
            if (t < quiet - 0.02) assertTrue("t " + t, end.isSpeaking());
            if (t > quiet + 0.02) assertFalse("others may rumble again", end.isSpeaking());
        }
        assertEquals(2, one.felt.size());
        assertEquals(2, two.felt.size());
        assertEquals(MATCH_TELEOP_S - END_LAST_ROUND_S, first, 0.02);
        assertEquals(MATCH_TELEOP_S - END_PARK_S, second, 0.02);
        assertTrue("they don't feel alike", one.felt.get(0).steps.size() == 3 && one.felt.get(1).steps.size() == 8);
        assertTrue("and both are longer than any other of ours (0.7 s)", ms(one.felt.get(0)) > 1000 && ms(one.felt.get(1)) > 1000);
    }

    @Test public void itSaysHowLong() {
        MatchEnd end = new MatchEnd();
        end.update(60, new Pad());
        assertEquals("", end.describe());
        end.update(95.5, new Pad());
        assertEquals("LAST ROUND: 25 s left", end.describe());
        end.update(112, new Pad());
        assertEquals("SHOOT AND PARK: 8 s left", end.describe());
        end.update(121, new Pad());
        assertEquals("THE 2 MINUTES ARE OVER", end.describe());
        end.update(130, new Pad());
        assertEquals("practice goes on", "", end.describe());
    }
}
