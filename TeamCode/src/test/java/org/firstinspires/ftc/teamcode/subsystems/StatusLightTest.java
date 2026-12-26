package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.subsystems.StatusLight.Sign;
import org.junit.Test;

import java.lang.reflect.Field;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.*;

public class StatusLightTest {

    /** Shooter off, nothing wrong. */
    private static Sign loading(Sign shot, int balls) { return StatusLight.choose(shot, balls, false, false, false, false, false); }

    private static Sign shooting(Sign shot, int balls, boolean atSpeed) { return StatusLight.choose(shot, balls, false, true, atSpeed, false, false); }

    @Test public void purpleMeansFourBalls() {
        for (int n = 0; n < 4; n++) for (Sign shot : new Sign[]{Sign.SHOOT, Sign.NO_SHOT, Sign.UNKNOWN}) assertEquals(shot, loading(shot, n));
        assertEquals(Sign.FULL, loading(Sign.NO_SHOT, 4));
        assertEquals(Sign.FULL, loading(Sign.UNKNOWN, 4));
        assertEquals(Sign.FULL_SHOOT, loading(Sign.SHOOT, 4));
    }

    /** Team, 24 Dec 2026: green only when the camera and the math agree. */
    @Test public void onlyTheMathIsYellow() {
        assertEquals("yellow", Sign.MATH_ONLY.color);
        assertEquals(Sign.MATH_ONLY, loading(Sign.MATH_ONLY, 3));
        assertEquals(Sign.FULL_MATH_ONLY, loading(Sign.MATH_ONLY, 4));
        assertEquals(Sign.SPEEDING_UP, shooting(Sign.MATH_ONLY, 4, false));
        assertEquals(Sign.MATH_ONLY, shooting(Sign.MATH_ONLY, 4, true));
        for (Sign s : Sign.values()) assertEquals(s.name(), s == Sign.SHOOT || s == Sign.FULL_SHOOT, "green".equals(s.color) || "green".equals(s.second));
    }

    @Test public void withTheShooterOnGreenMeansShootNow() {
        assertEquals(Sign.SPEEDING_UP, shooting(Sign.SHOOT, 4, false));
        assertEquals(Sign.SHOOT, shooting(Sign.SHOOT, 4, true));
        assertEquals("first drive there", Sign.NO_SHOT, shooting(Sign.NO_SHOT, 4, false));
        assertEquals(Sign.SPEEDING_UP, shooting(Sign.UNKNOWN, 0, false));
        assertEquals(Sign.UNKNOWN, shooting(Sign.UNKNOWN, 0, true));
    }

    @Test public void theMostImportantFirst() {
        assertEquals(Sign.SPIT_OUT, StatusLight.choose(Sign.SHOOT, 4, true, true, true, true, true));
        assertEquals(Sign.STUCK, StatusLight.choose(Sign.SHOOT, 4, false, true, true, true, true));
        assertEquals(Sign.STUCK, StatusLight.choose(Sign.SHOOT, 3, false, false, false, true, false));
        assertEquals("full: the supply stands against the gate", Sign.FULL, StatusLight.choose(Sign.NO_SHOT, 4, false, false, false, true, false));
        assertEquals(Sign.COUNTED, StatusLight.choose(Sign.SHOOT, 4, false, false, false, false, true));
        assertEquals(Sign.OFF, StatusLight.choose(Sign.OFF, 5, true, true, true, true, true));
    }

    /** Team, 24 Dec 2026: red and orange in turn when the battery is empty, also with 4 of 4 inside. */
    @Test public void anEmptyBatteryFlashesRedAndOrange() {
        for (int n = 0; n <= 4; n++) {
            assertEquals(Sign.LOW_BATTERY, loading(Sign.LOW_BATTERY, n));
            assertEquals(Sign.LOW_BATTERY, shooting(Sign.LOW_BATTERY, n, false));
            assertEquals(Sign.LOW_BATTERY, shooting(Sign.LOW_BATTERY, n, true));
        }
        assertEquals(LIGHT_RED, StatusLight.position(Sign.LOW_BATTERY, 0), 0);
        assertEquals(LIGHT_ORANGE, StatusLight.position(Sign.LOW_BATTERY, LIGHT_BLINK_S * 1.5), 0);
        assertEquals("the opponent's nectar first", Sign.SPIT_OUT, StatusLight.choose(Sign.LOW_BATTERY, 4, true, false, false, false, false));
        assertEquals(Sign.STUCK, StatusLight.choose(Sign.LOW_BATTERY, 2, false, false, false, true, false));
    }

    /** START half a second after INIT comes before the robot is ready for it (34 of 41 TeleOps, 24 to 26 Dec 2026): what it has to do before START, it does once. */
    @Test public void aQuickStartDoesTheWorkOnce() throws Exception {
        LinearOpMode opMode = new LinearOpMode() { @Override public void runOpMode() { } };
        Field started = LinearOpMode.class.getSuperclass().getSuperclass().getDeclaredField("isStarted");
        started.setAccessible(true);
        StatusLight light = new StatusLight(null);           // no light configured
        int[] times = {0};
        started.setBoolean(opMode, true);
        long ns = System.nanoTime();
        light.breatheUntilStart(opMode, () -> times[0]++);
        assertEquals(1, times[0]);
        assertTrue("without waiting", System.nanoTime() - ns < 15_000_000);

        times[0] = 0;
        started.setBoolean(opMode, false);
        light.breatheUntilStart(opMode, () -> {
            try {
                if (++times[0] == 4) started.setBoolean(opMode, true);
            } catch (IllegalAccessException e) {
                throw new AssertionError(e);
            }
        });
        assertEquals("again and again until START, not after it", 4, times[0]);
    }

    @Test public void everySignLooksDifferent() {
        Sign[] all = Sign.values();
        for (Sign a : all) for (Sign b : all) if (a != b)
            assertTrue(a + " " + b, StatusLight.position(a, 0) != StatusLight.position(b, 0)
                    || StatusLight.position(a, LIGHT_BLINK_S * 1.5) != StatusLight.position(b, LIGHT_BLINK_S * 1.5));
        assertEquals(LIGHT_VIOLET, StatusLight.position(Sign.FULL_SHOOT, 0), 0);
        assertEquals(LIGHT_GREEN, StatusLight.position(Sign.FULL_SHOOT, LIGHT_BLINK_S * 1.5), 0);
        assertEquals(LIGHT_VIOLET, StatusLight.position(Sign.FULL_SHOOT, LIGHT_BLINK_S * 2.5), 0);
        assertTrue("at most 5 flashes a second", 1 / (2 * LIGHT_BLINK_S) <= 5);
    }
}
