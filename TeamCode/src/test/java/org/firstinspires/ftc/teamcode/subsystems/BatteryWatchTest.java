package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.subsystems.StatusLight.Sign;
import org.junit.Test;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.*;

public class BatteryWatchTest {

    private final BatteryWatch watch = new BatteryWatch();
    private double t = 100;

    /** A loop every 20 ms, a reading every 0.25 s, like the robot. */
    private void run(double seconds, double amps, double volts) {
        for (int i = 1; i <= Math.round(seconds / 0.02); i++) {
            t += 0.02;
            watch.load(t, amps);
            if (i % 12 == 0) watch.reading(t, volts);
        }
    }

    /** The run of 25 Dec 2026, 12:30: 12.5 V at rest at first, 12.0 V at the end. The light said nothing. */
    @Test public void tellsBeforeTheBatteryIsEmpty() {
        run(3, 0, 12.5);
        assertFalse(watch.isLow());
        run(3, 0, 12.1);
        assertTrue(watch.isLow());
        assertEquals(12.1, watch.getRest(), 1e-9);
    }

    @Test public void aFullBatteryMaySagWhileMotorsRun() {
        run(3, 0, 13.2);
        for (int i = 0; i < 20; i++) {
            run(5, 30, 9.8);
            run(0.6, 0, 12.0);                                   // it comes back slowly after that
            assertFalse(watch.isLow());
        }
        run(3, 0, 12.9);
        assertFalse(watch.isLow());
    }

    @Test public void itStaysLowWhileTheRobotDrivesAndDoesNotFlicker() {
        run(3, 0, 12.1);
        run(30, 20, 11);
        assertTrue(watch.isLow());
        run(3, 0, BATTERY_LOW_V + BATTERY_LOW_BACK_V / 2);
        assertTrue("a little better after a rest", watch.isLow());
        run(3, 0, 13);
        assertFalse("another battery", watch.isLow());
    }

    @Test public void oneOddReadingDoesNotCount() {
        run(3, 0, 12.6);
        for (int i = 0; i < 9; i++) {
            t += 0.25;
            watch.load(t, 0);
            watch.reading(t, i % 3 == 0 ? 11.5 : 12.6);
        }
        assertFalse(watch.isLow());
    }

    /** One second in four; the driver still sees if a burst scores and if it is full. */
    @Test public void theLightFlashesNowAndThenAndKeepsItsColorsInBetween() {
        int flashing = 0, n = 0;
        for (double s = 0; s < 40; s += 0.01, n++) {
            Sign shown = StatusLight.withBattery(Sign.FULL_SHOOT, true, s);
            if (shown == Sign.LOW_BATTERY) flashing++; else assertEquals(Sign.FULL_SHOOT, shown);
            assertEquals("a good battery", Sign.FULL_SHOOT, StatusLight.withBattery(Sign.FULL_SHOOT, false, s));
            for (Sign first : new Sign[]{Sign.SPIT_OUT, Sign.STUCK, Sign.COUNTED, Sign.OFF}) assertEquals(first, StatusLight.withBattery(first, true, s));
        }
        assertEquals(LIGHT_BATTERY_S / LIGHT_BATTERY_EVERY_S, flashing / (double) n, 0.01);
        assertEquals("it starts with red", LIGHT_RED, StatusLight.position(Sign.LOW_BATTERY, LIGHT_BATTERY_EVERY_S * 7 + 0.01), 0);
        assertEquals(LIGHT_ORANGE, StatusLight.position(Sign.LOW_BATTERY, LIGHT_BATTERY_EVERY_S * 7 + LIGHT_BLINK_S + 0.01), 0);
    }
}
