package org.firstinspires.ftc.teamcode.subsystems;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

/** Which drive powers are sent to the hub. */
public class DrivetrainTest {

    @Test public void smallChangesAreNotSent() {
        assertTrue(Drivetrain.isNews(0, Double.NaN));
        assertFalse(Drivetrain.isNews(0.5, 0.5));
        assertFalse(Drivetrain.isNews(0.505, 0.5));
        assertTrue(Drivetrain.isNews(0.511, 0.5));
    }

    @Test public void stopStartFullPowerAndReversalAlwaysAre() {
        assertTrue(Drivetrain.isNews(0, 0.004));
        assertTrue(Drivetrain.isNews(0.004, 0));
        assertTrue(Drivetrain.isNews(1, 0.995));
        assertTrue(Drivetrain.isNews(-1, -0.995));
        assertTrue(Drivetrain.isNews(-0.003, 0.003));
    }

    @Test public void aStartingWheelGetsNoMoreThanItCanUse() {
        assertEquals(8 / 11.0, Drivetrain.startCap(1, 0, 11), 1e-9);
        assertEquals(-8 / 11.0, Drivetrain.startCap(-1, 0, 11), 1e-9);
        assertEquals(0.5, Drivetrain.startCap(0.5, 0, 12), 1e-9);              // less than that is not changed
        assertEquals(1, Drivetrain.startCap(1, 0.1, 12), 0);                   // all of it 0.1 s later
        assertEquals(1, Drivetrain.startCap(1, Double.NaN, 12), 0);
    }
}
