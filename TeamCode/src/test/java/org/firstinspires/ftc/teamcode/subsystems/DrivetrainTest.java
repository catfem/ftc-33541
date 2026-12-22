package org.firstinspires.ftc.teamcode.subsystems;

import org.junit.Test;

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
}
