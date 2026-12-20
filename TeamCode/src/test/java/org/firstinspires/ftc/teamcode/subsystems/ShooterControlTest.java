package org.firstinspires.ftc.teamcode.subsystems;

import org.junit.Test;

import static org.junit.Assert.*;

public class ShooterControlTest {
    private final ShooterControl shooter = new ShooterControl();

    @Test public void directDriveConversionMatchesEncoderCounts() {
        assertEquals(1400, ShooterControl.toTicksPerSecond(3000), 1e-6);
        assertEquals(6000, ShooterControl.toRpm(2800), 1e-6);
        assertEquals(-3000, ShooterControl.toRpm(-1400), 1e-6);
    }

    @Test public void requiresContinuousTimeWithinFivePercent() {
        shooter.toggle();
        shooter.sample(2850, 0);
        shooter.sample(3150, 100);
        shooter.sample(3000, 199);
        assertFalse(shooter.isReady());
        shooter.sample(3000, 200);
        assertTrue(shooter.isReady());
        shooter.sample(2849, 201);
        assertFalse(shooter.isReady());
        shooter.sample(3000, 202);
        shooter.sample(3000, 302);
        assertFalse(shooter.isReady());
        shooter.sample(3000, 402);
        assertTrue(shooter.isReady());
        shooter.sample(3151, 403);
        assertFalse(shooter.isReady());
    }

    @Test public void droppedSamplesAndInvalidVelocityClearReadiness() {
        spinUp();
        shooter.sample(3000, 301);
        assertFalse(shooter.isReady());
        shooter.sample(3000, 401);
        shooter.sample(3000, 501);
        assertTrue(shooter.isReady());
        shooter.sample(Double.NaN, 502);
        assertFalse(shooter.isReady());
    }

    @Test public void targetChangesResetTheTimerEvenInsideOverlappingBands() {
        shooter.toggle();
        shooter.sample(3120, 0);
        shooter.sample(3120, 100);
        shooter.sample(3120, 200);
        assertTrue(shooter.isReady());
        shooter.adjustTarget(1);
        shooter.sample(3120, 201);
        assertEquals(3250, shooter.targetRpm(), 0);
        assertFalse(shooter.isReady());
    }

    @Test public void zeroTargetDisablesAndRaisingItDoesNotRestart() {
        spinUp();
        shooter.adjustTarget(-100);
        assertEquals(0, shooter.targetRpm(), 0);
        assertFalse(shooter.isEnabled());
        shooter.toggle();
        shooter.sample(0, 300);
        shooter.sample(0, 400);
        shooter.sample(0, 500);
        assertFalse(shooter.isReady());
        shooter.adjustTarget(100);
        assertEquals(6000, shooter.targetRpm(), 0);
        assertFalse(shooter.isEnabled());
    }

    @Test public void stopClearsToggleAndReadinessWhileFlywheelCoasts() {
        spinUp();
        shooter.stop();
        shooter.sample(3000, 210);
        assertFalse(shooter.isEnabled());
        assertFalse(shooter.isReady());
        shooter.toggle();
        shooter.sample(3000, 220);
        assertTrue(shooter.isEnabled());
        assertFalse(shooter.isReady());
        shooter.toggle();
        assertFalse(shooter.isEnabled());
    }

    @Test public void heldForwardFeedCutsOutOnSpeedDropAndStop() {
        assertEquals(0, Feeder.requestedPower(true, false, shooter.isReady()), 0);
        spinUp();
        assertEquals(1, Feeder.requestedPower(true, false, shooter.isReady()), 0);
        shooter.sample(2500, 220);
        assertEquals(0, Feeder.requestedPower(true, false, shooter.isReady()), 0);
        shooter.stop();
        assertEquals(0, Feeder.requestedPower(true, false, shooter.isReady()), 0);
    }

    @Test public void reverseWorksWithoutReadinessAndConflictingTriggersCancel() {
        for (boolean ready : new boolean[]{true, false}) {
            assertEquals(-1, Feeder.requestedPower(false, true, ready), 0);
            assertEquals(0, Feeder.requestedPower(true, true, ready), 0);
            assertEquals(0, Feeder.requestedPower(false, false, ready), 0);
        }
    }

    private void spinUp() {
        shooter.toggle();
        shooter.sample(3000, 0);
        shooter.sample(3000, 100);
        shooter.sample(3000, 200);
        assertTrue(shooter.isReady());
    }
}
