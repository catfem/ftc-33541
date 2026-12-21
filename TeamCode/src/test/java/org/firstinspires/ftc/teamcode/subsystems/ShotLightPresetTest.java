package org.firstinspires.ftc.teamcode.subsystems;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.*;

public class ShotLightPresetTest {
    private boolean previousPersist;
    private ShotLight light;

    @Before public void startAtSimInit() {
        previousPersist = ShotLight.persist;
        ShotLight.persist = false;
        light = new ShotLight(null);
        light.nextGuide();
    }

    @After public void restoreSettings() {
        ShotLight.persist = previousPersist;
    }

    @Test public void eachCellRequiresItsOwnPointAndHeading() {
        for (double[] point : SimShotDatabase.POINTS) {
            light.updatePreset(point[0], point[1], 0, 0);
            assertTrue(light.isGreen());
            light.updatePreset(point[0], point[1], 3, 0);
            assertFalse(light.isGreen());
            light.updatePreset(point[0], point[1], 0, Math.toRadians(15));
            assertFalse(light.isGreen());
        }
        light.nextGuide();
        for (double[] point : SimShotDatabase.POINTS) {
            light.updatePreset(point[0], point[1], 0, Math.PI);
            assertFalse(light.isGreen());
            light.updatePreset(point[0], point[2], 0, -Math.PI);
            assertTrue(light.isGreen());
        }
    }

    @Test public void nearestRpmIsUsedAndUnknownRpmClearsGreen() {
        double[] first = SimShotDatabase.POINTS[0];
        light.updatePreset(first[0] + 49, first[1], 0, 0);
        assertTrue(light.isGreen());
        light.updatePreset(first[0] - 51, first[1], 0, 0);
        assertFalse(light.isGreen());
        assertTrue(light.describe().contains("YELLOW"));
        light.updatePreset(Double.NaN, first[1], 0, 0);
        assertTrue(light.describe().contains("select A or Y"));
    }
}
