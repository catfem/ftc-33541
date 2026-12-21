package org.firstinspires.ftc.teamcode.subsystems;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.web.FieldStart;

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

    @Test public void eachCellRequiresItsOwnRangeAndHeading() {
        for (double[] point : SimShotDatabase.POINTS) {
            light.updatePreset(point[0], point[1], 0, 0, false, null);
            assertTrue(light.isGreen());
            light.updatePreset(point[0], point[1] + 3, 0, 0, false, null);
            assertFalse(light.isGreen());
            light.updatePreset(point[0], point[1], 0, Math.toRadians(15), false, null);
            assertFalse(light.isGreen());
        }
        light.nextGuide();
        for (double[] point : SimShotDatabase.POINTS) {
            light.updatePreset(point[0], point[1], 0, Math.PI, false, null);
            assertFalse(light.isGreen());
            light.updatePreset(point[0], point[2], 0, -Math.PI, false, null);
            assertTrue(light.isGreen());
        }
    }

    @Test public void sidewaysMovementWorksWhenAimedInsideTheArc() {
        for (double deg : new double[]{-24, 24, 26}) {
            double bearing = Math.toRadians(deg);
            double x = 47.56 - 31 * Math.cos(bearing);
            double y = -31 * Math.sin(bearing);
            light.updatePreset(4400, x, y, bearing, false, null);
            assertEquals(Math.abs(deg) < 25, light.isGreen());
            light.updatePreset(4400, x, y, 0, false, null);
            assertFalse(light.isGreen());
        }
    }

    @Test public void nearestRpmIsUsedAndUnknownRpmClearsGreen() {
        double[] first = SimShotDatabase.POINTS[0];
        light.updatePreset(first[0] + 49, first[1], 0, 0, false, null);
        assertTrue(light.isGreen());
        light.updatePreset(first[0] - 51, first[1], 0, 0, false, null);
        assertFalse(light.isGreen());
        assertTrue(light.describe().contains("YELLOW"));
        light.updatePreset(Double.NaN, first[1], 0, 0, false, null);
        assertTrue(light.describe().contains("select A or Y"));
    }

    @Test public void webStartRotatesAndTranslatesTheRobotToTheFixedRedPoint() {
        FieldStart start = FieldStart.parse("40,-20,90");
        // At 4400 rpm, red starts at (63,-13.5) facing -X and travels 16.56 inches.
        light.updatePreset(4400, 6.5, -6.44, Math.PI / 2, false, start);
        assertTrue(light.isGreen());
        assertTrue(light.describe().contains("web INIT"));
        light.updatePreset(4400, 16.56, 0, 0, false, start);
        assertFalse(light.isGreen());
    }

    @Test public void limelightWinsOverWebPlacementAndBlueMirrorsBothCellPoses() {
        FieldStart start = FieldStart.parse("40,-20,90");
        light.updatePreset(4400, 46.44, -13.5, Math.PI, true, start);
        assertTrue(light.isGreen());
        assertTrue(light.describe().contains("Limelight"));
        light.toggleAlliance();
        light.updatePreset(4400, 46.44, -13.5, Math.PI, true, start);
        assertFalse(light.isGreen());
        light.updatePreset(4400, -46.44, 13.5, 0, true, null);
        assertTrue(light.isGreen());
        light.nextGuide();
        light.updatePreset(4400, 46.44, 13.5, -Math.PI, true, null);
        assertTrue(light.isGreen());
    }

    @Test public void centreIsAPlacementAndClearingRestoresTheSimFrame() {
        FieldStart centre = FieldStart.parse("0,0,0");
        light.updatePreset(4400, 46.44, -13.5, Math.PI, false, centre);
        assertTrue(light.isGreen());
        light.updatePreset(4400, 46.44, -13.5, Math.PI, false, FieldStart.parse("clear"));
        assertFalse(light.isGreen());
        assertNull(FieldStart.parse("-73,1,90"));
        assertNull(FieldStart.parse("0,10,NaN"));
    }
}
