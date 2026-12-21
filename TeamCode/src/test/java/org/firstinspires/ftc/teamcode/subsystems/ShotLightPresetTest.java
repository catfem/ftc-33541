package org.firstinspires.ftc.teamcode.subsystems;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.web.FieldStart;
import org.firstinspires.ftc.teamcode.web.FieldView;
import org.firstinspires.ftc.teamcode.tuning.BurstController;
import org.firstinspires.ftc.teamcode.tuning.ShooterGainStore;

import static org.junit.Assert.*;

public class ShotLightPresetTest {
    private boolean previousPersist;
    private ShotLight light;

    @Before public void startAtSimInit() {
        previousPersist = ShotLight.persist;
        ShotLight.persist = false;
        light = new ShotLight(null);
    }

    @After public void restoreSettings() {
        ShotLight.persist = previousPersist;
    }

    @Test public void eachCellRequiresItsOwnRangeRegardlessOfHeading() {
        for (double[] point : SimShotDatabase.POINTS) {
            light.updatePreset(point[0], point[1], 0, 0, false, null);
            assertTrue(light.isGreen());
            light.updatePreset(point[0], point[1] + 3, 0, 0, false, null);
            assertFalse(light.isGreen());
            light.updatePreset(point[0], point[1], 0, Math.toRadians(15), false, null);
            assertTrue(light.isGreen());
            assertTrue(light.describe().contains("turn"));
        }
        light.nextGuide();
        for (double[] point : SimShotDatabase.POINTS) {
            light.updatePreset(point[0], point[1], 0, Math.PI, false, null);
            assertFalse(light.isGreen());
            light.updatePreset(point[0], point[2], 0, -Math.PI, false, null);
            assertTrue(light.isGreen());
        }
    }

    @Test public void previewWorksBeforeSpinUpAndAfterStopping() {
        boolean persist = ShooterGainStore.persist;
        ShooterGainStore.persist = false;
        FieldView.begin("test");
        try {
            BurstController controller = new BurstController();
            double initial = controller.getShotStartRpm(0);
            assertTrue(initial > 0);
            double aim = controller.getShotStartRpm(4400);
            assertEquals(aim, controller.getShotStartRpm(0), 0);
            light.updatePreset(aim, 16.56, 0, 0, false, null);
            light.publishView(false);
            String json = FieldView.json(-1, 0);
            assertTrue(json.contains("\"color\":\"green\""));
            assertTrue(json.contains("\"enabled\":false"));
            assertTrue(json.contains("\"radius\":31"));
            assertTrue(json.contains("\"hives\":{\"offset\":15.44"));
            assertTrue(json.contains("\"point\":[46.44,-13.5,"));
            assertTrue(json.contains("\"arcs\":[[29,"));
            assertTrue(light.describe().contains("nearest (46.4, -13.5)"));
            assertFalse(json.contains("nearest ("));
            light.updatePreset(aim, 0, 0, 0, false, null);
            light.publishView(false);
            assertTrue(FieldView.json(-1, 0).contains("\"color\":\"red\""));
        } finally {
            ShooterGainStore.persist = persist;
            FieldView.end();
        }
        assertFalse(FieldView.json(-1, 0).contains("\"shot\":"));
    }

    @Test public void computedArcsIncludeSideShotsAndExcludeBlockedDirections() {
        for (double deg : new double[]{-150, -120, -90, -45, 45, 60, 90, 130, 175}) {
            double bearing = Math.toRadians(deg);
            double x = 47.56 - 31 * Math.cos(bearing);
            double y = -31 * Math.sin(bearing);
            light.updatePreset(4400, x, y, bearing, false, null);
            boolean clear = (deg >= -120 && deg <= 60) || deg == 130;
            assertEquals(clear, light.isGreen());
            light.updatePreset(4400, x, y, 0, false, null);
            assertEquals(clear, light.isGreen());
        }
    }

    @Test public void everyPresetHasReachablePointsAndBothAlliancesUseTheSameRelativeAngles() {
        ShotLight blue = new ShotLight(null);
        blue.toggleAlliance();
        for (int cell = 0; cell < 2; cell++) {
            double sign = cell == 0 ? 1 : -1;
            for (int i = 0; i < SimShotDatabase.POINTS.length; i++) {
                double rpm = SimShotDatabase.POINTS[i][0];
                double[][] rows = SimShotDatabase.ARCS[2 * i + cell];
                assertTrue(rows.length > 0);
                for (double[] row : rows) {
                    assertTrue(row.length >= 3 && row.length % 2 == 1);
                    for (int j = 1; j < row.length; j += 2) {
                        assertTrue(row[j] < row[j + 1]);
                        double angle = Math.toRadians((row[j] + row[j + 1]) / 2);
                        double x = sign * (15.44 + row[0] * Math.cos(angle));
                        double y = -13.5 + sign * row[0] * Math.sin(angle);
                        light.updatePreset(rpm, x, y, 0, true, null);
                        blue.updatePreset(rpm, -x, -y, 0, true, null);
                        assertTrue(light.isGreen());
                        assertTrue(blue.isGreen());
                    }
                }
            }
            light.nextGuide();
            blue.nextGuide();
        }
    }

    @Test public void nearestPointWrapsAcrossTheSeamAndFacesTheCell() {
        double[][] arcs = {{30, -179, -140, 20, 60}};
        ShotZone zone = new ShotZone(-35, 0.1, 0, 0, 0, 0, 30, 2, 0, 0, true, arcs);
        assertFalse(zone.inZone);
        assertEquals(30 * Math.cos(Math.toRadians(-179)), zone.pointX, 1e-8);
        assertEquals(30 * Math.sin(Math.toRadians(-179)), zone.pointY, 1e-8);
        assertEquals(Math.toRadians(1), zone.pointHeading, 1e-8);
    }

    @Test public void markedArcUsesTheActualCellAndTheMarkedRadiusAndBearing() {
        // Red start-side cell at (15.44,-13.5). Mark 30 inches away at 30 degrees.
        light.markField(15.44 + 30 * Math.cos(Math.PI / 6), 1.5, 0);
        assertTrue(light.fit(true));
        for (double deg : new double[]{-16, -15, 30, 75, 76}) {
            double a = Math.toRadians(deg);
            light.updateFieldMark(15.44 + 30 * Math.cos(a), -13.5 + 30 * Math.sin(a), 0);
            assertEquals(deg >= -15 && deg <= 75, light.isGreen());
        }
        light.updateFieldMark(15.44 + 33, -13.5, Math.PI);
        assertFalse(light.isGreen());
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
