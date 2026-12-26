package org.firstinspires.ftc.teamcode.subsystems;

import org.junit.Test;
import org.firstinspires.ftc.teamcode.web.FieldStart;
import org.firstinspires.ftc.teamcode.web.FieldView;
import org.firstinspires.ftc.teamcode.tuning.BurstController;
import org.firstinspires.ftc.teamcode.tuning.ShooterGainStore;

import static org.junit.Assert.*;

public class ShotLightPresetTest {
    private final ShotLight light = new ShotLight();

    private static final double INIT_X = 72 - 7.95;       // back against the wall
    /** At 4150 rpm: how far the best straight-on spot is from the opening, from INIT, and from the pivot. */
    private static final double BEST = straight(4150), FORWARD = INIT_X - 15.76 - BEST, SPOT_X = 15.76 + BEST;

    private static double straight(double rpm) {
        for (int i = 0; i < SimShotDatabase.RPM.length; i++) if (SimShotDatabase.RPM[i] == rpm) return straight(i, 0);
        throw new AssertionError("no preset at " + rpm);
    }

    /** Range of the straight-on best spot. */
    private static double straight(int speed, int cell) {
        for (double[] spot : SimShotDatabase.SPOTS[2 * speed + cell]) if (spot[0] == 0) return spot[1];
        throw new AssertionError("no straight-on spot at " + SimShotDatabase.RPM[speed]);
    }

    @Test public void eachCellRequiresItsOwnRangeRegardlessOfHeading() {
        for (int i = 0; i < SimShotDatabase.RPM.length; i++) {
            double rpm = SimShotDatabase.RPM[i], forward = INIT_X - 15.76 - straight(i, 0);
            light.updatePreset(rpm, forward, 0, 0, false, null);
            assertTrue(light.isGreen());
            light.updatePreset(rpm, INIT_X - 15.76 - 24, 0, 0, false, null);      // too close at every speed
            assertFalse(light.isGreen());
            light.updatePreset(rpm, forward, 0, Math.toRadians(15), false, null);
            assertTrue(light.isGreen());
            assertTrue(light.describe().contains("turn"));
        }
        light.nextCell();
        for (int i = 0; i < SimShotDatabase.RPM.length; i++) {
            double rpm = SimShotDatabase.RPM[i];
            light.updatePreset(rpm, INIT_X - 15.76 - straight(i, 0), 0, Math.PI, false, null);
            assertFalse(light.isGreen());
            light.updatePreset(rpm, INIT_X + 15.76 + straight(i, 1), 0, -Math.PI, false, null);
            assertTrue(light.isGreen());
        }
    }

    /** 23 Dec 2026: 10 of 23 bursts were shot from the other half with the start-side cell still picked. */
    @Test public void theCellFollowsTheRobot() {
        assertFalse(cellIsFar());
        light.followRobot(60);
        assertFalse(cellIsFar());
        light.followRobot(-3);                               // just over the middle: not yet
        assertFalse(cellIsFar());
        light.followRobot(-10);
        assertTrue(cellIsFar());
        light.followRobot(3);
        assertTrue(cellIsFar());
        light.nextCell();                                    // the driver's own pick stays in this half
        light.followRobot(-50);
        assertFalse(cellIsFar());
        light.followRobot(20);
        light.followRobot(-20);
        assertTrue(cellIsFar());
        light.toggleAlliance();                              // blue: the other way round
        light.followRobot(-20);
        assertFalse(cellIsFar());
        light.nextCell();
        light.setBlueAlliance(true);                         // it is already: the driver's pick stays
        light.followRobot(-20);
        assertTrue(cellIsFar());
        light.nextCell();
        light.setBlueAlliance(false);                        // the camera sees only after START that ours is the red hive
        light.followRobot(-20);
        assertTrue(cellIsFar());
    }

    private boolean cellIsFar() { return light.isFarSide(); }

    @Test public void theTableHasTheManualsHivesAndManySpots() {
        // Competition Manual figure 9-10: lip 53.5 in up, 25.5 in between the hives. The opening's
        // middle is 15.76 in from the pivot (42.91 in long hive, tilted 30 degrees).
        assertEquals(-12.75, SimShotDatabase.RED_INIT_Y, 0);
        assertEquals(15.76, SimShotDatabase.CELL_OFFSET_IN, 0);
        assertTrue(SimShotDatabase.RPM.length >= 18);
        assertEquals(INIT_X, SimShotDatabase.RED_INIT_X, 1e-9);
        assertEquals(INIT_X - 15.76, SimShotDatabase.WALL_RANGE_IN, 0.01);
        assertEquals(2 * SimShotDatabase.RPM.length, SimShotDatabase.ARCS.length);
        assertEquals(2 * SimShotDatabase.RPM.length, SimShotDatabase.SPOTS.length);
        int spots = 0;
        for (double[][] cell : SimShotDatabase.SPOTS) for (double[] spot : cell) {
            spots++;
            assertEquals(3, spot.length);
            assertTrue(spot[2] >= 2 && spot[2] <= 4);
        }
        assertTrue(spots > 400);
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
            light.setAhead(aim - 4150);                      // this robot's window lies that much higher
            assertEquals(aim, controller.getShotStartRpm(0), 0);
            light.updatePreset(aim, FORWARD, 0, 0, false, null);
            light.publishView(false);
            String json = FieldView.json(-1, 0);
            assertTrue(json.contains("\"color\":\"green\""));
            assertTrue(json.contains("\"enabled\":false"));
            assertTrue(json.contains(String.format(java.util.Locale.US, "\"radius\":%.0f,", BEST)));
            assertTrue(json.contains("\"hives\":{\"offset\":15.76,\"redY\":-12.75"));
            assertTrue(json.contains(String.format(java.util.Locale.US, "\"point\":[%.2f,-12.75,", SPOT_X)));
            assertTrue(json.contains("\"step\":1,"));
            assertTrue(json.contains("\"arcs\":[["));
            assertTrue(json.contains("\"spots\":[["));
            assertTrue(json.contains("\"expected\":"));
            assertTrue(light.describe().contains(String.format(java.util.Locale.US, "best spot near you (%.1f, -12.8), about ", SPOT_X)));
            assertFalse(json.contains("best spot near you"));
            light.updatePreset(aim, INIT_X - 15.76 - 24, 0, 0, false, null);      // too close
            light.publishView(false);
            assertTrue(FieldView.json(-1, 0).contains("\"color\":\"red\""));
        } finally {
            ShooterGainStore.persist = persist;
            FieldView.end();
        }
        assertFalse(FieldView.json(-1, 0).contains("\"shot\":"));
    }

    @Test public void theOpeningFacesOutwardSoOnlyShotsFromInFrontAreGreen() {
        for (double deg : new double[]{-150, -120, -90, -75, -45, -30, 0, 30, 45, 75, 90, 130, 175}) {
            double bearing = Math.toRadians(deg);
            double x = INIT_X - 15.76 - 49 * Math.cos(bearing);
            double y = -49 * Math.sin(bearing);
            light.updatePreset(4150, x, y, bearing, false, null);
            assertEquals(deg + " deg", Math.abs(deg) <= 45, light.isGreen());
            light.updatePreset(4150, x, y, 0, false, null);
            assertEquals(deg + " deg", Math.abs(deg) <= 45, light.isGreen());
        }
    }

    @Test public void everyPresetIsGreenInItsAreaAndSpotsForBothAlliances() {
        ShotLight blue = new ShotLight();
        blue.toggleAlliance();
        for (int cell = 0; cell < 2; cell++) {
            for (int i = 0; i < SimShotDatabase.RPM.length; i++) {
                double[][] rows = SimShotDatabase.ARCS[2 * i + cell], spots = SimShotDatabase.SPOTS[2 * i + cell];
                assertTrue(rows.length > 0 && spots.length > 0);
                double last = 0;
                for (double[] row : rows) {
                    assertTrue(row.length >= 3 && row.length % 2 == 1);
                    assertTrue(row[0] > last);
                    last = row[0];
                    for (int j = 1; j < row.length; j += 2) {
                        assertTrue(row[j] < row[j + 1]);
                        assertBothGreen(blue, i, cell, row[0], (row[j] + row[j + 1]) / 2);
                    }
                }
                for (double[] spot : spots) {
                    double[] at = assertBothGreen(blue, i, cell, spot[1], spot[0]);
                    java.util.regex.Matcher shown = java.util.regex.Pattern.compile(
                            "best spot near you \\((.+), (.+)\\), about (.+) of 4 go in").matcher(light.describe());
                    assertTrue(light.describe(), shown.find());
                    assertEquals(at[0], Double.parseDouble(shown.group(1)), 0.051);
                    assertEquals(at[1], Double.parseDouble(shown.group(2)), 0.051);
                    assertEquals(spot[2], Double.parseDouble(shown.group(3)), 0);
                }
            }
            light.nextCell();
            blue.nextCell();
        }
    }

    private double[] assertBothGreen(ShotLight blue, int speed, int cell, double range, double degrees) {
        double sign = cell == 0 ? 1 : -1, angle = Math.toRadians(degrees), rpm = SimShotDatabase.RPM[speed];
        double x = sign * (15.76 + range * Math.cos(angle)), y = -12.75 + sign * range * Math.sin(angle);
        light.updatePreset(rpm, x, y, 0, true, null);
        blue.updatePreset(rpm, -x, -y, 0, true, null);
        assertTrue(rpm + " rpm, " + range + " in, " + degrees + " deg", light.isGreen());
        assertTrue(blue.isGreen());
        return new double[]{x, y};
    }

    @Test public void nearestSpotWrapsAcrossTheSeamAndFacesTheCell() {
        double[][] arcs = {{30, -180, -140, 20, 60}}, spots = {{-179, 30, 3}, {40, 30, 3}};
        ShotZone zone = new ShotZone(-35, 0.1, 0, 0, 0, 0, 0, true, arcs, spots);
        assertFalse(zone.inZone);
        assertEquals(30 * Math.cos(Math.toRadians(-179)), zone.pointX, 1e-8);
        assertEquals(30 * Math.sin(Math.toRadians(-179)), zone.pointY, 1e-8);
        assertEquals(Math.toRadians(1), zone.pointHeading, 1e-8);
        assertEquals(3, zone.expected, 0);
    }

    @Test public void aGapBetweenANearAndAFarAreaIsRed() {
        double[][] arcs = {{28, -20, 20}, {29, -20, 20}, {30, -5, 5}, {60, -20, 20}, {61, -20, 20}};
        double[][] spots = {{0, 29, 2.5}, {0, 60, 2.2}};
        double[][] expected = {                      // range, bearing, green, green range shown
                {27.4, 0, 0, 27.5, 30.5}, {27.6, 0, 1, 27.5, 30.5}, {30.4, 0, 1, 27.5, 30.5},
                {30.4, 10, 0, 27.5, 29.5}, {31, 0, 0, 27.5, 30.5}, {59, 0, 0, 59.5, 61.5},
                {60, 10, 1, 59.5, 61.5}, {62, 0, 0, 59.5, 61.5}, {30, 90, 0, 27.5, 30.5}};
        for (double[] e : expected) {
            double a = Math.toRadians(e[1]);
            ShotZone zone = new ShotZone(e[0] * Math.cos(a), e[0] * Math.sin(a), 0, 0, 0, 0, 0, true, arcs, spots);
            assertEquals(e[0] + " in", e[2] > 0, zone.inZone);
            assertEquals(e[0] + " in", e[3], zone.low, 1e-9);
            assertEquals(e[0] + " in", e[4], zone.high, 1e-9);
        }
    }

    @Test public void greenNeedsTheCamera() {
        double rpm = SimShotDatabase.RPM[0], forward = INIT_X - 15.76 - straight(0, 0);
        light.updatePreset(rpm, forward, 0, 0, false, null);
        light.confirm(() -> "not sure for 3 s");
        assertFalse(light.isGreen());
        assertEquals(StatusLight.Sign.MATH_ONLY, light.getSign());
        assertTrue(light.describe(), light.describe().startsWith("YELLOW: only the math"));
        light.updatePreset(rpm, forward, 0, 0, false, null);
        light.confirm(null);
        assertEquals(StatusLight.Sign.SHOOT, light.getSign());
        light.updatePreset(rpm, forward + 100, 0, 0, false, null);
        light.confirm(null);
        assertEquals("the camera alone isn't enough", StatusLight.Sign.NO_SHOT, light.getSign());
    }

    @Test public void anEmptyBatteryIsShownWhereNoBurstScores() {
        double rpm = SimShotDatabase.RPM[0], forward = INIT_X - 15.76 - straight(0, 0);
        light.updatePreset(rpm, forward + 100, 0, 0, false, null);
        light.setBatteryLow(true);
        assertEquals(StatusLight.Sign.LOW_BATTERY, light.getSign());
        assertTrue(light.describe(), light.describe().contains("CHARGE THE BATTERY"));
        light.updatePreset(rpm, forward + 100, 0, 0, false, null);
        light.setBatteryLow(false);
        assertEquals("only the place is wrong", StatusLight.Sign.NO_SHOT, light.getSign());
        light.updatePreset(rpm, forward, 0, 0, false, null);
        light.confirm(null);
        light.setBatteryLow(true);
        assertEquals("from here it still scores", StatusLight.Sign.SHOOT, light.getSign());
    }

    @Test public void nearestRpmIsUsedAndUnknownRpmClearsGreen() {
        double first = SimShotDatabase.RPM[0], forward = INIT_X - 15.76 - straight(0, 0);
        light.updatePreset(first - 24, forward, 0, 0, false, null);
        assertTrue(light.isGreen());
        light.updatePreset(first - 26, forward, 0, 0, false, null);
        assertFalse(light.isGreen());
        assertTrue(light.describe().contains("YELLOW"));
        assertTrue(light.describe().contains("no good spot at"));
        light.updatePreset(Double.NaN, forward, 0, 0, false, null);
        assertTrue(light.describe().contains("select A or Y"));
        light.updatePreset(4162, FORWARD, 0, 0, false, null);
        assertTrue(light.describe().contains(" 4150 rpm"));
        light.updatePreset(4163, FORWARD, 0, 0, false, null);
        assertTrue(light.describe().contains(" 4175 rpm"));
    }

    /** The tables are flown at 4130 rpm for the wall; a robot whose own window lies 200 rpm higher needs 200 rpm more everywhere. */
    @Test public void theTablesFollowTheRobotsOwnWindow() {
        light.setAhead(200);
        light.updatePreset(4350, FORWARD, 0, 0, false, null);
        assertTrue(light.isGreen());
        assertTrue(light.describe().contains(" 4350 rpm"));
        light.updatePreset(4500, FORWARD, 0, 0, false, null);
        assertFalse(light.isGreen());
        assertTrue(light.describe(), light.describe().contains("(there are at 3900-4375)"));
    }

    @Test public void webStartRotatesAndTranslatesTheRobotToTheFixedRedPoint() {
        FieldStart start = FieldStart.parse("40,-20,90");
        // The best spot at 4150 rpm, facing the cell, seen from a robot placed at (40,-20) facing +Y.
        light.updatePreset(4150, 7.25, 40 - SPOT_X, Math.PI / 2, false, start);
        assertTrue(light.isGreen());
        assertTrue(light.describe().contains("web INIT"));
        assertTrue(light.describe().contains(String.format(java.util.Locale.US, "range %.1f in", BEST)));
        light.updatePreset(4150, FORWARD, -40, 0, false, start);
        assertFalse(light.isGreen());
    }

    @Test public void limelightWinsOverWebPlacementAndBlueMirrorsBothCellPoses() {
        FieldStart start = FieldStart.parse("40,-20,90");
        light.updatePreset(4150, SPOT_X, -12.75, Math.PI, true, start);
        assertTrue(light.isGreen());
        assertTrue(light.describe().contains("Limelight"));
        light.toggleAlliance();
        light.updatePreset(4150, SPOT_X, -12.75, Math.PI, true, start);
        assertFalse(light.isGreen());
        light.updatePreset(4150, -SPOT_X, 12.75, 0, true, null);
        assertTrue(light.isGreen());
        light.nextCell();
        light.updatePreset(4150, SPOT_X, 12.75, -Math.PI, true, null);
        assertTrue(light.isGreen());
    }

    @Test public void centreIsAPlacementAndClearingRestoresTheSimFrame() {
        FieldStart centre = FieldStart.parse("0,0,0");
        light.updatePreset(4150, SPOT_X, -12.75, Math.PI, false, centre);
        assertTrue(light.isGreen());
        light.updatePreset(4150, SPOT_X, -12.75, Math.PI, false, FieldStart.parse("clear"));
        assertFalse(light.isGreen());
        assertNull(FieldStart.parse("-73,1,90"));
        assertNull(FieldStart.parse("0,10,NaN"));
    }
}
