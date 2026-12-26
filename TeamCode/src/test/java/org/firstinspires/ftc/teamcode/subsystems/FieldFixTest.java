package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import org.firstinspires.ftc.teamcode.web.FieldStart;
import org.junit.Before;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.RobotConstants;
import java.io.File;
import java.nio.file.Files;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/** The hive's tags put the robot on the field (HiveTags, FieldFix). */
public class FieldFixTest {

    private static final double CELL_X = SimShotDatabase.CELL_OFFSET_IN, CELL_Y = SimShotDatabase.RED_INIT_Y;

    @Before
    public void nothingLearned() {
        FieldFix.forgetLearned();
        CameraSim.stuckShare = CameraSim.coverShare = 0;
    }

    /** The camera as it stood on 23 Dec 2026, for real(): 2.4 in too far, turned by 2.5 deg, 0.7 in too low. */
    private static void cameraOf23Dec() { FieldFix.setLearned(2.4, Math.toRadians(-2.5), -0.7); }

    /** The real camera, 23 Dec 2026, middle of 40 pictures: {id, ahead, left, up} in metres from the robot's turning point. */
    private static HiveTags real() {
        double[][] seen = {{31, 1.356, 0.049, 1.250}, {32, 1.363, -0.094, 1.257}, {30, 1.333, 0.143, 1.230}, {33, 1.358, -0.190, 1.254}};
        HiveTags tags = new HiveTags();
        tags.clear();
        for (double[] s : seen) tags.add((int) s[0], s[1] / 0.0254, s[2] / 0.0254, s[3] / 0.0254);
        assertEquals(4, tags.solve());
        return tags;
    }

    @Test
    public void theTagsAreWhereTheManualHasThem() {
        assertArrayEquals(new double[]{13.07, -19.25, 49.85}, HiveTags.place(34, true), 0.02);      // red, audience, left as seen from there
        assertArrayEquals(new double[]{-13.07, -6.25, 49.85}, HiveTags.place(30, true), 0.02);
        assertArrayEquals(new double[]{13.07, 19.25, 49.85}, HiveTags.place(41, true), 0.02);
        assertArrayEquals(new double[]{-11.65, 6.25, 35.59}, HiveTags.place(45, false), 0.02);
    }

    @Test
    public void theLimelightMapHasTheSamePlaces() throws Exception {
        String map = new String(Files.readAllBytes(new File("../tools/limelight/33541_biobuzz.fmap").toPath()), "UTF-8");
        Matcher m = Pattern.compile("\"id\": (\\d+),\\s+\"size\": 82.55,\\s+\"transform\": \\[([^\\]]+)\\]").matcher(map);
        int n = 0;
        while (m.find()) {
            String[] v = m.group(2).split(",");
            double[] at = HiveTags.place(Integer.parseInt(m.group(1)), true);
            for (int k = 0; k < 3; k++) assertEquals(at[k], Double.parseDouble(v[4 * k + 3].trim()) / 0.0254, 0.01);
            n++;
        }
        assertEquals(16, n);
    }

    /** Green light: the camera must have been sure just now, and see the robot where the math has it. */
    @Test
    public void theCameraConfirmsOnlyWhatItSeesNow() {
        FieldFix fix = new FieldFix();
        assertTrue(Localizer.cameraDoubt(fix, 0), Localizer.cameraDoubt(fix, 0).startsWith("it hasn't found"));
        for (int i = 0; i < LL_FIRST; i++) fix.picture(real(), 0, 0, 0, true);
        assertTrue(fix.isOnField());
        assertEquals("", Localizer.cameraDoubt(fix, 0.05));
        assertTrue(Localizer.cameraDoubt(fix, LL_AGREE_S + 1).startsWith("not sure for 3 s"));
        fix.picture(real(), LL_AGREE_IN + 1.5, 0, 0, false);                             // the pods went on, the camera saw it stand
        assertTrue(Localizer.cameraDoubt(fix, 0.05), Localizer.cameraDoubt(fix, 0.05).contains("in from there"));
        for (int i = 0; i < 60; i++) fix.picture(real(), LL_AGREE_IN + 1.5, 0, 0, false);
        assertEquals("", Localizer.cameraDoubt(fix, 0.05));
        fix.picture(real(), LL_AGREE_IN + 41.5, 0, 0, false);                            // carried
        assertTrue(fix.isApart());
        assertTrue(Localizer.cameraDoubt(fix, 0.05), Localizer.cameraDoubt(fix, 0.05).startsWith("it sees the robot 40 in from there"));
    }

    @Test
    public void theRealPicturesAreOfTheRedFarCellUp() {
        HiveTags tags = real();
        assertEquals("red far cell UP", tags.describe());
        assertEquals(-0.7, tags.getHeightOff(), 0.3);
        double[] p = tags.robotAt(0, 0);                                             // facing the audience
        assertEquals(-66.4, p[0], 0.3);
        assertEquals(-11.8, p[1], 0.3);
        assertEquals(-2.5, Math.toDegrees(tags.getHeading()), 2);
    }

    @Test
    public void atTheWallTheDistanceStaysTheTunedOne() {
        cameraOf23Dec();
        FieldFix fix = new FieldFix();
        HiveTags tags = real();
        for (int i = 0; i < 60; i++) fix.picture(tags, 0, 0, 0, true);
        assertTrue(fix.isOnField());
        assertEquals(-1, fix.getFacing());
        assertEquals(48.29, Math.hypot(-CELL_X - fix.toX(0, 0), CELL_Y - fix.toY(0, 0)), 0.1);
        assertEquals(2.4, FieldFix.getTooFar(), 0.3);
        assertEquals(0, Math.toDegrees(fix.getRot()), 0.5);
        assertNull(fix.getElsewhere());
    }

    @Test
    public void aTippingHiveIsLeftOut() {
        HiveTags tags = new HiveTags();
        for (int deg = -30; deg <= 30; deg++) {
            double[] at = HiveTags.place(35, Math.toRadians(deg));
            tags.clear();
            tags.add(35, 60 - at[0], 0, at[2]);
            boolean used = tags.solve() > 0;
            if (Math.abs(deg) < 8) assertFalse(deg + " deg", used);                        // and FieldFix wants the height it knows
            if (Math.abs(deg) >= 25) assertTrue(deg + " deg", used);
            if (used) assertEquals(deg + " deg", 60, tags.robotAt(Math.PI, 0)[0], 2.6);    // the furthest; FieldFix takes only the end's last 1.5 in of height: 0.8 in
            if (used) assertTrue(tags.describe().endsWith(deg > 0 ? "UP" : "down"));
        }
    }

    @Test
    public void whileItTipsThePositionStays() {
        for (int seed = 0; seed < 20; seed++) {
            FieldFix.forgetLearned();
            CameraSim s = new CameraSim(seed);
            s.tipsAt = new double[]{2, 1e9};
            for (int i = 0; i < 300; i++) {
                s.step(0, 0, 0);
                assertTrue("seed " + seed + ": " + s.wrong(CELL_X, CELL_Y)[0], Math.abs(s.wrong(CELL_X, CELL_Y)[0]) < 1.5);
            }
            assertTrue(s.fix.isOnField());
        }
    }

    @Test
    public void aRobotThatIsNotOnItsStartSpotIsFound() {
        for (int seed = 0; seed < 20; seed++) {
            FieldFix.forgetLearned();
            CameraSim s = new CameraSim(seed);
            s.x = 50;
            s.y = 5;
            s.h = Math.atan2(CELL_Y - 5, CELL_X - 50) + 0.1;
            for (int i = 0; i < 60; i++) s.step(0, 0, 0);
            assertFalse("the camera alone: not after a short look", s.fix.isOnField());
            for (int i = 0; i < 90; i++) s.step(0, 0, 0);
            double[] e = s.wrong(CELL_X, CELL_Y);
            assertTrue(s.fix.isOnField());
            assertNotNull(s.fix.getElsewhere());
            assertEquals(0, s.fix.getFacing());
            assertTrue("seed " + seed + ": " + e[0] + " in, " + e[1] + " deg", Math.abs(e[0]) < 4 && Math.abs(e[1]) < 5);
            assertEquals(50, s.pose()[0], 5);
            assertEquals(5, s.pose()[1], 5);
        }
    }

    @Test
    public void atTheBlueHiveTheAllianceIsBlue() {
        CameraSim s = new CameraSim(3);
        s.x = -64.05;
        s.y = 12.75;
        s.h = 0;
        for (int i = 0; i < 60; i++) s.step(0, 0, 0);
        assertEquals(1, s.fix.getFacing());
        assertEquals(-64.05, s.pose()[0], 0.5);
        assertEquals(12.75, s.pose()[1], 2);
    }

    /** START before the camera saw anything: the robot drove off, and the first look at the hive still says which one was in front of it at INIT. */
    @Test
    public void theAllianceIsFoundAfterStartToo() {
        for (int seed = 0; seed < 20; seed++) for (int side = -1; side <= 1; side += 2) {                 // -1 blue, on the far side
            FieldFix.forgetLearned();
            CameraSim s = new CameraSim(seed);
            s.x *= side;
            s.y *= side;
            s.h = side > 0 ? Math.PI : 0;
            s.camera = false;
            s.drive(40 * side, -50 * side, Math.PI / 2, 60, 0);
            assertEquals(0, s.fix.getFacing());
            s.camera = true;
            s.drive(50 * side, -20 * side, Math.atan2((CELL_Y + 20) * side, (CELL_X - 50) * side), 60, 0.5);
            assertEquals("seed " + seed, -side, s.fix.getFacing());
            assertEquals(s.x, s.pose()[0], 3);
            assertEquals(s.y, s.pose()[1], 3);
        }
    }

    /** The robot is put down this far off the wall and crooked; its camera was set by the wall before. */
    private static CameraSim putDown(long seed, double off, double deg) {
        FieldFix.forgetLearned();
        CameraSim first = new CameraSim(seed);
        for (int i = 0; i < 60; i++) first.step(0, 0, 0);
        CameraSim s = new CameraSim(1000 + seed);
        s.pitchOff = first.pitchOff; s.scale = first.scale; s.yawOff = first.yawOff;
        s.x -= off;
        s.h += Math.toRadians(deg);
        return s;
    }

    @Test
    public void theCameraSaysWhereItStartsNotTheSpot() {
        for (int seed = 0; seed < 20; seed++) for (double off : new double[]{2.5, 4, 9}) {
            CameraSim s = putDown(seed, off, 0);
            if (off < 5) s.fix.setStart(new FieldStart(64.05, -12.75, Math.PI), seed % 2 == 0);     // Auto and TeleOp
            for (int i = 0; i < (off < 5 ? 60 : 150); i++) s.step(0, 0, 0);
            assertTrue(s.fix.isOnField());
            assertEquals("seed " + seed + ", " + off + " in off the wall", s.x, s.pose()[0], 0.6);
            if (off < 5) assertEquals(off, s.fix.getMoved()[0], 2.6);                              // sideways too: the heading is the start's
        }
    }

    @Test
    public void theCamerasOwnErrorIsLearnedOnlyAtTheWall() {
        CameraSim s = putDown(1, 3, 0);
        double reads = FieldFix.getTooFar();
        assertEquals(RobotConstants.LL_READS_FAR_IN, reads, 0.3);
        assertNotNull(FieldFix.takeLearned());
        for (int i = 0; i < 60; i++) s.step(0, 0, 0);
        assertEquals(reads, FieldFix.getTooFar(), 0);
        assertNull("nothing new to save", FieldFix.takeLearned());
    }

    /**
     * The same robot at the wall read 0.7 to 2.7 in too far, start by start (23 to 25 Dec 2026). Until 25 Dec a reading further away counted fully
     * and a nearer one by a tenth: the number only grew, to 3.5 in, and it thought it stood that much nearer to the hive.
     */
    @Test
    public void manyStartsDoNotPushTheCamerasErrorAway() {
        for (double real : new double[]{0.3, 1, 1.9}) for (int seed = 0; seed < 5; seed++) {
            FieldFix.forgetLearned();
            java.util.Random random = new java.util.Random(seed);
            double sum = 0, most = 0;
            for (int k = 0; k < 40; k++) {
                CameraSim s = new CameraSim(100 * seed + k);
                double more = real - 1 + 0.8 * random.nextGaussian();                 // and 0.3 in higher for every inch, as at those starts
                s.pitchOff = 1.4 + 0.36 * more;
                s.scale = 1 + 0.015 * more;
                for (int i = 0; i < 40; i++) s.step(0, 0, 0);
                if (k >= 10) sum += FieldFix.getTooFar() / 30;
                most = Math.max(most, FieldFix.getTooFar());
            }
            assertEquals("seed " + seed, real, sum, 0.5);
            assertTrue(real + " in: " + most, most <= RobotConstants.LL_READS_FAR_IN + RobotConstants.LL_LEARN_IN);
        }
    }

    @Test
    public void theDriverCanSayThatItStandsAtTheWall() {
        CameraSim s = putDown(2, 0, 0);
        double reads = FieldFix.getTooFar();
        FieldFix.setLearned(reads + 4, 0, -0.7);                                                     // the camera was mounted anew
        for (int i = 0; i < 60; i++) s.step(0, 0, 0);
        assertEquals(4, s.fix.getMoved()[0], 1);
        s.fix.setByWall();
        for (int i = 0; i < 60; i++) s.step(0, 0, 0);
        assertEquals(reads, FieldFix.getTooFar(), 0.3);
        assertEquals(64.05, s.pose()[0], 0.3);
        assertEquals(0, s.fix.getMoved()[0], 2);
    }

    /** ... and that the camera is wrong: knocked sideways or far off, it is not believed. */
    @Test
    public void atTheWallTheDriversWordCountsMoreThanAKnockedCamera() {
        CameraSim s = putDown(2, 0, 0);
        s.yawOff += 20;                                                               // degrees
        s.fix.setByWall();
        for (int i = 0; i < 200; i++) s.step(0, 0, 0);
        assertFalse(s.fix.isOnField());
        assertEquals("the start spot", 64.05, s.pose()[0], 0.01);
        assertTrue(s.fix.getDoubt(), s.fix.getDoubt().contains("check its mount"));
        s = putDown(2, 0, 0);                                                         // an old spot on the web page, but it stands at the wall
        s.fix.setStart(new FieldStart(40, -40, Math.PI / 2), false);
        s.fix.setByWall();
        for (int i = 0; i < 60; i++) s.step(0, 0, 0);
        assertTrue(s.fix.isOnField());
        assertEquals(64.05, s.pose()[0], 0.6);
    }

    /** One tag, a pattern that doesn't fit (two tags wrong: one alone is left out), tags at another height, a place outside the field: nothing moves. */
    @Test
    public void whatItIsNotSureOfDoesNotCount() {
        double[][] seen = {{31, 53.39, 1.93, 49.21}, {32, 53.66, -3.70, 49.49}, {30, 52.48, 5.63, 48.43}, {33, 53.46, -7.48, 49.37}};
        FieldFix fix = new FieldFix();
        for (int i = 0; i < 60; i++) fix.picture(real(), 0, 0, 0, true);
        double x = fix.getX(), y = fix.getY(), rot = fix.getRot();
        assertNull(fix.getDoubt());
        for (int kind = 0; kind < 4; kind++) {
            for (int k = 0; k < 100; k++) {
                HiveTags tags = new HiveTags();
                tags.clear();
                for (int i = 0; i < (kind == 0 ? 1 : 4); i++)
                    tags.add((int) seen[i][0], seen[i][1] + (kind == 1 && i % 2 == 0 ? 6 : 0) + (kind == 3 ? 15 : 3), seen[i][2], seen[i][3] + (kind == 2 ? 2 : 0));
                assertTrue(tags.solve() > 0);
                assertFalse(fix.picture(tags, 0, 0, 0, false));
            }
            assertNotNull("" + kind, fix.getDoubt());
            assertArrayEquals(new double[]{x, y, rot}, new double[]{fix.getX(), fix.getY(), fix.getRot()}, 0);
        }
        assertEquals(400, fix.getUnsure());
    }

    /** A flat tag fits two poses: when the camera takes the wrong one, the tag looks too near or too far. The other three say so. */
    @Test
    public void aFlippedTagIsLeftOut() {
        double[][] seen = {{31, 53.39, 1.93, 49.21}, {32, 53.66, -3.70, 49.49}, {30, 52.48, 5.63, 48.43}, {33, 53.46, -7.48, 49.37}};
        for (int wrong = 0; wrong < 4; wrong++) for (double by : new double[]{-0.2, -0.1, -0.06, 0.06, 0.1, 0.2}) {
            cameraOf23Dec();
            FieldFix fix = new FieldFix();
            for (int i = 0; i < 60; i++) fix.picture(real(), 0, 0, 0, true);
            double x = fix.getX(), y = fix.getY(), rot = fix.getRot();
            for (int i = 0; i < 100; i++) {
                HiveTags tags = new HiveTags();
                tags.clear();
                for (int k = 0; k < 4; k++) { double q = k == wrong ? 1 + by : 1; tags.add((int) seen[k][0], q * seen[k][1], q * seen[k][2], q * seen[k][3]); }
                assertEquals(4, tags.solve());
                assertTrue(fix.picture(tags, 0, 0, 0, false));
                assertEquals(3, tags.getUsed());
            }
            assertEquals(wrong + " by " + by, 0, Math.hypot(fix.getX() - x, fix.getY() - y), 0.7);              // (with it: up to 2.7)
            assertEquals(0, Math.toDegrees(fix.getRot() - rot), 0.6);
        }
    }

    @Test
    public void twoTagsThatDisagreeDoNotCount() {
        cameraOf23Dec();
        FieldFix fix = new FieldFix();
        for (int i = 0; i < 60; i++) fix.picture(real(), 0, 0, 0, true);
        for (double by : new double[]{0, 0.05}) {
            HiveTags tags = new HiveTags();
            tags.clear();
            tags.add(31, 53.39, 1.93, 49.21);
            tags.add(32, (1 + by) * 53.66, (1 + by) * -3.70, (1 + by) * 49.49);
            assertEquals(2, tags.solve());
            assertEquals(by == 0, fix.picture(tags, 0, 0, 0, false));
            if (by > 0) assertTrue(fix.getDoubt(), fix.getDoubt().contains("one of the 2 tags is wrong"));
        }
    }

    /** One tag flipped for 1.5 s at a time, most of the time, and tags covered: before 24 Dec it stood up to 20 in and 28 deg wrong. */
    @Test
    public void flippedTagsDoNotSwingTheRobot() {
        CameraSim.stuckShare = 0.8;
        CameraSim.coverShare = 0.3;
        double[] e = CameraSim.standing(60, 0);
        assertTrue("place " + e[1] + " in", e[1] < 5);
        assertTrue("heading " + e[3] + " deg", e[3] < 6);
        double[][] start = CameraSim.startErrors(60, 4, 0, 1.5);
        assertTrue("start " + start[2][2] + " deg", start[2][2] < 8);
        CameraSim.stuckShare = 0.5;
        CameraSim.coverShare = 0;
        double[] shots = CameraSim.all(100, true);
        assertTrue(shots[1] + " in, " + shots[4] + " deg", shots[1] < 1 && shots[4] < 2.5);
    }

    @Test
    public void unsureFromTheStartTheSpotCounts() {
        CameraSim s = new CameraSim(7);
        s.onlyOne = true;
        for (int i = 0; i < 200; i++) s.step(0, 0, 0);
        assertFalse(s.fix.isOnField());
        assertTrue("" + s.fix.getUnsure(), s.fix.getUnsure() > 100);
        assertEquals(64.05, s.pose()[0], 0.01);                                       // the pods from the start spot, as without a camera
    }

    @Test
    public void aCameraThatMovedInItsMountIsNotUsedUntilTheNextWall() {
        CameraSim s = putDown(8, 0, 0);
        for (int i = 0; i < 60; i++) s.step(0, 0, 0);
        double before = s.pose()[0];
        s.pitchOff -= 3;                                                              // its mount got soft: 2.6 in in height, 2.2 in in distance
        for (int i = 0; i < 300; i++) s.step(0, 0, 0);
        assertEquals(before, s.pose()[0], 1e-9);
        assertTrue(s.fix.getDoubt(), s.fix.getDoubt().contains("mount"));
        CameraSim next = new CameraSim(9);
        next.pitchOff = s.pitchOff; next.scale = s.scale; next.yawOff = s.yawOff;
        for (int i = 0; i < 100; i++) next.step(0, 0, 0);
        assertTrue(next.fix.isOnField());
        assertEquals(64.05, next.pose()[0], 0.3);
    }

    @Test
    public void theHeadingDoesNotFollowTheCamerasWandering() {
        double[] e = CameraSim.standing(40, 0.1);
        assertTrue("heading " + e[2] + " deg", e[2] < 2);
        assertTrue("place " + e[0] + " in", e[0] < 2.2);
    }

    @Test
    public void inAutoTagsThatSaySomethingElseAreNotUsed() {
        CameraSim s = new CameraSim(4);                                               // it stands at the red start
        s.fix.setStart(new FieldStart(-64.05, 12.75, 0), true);                       // the auto is the blue one
        for (int i = 0; i < 200; i++) s.step(0, 0, 0);
        assertFalse(s.fix.isOnField());
        assertEquals(64, s.fix.getElsewhere()[0], 5);
        s.fix.setStart(new FieldStart(64.05, -12.75, Math.PI), true);                 // now the red one is picked
        for (int i = 0; i < 60; i++) s.step(0, 0, 0);
        assertTrue(s.fix.isOnField());
        assertNull(s.fix.getElsewhere());
        s.slipX = 15;                                                                 // on the way it is believed
        for (int i = 0; i < 200; i++) s.step(0, 0, 0);
        assertEquals(0, s.wrong(CELL_X, CELL_Y)[0], 1);
    }

    @Test
    public void aRobotThatWasCarriedIsFoundAgain() {
        CameraSim s = new CameraSim(5);
        for (int i = 0; i < 60; i++) s.step(0, 0, 0);
        s.slipX = 14;
        s.step(0, 0, 0);
        for (int i = 0; i < 10; i++) s.step(0, 0, 0);
        assertTrue("not from a few pictures", Math.abs(s.wrong(CELL_X, CELL_Y)[0]) > 10);
        for (int i = 0; i < 60; i++) s.step(0, 0, 0);
        assertEquals(0, s.wrong(CELL_X, CELL_Y)[0], 1);
    }

    @Test
    public void standingStillItDoesNotShake() {
        CameraSim s = new CameraSim(6);
        for (int i = 0; i < 100; i++) s.step(0, 0, 0);
        double minIn = 99, maxIn = -99, minDeg = 99, maxDeg = -99;
        for (int i = 0; i < 200; i++) {
            s.step(0, 0, 0);
            double[] e = s.wrong(CELL_X, CELL_Y);
            minIn = Math.min(minIn, e[0]); maxIn = Math.max(maxIn, e[0]);
            minDeg = Math.min(minDeg, e[1]); maxDeg = Math.max(maxDeg, e[1]);
        }
        assertTrue((maxIn - minIn) + " in", maxIn - minIn < 0.4);
        assertTrue((maxDeg - minDeg) + " deg", maxDeg - minDeg < 0.4);
    }

    @Test
    public void inAMatchTheDistanceIsRightWithTheCamera() {
        double[] without = CameraSim.all(100, false), with = CameraSim.all(100, true);
        assertTrue(with[1] + " in", with[1] < 1.0);
        assertTrue(with[2] + " in at worst", with[2] < 2.0);
        assertTrue(with[4] + " deg", with[4] < 2.5);
        assertTrue(with[1] < 0.4 * without[1] && with[4] < 0.5 * without[4]);
    }

    @Test
    public void theWallsWaitWhileTheCameraSeesTheHive() {
        FieldWalls walls = new FieldWalls(64.05, -12.75, Math.PI);
        PodDirections pods = new PodDirections(true);
        walls.setFrame(67, -12.75, Math.PI, true);                                   // 3 in into the wall, says the camera
        for (int i = 0; i < 50; i++) walls.update(0.026, 0, 0, 0, 0, 0, 0, 0, 0, 0, pods, true, false, false);
        assertEquals(0, walls.getAddX(), 1e-9);
        walls.setFrame(67, -12.75, Math.PI, false);                                  // it doesn't see it any more
        for (int i = 0; i < 50; i++) walls.update(0.026, 0, 0, 0, 0, 0, 0, 0, 0, 0, pods, true, false, false);
        assertEquals(2.95, walls.getAddX(), 0.01);
    }
}
