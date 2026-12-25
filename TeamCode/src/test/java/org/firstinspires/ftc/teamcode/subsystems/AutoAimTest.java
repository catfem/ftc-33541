package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.control.TurnLoop;
import org.firstinspires.ftc.teamcode.web.FieldStart;
import org.junit.Test;

import static org.junit.Assert.*;

public class AutoAimTest {
    @Test public void turnsTheShotOntoTheSelectedCellForBothCellsAndAlliances() {
        for (int blue = 0; blue < 2; blue++) for (int far = 0; far < 2; far++) {
            ShotLight light = new ShotLight();
            if (blue == 1) light.toggleAlliance();
            if (far == 1) light.nextCell();
            double side = blue == 1 ? -1 : 1, out = far == 1 ? -side : side;
            double cellX = out * SimShotDatabase.CELL_OFFSET_IN, cellY = side * SimShotDatabase.RED_INIT_Y;
            for (double bearing : new double[]{-60, -20, 0, 45}) for (double heading = -170; heading < 190; heading += 40) {
                double a = Math.toRadians(bearing) + (out > 0 ? 0 : Math.PI);
                double[] robot = {cellX + 40 * Math.cos(a), cellY + 40 * Math.sin(a), Math.toRadians(heading)};
                double left = Math.abs(settle(light, robot, 0, 0));
                assertTrue("still " + left + " rad off", left < 0.01);
                assertTrue("misses by " + miss(robot, cellX, cellY), miss(robot, cellX, cellY) < 0.4);
            }
        }
    }

    @Test public void staysOnTheCellWhileTheRobotDrivesPast() {
        ShotLight light = new ShotLight();
        double cellX = SimShotDatabase.CELL_OFFSET_IN, cellY = SimShotDatabase.RED_INIT_Y;
        double[] robot = {cellX + 45, cellY - 40, Math.PI};
        double left = settle(light, robot, 0, 40);                // 40 in/s along the wall for 1.5 s
        assertTrue("lags by " + Math.toDegrees(left) + " deg", Math.abs(left) < Math.toRadians(2));
        // The pollen drifts along with the robot: aimed that much beside the cell, against the drive.
        double c = Math.cos(robot[2]), s = Math.sin(robot[2]);
        DrivingShot d = new DrivingShot(robot[0], robot[1], 0, 40, cellX, cellY);
        assertTrue(miss(new double[]{d.aimX, d.aimY, robot[2]}, cellX, cellY) < 2);
        double passes = robot[1] + (cellX - robot[0]) * Math.tan(robot[2]) - cellY;
        assertEquals(-26, passes, 6);
    }

    /** Shooting while driving: aim, place and speed count on the pollen drifting along. */
    @Test public void aimsAheadOnlyWhenTheRobotReallyDrives() {
        double x = SimShotDatabase.CELL_OFFSET_IN, y = SimShotDatabase.RED_INIT_Y, far = x + 46;     // the cell opens to +x
        for (double[] v : new double[][]{{0, 0}, {1, -1.5}, {Double.NaN, 0}}) {                     // the hold's own small corrections
            DrivingShot d = new DrivingShot(far, y, v[0], v[1], x, y);
            assertFalse(d.driving);
            assertArrayEquals(new double[]{far, y, far, y, 0, 0, 1}, new double[]{d.aimX, d.aimY, d.speedX, d.speedY, d.rpm, d.lead, d.in}, 0);
        }
        DrivingShot up = new DrivingShot(far, y, 0, 30, x, y), down = new DrivingShot(far, y, 0, -30, x, y);
        assertEquals(y + 19, up.aimY, 1.5);                  // it lands 19 in further up: as if shot from there
        assertEquals(-up.lead, down.lead, 1e-9);
        assertEquals(Math.atan(19 / 46.0), up.lead, 0.04);   // facing -x, left is -y: aimed left of the cell
        assertEquals(0, up.rpm, 1e-9);                       // sideways: only a place further off
        assertTrue(Math.hypot(up.speedX - x, up.speedY - y) > 48);
        DrivingShot away = new DrivingShot(far, y, 30, 0, x, y), at = new DrivingShot(far, y, -30, 0, x, y);
        assertEquals(0, away.lead, 1e-9);
        assertEquals(520, away.rpm, 5);                      // slower towards the hive by itself: more speed
        assertTrue(at.rpm < 0);
        assertTrue(new DrivingShot(x + 30, y, -30, 0, x, y).rpm > 400);       // close in it must go up steeply
        assertTrue(new DrivingShot(x + 30, y, -45, 0, x, y).in < 0.5);        // and hardly any goes in
        assertTrue(new DrivingShot(x + 62, y, 60, 0, x, y).in < 0.5);
        double lead = 0;
        for (double v = 0; v < 75; v += 0.5) {               // it all sets in smoothly
            DrivingShot d = new DrivingShot(far, y, 0, v, x, y);
            assertTrue(d.lead >= lead && d.lead < lead + Math.toRadians(3));
            lead = d.lead;
        }
    }

    /** When it turns round, the aim swings over: the rate says so, standing it says nothing. */
    @Test public void theRateCountsTheSwingOfTheAim() {
        ShotLight light = new ShotLight();
        double[] pose = {SimShotDatabase.CELL_OFFSET_IN + 46, SimShotDatabase.RED_INIT_Y, Math.PI};
        double t = 0, sum = 0;
        for (; t < 1; t += 0.02) assertEquals(0, light.presetAim(pose, 0, 0, t)[1], 1e-9);
        for (double v = 0; v <= 30; v += 1.5, t += 0.02) sum += 0.02 * (light.presetAim(pose, 0, v, t)[1] - light.presetAim(pose, 0, v)[1]);
        for (int i = 0; i < 40; i++, t += 0.02) sum += 0.02 * (light.presetAim(pose, 0, 30, t)[1] - light.presetAim(pose, 0, 30)[1]);
        assertEquals(light.presetAim(pose, 0, 30)[0] - light.presetAim(pose, 0, 0)[0], sum, 0.05);     // all of the swing, no more
        assertTrue(Math.abs(light.presetAim(pose, 0, 30, t)[1] - light.presetAim(pose, 0, 30)[1]) < 0.02);
    }

    /** 24 Dec 2026: not shooting, every touch of the left stick swung the robot 15-20 deg beside the hive and back. */
    @Test public void withoutTheTriggerItAimsStraightAtTheHive() {
        ShotLight light = new ShotLight();
        double[] pose = {SimShotDatabase.CELL_OFFSET_IN + 46, SimShotDatabase.RED_INIT_Y, Math.PI};
        double t = 0;
        for (double v = 0; v <= 30; v += 1.5, t += 0.02) assertEquals(0, light.presetAim(pose, 0, v, t, false)[0], 1e-9);
        double[] straight = light.presetAim(pose, 0, 30, t, false), shoots = light.presetAim(pose, 0, 30, t + 0.02, true);
        assertEquals("how fast the hive passes by", 30.0 / 46, Math.abs(straight[1]), 0.01);
        assertArrayEquals("the whole lead at once", light.presetAim(pose, 0, 30), shoots, 1e-9);
        assertTrue(Math.abs(shoots[0]) > Math.toRadians(10));
        assertArrayEquals(straight, light.presetAim(pose, 0, 30, t + 0.04, false), 1e-9);
    }

    @Test public void everyReferenceAimsAtTheSamePlace() {
        ShotLight light = new ShotLight();
        FieldStart start = FieldStart.parse("40,-20,90");
        double[] web = light.fieldPose(10, 5, 0.3, false, start), limelight = light.fieldPose(web[0], web[1], web[2], true, start);
        assertEquals(light.presetAim(web, 0, 0)[0], light.presetAim(limelight, 0, 0)[0], 1e-9);
        // At INIT (back against the wall, in line with the hive) only the exit's offset is left: a little to the left.
        double[] init = light.presetAim(light.fieldPose(0, 0, 0, false, null), 0, 0);
        assertEquals(Math.asin(RobotConstants.AIM_EXIT_RIGHT_IN / SimShotDatabase.WALL_RANGE_IN), init[0], 1e-3);
        light.toggleAlliance();
        assertEquals(init[0], light.presetAim(light.fieldPose(0, 0, 0, false, null), 0, 0)[0], 1e-9);
        assertNull(light.presetAim(new double[]{-SimShotDatabase.CELL_OFFSET_IN, 12, 0}, 0, 0));     // on top of the cell
    }

    @Test public void aNewOdometrySetupDoesNotMoveTheShots() {
        double left0 = RobotConstants.ODO_FORWARD_LEFT_MM, ahead0 = RobotConstants.ODO_SIDEWAYS_AHEAD_MM;
        ShotLight light = new ShotLight();
        try {
            for (FieldStart start : new FieldStart[]{null, FieldStart.parse("40,-20,90")})
                for (double heading = -3; heading <= 3; heading += 0.5) {
                    double[] want = null;
                    // The 21 Dec setup, then the CAD's middle: the same robot moves, another point of it is tracked.
                    for (double[] pods : new double[][]{{28.2, 169.6}, {53, 142.5}}) {
                        RobotConstants.ODO_FORWARD_LEFT_MM = pods[0];
                        RobotConstants.ODO_SIDEWAYS_AHEAD_MM = pods[1];
                        // Tracked point from the 21 Dec point (in, ahead / left), and how far it has moved since INIT.
                        double a = (169.6 - pods[1]) / 25.4, l = (28.2 - pods[0]) / 25.4;
                        double c = Math.cos(heading), s = Math.sin(heading);
                        double x = 12 + a * c - l * s - a, y = 7 + a * s + l * c - l;
                        double[] pose = light.fieldPose(x, y, heading, false, start), spot = light.spot(pose[0], pose[1]);
                        double[] got = {spot[0], spot[1], light.presetAim(pose, 0, 0)[0]};
                        if (want == null) want = got;
                        else assertArrayEquals(want, got, 1e-9);
                    }
                }
        } finally {
            RobotConstants.ODO_FORWARD_LEFT_MM = left0;
            RobotConstants.ODO_SIDEWAYS_AHEAD_MM = ahead0;
        }
    }

    @Test public void powerTurnsTowardsTheTargetAndNeverOverFull() {
        assertTrue(power(0.5, 0) > 0);                             // target to the left: turn left
        assertTrue(power(-0.5, 0) < 0);
        assertTrue(power(0.1, 3) < 0);                             // almost there and fast: brake
        assertEquals(1, power(3, 0), 0);
        assertEquals(-1, power(-3, 0), 0);
        assertEquals(0, power(0, 0), 0);
    }

    private static double power(double err, double omega) { return new TurnLoop().power(err, omega, 0, true, 0.01); }

    /** Turns a made-up robot {x, y, heading} with the real aim and power for 1.5 s, driving at (vx, vy) on the field. */
    private static double settle(ShotLight light, double[] robot, double vx, double vy) {
        double omega = 0, left = 0;
        TurnLoop turn = new TurnLoop();
        for (int i = 0; i < 150; i++) {
            double c = Math.cos(robot[2]), s = Math.sin(robot[2]);
            double[] aim = light.presetAim(robot, vx * c + vy * s, -vx * s + vy * c);
            left = aim[0];
            omega += (9 * turn.power(aim[0], omega, aim[1], true, 0.01) - omega) * 0.1;
            robot[2] += omega * 0.01;
            robot[0] += vx * 0.01;
            robot[1] += vy * 0.01;
        }
        return left;
    }

    /** How far beside the cell's middle the shot passes (in); huge if it flies the other way. */
    private static double miss(double[] robot, double cellX, double cellY) {
        double c = Math.cos(robot[2]), s = Math.sin(robot[2]), right = RobotConstants.AIM_EXIT_RIGHT_IN;
        double dx = cellX - (robot[0] + right * s), dy = cellY - (robot[1] - right * c);
        return dx * c + dy * s > 0 ? Math.abs(-dx * s + dy * c) : 1e9;
    }
}
