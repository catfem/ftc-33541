package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.Test;

/** The walls correct the position. The robot starts with its back on the +x wall of the field, facing -x. */
public class FieldWallsTest {

    private static final double DT = 0.026;
    private final FieldWalls walls = new FieldWalls(64.05, -12.75, Math.PI);
    private final PodDirections pods = new PodDirections(true);

    /** Standing still at this position (odometry frame, without corrections) with this power. */
    private boolean stand(double x, double y, double h, double forward, double left, double seconds, boolean said) {
        boolean used = false;
        for (double t = 0; t < seconds; t += DT) {
            used |= walls.update(DT, x, y, h, 0, 0, 0, 0, forward, left, pods, true, forward != 0 || left != 0, said && t == 0);
        }
        return used;
    }

    @Test
    public void atTheStartNothingChanges() {
        stand(0, 0, 0, -0.5, 0, 1, false);
        assertEquals(0, walls.getAddX(), 1e-9);
        assertEquals(0, walls.getAddY(), 1e-9);
        assertEquals(0, walls.getFixes());
    }

    @Test
    public void pushingBackOnTheStartWallSetsItToZero() {
        stand(1.8, 5, 0.03, -0.5, 0, 1, false);
        assertEquals(-1.8, walls.getAddX(), 0.25);
        assertEquals(0, walls.getAddY(), 1e-9);
    }

    @Test
    public void farFromAWallAPushIsARobot() {
        stand(40, 5, 0, 0.6, 0, 2, false);
        assertEquals(0, walls.getAddX(), 1e-9);
    }

    @Test
    public void beyondAWallIsMovedBackOntoIt() {
        stand(-3, 0, 0, 0, 0, 0.1, false);
        assertEquals(3, walls.getAddX(), 1e-9);
        assertFalse(walls.isOff());
    }

    @Test
    public void drivingThroughAWallMeansThereIsNone() {
        for (double x = 0; x > -60; x -= 0.5) walls.update(DT, x, 0, 0, -0.5, 0, 0, 0, -0.4, 0, pods, false, true, false);
        assertTrue(walls.isOff());
        assertEquals(0, walls.getAddX(), 0);
    }

    /** Drives straight there and back between the two x walls; the pods count this many times too far. */
    private double cross(FieldWalls w, double times, int ways) {
        double length = RobotConstants.FIELD_SIZE_IN - RobotConstants.ROBOT_BACK_IN - RobotConstants.ROBOT_FRONT_IN, real = 0, pod = 0;
        for (int i = 0; i < ways; i++) {
            for (double in = 0; in < length; in += 1) {
                double step = (i % 2 == 0 ? 1 : -1) * Math.min(1, length - in);
                real += step;
                pod += step * times;
                w.update(DT, pod, 0, 0, step * times, 0, 0, 0, Math.signum(step) * 0.5, 0, pods, false, true, false);
            }
        }
        return pod + w.getAddX() - real;
    }

    @Test
    public void theFieldSaysHowMuchTooFarThePodsCount() {
        cross(walls, 1.04, 8);
        assertEquals(1.03, walls.getStretch(), 0.01);
        double before = walls.getAddX();                             // half the way into the field, no wall there: 2.4 in too far without it
        double at = 0;
        for (int i = 0; i < 60; i++) walls.update(DT, at += 1.04, 0, 0, 1.04, 0, 0, 0, 0.5, 0, pods, false, true, false);
        assertEquals(60, at + walls.getAddX() - before, 1.2);
        assertTrue(walls.describe().contains("too far"));
    }

    @Test
    public void rightPodsAreLeftAlone() {
        assertEquals(0, cross(walls, 1, 8), 0.01);
        assertEquals(1, walls.getStretch(), 0.002);
        FieldWalls w = new FieldWalls(64.05, -12.75, Math.PI);       // crossings that end before the wall say nothing either
        for (int i = 0; i < 6; i++) for (int k = 0; k < 110; k++) w.update(DT, i % 2 == 0 ? k : 110 - k, 0, 0, i % 2 == 0 ? 1 : -1, 0, 0, 0, 0.5, 0, pods, false, true, false);
        assertEquals(1, w.getStretch(), 0);
    }

    @Test
    public void aFlowerInBetweenIsNotTheWall() {
        // its back on the flower at (-69.25, -24): 4 in away from the wall (field heading 0)
        FieldWalls w = new FieldWalls(-57.5, -20, 0);
        for (int i = 0; i < 40; i++) w.update(DT, 0, 0, 0, i == 0 ? 100 : 0, 0, 0, 0, -0.5, 0, pods, true, true, false);
        assertEquals(0, w.getAddX(), 0);
        w = new FieldWalls(-60, 20, 0);                              // no flower there: 4 in off after a long way is the wall
        for (int i = 0; i < 40; i++) w.update(DT, 0, 0, 0, i == 0 ? 100 : 0, 0, 0, 0, -0.5, 0, pods, true, true, false);
        assertEquals(-4, w.getAddX(), 0.4);
    }

    /** 900 in to and fro in the field, no wall touched. */
    private void longDrive() {
        for (int i = 0; i < 30; i++) for (int k = 0; k < 30; k++) {
            walls.update(DT, i % 2 == 0 ? 20 + k : 50 - k, 5, 0, i % 2 == 0 ? 1 : -1, 0, 0, 0, 0.5, 0, pods, false, true, false);
        }
        assertEquals(0, walls.getAddX(), 0);
    }

    @Test
    public void afterALongDriveARobotInTheFieldIsStillNotTheWall() {
        longDrive();
        stand(20, 5, 0, -0.5, 0, 2, false);                          // its back 20 in from the wall, on another robot
        assertEquals(0, walls.getAddX(), 0);
        stand(6, 5, 0, -0.5, 0, 1, false);                           // 6 in off after such a way: that is the wall
        assertEquals(-6, walls.getAddX(), 0.01);
    }

    @Test
    public void putBackOntoAWallItIsAboutThere() {
        longDrive();
        stand(-3, 5, 0, 0, 0, 0.1, false);                           // beyond the wall: put back
        assertEquals(3, walls.getAddX(), 0.01);
        stand(3, 5, 0, -0.5, 0, 1, false);                           // 6 in away from it now: a robot
        assertEquals(3, walls.getAddX(), 0.01);
    }

    @Test
    public void afterALongDriveMissingWallsAreStillNoticed() {
        longDrive();
        for (double x = 20; x > -66; x -= 0.5) walls.update(DT, x, 5, 0, -0.5, 0, 0, 0, -0.4, 0, pods, false, true, false);
        assertTrue(walls.isOff());
    }

    @Test
    public void theDriverSaysSo() {
        assertTrue(stand(30, 5, 0.02, -0.4, 0, 0.1, true));          // thought to be 30 in away
        assertEquals(-30, walls.getAddX(), 0.3);
        assertFalse(stand(30, 5, 0.6, -0.4, 0, 0.1, true));          // not square: no
        // turned with its left side to the start wall (heading -90 deg), pushing left
        FieldWalls w = new FieldWalls(64.05, -12.75, Math.PI);
        assertTrue(w.update(DT, 9, 20, -Math.PI / 2, 0, 0, 0, 0, 0, -0.4, pods, true, true, true));
        assertEquals(-9 + RobotConstants.ROBOT_LEFT_IN - RobotConstants.ROBOT_BACK_IN + RobotConstants.ROBOT_SIZE_UNSURE_IN, w.getAddX(), 0.01);
    }

    @Test
    public void theFlowerArmsAreNotTheRobotsFront() {
        // the arms' tips on the far wall: the front is still 5 in away from it
        double x = RobotConstants.FIELD_SIZE_IN - RobotConstants.ROBOT_BACK_IN - RobotConstants.ROBOT_FRONT_ARMS_IN;
        walls.setFrontBusy(true);
        assertFalse(stand(x, 5, 0, 0.6, 0, 2, true));
        assertEquals(0, walls.getAddX(), 0);
    }

    @Test
    public void aRobotLongerThanTheCadIsNotMoved() {
        // its front on the far wall, 1.5 in longer than ROBOT_FRONT_IN: right where the pods say
        double x = RobotConstants.FIELD_SIZE_IN - RobotConstants.ROBOT_BACK_IN - RobotConstants.ROBOT_FRONT_IN - 1.5;
        stand(x, 5, 0, 0.6, 0, 2, false);
        assertEquals(0, walls.getAddX(), 0);
        stand(x - 5, 5, 0, 0.6, 0, 0.1, true);                       // 5 in off, and the driver says so
        assertEquals(5 + 1.5 - RobotConstants.ROBOT_SIZE_UNSURE_IN, walls.getAddX(), 1e-9);
    }
}
