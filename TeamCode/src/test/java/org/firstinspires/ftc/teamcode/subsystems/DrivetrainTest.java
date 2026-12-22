package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.Test;

import static org.junit.Assert.*;

/** Which way the wheels turn (fl, bl, fr, br; + = that wheel drives its corner forward). */
public class DrivetrainTest {

    private static double[] mix(double forward, double right, double clockwise) {
        double[] w = new double[4];
        Drivetrain.mix(forward, right, clockwise, w);
        return w;
    }

    @Test public void onlySidewaysIsTurnedRound() {
        boolean was = RobotConstants.REVERSE_STRAFE;
        try {
            RobotConstants.REVERSE_STRAFE = false;
            double[] forward = mix(1, 0, 0), right = mix(0, 1, 0), turn = mix(0, 0, 1);
            assertArrayEquals(new double[]{1, -1, -1, 1}, right, 0);           // a mecanum drive with the names right
            RobotConstants.REVERSE_STRAFE = true;
            assertArrayEquals(forward, mix(1, 0, 0), 0);
            assertArrayEquals(turn, mix(0, 0, 1), 0);
            assertArrayEquals(new double[]{-1, 1, 1, -1}, mix(0, 1, 0), 0);
            // the same as swapping the front and the back motor of each side
            double[] w = mix(0.5, 0.3, 0.2), swapped = new double[4];
            RobotConstants.REVERSE_STRAFE = false;
            double[] plain = mix(0.5, 0.3, 0.2);
            for (int i = 0; i < 4; i++) swapped[i] = plain[i ^ 1];
            assertArrayEquals(swapped, w, 1e-12);
        } finally {
            RobotConstants.REVERSE_STRAFE = was;
        }
    }

    @Test public void ourRobotStrafesTheOtherWayRound() { assertTrue(RobotConstants.REVERSE_STRAFE); }

    /** Shooter Bot's signs were tested on the robot: for every stick, both TeleOps must be the same drive. */
    @Test public void turnsAndStrafesTheSameWayRoundAsShooterBot() {
        // raw motor powers, LF LB RF RB: Shooter Bot = left FORWARD, right REVERSE, sideways and turn negated
        double lx = 0.4, rx = 0.3, ly = 0.2;                                   // stick right, stick right, stick up
        double[] bot = {ly - lx - rx, ly + lx - rx, -(ly + lx + rx), -(ly - lx + rx)};
        double[] w = mix(ly, lx, rx), ours = {-w[0], -w[1], w[2], w[3]};      // ours = left REVERSE, right FORWARD
        // Its forward is the other end of the robot: seen from there, right is our left.
        double[] seen = mix(-ly, -lx, rx), oursSeen = {-seen[0], -seen[1], seen[2], seen[3]};
        assertArrayEquals(bot, oursSeen, 1e-12);
        assertNotEquals(bot[0], ours[0], 1e-6);
    }
}
