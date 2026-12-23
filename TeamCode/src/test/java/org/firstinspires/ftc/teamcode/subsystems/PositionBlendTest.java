package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.Test;

/** The pods weighed against the prediction: good pods stay exactly as good, bumps and a blind pod are filled in. */
public class PositionBlendTest {

    private static final double DT = 0.026;
    private final PositionBlend blend = new PositionBlend();
    private double v = 0, trueX = 0, podX = 0, t = 0;

    /** The robot drives like the prediction x strength; the forward pod counts `part` of it, the other one shakes. */
    private void drive(double power, double seconds, double part, double strength) { drive(power, seconds, part, strength, false); }

    private void drive(double power, double seconds, double part, double strength, boolean blocked) {
        for (double end = t + seconds; t < end; t += DT) {
            double want = Math.signum(power) * RobotConstants.ODO_PREDICT_FORWARD_IPS * strength
                    * Math.max(0, Math.abs(power) - RobotConstants.ODO_PREDICT_FORWARD_FRICTION);
            double was = v;
            v = blocked ? 0 : v + (want - v) * (1 - Math.exp(-DT / RobotConstants.ODO_PREDICT_FORWARD_LAG_S));
            double step = blocked ? 0 : (was + v) / 2 * DT, pod = step * part, side = Math.abs(v) > 2 || blocked ? 0.01 * Math.signum(Math.sin(t * 100)) : 0;
            trueX += step;
            podX += pod;
            blend.update(DT, pod, side, 0, 0, power, 0, 12, power != 0);
        }
    }

    private double off() { return podX + blend.getAddX() - trueX; }

    @Test
    public void goodPodsAreNotTouched() {
        for (double p : new double[]{0.6, 0, -0.8, 0.3, 1, -1, 0}) drive(p, 1.2, 1, 1.25);
        assertEquals(0, blend.getPredicted(), 0);
        assertEquals(0, blend.getAddX(), 0);
    }

    @Test
    public void aBumpIsPutBack() {
        drive(0.8, 1.0, 1, 1);
        drive(0.8, 0.15, 0, 1);                              // off the floor
        drive(0.8, 0.5, 1, 1);
        assertTrue("the pod missed " + (trueX - podX), trueX - podX > 5);
        assertEquals(0, off(), 0.7);
    }

    @Test
    public void aStopAtAWallIsNotABump() {
        drive(0.8, 1.0, 1, 1);
        drive(0.8, 0.6, 1, 1, true);                         // it stands, and its wheels shake it
        v = 0;
        drive(0.8, 1.0, 1, 1);                               // free again: speeds up as fast as the motors can
        assertEquals(0, off(), 1e-9);
    }

    @Test
    public void aBlindPodIsFoundAndFilledIn() {
        for (int i = 0; i < 4; i++) {
            drive(0.7, 0.9, 1, 1.1);
            drive(0, 0.3, 1, 1.1);
            drive(-0.7, 0.9, 0, 1.1);
            drive(0, 0.3, 0, 1.1);
        }
        assertEquals(" BACKWARD", blend.blindWays());
        double missed = podX - trueX;                        // the pods alone: far away
        assertTrue("missed " + missed, missed > 80);
        assertEquals(0, off(), 0.2 * missed);                // the prediction is 10 % too slow for this robot
        drive(-0.7, 0.6, 1, 1.1);                            // it counts again
        assertEquals("", blend.blindWays());
    }

    @Test
    public void aPodThatIsBlindNowAndThenIsFoundSooner() {
        aBlindPodIsFoundAndFilledIn();
        drive(0.7, 0.9, 1, 1.1);
        drive(0, 0.3, 1, 1.1);
        drive(-0.7, 0.6, 0, 1.1);                            // one sign is enough now
        assertEquals(" BACKWARD", blend.blindWays());
        drive(-0.7, 1.5, 1, 1.1);                            // rolls well for a long way: trusted again
        drive(0.7, 0.9, 1, 1.1);
        drive(0, 0.3, 1, 1.1);
        drive(-0.7, 0.6, 0, 1.1);
        assertEquals("", blend.blindWays());
    }

    /** It rolled well, then its plug came loose: found once, one sign is enough each time after that. */
    @Test
    public void aGoodPodThatGoesBlindIsFoundSoonerToo() {
        drive(-0.7, 1.5, 1, 1.1);
        for (int i = 0; i < 6; i++) {
            drive(0, 0.3, 1, 1.1);
            drive(0.7, 0.9, 1, 1.1);
            drive(0, 0.3, 1, 1.1);
            drive(-0.7, 0.6, 0, 1.1);
        }
        assertEquals(" BACKWARD", blend.blindWays());
        drive(-0.7, 0.2, 1, 1.1);                            // counts a few inches
        assertEquals("", blend.blindWays());
        drive(0, 0.3, 1, 1.1);
        drive(0.7, 0.9, 1, 1.1);
        drive(0, 0.3, 1, 1.1);
        drive(-0.7, 0.6, 0, 1.1);
        assertEquals(" BACKWARD", blend.blindWays());
    }

    /** 23 Dec 2026: twice held by something it had slid along, and 17 in were put back that the robot never drove. */
    @Test
    public void aPodThatRolledWellThatWayIsNotBlindAfterTwoPushes() {
        drive(-0.8, 1.2, 1, 1);
        for (int i = 0; i < 2; i++) {
            drive(0, 0.4, 1, 1);
            drive(0.6, 0.5, 1, 1);
            drive(0, 0.4, 1, 1);
            drive(-0.6, 0.6, 1, 1, true);
        }
        assertEquals("", blend.blindWays());
        assertEquals(0, off(), 1e-9);
    }

    @Test
    public void pushingOnAWallAgainAndAgainIsNotBlind() {
        drive(-0.6, 0.8, 1, 1);
        for (int i = 0; i < 8; i++) {
            drive(-0.6, 0.7, 1, 1, true);
            drive(0, 0.3, 1, 1, true);
        }
        assertEquals("", blend.blindWays());
        assertEquals(0, off(), 1e-9);
    }

    @Test
    public void theStrengthFollowsTheRobot() {
        for (int i = 0; i < 12; i++) { drive(0.8, 1.2, 1, 1.4); drive(-0.8, 1.2, 1, 1.4); }
        assertEquals(1.4, blend.getStrengthForward(), 0.12);
    }
}
