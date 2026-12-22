package org.firstinspires.ftc.teamcode.tuning;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.tuning.OdometryCalibration.Step;
import org.junit.Test;

import java.util.Random;

import static org.junit.Assert.*;

/** The motor-driven Odometry Setup against a made-up robot (mm, s, rad; left + / counter-clockwise +). */
public class OdometryCalibrationTest {

    /** A robot with pods, motors that lag and mistakes in the wiring. */
    private static class Bot {
        double fwdSign = 1, sideSign = 1, leftMm = 28.2, aheadMm = 169.6;       // about ours
        boolean swapped = false, upsideDown = false, forwardPodUp = false;
        double turnDir = 1, forwardDir = 1, strafeDir = 1;                      // -1: the drive goes the other way
        /** The point it turns about, off the middle (mm ahead, mm left): turning left / right. */
        double[] pivotLeft = {0, 0}, pivotRight = {0, 0};
        double strafeTurn = 0;                                                  // strafing also turns it (rad/s)
        double x, y, h, vf, vl, w, podX, podY;
        final Random random = new Random(33541);
        Random bumps = null;                                                    // a pod off the floor now and then
        double upX = 0, upY = 0;

        void step(double forward, double strafe, double turn, double dt) {
            double wantW = -turn * 9.4 * turnDir - strafe * strafeTurn, wantF = forward * 2370 * forwardDir, wantL = -strafe * 1900 * strafeDir;
            double[] pivot = wantW > 0 ? pivotLeft : pivotRight;
            w += (wantW - w) * dt / 0.12;
            vf += (wantF - vf) * dt / 0.12;
            vl += (wantL - vl) * dt / 0.12;
            double bf = vf + w * pivot[1], bl = vl - w * pivot[0];              // the middle circles the pivot
            h += w * dt;
            x += (bf * Math.cos(h) - bl * Math.sin(h)) * dt;
            y += (bf * Math.sin(h) + bl * Math.cos(h)) * dt;
            if (bumps != null) {                                                // ~20 % of the time, 0.05-0.3 s each
                if (upX <= 0 && bumps.nextDouble() < dt / 0.8) upX = 0.05 + 0.25 * bumps.nextDouble();
                if (upY <= 0 && bumps.nextDouble() < dt / 0.8) upY = 0.05 + 0.25 * bumps.nextDouble();
                upX -= dt;
                upY -= dt;
            }
            podX += forwardPodUp || upX > 0 ? 0 : fwdSign * (bf - w * leftMm) * dt;
            podY += upY > 0 ? 0 : sideSign * (bl + w * aheadMm) * dt;
        }

        int count(double mm) { return (int) Math.round(mm * RobotConstants.ODO_TICKS_PER_MM); }
    }

    private double t;

    private OdometryCalibration run(Bot bot) { return run(bot, 60); }

    /** A driver who holds A, lets go when asked, and says what they saw. */
    private OdometryCalibration run(Bot bot, double seconds) {
        OdometryCalibration cal = new OdometryCalibration();
        t = 0;
        return keepGoing(cal, bot, seconds);
    }

    private OdometryCalibration keepGoing(OdometryCalibration cal, Bot bot, double seconds) {
        Step seen = null;
        double since = t, end = t + seconds;
        while (t < end && cal.getStep() != Step.DONE && cal.getStep() != Step.FAILED) {
            Step step = cal.getStep();
            if (step != seen && !(step == Step.SPIN_RIGHT)) since = t;           // new instruction: let go, read it
            seen = step;
            boolean asking = step == Step.CONFIRM_TURN || step == Step.CONFIRM_FORWARD || step == Step.CONFIRM_LEFT, ready = t - since > 0.6;
            boolean wentTheRightWay = (step == Step.CONFIRM_TURN ? bot.turnDir : step == Step.CONFIRM_FORWARD ? bot.forwardDir : bot.strafeDir) > 0;
            loop(cal, bot, ready && !asking, ready && asking && wentTheRightWay, ready && asking && !wentTheRightWay, 0);
        }
        return cal;
    }

    private void loop(OdometryCalibration cal, Bot bot, boolean hold, boolean yes, boolean no, double stick) {
        double sign = bot.upsideDown ? -1 : 1;
        int px = bot.count(bot.podX), py = bot.count(bot.podY);
        cal.update(t, bot.swapped ? py : px, bot.swapped ? px : py, sign * bot.h, sign * bot.w + 0.004 * bot.random.nextGaussian(),
                hold, yes, no, stick, 0, 0);
        for (int i = 0; i < 12; i++) bot.step(cal.forward, cal.strafe, cal.turn, 0.001);
        t += 0.012;
    }

    @Test public void measuresBothPodsForEverySideAndDirection() {
        for (int fs = -1; fs <= 1; fs += 2) for (int ss = -1; ss <= 1; ss += 2)
            for (int left = -1; left <= 1; left += 2) for (int ahead = -1; ahead <= 1; ahead += 2) {
                Bot bot = new Bot();
                bot.fwdSign = fs;
                bot.sideSign = ss;
                bot.leftMm = 28.2 * left;
                bot.aheadMm = 169.6 * ahead;
                OdometryCalibration cal = run(bot);
                assertEquals(cal.warn, Step.DONE, cal.getStep());
                assertEquals(fs, cal.forwardSign, 0);
                assertEquals(ss, cal.sidewaysSign, 0);
                assertEquals(bot.leftMm, cal.leftMm, 0.3);
                assertEquals(bot.aheadMm, cal.aheadMm, 0.3);
                assertEquals("", cal.warn);
                assertTrue("took " + t + " s", t < 30);
            }
    }

    @Test public void takesTheMiddleOfTheTwoPointsItTurnsAbout() {
        Bot bot = new Bot();
        bot.pivotLeft = new double[]{9, 6};                                     // turns about a point off its middle,
        bot.pivotRight = new double[]{-8, -7};                                  // the other side turning back
        bot.strafeTurn = 0.4;                                                   // and strafing pulls it round
        OdometryCalibration cal = run(bot);
        assertEquals(cal.warn, Step.DONE, cal.getStep());
        assertEquals(bot.leftMm, cal.leftMm, 1);                                // one way alone: 6-9 mm off
        assertEquals(bot.aheadMm, cal.aheadMm, 1);
        assertEquals(1, cal.sidewaysSign, 0);
    }

    @Test public void wiringMistakesStopItWithTheReason() {
        Bot bot = new Bot();
        bot.swapped = true;
        failsWith(run(bot), "swapped");
        bot = new Bot();
        bot.upsideDown = true;
        failsWith(run(bot), "upside down");
        bot = new Bot();
        bot.turnDir = -1;
        failsWith(run(bot), "reversed");
        bot = new Bot();
        bot.turnDir = 0;
        failsWith(run(bot), "doesn't turn");
        bot = new Bot();
        bot.strafeDir = -1;                                                     // only the driver's eyes can tell
        failsWith(run(bot), "LF <-> LB");
        bot = new Bot();
        bot.forwardDir = -1;
        failsWith(run(bot), "FORWARD");
        bot = new Bot();
        bot.turnDir = -1;                                                       // two mistakes that hide each other
        bot.upsideDown = true;
        failsWith(run(bot), "swapped");
    }

    @Test public void aBlockedDriveAsksForAnotherTry() {
        Bot bot = new Bot();
        bot.forwardDir = 0.02;                                                  // against a wall
        OdometryCalibration cal = run(bot, 20);
        assertEquals(Step.FORWARD, cal.getStep());
        assertTrue(cal.warn, cal.warn.contains("try again"));
        assertTrue(cal.isUnclear());
    }

    @Test public void aBadFloorDoesNotStopIt() {
        for (int seed = 0; seed < 20; seed++) {                                 // pods that keep losing the floor
            Bot bot = new Bot();
            bot.sideSign = seed % 2 == 0 ? 1 : -1;
            bot.bumps = new Random(seed);
            OdometryCalibration cal = run(bot);
            assertEquals(seed + " " + cal.warn, Step.DONE, cal.getStep());
            assertTrue(cal.directionsChecked);
            assertEquals(1, cal.forwardSign, 0);
            assertEquals(bot.sideSign, cal.sidewaysSign, 0);
            assertEquals(bot.aheadMm, cal.aheadMm, 45);                         // rough, but on the right side
        }
    }

    @Test public void aPodThatShowsNothingCanBeUsedAsItIs() {
        Bot bot = new Bot();
        bot.forwardPodUp = true;
        OdometryCalibration cal = run(bot, 25);
        assertEquals(cal.warn, Step.FORWARD, cal.getStep());
        assertTrue(cal.isUnclear());
        cal.useAsIs();
        assertEquals(Step.CONFIRM_FORWARD, cal.getStep());
        bot.forwardPodUp = false;
        keepGoing(cal, bot, 30);
        assertEquals(cal.warn, Step.DONE, cal.getStep());
        assertFalse("TeleOp must check it", cal.directionsChecked);
        assertEquals(1, cal.sidewaysSign, 0);
    }

    @Test public void lettingGoStopsAtOnceAndGoesOnLaterAndTheSticksStartItOver() {
        Bot bot = new Bot();
        OdometryCalibration cal = new OdometryCalibration();
        t = 0;
        loop(cal, bot, true, false, false, 0);
        assertEquals("held since before the step: must be let go first", 0, cal.turn, 0);
        loop(cal, bot, false, false, false, 0);
        for (int i = 0; i < 200; i++) loop(cal, bot, true, false, false, 0);
        assertTrue(cal.turn < 0);                                               // left
        double done = cal.getProgress();
        assertTrue(done > 0.2);
        loop(cal, bot, false, false, false, 0);
        assertEquals(0, cal.turn, 0);
        for (int i = 0; i < 100; i++) loop(cal, bot, false, false, false, 0);
        loop(cal, bot, true, false, false, 0);
        assertTrue("goes on where it was", cal.getProgress() >= done);
        loop(cal, bot, false, false, false, 0);
        loop(cal, bot, false, false, false, 1);                                 // the driver moves it
        assertEquals(OdometryCalibration.STICK_SCALE, cal.forward, 1e-9);
        assertEquals(0, cal.getProgress(), 0);
        assertEquals(Step.SPIN_LEFT, cal.getStep());
    }

    private static void failsWith(OdometryCalibration cal, String reason) {
        assertEquals(reason + ": " + cal.warn, Step.FAILED, cal.getStep());
        assertTrue(cal.warn, cal.warn.contains(reason));
        assertEquals(0, Math.abs(cal.forward) + Math.abs(cal.strafe) + Math.abs(cal.turn), 0);
    }
}
