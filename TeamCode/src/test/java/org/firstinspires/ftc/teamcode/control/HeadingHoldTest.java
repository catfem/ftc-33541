package org.firstinspires.ftc.teamcode.control;

import org.junit.Test;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.*;

/** The heading hold on a made-up robot that needs real power to start turning, like ours (22 Dec logs: ~0.11). */
public class HeadingHoldTest {
    private static final double DT = 0.026, START = 0.11, FREE = 10;     // s per loop; turn power; rad/s at full power

    /** Turns from errDeg off towards the heading. @return {degrees off at the end, most it went past} */
    private static double[] turn(double errDeg, boolean unstickOn) {
        double h = 0, w = 0, add = 0, target = Math.toRadians(errDeg), past = 0;
        for (double t = 0; t < 2; t += DT) {
            double err = target - h;
            add = unstickOn ? DriveAssist.unstick(add, err, w, 0, DT) : 0;
            double p = DriveAssist.headingPower(err, w, 0) + Math.signum(err) * add;
            for (int i = 0; i < 26; i++) {
                if (Math.abs(w) < 0.02 && Math.abs(p) <= START) { w = 0; continue; }
                double drag = START * Math.signum(w != 0 ? w : p);
                w += ((p - drag) * FREE - w) * 0.001 / 0.15;
                h += w * 0.001;
            }
            past = Math.max(past, (h - target) * Math.signum(target));
        }
        return new double[]{Math.toDegrees(Math.abs(target - h)), Math.toDegrees(past)};
    }

    @Test public void itDoesNotStopShortOfTheHeading() {
        double before = 0;
        for (double e : new double[]{2, -3, 8, -30, 100}) {
            before = Math.max(before, turn(e, false)[0]);
            double[] now = turn(e, true);
            assertTrue("from " + e + " deg: ends " + now[0] + " deg off", now[0] < 0.6);
            assertTrue("from " + e + " deg: " + now[1] + " deg past it", now[1] < 1);
        }
        assertTrue("without it: " + before + " deg off", before > 1);
    }

    @Test public void theExtraPowerIsGoneOnceItTurnsOrIsThere() {
        double p = 0;
        for (int i = 0; i < 100; i++) p = DriveAssist.unstick(p, 0.02, 0, 0, DT);
        assertEquals(HEADING_UNSTICK_MAX, p, 1e-9);
        assertEquals("creeping there", HEADING_UNSTICK_MAX, DriveAssist.unstick(p, 0.02, 0.1, 0, DT), 1e-9);
        assertEquals("turned away by a push", 0, DriveAssist.unstick(p, 0.02, -0.1, 0, DT), 0);
        assertEquals("turning", 0, DriveAssist.unstick(p, 0.02, 0.3, 0, DT), 0);
        assertEquals("there", 0, DriveAssist.unstick(p, 0.003, 0, 0, DT), 0);
        assertEquals("the hive's direction turns (driving)", 0, DriveAssist.unstick(p, 0.02, 0, 0.3, DT), 0);
    }
}
