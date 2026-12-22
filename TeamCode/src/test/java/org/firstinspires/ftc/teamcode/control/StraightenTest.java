package org.firstinspires.ftc.teamcode.control;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

/** Full stick a few degrees off straight or sideways drives exactly straight or sideways (DriveAssist.straighten). */
public class StraightenTest {

    private static final double SNAP = Math.toRadians(8);

    private static double[] at(double deg, double size) {
        return DriveAssist.straighten(size * Math.cos(Math.toRadians(deg)), size * Math.sin(Math.toRadians(deg)), SNAP);
    }

    @Test public void nearAnAxisItIsTheAxis() {
        for (int axis = 0; axis < 360; axis += 90) for (int off = -7; off <= 7; off++) {
            double[] p = at(axis + off, 1);
            String what = axis + " deg " + off;
            assertEquals(what, Math.cos(Math.toRadians(axis)), p[0], 1e-9);
            assertEquals(what, Math.sin(Math.toRadians(axis)), p[1], 1e-9);
        }
    }

    @Test public void neverMoreThanTheSnapOffAndNoJumps() {
        double[] last = at(0, 1);
        for (double deg = 0; deg <= 360; deg += 0.25) {
            double[] p = at(deg, 1);
            double turned = Math.toDegrees(Math.atan2(p[1], p[0])) - deg;
            turned -= 360 * Math.rint(turned / 360);
            assertTrue(deg + " deg", Math.abs(turned) <= 8.01);
            assertEquals(deg + " deg: as much power as before", 1, Math.hypot(p[0], p[1]), 1e-9);
            assertTrue(deg + " deg", Math.hypot(p[0] - last[0], p[1] - last[1]) < 0.02);
            last = p;
        }
        assertEquals(at(45, 1)[0], at(45, 1)[1], 1e-9);
    }

    @Test public void slowDrivingIsExact() {
        double[] p = at(5, 0.6);
        assertEquals(0.6 * Math.cos(Math.toRadians(5)), p[0], 1e-9);
        assertEquals(0.6 * Math.sin(Math.toRadians(5)), p[1], 1e-9);
        assertEquals(0, DriveAssist.straighten(0, 0, SNAP)[0], 0);
    }
}
