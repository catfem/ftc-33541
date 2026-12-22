package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.web.FieldStart;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

/** From Auto to TeleOp: where the robot stands, with what it still rolled. */
public class CarriedPoseTest {

    private static final long S = 1_000_000_000L;

    /** Auto ended at 10, -50 facing 180 on the field; the Pinpoint itself said 30, 5 facing 90 then. */
    private static FieldStart after(double x, double y, double h, double seconds) {
        CarriedPose.save(new double[]{10, -50, Math.PI}, new double[]{30, 5, Math.PI / 2}, true, 5 * S);
        return CarriedPose.take(new double[]{x, y, h}, 5 * S + (long) (seconds * S));
    }

    @Test public void addsWhatItStillRolled() {
        FieldStart same = after(30, 5, Math.PI / 2, 10);
        assertEquals(10, same.x, 1e-9);
        assertEquals(-50, same.y, 1e-9);
        assertEquals(180, same.degrees);
        assertTrue(CarriedPose.isBlue());
        FieldStart on = after(30, 8, Math.PI / 2 + 0.1, 10);              // 3 in forward, a little to the left
        assertEquals(7, on.x, 1e-9);
        assertEquals(-50, on.y, 1e-9);
        assertEquals(Math.PI + 0.1, on.heading, 1e-9);
    }

    @Test public void onlyRightAfterAuto() {
        assertNull(after(30, 5, Math.PI / 2, 61));
        assertNull(after(50, 5, Math.PI / 2, 10));                         // carried away
        assertNull(after(30, 5, Math.PI, 10));
        assertNull(after(Double.NaN, 5, Math.PI / 2, 10));
        assertNotNull(after(30, 5, Math.PI / 2, 10));
        assertNull(CarriedPose.take(new double[]{30, 5, Math.PI / 2}, 6 * S));   // once
    }
}
