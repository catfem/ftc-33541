package org.firstinspires.ftc.teamcode.tuning;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.FieldFix;
import org.junit.After;
import org.junit.Test;

/** The camera's own error in its file (CameraStore). */
public class CameraStoreTest {

    @After
    public void asBefore() { FieldFix.setLearned(RobotConstants.LL_READS_FAR_IN, 0, RobotConstants.LL_READS_HIGH_IN); }

    @Test
    public void readsWhatItWrote() {
        assertTrue(CameraStore.read(CameraStore.text(new double[]{2.35, Math.toRadians(-2.5), -0.71})));
        assertTrue(FieldFix.describeError(), FieldFix.describeError().contains("+2.4 in, -2.5 deg") || FieldFix.describeError().contains("+2.3 in, -2.5 deg"));
    }

    @Test
    public void nothingFromABrokenFile() {
        FieldFix.setLearned(1.5, 0, -0.7);
        String was = FieldFix.describeError();
        for (String text : new String[]{"", "readsTooFarIn=2\n", "readsTooFarIn=2\nturnedDeg=NaN\ntagsTooHighIn=0\n",
                "readsTooFarIn=40\nturnedDeg=0\ntagsTooHighIn=0\n", "readsTooFarIn=x\nturnedDeg=0\ntagsTooHighIn=0\n"}) {
            assertFalse(text, CameraStore.read(text));
            assertTrue(was.equals(FieldFix.describeError()));
        }
    }
}
