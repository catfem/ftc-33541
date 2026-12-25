package org.firstinspires.ftc.teamcode.tuning;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.FieldFix;

import java.io.File;
import java.io.IOException;
import java.util.Locale;

/**
 * The camera's own error, as learned with the robot's back on the wall at INIT (FieldFix), on the Robot Controller:
 * FIRST/settings/33541_camera_dec25.txt. Without the file the measured numbers count (LL_READS_*).
 */
public final class CameraStore {

    private static final String FILE_NAME = "33541_camera_dec25.txt";        // (33541_camera.txt: learned one-sided, 3 in wrong)
    /** false = never touch the file (PC tests). */
    public static boolean persist = true;

    private CameraStore() {}

    private static File file() { return SafeFile.settings(FILE_NAME); }

    public static void load() {
        if (!persist) return;
        try {
            read(SafeFile.read(file()));
        } catch (IOException | RuntimeException ignored) {
            // the numbers it has
        }
    }

    /** Saves what was learned since the last call, if anything was. */
    public static void saveLearned() {
        double[] v = FieldFix.takeLearned();
        if (v == null || !persist) return;
        try {
            SafeFile.write(file(), text(v));
        } catch (IOException | RuntimeException ignored) {
            // it counts until the robot is switched off
        }
    }

    static String text(double[] v) {
        return String.format(Locale.US, "readsTooFarIn=%.2f\nturnedDeg=%.2f\ntagsTooHighIn=%.2f\n", v[0], Math.toDegrees(v[1]), v[2]);
    }

    /** All three numbers, and possible ones, or none of them. */
    static boolean read(String text) {
        double far = Double.NaN, deg = Double.NaN, high = Double.NaN;
        for (String line : text.split("\n")) {
            String[] kv = line.trim().split("=");
            if (kv.length != 2) continue;
            double v;
            try {
                v = Double.parseDouble(kv[1].trim());
            } catch (NumberFormatException e) {
                continue;
            }
            if (kv[0].trim().equals("readsTooFarIn")) far = v;
            if (kv[0].trim().equals("turnedDeg")) deg = v;
            if (kv[0].trim().equals("tagsTooHighIn")) high = v;
        }
        if (!(Math.abs(far) <= RobotConstants.LL_TOO_FAR_IN && Math.abs(deg) <= RobotConstants.LL_START_DEG && Math.abs(high) <= RobotConstants.LL_HEIGHT_IN)) return false;
        FieldFix.setLearned(far, Math.toRadians(deg), high);
        return true;
    }
}
