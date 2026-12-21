package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.RobotConstants;

import java.io.File;
import java.util.Locale;

/**
 * Saved odometry setup on the Robot Controller (FIRST/settings/33541_odometry.txt): which way
 * the two pods on the goBILDA Pinpoint count and where they sit. Written ONLY by the "33541
 * Odometry Setup" OpMode (the team runs it on purpose); read when the robot starts. Nothing else
 * changes it.
 *
 * "setup=pinpoint2" (21 Dec 2026): both pods' directions measured by a push. An older file
 * ("setup=pinpoint") took the sideways pod's direction from the CAD, and if the CAD guess is wrong
 * a sideways push reads backwards: the counter hit then drives away from its spot (towards the
 * push) instead of back. An old file is NOT used: no position until the setup is run again.
 */
public final class OdometryStore {

    private static final String FILE_NAME = "33541_odometry.txt";

    /** false = never touch the file (PC tests). */
    public static boolean persist = true;
    /** The saved setup is the old one (sideways direction not measured): run the setup again. */
    public static boolean oldSetup = false;

    private OdometryStore() {}

    private static File file() {
        return AppUtil.getInstance().getSettingsFile(FILE_NAME);
    }

    /** Loads the saved setup into RobotConstants. Returns false if there is none. */
    public static boolean load() {
        if (!persist) return false;
        try {
            File f = file();
            if (!f.exists()) return false;
            boolean pinpoint = false;
            oldSetup = false;
            for (String line : ReadWriteFile.readFile(f).split("\n")) {
                String[] kv = line.trim().split("=");
                if (kv.length != 2) continue;
                String k = kv[0].trim(), s = kv[1].trim();
                if (k.equals("setup")) { pinpoint = s.equals("pinpoint2"); oldSetup = s.equals("pinpoint"); continue; }
                double v;
                try {
                    v = Double.parseDouble(s);
                } catch (NumberFormatException e) {
                    continue;
                }
                if (Double.isNaN(v) || Double.isInfinite(v)) continue;
                switch (k) {
                    case "forwardSign":     RobotConstants.ODO_FORWARD_SIGN = Math.signum(v); break;
                    case "sidewaysSign":    RobotConstants.ODO_SIDEWAYS_SIGN = Math.signum(v); break;
                    case "forwardLeftMm":   RobotConstants.ODO_FORWARD_LEFT_MM = v; break;
                    case "sidewaysAheadMm": RobotConstants.ODO_SIDEWAYS_AHEAD_MM = v; break;
                    default: break;                      // (old files: gyroSign = the removed navX)
                }
            }
            return pinpoint;
        } catch (RuntimeException e) {
            return false;
        }
    }

    public static boolean save() {
        if (!persist) return true;
        try {
            ReadWriteFile.writeFile(file(), String.format(Locale.US,
                    "setup=pinpoint2\nforwardSign=%s\nsidewaysSign=%s\nforwardLeftMm=%s\nsidewaysAheadMm=%s\n",
                    RobotConstants.ODO_FORWARD_SIGN, RobotConstants.ODO_SIDEWAYS_SIGN,
                    RobotConstants.ODO_FORWARD_LEFT_MM, RobotConstants.ODO_SIDEWAYS_AHEAD_MM));
            return true;
        } catch (RuntimeException e) {
            return false;
        }
    }
}
