package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.RobotConstants;

import java.io.File;
import java.util.Locale;

/**
 * Saved odometry setup on the Robot Controller (FIRST/settings/33541_odometry.txt): which drive
 * ports' encoder plugs have the two pods, which way they count, where they sit, and the IMU's
 * sign. Written ONLY by the "33541 Odometry Setup" OpMode (the team runs it on purpose); read
 * when the robot starts. Nothing else changes it.
 */
public final class OdometryStore {

    private static final String FILE_NAME = "33541_odometry.txt";

    /** false = never touch the file (PC tests). */
    public static boolean persist = true;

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
            boolean ports = false;
            for (String line : ReadWriteFile.readFile(f).split("\n")) {
                String[] kv = line.trim().split("=");
                if (kv.length != 2) continue;
                String k = kv[0].trim(), s = kv[1].trim();
                if (k.equals("forwardPort"))  { RobotConstants.ODO_FORWARD_PORT = s; ports = true; continue; }
                if (k.equals("sidewaysPort")) { RobotConstants.ODO_SIDEWAYS_PORT = s; continue; }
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
                    case "imuSign":         RobotConstants.IMU_SIGN = Math.signum(v); break;
                    default: break;
                }
            }
            return ports;
        } catch (RuntimeException e) {
            return false;
        }
    }

    public static boolean save() {
        if (!persist) return true;
        try {
            ReadWriteFile.writeFile(file(), String.format(Locale.US,
                    "forwardPort=%s\nsidewaysPort=%s\nforwardSign=%s\nsidewaysSign=%s\n"
                            + "forwardLeftMm=%s\nsidewaysAheadMm=%s\nimuSign=%s\n",
                    RobotConstants.ODO_FORWARD_PORT, RobotConstants.ODO_SIDEWAYS_PORT,
                    RobotConstants.ODO_FORWARD_SIGN, RobotConstants.ODO_SIDEWAYS_SIGN,
                    RobotConstants.ODO_FORWARD_LEFT_MM, RobotConstants.ODO_SIDEWAYS_AHEAD_MM,
                    RobotConstants.IMU_SIGN));
            return true;
        } catch (RuntimeException e) {
            return false;
        }
    }
}
