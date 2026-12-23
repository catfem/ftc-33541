package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.RobotConstants;

import java.io.File;
import java.io.IOException;
import java.util.Locale;

/**
 * Saved odometry setup on the Robot Controller (FIRST/settings/33541_odometry.txt): which way
 * the two pods on the goBILDA Pinpoint count and where they sit. Written ONLY by the "33541
 * Odometry Setup" OpMode (the team runs it on purpose); read when the robot starts. Nothing else
 * changes it.
 *
 * Any setup is used (team, 22 Dec 2026). Which way a pod counts and which way the motors drive must agree,
 * or the counter hit drives away from its spot (towards the push) instead of back. Only "setup=pinpoint3"
 * with "directions=checked" (measured with the drive motors on 22 Dec or later) is sure of that. The older
 * files ("pinpoint": sideways pod guessed from the CAD, "pinpoint2": pushed by hand, before the drive motors
 * were rewired) and a setup saved "as it is" on a bad floor are not: PodDirections checks them against the
 * motors in the first moments of driving, and the counter hit waits for that.
 */
public final class OdometryStore {

    private static final String FILE_NAME = "33541_odometry.txt";

    /** false = never touch the file (PC tests). */
    public static boolean persist = true;
    /** The setup made sure which way the pods count (false: an old or a rough one). */
    public static boolean checked = false;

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
            boolean pinpoint = false, sure = true;
            checked = false;
            for (String line : ReadWriteFile.readFile(f).split("\n")) {
                String[] kv = line.trim().split("=");
                if (kv.length != 2) continue;
                String k = kv[0].trim(), s = kv[1].trim();
                if (k.equals("setup")) { pinpoint = s.startsWith("pinpoint"); sure &= s.equals("pinpoint3"); continue; }
                if (k.equals("directions")) { sure &= s.equals("checked"); continue; }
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
            checked = pinpoint && sure;
            return pinpoint;
        } catch (RuntimeException e) {
            return false;
        }
    }

    public static boolean save() {
        if (!persist) return true;
        try {
            // OrThrow: writeFile() only logs a full storage, and this would then say "saved"
            ReadWriteFile.writeFileOrThrow(file(), String.format(Locale.US,
                    "setup=pinpoint3\ndirections=%s\nforwardSign=%s\nsidewaysSign=%s\nforwardLeftMm=%s\nsidewaysAheadMm=%s\n",
                    checked ? "checked" : "unchecked", RobotConstants.ODO_FORWARD_SIGN, RobotConstants.ODO_SIDEWAYS_SIGN,
                    RobotConstants.ODO_FORWARD_LEFT_MM, RobotConstants.ODO_SIDEWAYS_AHEAD_MM));
            return true;
        } catch (IOException | RuntimeException e) {
            return false;
        }
    }
}
