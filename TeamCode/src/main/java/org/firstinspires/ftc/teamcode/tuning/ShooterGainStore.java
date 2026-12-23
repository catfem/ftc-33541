package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.RobotConstants;

import java.io.File;
import java.io.IOException;
import java.util.Locale;

/**
 * Saved shooter settings on the Robot Controller (FIRST/settings/33541_shooter_pidf.txt):
 * flywheel model, PIDF gains, A / Y speeds, start boost, burst gap and the per-pollen trims.
 * Read when the robot starts; written by the shooter calibration (ShooterCalibrator.apply) and
 * when the driver changes a pollen's trim (gamepad 2 dpad up / down).
 * Keys from older versions (trims, corrections, timing, waits ...) are ignored.
 */
public final class ShooterGainStore {

    private static final String FILE_NAME = "33541_shooter_pidf.txt";

    /** false = never touch the file (PC simulation / tests). */
    public static boolean persist = true;

    private ShooterGainStore() {}

    private static File file() {
        return AppUtil.getInstance().getSettingsFile(FILE_NAME);
    }

    /** Loads saved values into RobotConstants. Returns false if there is no valid saved file. */
    public static boolean load() {
        if (!persist) return false;
        try {
            File f = file();
            if (!f.exists()) return false;
            boolean any = false;
            for (String line : ReadWriteFile.readFile(f).split("\n")) {
                String[] kv = line.trim().split("=");
                if (kv.length != 2) continue;
                double v;
                try {
                    v = Double.parseDouble(kv[1].trim());
                } catch (NumberFormatException e) {
                    continue;
                }
                if (Double.isNaN(v) || Double.isInfinite(v)) continue;
                switch (kv[0].trim()) {
                    case "kP": RobotConstants.SHOOTER_KP = v; break;
                    case "kI": RobotConstants.SHOOTER_KI = v; break;
                    case "kD": RobotConstants.SHOOTER_KD = v; break;
                    case "kF": RobotConstants.SHOOTER_KF = v; break;
                    case "kS": RobotConstants.SHOOTER_KS = v; break;
                    case "nearRpm": RobotConstants.SHOOTER_NEAR_RPM = v; break;
                    case "farRpm":  RobotConstants.SHOOTER_FAR_RPM = v; break;
                    case "modelA": RobotConstants.MODEL_A = v; break;
                    case "modelB": RobotConstants.MODEL_B = v; break;
                    case "modelC": RobotConstants.MODEL_C = v; break;
                    case "startBoost": RobotConstants.BURST_START_BOOST_RPM = v; break;
                    case "gap": RobotConstants.BURST_GAP_S = v; break;
                    case "pollenTrim1": RobotConstants.POLLEN_TRIM_RPM[0] = v; break;
                    case "pollenTrim2": RobotConstants.POLLEN_TRIM_RPM[1] = v; break;
                    case "pollenTrim3": RobotConstants.POLLEN_TRIM_RPM[2] = v; break;
                    case "pollenTrim4": RobotConstants.POLLEN_TRIM_RPM[3] = v; break;
                    default: continue;   // old / unknown key
                }
                any = true;
            }
            return any;
        } catch (RuntimeException e) {
            return false; // corrupt file: keep current values
        }
    }

    public static boolean save() {
        if (!persist) return true;
        try {
            // OrThrow: writeFile() only logs a full storage, and this would then say "saved"
            ReadWriteFile.writeFileOrThrow(file(), String.format(Locale.US,
                    "kP=%s\nkI=%s\nkD=%s\nkF=%s\nkS=%s\nnearRpm=%s\nfarRpm=%s\n"
                            + "modelA=%s\nmodelB=%s\nmodelC=%s\nstartBoost=%s\ngap=%s\n"
                            + "pollenTrim1=%s\npollenTrim2=%s\npollenTrim3=%s\npollenTrim4=%s\n",
                    RobotConstants.SHOOTER_KP, RobotConstants.SHOOTER_KI, RobotConstants.SHOOTER_KD,
                    RobotConstants.SHOOTER_KF, RobotConstants.SHOOTER_KS,
                    RobotConstants.SHOOTER_NEAR_RPM, RobotConstants.SHOOTER_FAR_RPM,
                    RobotConstants.MODEL_A, RobotConstants.MODEL_B, RobotConstants.MODEL_C,
                    RobotConstants.BURST_START_BOOST_RPM, RobotConstants.BURST_GAP_S,
                    RobotConstants.POLLEN_TRIM_RPM[0], RobotConstants.POLLEN_TRIM_RPM[1],
                    RobotConstants.POLLEN_TRIM_RPM[2], RobotConstants.POLLEN_TRIM_RPM[3]));
            return true;
        } catch (IOException | RuntimeException e) {
            return false;
        }
    }
}
