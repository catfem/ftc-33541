package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.tuning.ShooterGainStore;
import org.firstinspires.ftc.teamcode.tuning.ShotWindow;

import java.io.File;
import java.util.Locale;
import java.util.concurrent.Executor;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * How much faster (+) or slower (-) the flywheel must turn from a spot than with the robot's back
 * against the wall, straight at the hive. The scoring window (ShotWindow) was learned there, so at
 * the wall this is 0 and the burst is the tuned one.
 *
 *   rpm(range, bearing) = the simulated table (SimShotDatabase.LOWEST, HIGHEST) + what the reports taught
 *
 * The table is sure to ~100 rpm from 32 in out to the wall, but only to ~350 rpm closer than 30 in (the
 * launch angle is not measured). So a gamepad 2 report of a burst shot AWAY from the wall teaches the
 * distance it was shot from: DISTANCE_LEARN_RPM up when all of it was LOW, down when all was HIGH,
 * fading out 8 in nearer and farther. It never moves the wall window, and a wall report never
 * moves this. What a shot from the side teaches about the wall's own distance (48-52 in) counts only from the side: from
 * 10 deg on, all of it from 20 deg. Saved in FIRST/settings/33541_shot_distance.txt. Nothing is learned without a report.
 *
 * Range (in) from the robot centre to the middle of the raised cell's opening; bearing (deg) from
 * the way the opening faces.
 */
public class DistanceSpeed {

    public static final String FILE_NAME = "33541_shot_distance.txt";
    private static final double NODE_R0 = 24, NODE_STEP = 4, REACH_IN = 8, MAX_LEARNED = 600;
    private static final int NODES = 13;                 // 24-72 in

    private final double[] learned = new double[NODES];
    private double[] before = null;

    /** Close enough to where the scoring window was learned to teach that window. */
    public static boolean atWall(double range, double bearing) {
        return Math.abs(range - SimShotDatabase.WALL_RANGE_IN) <= 4 && Math.abs(bearing) <= 20;
    }

    /**
     * Rpm to add to the wall's speeds here: how far the middle of the window that scores has moved, plus what the reports
     * taught. It fades out to 0 where nothing goes in: beside or behind the cell (70 to 80 deg), under it (26 to 18 in) and far
     * away (66 to 74 in). The flywheel then doesn't race while driving there, and when the robot thinks it shoots from there,
     * its position is wrong (23 Dec: INIT in the middle of the field) and the wall's speeds are the better guess.
     */
    public double rpm(double range, double bearing) {
        double f = inFront(range, bearing);
        return f <= 0 ? 0 : f * ((table(SimShotDatabase.LOWEST, range, bearing) + table(SimShotDatabase.HIGHEST, range, bearing)) / 2 + learned(range, bearing));
    }

    /**
     * How much farther in than at the wall each edge of that window is (rpm; less than 0: it is wider). The opening is a house
     * with a sloped roof: from the side it looks narrower and its roof comes down.
     */
    public double narrower(double range, double bearing) {
        double f = inFront(range, bearing);
        return f <= 0 ? 0 : f * (table(SimShotDatabase.LOWEST, range, bearing) - table(SimShotDatabase.HIGHEST, range, bearing)) / 2;
    }

    private static double inFront(double range, double bearing) {
        return Double.isNaN(range + bearing) ? 0 : clamp((80 - Math.abs(bearing)) / 10, 1) * clamp((range - 18) / 8, 1) * clamp((74 - range) / 8, 1);
    }

    private static double table(short[][] t, double range, double bearing) {
        double r = clamp((range - SimShotDatabase.SPEED_R0) / SimShotDatabase.SPEED_R_STEP, t.length - 1);
        double b = clamp((bearing - SimShotDatabase.SPEED_B0) / SimShotDatabase.SPEED_B_STEP, t[0].length - 1);
        int i = Math.min((int) r, t.length - 2), j = Math.min((int) b, t[0].length - 2);
        double u = r - i, v = b - j;
        return (1 - u) * ((1 - v) * t[i][j] + v * t[i][j + 1]) + u * ((1 - v) * t[i + 1][j] + v * t[i + 1][j + 1]);
    }

    /** The reports' part here. */
    double learned(double range, double bearing) {
        double r = clamp((range - NODE_R0) / NODE_STEP, NODES - 1);
        int i = Math.min((int) r, NODES - 2);
        double a = node(i, bearing);
        return a + (r - i) * (node(i + 1, bearing) - a);
    }

    /** At the wall's distance the reports' part is only for shots from the side: straight on the scoring window has it all. */
    private double node(int i, double bearing) {
        return atWall(NODE_R0 + i * NODE_STEP, 0) ? learned[i] * clamp((Math.abs(bearing) - 10) / 10, 1) : learned[i];
    }

    /** One report of a burst shot from here. Returns the change here (rpm). */
    public double learn(double range, double bearing, int[] codes) {
        before = learned.clone();
        int reported = 0, up = 0;
        for (int c : codes) {
            if (c != ShotWindow.IN && c != ShotWindow.LOW && c != ShotWindow.HIGH) continue;
            reported++;
            if (c == ShotWindow.LOW) up++;
            else if (c == ShotWindow.HIGH) up--;
        }
        if (reported == 0) return 0;
        double was = learned(range, bearing);
        for (int i = 0; i < NODES; i++) {
            double r = NODE_R0 + i * NODE_STEP, weight = 1 - Math.abs(r - range) / REACH_IN;
            if (weight <= 0 || atWall(r, bearing)) continue;   // straight on the wall belongs to the scoring window
            double next = learned[i] + weight * DISTANCE_LEARN_RPM * up / reported;
            learned[i] = Math.max(-MAX_LEARNED, Math.min(MAX_LEARNED, next));
        }
        return learned(range, bearing) - was;
    }

    /** Takes back the last learn(). */
    public void undoLast() {
        if (before != null) System.arraycopy(before, 0, learned, 0, NODES);
        before = null;
    }

    private static double clamp(double v, double max) {
        return Math.max(0, Math.min(max, v));
    }

    // ------------------------------------------------------------------ the file

    private static File file() {
        return AppUtil.getInstance().getSettingsFile(FILE_NAME);
    }

    public void load() {
        if (!ShooterGainStore.persist) return;
        try {
            File f = file();
            if (!f.exists()) return;
            for (String line : ReadWriteFile.readFile(f).split("\n")) {
                String[] p = line.trim().split("\\s+");
                if (p.length != 3 || !p[0].equals("in")) continue;
                try {
                    double i = (Double.parseDouble(p[1]) - NODE_R0) / NODE_STEP, v = Double.parseDouble(p[2]);
                    if (i >= 0 && i < NODES && i == Math.rint(i) && Math.abs(v) <= MAX_LEARNED) learned[(int) i] = v;
                } catch (NumberFormatException ignored) {
                    // skip a broken line
                }
            }
        } catch (RuntimeException ignored) {
            // corrupt file: the table alone
        }
    }

    /** Saves it as it is now; the writer does the writing (BurstController: not in the drive loop). */
    public void save(Executor writer) {
        if (!ShooterGainStore.persist) return;
        StringBuilder sb = new StringBuilder("# rpm the reports added at each distance (in) from the cell\n");
        for (int i = 0; i < NODES; i++)
            sb.append(String.format(Locale.US, "in %.0f %.1f\n", NODE_R0 + i * NODE_STEP, learned[i]));
        writer.execute(() -> {
            try {
                ReadWriteFile.writeFile(file(), sb.toString());
            } catch (RuntimeException ignored) {
                // can't save: keep going
            }
        });
    }
}
