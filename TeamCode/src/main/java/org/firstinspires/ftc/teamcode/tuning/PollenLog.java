package org.firstinspires.ftc.teamcode.tuning;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * PER-POLLEN SPEED LOG: one row per pollen of every burst, and one row per pollen of every
 * gamepad 2 report. Robot: /sdcard/FIRST/data/33541_pollen_YYYYMMDD_HHMMSS.csv. Every row is
 * flushed at once, so tools/live_watch.py can follow it live over adb.
 *
 * Columns: t,kind,burst,pollen,aim,trim,exit,gap_ms,wait_ms,lead_ms,volts,target,result,early_ms
 *   kind     POLLEN (written when the burst ends), REPORT (result = IN / LOW / HIGH / MISS / ---),
 *            UNDO (the report of that burst was taken back)
 *   aim      the speed this pollen was aimed at (rpm, as the robot reads it)
 *   trim     its per-pollen trim (NaN: per-pollen control off)
 *   exit     the speed it really left at (rpm right before its hit; NaN: not seen)
 *   gap_ms   ms since the pollen before it (pollen 1: since the supply started)
 *   wait_ms  ms the supply held it so the flywheel could get to its aim (NaN: not held)
 *   lead_ms  ms from the supply letting it go to its hit being seen (~60 ms after it touched the
 *            roller; RobotConstants.POLLEN_TRAVEL_S of travel minus what the line moved since the last touch)
 *   early_ms ms the supply stopped before this pollen's hit was sure: on a likely touch (POLLEN_EARLY_STOP) or ahead,
 *            when it must have touched (POLLEN_STOP_MARGIN_S). NaN: it did not; pollen 4 never has one
 *   range    in from the robot centre to the cell's opening, bearing = deg off the way it faces, when
 *            the speed followed the distance (NaN: it didn't); dist_rpm = what that added to the aim
 *   takes    AutoAdjust: what it reckons one pollen takes (rpm), push = the flywheel's strength (1 = as calibrated),
 *            extra = rpm this pollen's supply waits for on top
 *   left_range, left_bearing   where the robot was when this pollen left (range and bearing: when the burst began)
 *   to, left   how fast it drove then: at the hive (- = away from it) and to the left of it (in/s, DrivingShot; 0 = it stood)
 */
public class PollenLog {

    public static final String PREFIX = "33541_pollen_";
    public static final String HEADER = "t,kind,burst,pollen,aim,trim,exit,gap_ms,wait_ms,lead_ms,volts,target,result,early_ms,range,bearing,dist_rpm,takes,push,extra,left_range,left_bearing,to,left";

    private final File file;
    private BufferedWriter out;

    public PollenLog(File dir) {
        //noinspection ResultOfMethodCallIgnored
        dir.mkdirs();
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        file = new File(dir, PREFIX + stamp + ".csv");
        try {
            out = new BufferedWriter(new FileWriter(file));
            out.write(HEADER);
            out.newLine();
            out.flush();
        } catch (IOException e) {
            out = null;
        }
    }

    public void pollen(double t, int burst, int pollen, double aim, double trim, double exit,
                       double gapMs, double waitMs, double leadMs, double volts, double target, double earlyMs,
                       double range, double bearing, double distanceRpm, double takes, double push, double extra, double[] leftAt) {
        write(String.format(Locale.US, "%.3f,POLLEN,%d,%d,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.2f,%.0f,,%.0f,%.1f,%.0f,%.0f,%.0f,%.3f,%.0f,%.1f,%.0f,%.1f,%.1f",
                t, burst, pollen, aim, trim, exit, gapMs, waitMs, leadMs, volts, target, earlyMs, range, bearing, distanceRpm,
                takes, push, extra, leftAt == null ? Double.NaN : leftAt[0], leftAt == null ? Double.NaN : leftAt[1],
                leftAt == null ? Double.NaN : leftAt[2], leftAt == null ? Double.NaN : leftAt[3]));
    }

    public void report(double t, int burst, BallReport.Status[] st) {
        for (int k = 0; k < st.length; k++) {
            write(String.format(Locale.US, "%.3f,REPORT,%d,%d,,,,,,,,,%s,", t, burst, k + 1, st[k].label));
        }
    }

    public void undo(double t, int burst) {
        write(String.format(Locale.US, "%.3f,UNDO,%d,,,,,,,,,,,", t, burst));
    }

    private void write(String line) {
        if (out == null) return;
        try {
            out.write(line);
            out.newLine();
            out.flush();
        } catch (IOException e) {
            close();
        }
    }

    public void close() {
        if (out == null) return;
        try {
            out.close();
        } catch (IOException ignored) {
            // nothing more to do
        }
        out = null;
    }

    public File getFile() { return file; }
}
