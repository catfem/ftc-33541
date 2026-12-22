package org.firstinspires.ftc.teamcode.tuning;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * CSV log of a driven path (33541 Auto: Drive Path), every loop: /sdcard/FIRST/data/33541_path_<time>.csv.
 * Field inches and degrees; speeds in/s; powers -1 to 1, + = forward, left, turning left; wanted = asked speed along the path;
 * done = share of the path, off = inches off it. doing = what the intake and the shooter do (PathEvents.describe), rpm and aim = the
 * flywheel's speed and what the next pollen should get, hits = pollen counted in this burst, balls = what the color sensor counts.
 */
public class PathLog {

    private BufferedWriter out;

    public PathLog(File dir) {
        //noinspection ResultOfMethodCallIgnored
        dir.mkdirs();
        String name = "33541_path_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + ".csv";
        try {
            out = new BufferedWriter(new FileWriter(new File(dir, name)), 1 << 16);
            out.write("t,state,done,off,x,y,heading,target_x,target_y,target_heading,wanted,v_forward,v_left,turn_rate,"
                    + "forward,left,turn,volts,predict_x,predict_y,wall_x,wall_y,doing,rpm,aim,hits,balls\n");
        } catch (IOException e) {
            out = null;                                  // no log: drive anyway
        }
    }

    public void log(double t, String state, double done, double off, double[] pose, double[] target, double wanted,
                    double vf, double vl, double w, double[] power, double volts, double[] fixes,
                    String doing, double rpm, double aim, int hits, int balls) {
        if (out == null) return;
        try {
            out.write(String.format(Locale.US, "%.3f,%s,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%s,%.0f,%.0f,%d,%d\n",
                    t, state, done, off, pose[0], pose[1], Math.toDegrees(pose[2]), target[0], target[1], Math.toDegrees(target[2]), wanted,
                    vf, vl, w, power[0], power[1], power[2], volts, fixes[0], fixes[1], fixes[2], fixes[3], doing, rpm, aim, hits, balls));
        } catch (IOException e) {
            out = null;
        }
    }

    public void close() {
        if (out == null) return;
        try {
            out.close();
        } catch (IOException ignored) { }
        out = null;
    }
}
