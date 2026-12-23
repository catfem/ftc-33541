package org.firstinspires.ftc.teamcode.tuning;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * CSV log of every shooter loop (and every gamepad 2 report), for the calibration
 * ({@link ShooterCalibrator}) and to look at bursts on a PC.
 * Robot: /sdcard/FIRST/data/33541_shooter_YYYYMMDD_HHMMSS.csv  (pull with
 *   adb pull /sdcard/FIRST/data/  to look at it in Excel / Sheets).
 *
 * Columns:
 *   t        seconds since start
 *   stage    TELEOP, or STEP / HOLD / BURST in the shooter test, or
 *            REPORT_burst<n>_<IN/LOW/...> on the loop a gamepad 2 report was submitted
 *   power    shooter motor power applied (0..1)
 *   volts    battery
 *   rpm      flywheel RPM
 *   target   target RPM (0 = off)
 *   feeding  1 = a burst is feeding (also during its supply stops)
 *   burst    burst number (1, 2, ...) while a burst is live, else 0
 *   hits     pollen hits so far in this burst
 *   exit     flywheel RPM right before the last hit (= that pollen's speed)
 *   aim      planned speed for the next pollen (NaN when not planning)
 *   dist     1 = pollen touching the flywheel (not motor data)
 *   gap      ms between the last detected pollen and the one before
 *   supply   what the supply motor does: 1 = forward, 0 = stopped, -1 = reverse (2 = forward slow: old logs only)
 *   intake   the intake's power: in a burst, the short push for the last pollen
 *   cam_x, cam_y, cam_deg  where the last picture of the hive's tags alone puts the robot (in, deg)   cam_high  how much too high they look (in)
 *   cam_tags how many (0 = none now)   on_field  1 = x, y and heading are the place on the field, 0 = counted from INIT
 */
public class ShooterLog {

    public static final String PREFIX = "33541_shooter_";
    /** gap = ms between the last detected pollen and the one before (pollen 1: since the supply started). */
    public static final String HEADER = "t,stage,power,volts,rpm,target,feeding,burst,hits,exit,aim,dist,gap,supply"
            + ",vread,amps,x,y,heading,drive,supply_rpm,supply_power,cmd_forward,cmd_right,cmd_turn"
            + ",turn_rate,vx,vy,pp_vx,pp_vy,predict_x,predict_y,wall_x,wall_y"
            + ",color_near,color_red,color_green,color_blue,balls,intake"
            + ",cam_x,cam_y,cam_deg,cam_high,cam_tags,on_field";

    // Extra columns (20 Dec 2026), set by setExtra() before log(); NaN / "" when not set:
    // vread = last real battery reading (volts = the corrected estimate), amps = battery current
    // the robot can see (drive + flywheel), x / y in, heading deg, drive = drive state.
    private double xVread = Double.NaN, xAmps = Double.NaN, xX = Double.NaN, xY = Double.NaN, xH = Double.NaN;
    private String xDrive = "";
    private double xSupplyRpm = Double.NaN, xSupplyPower = Double.NaN, xIntake = Double.NaN;

    private double xForward = Double.NaN, xRight = Double.NaN, xTurn = Double.NaN;

    /** Drive power sent (-1 to 1; + = forward, right, clockwise) (22 Dec 2026), before log(). */
    public void setDrive(double forward, double right, double turn) {
        xForward = forward;
        xRight = right;
        xTurn = turn;
    }

    private double[] xSpeeds = {Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN};

    /** Localizer.getSpeeds() (22 Dec 2026), before log(): are the Pinpoint's own speeds as good as the counted ones? */
    public void setSpeeds(double[] speeds) { xSpeeds = speeds; }

    private double[] xFixes = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};

    /** Localizer.getFixes() (22 Dec 2026), before log(): how much of x and y the pods didn't count (in, odometry frame). */
    public void setFixes(double[] fixes) { xFixes = fixes; }

    private double[] xCamera = {Double.NaN, Double.NaN, Double.NaN, Double.NaN, 0, 0};

    /** Localizer.getCamera() (23 Dec 2026), before log(). */
    public void setCamera(double[] camera) { xCamera = camera; }

    private int[] xColor = null;
    private int xBalls = 0;

    /** BallSensor.getReading() (null = not reading: 0s) and how many balls are in the robot (22 Dec 2026), before log(). */
    public void setBalls(int[] reading, int balls) {
        xColor = reading;
        xBalls = balls;
    }

    /** Supply motor speed and power (22 Dec 2026), and the intake's power (23 Dec), before log(). */
    public void setSupply(double rpm, double power, double intakePower) {
        xIntake = intakePower;
        xSupplyRpm = rpm;
        xSupplyPower = power;
    }

    public void setExtra(double vread, double amps, double x, double y, double headingDeg, String drive) {
        xVread = vread; xAmps = amps; xX = x; xY = y; xH = headingDeg;
        xDrive = drive == null ? "" : drive.replace(',', ';');
    }

    private final File file;
    private BufferedWriter out;
    private int lines = 0;
    private long lastFlushNs = System.nanoTime();

    public ShooterLog(File dir) {
        //noinspection ResultOfMethodCallIgnored
        dir.mkdirs();
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        file = new File(dir, PREFIX + stamp + ".csv");
        try {
            out = new BufferedWriter(new FileWriter(file), 1 << 16);
            out.write(HEADER);
            out.newLine();
        } catch (IOException e) {
            out = null;
        }
    }

    public void log(double t, String stage, double power, double volts, double rpm, double target,
                    boolean feeding, int burst, int hits, double exit, double aim, boolean disturbed, double gapMs,
                    int supply) {
        if (out == null) return;
        try {
            out.write(String.format(Locale.US, "%.4f,%s,%.4f,%.3f,%.1f,%.0f,%d,%d,%d,%.1f,%.1f,%d,%.0f,%d"
                            + ",%.3f,%.2f,%.2f,%.2f,%.1f,%s,%.0f,%.2f,%.2f,%.2f,%.2f,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f"
                            + ",%d,%d,%d,%d,%d,%.2f,%.2f,%.2f,%.1f,%.2f,%.0f,%.0f",
                    t, stage, power, volts, rpm, target, feeding ? 1 : 0, burst, hits,
                    exit, aim, disturbed ? 1 : 0, gapMs, supply, xVread, xAmps, xX, xY, xH, xDrive,
                    xSupplyRpm, xSupplyPower, xForward, xRight, xTurn,
                    xSpeeds[0], xSpeeds[1], xSpeeds[2], xSpeeds[3], xSpeeds[4],
                    xFixes[0], xFixes[1], xFixes[2], xFixes[3], xColor == null ? 0 : xColor[0], xColor == null ? 0 : xColor[1],
                    xColor == null ? 0 : xColor[2], xColor == null ? 0 : xColor[3], xBalls, xIntake,
                    xCamera[0], xCamera[1], xCamera[2], xCamera[3], xCamera[4], xCamera[5]));
            out.newLine();
            lines++;
            // Flush twice a second (and at once for a report) so a PC can follow it live over adb.
            long now = System.nanoTime();
            if (now - lastFlushNs > 500_000_000L || stage.startsWith("REPORT")) {
                out.flush();
                lastFlushNs = now;
            }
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

    public boolean isOk() { return out != null; }
    public File getFile() { return file; }
    public int getLines() { return lines; }

    /** Newest 33541_shooter_*.csv in dir, or null. */
    public static File latest(File dir) {
        File[] files = dir.listFiles();
        if (files == null) return null;
        File best = null;
        for (File f : files) {
            String n = f.getName();
            if (!n.startsWith(PREFIX) || !n.endsWith(".csv")) continue;
            // Names sort by time (yyyyMMdd_HHmmss); the robot clock can be wrong, so use both.
            if (best == null || f.lastModified() > best.lastModified()
                    || (f.lastModified() == best.lastModified() && n.compareTo(best.getName()) > 0)) {
                best = f;
            }
        }
        return best;
    }
}
