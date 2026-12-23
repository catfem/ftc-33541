package org.firstinspires.ftc.teamcode.calib;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.control.FlywheelModel;
import org.firstinspires.ftc.teamcode.tuning.AutoAdjust;
import org.firstinspires.ftc.teamcode.tuning.OdometryStore;
import org.firstinspires.ftc.teamcode.tuning.ShooterGainStore;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.charset.Charset;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;
import java.util.Set;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * What "33541: Auto Calibrate" measured (FIRST/settings/33541_calibration.txt), and the way back.
 *
 *  - The odometry's and the flywheel's numbers go in the files they always had. The rest are numbers from RobotConstants.java: here the
 *    measured one is kept TOGETHER WITH the number the code had. Whoever changes that number in the code later wins: the
 *    measured one is then no longer used.
 *  - Before anything is saved, the old numbers go into 33541_before_calibration.txt. undo() puts them back, and undo() again takes the
 *    calibration's again. Only the numbers that calibration changed: what gamepad 2's reports taught the shooter since then stays.
 */
public final class CalibrationStore {

    private static final String OWN = "33541_calibration.txt", BEFORE = "33541_before_calibration.txt";
    private static final Charset UTF8 = Charset.forName("UTF-8");
    private static final String CODE = "code";                           // the number of RobotConstants.java, whatever it is by then

    /** Only the PC tests set it: their own folder. */
    static File folder = null;
    private static final Map<Item, Double> saved = new EnumMap<>(Item.class);
    private static final List<String> outdated = new ArrayList<>();

    private CalibrationStore() { }

    private static File file(String name) { return folder != null ? new File(folder, name) : AppUtil.getInstance().getSettingsFile(name); }

    /** At INIT, before any part of the robot is made: the measured numbers, else those of RobotConstants.java. */
    public static void load() {
        for (Item i : Item.values()) if (i.home == Item.Home.OTHER) i.set(i.code);
        saved.clear();
        outdated.clear();
        if (folder == null && !OdometryStore.persist) return;            // PC tests
        try {
            for (String line : read(OWN).split("\n")) {
                String[] kv = line.trim().split("[=;]");                 // key=measured;the code's number then
                Item i = kv.length == 3 ? Item.of(kv[0].trim()) : null;
                if (i == null || i.home != Item.Home.OTHER) continue;
                double v, code;
                try {
                    v = Double.parseDouble(kv[1].trim());
                    code = Double.parseDouble(kv[2].trim());
                } catch (NumberFormatException e) {
                    continue;
                }
                if (!i.isBelievable(v)) continue;
                if (Math.abs(code - i.code) > 1e-9) {
                    outdated.add(i.label);
                    continue;
                }
                saved.put(i, v);
                i.set(v);
            }
        } catch (IOException | RuntimeException e) {
            // no file, or not readable: the code's numbers
        }
    }

    /** Uses these numbers from now on and saves them. @return what happened, for the Driver Station */
    static String save(Map<Item, Double> chosen, boolean directionsSure) {
        if (chosen.isEmpty()) return "Nothing chosen, nothing saved.";
        for (Map.Entry<Item, Double> e : chosen.entrySet()) if (!e.getKey().isBelievable(e.getValue())) return "NOT SAVED: " + e.getKey().label + " can't be right";
        if (has(chosen.keySet(), Item.Home.SHOOTER)) ShooterGainStore.load();       // the gains as saved, not those Shooter made from its model
        try {
            write(BEFORE, now(chosen.keySet()));
        } catch (IOException | RuntimeException e) {
            return "NOT SAVED: the numbers from before could not be kept (storage full?)";
        }
        boolean shooter = false, setUp = OdometryStore.setUp;
        for (Map.Entry<Item, Double> e : chosen.entrySet()) {
            Item i = e.getKey();
            i.set(e.getValue());
            shooter |= i.home == Item.Home.SHOOTER;
            if (i.home == Item.Home.OTHER) saved.put(i, e.getValue());
        }
        if (chosen.containsKey(Item.FORWARD_SIGN)) {
            OdometryStore.checked = directionsSure;
            setUp = true;
        }
        if (shooter) new FlywheelModel().applyGains();                   // the saved fixed gains (model control OFF) follow
        return keep(chosen.keySet(), setUp) ? "SAVED: every OpMode uses it from its next INIT." : "SAVE FAILED (storage full?): used only until the robot is switched off.";
    }

    /** What these numbers are now, one a line. */
    private static String now(Set<Item> items) {
        StringBuilder s = new StringBuilder();
        for (Item i : items) s.append(i.key).append('=').append(i.home == Item.Home.OTHER && !saved.containsKey(i) ? CODE : i.get()).append('\n');
        if (has(items, Item.Home.ODOMETRY)) s.append("setUp=").append(OdometryStore.setUp).append("\nchecked=").append(OdometryStore.checked).append('\n');
        if (has(items, Item.Home.SHOOTER)) s.append("gains=").append(SHOOTER_KP).append(' ').append(SHOOTER_KI).append(' ').append(SHOOTER_KD).append(' ').append(SHOOTER_KF).append(' ').append(SHOOTER_KS).append('\n');
        return s.toString();
    }

    private static boolean has(Set<Item> items, Item.Home home) {
        for (Item i : items) if (i.home == home) return true;
        return false;
    }

    /** Writes the files these numbers live in. */
    private static boolean keep(Set<Item> items, boolean setUp) {
        boolean ok = true;
        if (has(items, Item.Home.ODOMETRY)) ok = OdometryStore.save(setUp);
        if (has(items, Item.Home.SHOOTER)) {
            AutoAdjust.shared().calibrated();                            // what it learned about the other model doesn't fit this one
            ok &= ShooterGainStore.save();
        }
        try {
            StringBuilder s = new StringBuilder();
            for (Map.Entry<Item, Double> e : saved.entrySet())
                s.append(e.getKey().key).append('=').append(e.getValue()).append(';').append(e.getKey().code).append('\n');
            write(OWN, s.toString());
        } catch (IOException | RuntimeException e) {
            ok = false;
        }
        return ok;
    }

    public static boolean canUndo() {
        try {
            return !read(BEFORE).isEmpty();
        } catch (IOException | RuntimeException e) {
            return false;
        }
    }

    /** The numbers the last save() changed back to before it; a second time: the calibration's again. */
    static String undo() {
        // as the files say now: numbers in the same files that others changed since stay
        load();
        OdometryStore.load();
        ShooterGainStore.load();
        boolean setUp = OdometryStore.setUp, checked = OdometryStore.checked, gyro = !Double.isNaN(ODO_YAW_SCALAR);
        Map<Item, String> old = new EnumMap<>(Item.class);
        double[] gains = null;
        String now;
        try {
            for (String line : read(BEFORE).split("\n")) {
                String[] kv = line.trim().split("=");
                if (kv.length != 2) continue;
                Item i = Item.of(kv[0]);
                if (i != null) {
                    if (!kv[1].equals(CODE)) Double.parseDouble(kv[1]);  // broken: nothing is changed
                    old.put(i, kv[1]);
                } else if (kv[0].equals("setUp")) setUp = Boolean.parseBoolean(kv[1]);
                else if (kv[0].equals("checked")) checked = Boolean.parseBoolean(kv[1]);
                else if (kv[0].equals("gains")) {
                    String[] g = kv[1].split(" ");
                    gains = new double[]{Double.parseDouble(g[0]), Double.parseDouble(g[1]), Double.parseDouble(g[2]), Double.parseDouble(g[3]), Double.parseDouble(g[4])};
                }
            }
            if (old.isEmpty()) return "There is nothing to put back.";
            now = now(old.keySet());
        } catch (IOException | RuntimeException e) {
            return "NOT PUT BACK: the file can't be read.";
        }
        for (Map.Entry<Item, String> e : old.entrySet()) {
            Item i = e.getKey();
            boolean code = e.getValue().equals(CODE);
            double v = code ? i.code : Double.parseDouble(e.getValue());
            i.set(v);
            if (code) saved.remove(i);
            else if (i.home == Item.Home.OTHER) saved.put(i, v);
        }
        OdometryStore.checked = checked;
        if (gains != null) {
            SHOOTER_KP = gains[0]; SHOOTER_KI = gains[1]; SHOOTER_KD = gains[2]; SHOOTER_KF = gains[3]; SHOOTER_KS = gains[4];
        }
        boolean ok = keep(old.keySet(), setUp);
        try {
            write(BEFORE, now);                                          // last: a power cut before it only means undo() once more
        } catch (IOException | RuntimeException e) {
            ok = false;
        }
        if (!ok) return "NOT ALL PUT BACK (storage full?): the old numbers count only until the robot is switched off.";
        return "PUT BACK: the numbers from before the last calibration. (Again = the calibration's.)"
                + (gyro && Double.isNaN(ODO_YAW_SCALAR) ? " Switch the robot off and on once: until then the Pinpoint keeps the gyro's scale." : "");
    }

    /** "" = there is none. */
    private static String read(String name) throws IOException {
        File f = file(name);
        return f.exists() ? new String(Files.readAllBytes(f.toPath()), UTF8) : "";
    }

    /** Written beside it first: a power cut in the middle leaves the old file. */
    private static void write(String name, String text) throws IOException {
        File f = file(name), fresh = new File(f.getPath() + ".new");
        try (FileOutputStream out = new FileOutputStream(fresh)) {
            out.write(text.getBytes(UTF8));
            out.getFD().sync();
        }
        if (!fresh.renameTo(f)) {                                        // (Windows doesn't rename onto a file that is there)
            if (!f.delete() || !fresh.renameTo(f)) throw new IOException("can't write " + name);
        }
    }

    /** For the Driver Station: numbers of RobotConstants.java that a calibration replaces, and those changed there since. */
    public static String describe() {
        StringBuilder s = new StringBuilder();
        for (Map.Entry<Item, Double> e : saved.entrySet()) s.append(s.length() == 0 ? "calibrated: " : ", ").append(e.getKey().label).append(' ').append(e.getKey().say(e.getValue()));
        if (!outdated.isEmpty()) s.append(s.length() == 0 ? "" : " | ").append("changed in the code since, not used: ").append(String.join(", ", outdated));
        return s.toString();
    }
}
