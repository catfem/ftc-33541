package org.firstinspires.ftc.teamcode.tuning;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.control.Auto;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStreamReader;
import java.util.ArrayList;
import java.util.List;

/**
 * The team's own autos and the one that is chosen, on the Robot Controller (FIRST/settings/33541_autos.txt):
 *   auto|name|x,y,degrees|path          one line each (control/PathPlan)
 *   choice|name|red|0                   the auto "33541 Auto" drives, for which alliance, START delay (s)
 * Changed on the field web page and with the gamepad in "33541 Auto" before START, by nothing else. Used from the web server's
 * threads and the OpMode's.
 */
public final class AutoStore {

    public static final int MAX_DELAY_S = 20;
    private static final int MAX = 20;
    private static final String FILE_NAME = "33541_autos.txt";

    /** PC: this file instead of the hub's. */
    public static File testFile;

    private static final List<Auto> own = new ArrayList<>();
    private static String chosen = Auto.READY.get(0).name;
    private static boolean blue = false, loaded = false;
    private static int delay = 0, revision = 1;

    private AutoStore() { }

    private static File file() { return testFile != null ? testFile : AppUtil.getInstance().getSettingsFile(FILE_NAME); }

    /** Reads the file (once; again = also if it was read before). */
    public static synchronized void load(boolean again) {
        if (loaded && !again) return;
        loaded = true;
        revision++;
        own.clear();
        try (BufferedReader in = new BufferedReader(new InputStreamReader(new FileInputStream(file()), "UTF-8"))) {
            for (String line; (line = in.readLine()) != null; ) {
                String[] f = line.trim().split("\\|", -1);
                if (f.length != 4) continue;
                if (f[0].equals("auto")) {
                    Auto auto = Auto.read(f[1], f[2], f[3]);
                    if (auto != null && find(auto.name) == null && own.size() < MAX) own.add(auto);
                } else if (f[0].equals("choice")) {
                    chosen = f[1];
                    blue = f[2].equals("blue");
                    delay = seconds(f[3]);
                }
            }
        } catch (IOException | RuntimeException ignored) { }               // no file yet: only the ready-made ones
        if (find(chosen) == null) chosen = Auto.READY.get(0).name;
    }

    private static int seconds(String text) {
        try {
            return Math.max(0, Math.min(MAX_DELAY_S, Integer.parseInt(text)));
        } catch (NumberFormatException e) {
            return 0;
        }
    }

    /** false = it couldn't be written. */
    private static boolean write() {
        revision++;
        StringBuilder out = new StringBuilder("# 33541 autos, made on the field web page\n");
        for (Auto a : own) out.append("auto|").append(a.name).append('|').append(a.start.text()).append('|').append(a.path).append('\n');
        out.append("choice|").append(chosen).append('|').append(blue ? "blue" : "red").append('|').append(delay).append('\n');
        // first beside it, then in its place: the robot may be switched off at any moment
        File file = file(), next = new File(file.getPath() + ".new");
        try {
            try (FileOutputStream to = new FileOutputStream(next)) {
                to.write(out.toString().getBytes("UTF-8"));
                to.getFD().sync();
            }
            return next.renameTo(file) || file.delete() && next.renameTo(file);
        } catch (IOException | RuntimeException e) {
            return false;
        }
    }

    /** The team's own, then the ready-made ones. */
    public static synchronized List<Auto> all() {
        load(false);
        List<Auto> out = new ArrayList<>(own);
        out.addAll(Auto.READY);
        return out;
    }

    public static synchronized Auto find(String name) {
        for (Auto a : own) if (a.name.equalsIgnoreCase(name)) return a;
        for (Auto a : Auto.READY) if (a.name.equalsIgnoreCase(name)) return a;
        return null;
    }

    /** The auto to drive, for the alliance that is chosen. */
    public static synchronized Auto getChosen() {
        load(false);
        return find(chosen).forAlliance(blue);
    }
    public static synchronized boolean isBlue() { load(false); return blue; }
    public static synchronized int getDelay() { load(false); return delay; }
    /** Changes with every change: the page then asks for the list again. */
    public static synchronized int getRevision() { return revision; }

    public static synchronized boolean choose(String name, boolean forBlue, int delayS) {
        load(false);
        Auto auto = find(name);
        if (auto == null) return false;
        int wait = Math.max(0, Math.min(MAX_DELAY_S, delayS));
        if (auto.name.equals(chosen) && blue == forBlue && delay == wait) return true;
        chosen = auto.name;
        blue = forBlue;
        delay = wait;
        return write();
    }

    /** A new one, or a new version of one of the team's own; old = its name before (null: the same). It is chosen then. */
    public static synchronized boolean save(Auto auto, String old) {
        load(false);
        Auto same = find(auto.name), before = old == null ? null : find(old);
        if (same != null && same.ready || same != null && before != null && same != before) return false;     // that name is taken
        int at = own.indexOf(before != null && !before.ready ? before : same);
        if (at >= 0) own.set(at, auto);
        else if (own.size() >= MAX) return false;
        else own.add(auto);
        chosen = auto.name;
        blue = auto.isBlue();
        return write();
    }

    public static synchronized boolean delete(String name) {
        load(false);
        Auto auto = find(name);
        if (auto == null || !own.remove(auto)) return false;
        if (find(chosen) == null) chosen = own.isEmpty() ? Auto.READY.get(0).name : own.get(0).name;
        return write();
    }
}
