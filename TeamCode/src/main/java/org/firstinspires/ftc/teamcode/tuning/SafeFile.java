package org.firstinspires.ftc.teamcode.tuning;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.DataInputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.charset.Charset;

/**
 * The robot's own settings files (FIRST/settings/33541_*.txt), never half written. The robot may be switched off at any moment, and its
 * storage may be full: written straight over the old one, a file is then empty, and what the shooter learned is gone (25 Dec 2026, code
 * review). So the new text goes into a file beside it ("....new") and takes its place only when all of it is on the storage.
 *
 * Only java.io: java.nio.file came with Android 8, the Control Hub has 7.
 */
public final class SafeFile {

    private static final Charset UTF8 = Charset.forName("UTF-8");

    /** Only the PC tests set it: their own folder instead of the hub's settings. */
    public static File folder = null;

    private SafeFile() { }

    /** One of the settings files. */
    public static File settings(String name) { return folder != null ? new File(folder, name) : AppUtil.getInstance().getSettingsFile(name); }

    /** The file is this text from now on, or, if that fails, what it was before. */
    public static void write(File file, String text) throws IOException {
        File next = new File(file.getPath() + ".new"), dir = file.getParentFile();
        if (dir != null && !dir.isDirectory() && !dir.mkdirs()) throw new IOException("no folder " + dir);
        boolean there = false;
        try {
            try (FileOutputStream out = new FileOutputStream(next)) {
                out.write(text.getBytes(UTF8));
                out.getFD().sync();
            }
            // Windows (the PC tests) doesn't rename onto a file that is there. The hub does: there the old one is never deleted
            there = next.renameTo(file) || File.separatorChar == '\\' && file.delete() && next.renameTo(file);
        } finally {
            if (!there) next.delete();                                   // a part of it only takes room
        }
        if (!there) throw new IOException("can't write " + file.getName());
    }

    /** Its text. "" = there is none. */
    public static String read(File file) throws IOException {
        if (!file.exists()) return "";
        byte[] all = new byte[(int) file.length()];
        try (DataInputStream in = new DataInputStream(new FileInputStream(file))) {
            in.readFully(all);
        }
        return new String(all, UTF8);
    }
}
