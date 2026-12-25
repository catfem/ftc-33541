package org.firstinspires.ftc.teamcode.tuning;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.DistanceSpeed;
import org.junit.After;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.List;
import java.util.stream.Collectors;
import java.util.stream.Stream;

import static org.junit.Assert.*;

/** What the robot learned is still there after a power cut or with a full storage. */
public class SafeFileTest {

    @Rule public final TemporaryFolder folder = new TemporaryFolder();
    private boolean persist;

    @Before public void ownFolder() {
        persist = ShooterGainStore.persist;
        ShooterGainStore.persist = true;
        ShotWindow.simLoadFile = null;
        SafeFile.folder = folder.getRoot();
    }

    @After public void back() {
        ShooterGainStore.persist = persist;
        SafeFile.folder = null;
    }

    @Test public void readsWhatItWroteAndLeavesNothingElse() throws IOException {
        File f = SafeFile.settings("a.txt");
        assertEquals("", SafeFile.read(f));
        SafeFile.write(f, "one\ntwo, longer\n");
        assertEquals("one\ntwo, longer\n", SafeFile.read(f));
        SafeFile.write(f, "\u4e09\n");
        assertEquals("\u4e09\n", SafeFile.read(f));
        assertArrayEquals(new String[]{"a.txt"}, folder.getRoot().list());
    }

    @Test public void theOldOneStaysWhenTheNewOneCantBeWritten() throws IOException {
        File f = SafeFile.settings("a.txt");
        SafeFile.write(f, "learned\n");
        assertTrue(new File(folder.getRoot(), "a.txt.new").mkdir());          // in the way of the new file: like a full storage
        try {
            SafeFile.write(f, "new\n");
            fail("it must say so");
        } catch (IOException expected) { }
        assertEquals("learned\n", SafeFile.read(f));
    }

    private static ShotWindow window() {
        ShotWindow w = new ShotWindow();
        w.load();
        return w;
    }

    private static DistanceSpeed places(ShotWindow w) {
        DistanceSpeed d = new DistanceSpeed();
        d.load();
        d.fit(w);
        return d;
    }

    @Test public void anEmptyOrBrokenFileCountsAsNone() throws IOException {
        ShotWindow first = window();
        int reports = first.ownCount("A");
        double speed = first.bestSpeed("A", 0, 4900), near = places(first).rpm(36, 9);
        assertTrue(reports > 100);
        for (String text : new String[]{"", "offn 0\noff 0 0 0 0\n", "\0\0\0\0\0\0\0\0"}) {
            Files.write(new File(folder.getRoot(), ShotWindow.fileName()).toPath(), text.getBytes(StandardCharsets.UTF_8));
            Files.write(new File(folder.getRoot(), "33541_shot_places_dec25b.txt").toPath(), text.getBytes(StandardCharsets.UTF_8));
            ShotWindow w = window();
            assertTrue("a window to aim with", w.known("A"));
            assertEquals(reports, w.ownCount("A"));
            assertEquals(speed, w.bestSpeed("A", 0, 4900), 1e-9);
            assertEquals(near, places(w).rpm(36, 9), 1e-9);
        }
    }

    @Test public void theLearnedFilesComeBackAsTheyWere() {
        ShotWindow w = window();
        w.learn("A", new int[]{ShotWindow.HIGH, ShotWindow.IN, ShotWindow.IN, ShotWindow.LOW}, new double[]{4390, 4300, 4290, 4100}, 1);
        w.save();
        DistanceSpeed d = places(w);
        d.save();
        ShotWindow again = window();
        assertEquals(w.ownCount("A"), again.ownCount("A"));
        for (int k = 0; k < 4; k++) assertEquals(w.bestSpeed("A", k, 4900), again.bestSpeed("A", k, 4900), 5);
        assertEquals(d.rpm(36, 9), places(again).rpm(36, 9), 5);

        double trim = RobotConstants.POLLEN_TRIM_RPM[2];
        try {
            RobotConstants.POLLEN_TRIM_RPM[2] = 25;
            assertTrue(ShooterGainStore.save());
            RobotConstants.POLLEN_TRIM_RPM[2] = 0;
            assertTrue(ShooterGainStore.load());
            assertEquals(25, RobotConstants.POLLEN_TRIM_RPM[2], 0);
        } finally {
            RobotConstants.POLLEN_TRIM_RPM[2] = trim;
        }
    }

    /** Team, 25 Dec 2026: "make it consistent learning": what the shooter measured by itself is not gone with the power switch. */
    @Test public void whatTheShooterMeasuredIsStillThereAfterAPowerCut() throws IOException {
        File file = new File(folder.getRoot(), "33541_shooter_adjust.txt");
        double model = RobotConstants.MODEL_A;
        try {
            AutoAdjust.switchedOff();
            AutoAdjust a = AutoAdjust.shared();                                // no file yet: the normal numbers
            assertEquals(1, a.getStrength(), 0);
            assertEquals(-RobotConstants.ADJUST_EARLY_RPM, a.getExtra(1), 0);
            double[] s = a.state();
            for (int i = 0; i < 6; i++) {
                a.pollenTook(420);
                a.left(1, 4300, 4200);
                a.left(3, 4300, 4350);
            }
            AutoAdjust.save(a.text().replace("push=1.0", "push=0.97"));
            AutoAdjust.switchedOff();
            AutoAdjust b = AutoAdjust.shared();
            assertNotSame(a, b);
            assertEquals(a.getTakes(), b.getTakes(), 1e-9);
            assertEquals(0.97, b.getStrength(), 1e-9);
            for (int k = 0; k < 4; k++) assertEquals("pollen " + (k + 1), a.getExtra(k), b.getExtra(k), 1e-9);
            assertNotEquals(s[2], b.getExtra(1), 1);
            assertSame("the next OpMode", b, AutoAdjust.shared());

            RobotConstants.MODEL_A = model + 100;                              // calibrated since: the push was measured with the old model
            AutoAdjust.switchedOff();
            assertEquals(1, AutoAdjust.shared().getStrength(), 0);
            assertEquals(a.getExtra(1), AutoAdjust.shared().getExtra(1), 1e-9);
            RobotConstants.MODEL_A = model;

            AutoAdjust.save(a.text().replace("push=1.0", "push=0.85"));        // WEAK: it starts as if repaired
            AutoAdjust.switchedOff();
            assertEquals(1, AutoAdjust.shared().getStrength(), 0);

            for (String text : new String[]{"", "takes=\npush=x\npollen2=\npollen3=,\npollen4=NaN,NaN\n=\n", "\0\0\0"}) {
                SafeFile.write(file, text);
                AutoAdjust.switchedOff();
                AutoAdjust c = AutoAdjust.shared();
                assertEquals(RobotConstants.POLLEN_TAKES_RPM, c.getTakes(), 0);
                assertEquals(1, c.getStrength(), 0);
                for (int k = 1; k < 4; k++) assertEquals(-RobotConstants.ADJUST_EARLY_RPM, c.getExtra(k), 0);
            }
            SafeFile.write(file, "takes=9999\npollen2=-500,-3\npollen4=Infinity,7\n");      // never outside the limits
            AutoAdjust.switchedOff();
            assertEquals(RobotConstants.ADJUST_TAKES_MAX, AutoAdjust.shared().getTakes(), 0);
            assertEquals(-RobotConstants.ADJUST_EARLY_MAX, AutoAdjust.shared().getExtra(1), 0);
            assertEquals(RobotConstants.ADJUST_EXTRA_MAX, AutoAdjust.shared().getExtra(3), 0);
        } finally {
            RobotConstants.MODEL_A = model;
            AutoAdjust.forget();
        }
    }

    /** The Control Hub has Android 7: with one of these the OpMode would stop with an error there, and no PC test shows it. */
    @Test public void noJavaThatTheHubDoesNotHave() throws IOException {
        Path code = Paths.get("src/main/java");
        assertTrue(Files.isDirectory(code));
        try (Stream<Path> all = Files.walk(code)) {
            List<Path> files = all.filter(p -> p.toString().endsWith(".java")).collect(Collectors.toList());
            assertTrue(files.size() > 50);
            for (Path p : files) {
                String text = new String(Files.readAllBytes(p), StandardCharsets.UTF_8);
                for (String bad : new String[]{"import java.nio.file.", "import java.time.", ".toPath()"}) assertFalse(p + " uses " + bad, text.contains(bad));
            }
        }
    }
}
