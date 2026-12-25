package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.tuning.AutoStore;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.io.File;
import java.io.IOException;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

/** The ready-made autos, both alliances, and the saved list. */
public class AutoTest {

    private File file;

    @Before public void ownFile() throws IOException {
        file = File.createTempFile("autos", ".txt");
        assertTrue(file.delete());
        AutoStore.testFile = file;
        AutoStore.load(true);
    }

    @After public void clean() {
        //noinspection ResultOfMethodCallIgnored
        file.delete();
        AutoStore.load(true);
        AutoStore.testFile = null;
    }

    @Test public void theReadyOnesAreAllowedAndFitInTheTime() {
        for (Auto red : Auto.READY) for (boolean blue : new boolean[]{false, true}) {
            Auto a = red.forAlliance(blue);
            PathPlan plan = a.plan();
            assertNotNull(a.name, Auto.read(a.name, a.start.text(), a.path));
            assertEquals(blue, a.isBlue());
            assertEquals(blue, plan.blue);
            boolean three = a.name.startsWith("3");                        // alone that is all of Auto and a little more, and the screen must say so
            assertEquals(a.name, three ? "needs longer than the 30 s of Auto" : "", plan.warning);
            assertEquals(a.name, "", plan.startNote);
            assertEquals(a.name, three ? 3 : a.name.startsWith("2") ? 2 : 1, plan.tips);
            assertTrue(a.name, plan.seconds - (plan.tips == 2 ? 4 : 0) < (three ? 34.5 : plan.tips == 2 ? 25 : 20));
            assertEquals(a.name, a.path.contains("-36,-59") || a.path.contains("36,59"), plan.parks);
            assertNotNull(a.name, a.atSpeed(50).plan());
            assertTrue(a.name, plan.tips > 1 || a.atSpeed(50).plan().seconds < 30);
        }
        assertEquals("tip, leave, park: 28 points", Auto.score(Auto.READY.get(0).plan()));
        assertEquals("2 tips, leave, park: 48 points", Auto.score(AutoStore.find("2 tips + park").plan()));
        assertEquals("3 tips, leave: 63 points", Auto.score(AutoStore.find("3 tips").plan()));
    }

    @Test public void theOtherAllianceIsTheSameTurned() {
        Auto red = Auto.READY.get(1), blue = red.forAlliance(true), back = blue.forAlliance(false);
        assertEquals("-64,13,0", blue.start.text());
        assertEquals(red.path, back.path);
        assertEquals(red.start.text(), back.start.text());
        assertEquals(red.plan().seconds, blue.plan().seconds, 0.1);
        assertEquals(red.plan().points, blue.plan().points);
    }

    @Test public void saysHowToPutTheRobot() {
        assertEquals("Back flat against the audience wall, right side 5.7 in from the middle of that wall.", Auto.READY.get(0).placement());
        assertEquals("Back flat against the rear wall, right side 5.7 in from the middle of that wall.", Auto.READY.get(0).forAlliance(true).placement());
        String side = Auto.READY.get(3).placement();
        assertTrue(side, side.startsWith("Back flat against the red wall, right side 17.2 in from the audience wall"));
        String turned = Auto.read("a", "40,-40,45", "50s").placement();
        assertTrue(turned, turned.contains("facing 45 degrees"));
    }

    @Test public void onlyShootsWithoutDriving() {
        Auto shoot = Auto.READY.get(0).onlyShoot();
        assertEquals("100s", shoot.path);
        assertEquals(1, shoot.plan().bursts());
        assertEquals(0, shoot.plan().length(), 0);
        assertNull(Auto.READY.get(3).onlyShoot());                         // its first burst is somewhere else
    }

    @Test public void readsOnlyGoodOnes() {
        assertNotNull(Auto.read("Left + 2 (new)", "64,-13,180", "100s"));
        for (String name : new String[]{null, "", " x", "a|b", "<b>", "a\nb", "1234567890123456789012345678901"}) assertNull(Auto.read(name, "64,-13,180", "100s"));
        assertNull(Auto.read("a", "64,-13", "100s"));
        assertNull(Auto.read("a", "64,-13,180", "100"));
    }

    @Test public void keepsTheListAndTheChoice() {
        assertEquals(Auto.READY.get(0).name, AutoStore.getChosen().name);
        int revision = AutoStore.getRevision();
        assertTrue(AutoStore.save(Auto.read("Mine", "-64,13,0", "80s;-40,50,0,h"), null));
        assertTrue(AutoStore.getRevision() > revision);
        assertTrue(AutoStore.isBlue());                                    // as it was drawn
        assertTrue(AutoStore.choose("Mine", false, 3));
        assertTrue(AutoStore.save(Auto.read("Other", "64,-13,180", "50s"), null));
        assertTrue(AutoStore.choose("Mine", false, 99));
        AutoStore.load(true);                                              // the next start of the robot
        assertEquals("Mine", AutoStore.getChosen().name);
        assertEquals("64,-13,180", AutoStore.getChosen().start.text());    // for red
        assertEquals(AutoStore.MAX_DELAY_S, AutoStore.getDelay());
        assertEquals(2 + Auto.READY.size(), AutoStore.all().size());
        // a new version, a new name, names that are taken
        assertTrue(AutoStore.save(Auto.read("Mine 2", "-64,13,0", "90s;-40,50,0,h"), "Mine"));
        assertNull(AutoStore.find("Mine"));
        assertEquals("90s;-40,50,0,h", AutoStore.find("mine 2").path);
        assertFalse(AutoStore.save(Auto.read("Other", "-64,13,0", "90s"), "Mine 2"));
        assertFalse(AutoStore.save(Auto.read("Tip + park", "-64,13,0", "90s"), null));
        assertFalse(AutoStore.delete("Tip + park"));
        assertFalse(AutoStore.choose("nothing", false, 0));
        assertTrue(AutoStore.delete("Mine 2"));
        assertTrue(AutoStore.delete("Other"));
        assertEquals(Auto.READY.get(0).name, AutoStore.getChosen().name);
    }
}
