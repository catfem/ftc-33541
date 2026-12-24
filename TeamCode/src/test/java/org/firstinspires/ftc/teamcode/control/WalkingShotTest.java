package org.firstinspires.ftc.teamcode.control;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

/** Shooting while driving: when the robot turns by itself, when the burst waits, and what comes out in the simulation. */
public class WalkingShotTest {

    @Before public void window() { PathSim.window(true); }
    @After public void noWindow() { PathSim.window(false); }

    private static final double[] AIMED = {Math.toRadians(1), 0}, OFF = {Math.toRadians(30), 0};

    @Test public void standingNothingChanges() {
        WalkingShot walk = new WalkingShot();
        for (int i = 0; i < 100; i++) {
            walk.update(0.02, true, false, false, 0);        // the trigger held, no stick
            assertFalse(walk.isOn());
            assertFalse(walk.waits(false, OFF, false));
            walk.update(0.02, true, false, false, 30);       // pushed by another robot
            assertFalse(walk.isOn());
            walk.update(0.02, true, true, false, 3);         // a touch of the stick
            assertFalse(walk.isOn());
            walk.update(0.02, false, true, false, 40);       // driving without the trigger
            assertFalse(walk.isOn());
        }
    }

    @Test public void turnsAndWaitsWhileDriving() {
        WalkingShot walk = new WalkingShot();
        walk.update(0.02, true, true, false, 20);
        assertTrue(walk.isOn());
        assertTrue(walk.waits(false, OFF, true));
        assertEquals("turning to the hive", walk.waitsFor());
        assertTrue(walk.waits(false, AIMED, false));
        assertEquals("no shot from here at this speed", walk.waitsFor());
        assertFalse(walk.waits(false, AIMED, true));
        assertEquals("", walk.waitsFor());
        assertFalse(walk.waits(false, null, false));         // no position: it can't wait for anything
        double[] nearly = {Math.toRadians((SHOT_WALK_DEG + SHOT_WALK_ON_DEG) / 2), 0};
        assertTrue(walk.waits(false, nearly, true));
        assertFalse(walk.waits(true, nearly, true));         // in the burst a little further off is good enough
    }

    @Test public void theRightStickTakesTheTurnBackUntilTheTriggerIsLetGo() {
        WalkingShot walk = new WalkingShot();
        walk.update(0.02, true, true, false, 20);
        walk.update(0.02, true, true, true, 20);
        assertFalse(walk.isOn());
        assertFalse(walk.waits(false, OFF, false));
        walk.update(0.02, true, true, false, 20);
        assertFalse(walk.isOn());
        walk.update(0.02, false, true, false, 20);
        walk.update(0.02, true, true, false, 20);
        assertTrue(walk.isOn());
    }

    /** A wrong position must not stop the burst for good: with the stick let go it shoots after a moment. */
    @Test public void stoppingEndsTheWait() {
        WalkingShot walk = new WalkingShot();
        walk.update(0.02, true, true, false, 20);
        double waited = 0;
        while (waited < 5) {
            walk.update(0.02, true, false, false, 0);
            waited += 0.02;
            assertTrue(walk.isOn());                         // it stays aimed
            if (!walk.waits(true, OFF, false)) break;
        }
        assertEquals(SHOT_WALK_WAIT_S, waited, 0.03);
    }

    /**
     * The whole robot: the pollen leave aimed and with their speed, whatever way it drives, and the driver loses next to no way. A
     * rare one is late: the driver turns round just as it reaches the wheel, and nothing holds it any more. A rare one follows the last too
     * closely and leaves slow (24 Dec, all six robots, 324 bursts: 28 of 1260; 36 of 1264 with the numbers before).
     */
    @Test public void thePollenLeaveAimedWhileItDrives() {
        double way = 0, wayBefore = 0;
        int all = 0, late = 0, slow = 0;
        for (WalkingSim.Drive d : WalkingSim.DRIVES) {
            if (d.kind == 1) continue;                       // left and right all the time: it may hold its fire
            for (double stick : new double[]{0.5, 1}) for (double off : new double[]{0, 150}) {
                WalkingSim.Result a = WalkingSim.shoot(PathSim.ALU[0], d, stick, Math.toRadians(off), 2);
                String what = d.name + ", stick " + stick + ", " + off + " deg off";
                assertEquals(what, 4, a.pollen.size());
                for (WalkingSim.Pollen p : a.pollen) {
                    all++;
                    if (Math.abs(p.turn) > SHOT_WALK_ON_DEG) late++;
                    assertTrue(what + ": pollen " + p.k + " aimed " + p.turn + " deg off", Math.abs(p.turn) < 2 * SHOT_WALK_ON_DEG);
                    if (p.off < -120) slow++;
                    assertTrue(what + ": pollen " + p.k + " " + p.off + " rpm off", p.off > -250 && p.off < 180);
                }
                way += a.way;
                wayBefore += WalkingSim.shoot(PathSim.ALU[0], d, stick, Math.toRadians(off), 0).way;
            }
        }
        assertTrue(slow + " of " + all + " left too slow", slow <= 0.03 * all);
        assertTrue(late + " of " + all + " left more than " + SHOT_WALK_ON_DEG + " deg off", late <= 0.05 * all);
        assertTrue(way + " in, before " + wayBefore, way > 0.9 * wayBefore);
    }

    /** Before: the heading held, nothing knew of the drift. */
    @Test public void withoutItTheyLeaveBesideTheHive() {
        int off = 0;
        for (WalkingSim.Pollen p : WalkingSim.shoot(PathSim.ALU[0], WalkingSim.DRIVES[0], 0.5, 0, 0).pollen) if (Math.abs(p.turn) > 12) off++;
        assertTrue("" + off, off >= 3);
    }
}
