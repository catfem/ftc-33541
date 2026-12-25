package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** The intake keeps the last pollen in while the robot drives, and does nothing else. */
public class IntakeHoldTest {

    @Test
    public void itHoldsWhereABallCanRollOut() {
        assertTrue("drives off backwards: at once, before it moves", IntakeHold.rollsOut(-0.6, 0, 0, 0));
        assertTrue("backwards", IntakeHold.rollsOut(-0.8, -48, 0, 0));
        assertTrue("brakes", IntakeHold.rollsOut(0, 40, 0, 0));
        assertTrue("turns fast", IntakeHold.rollsOut(0, 0, 0, -4));
        assertTrue("sideways", IntakeHold.rollsOut(0, 0, -40, 0));
        assertFalse("stands", IntakeHold.rollsOut(0, 0.5, 0.3, 0.1));
        assertFalse("drives off forward", IntakeHold.rollsOut(1, 0, 0, 0));
        assertFalse("straight ahead: a 5th ball could lie there", IntakeHold.rollsOut(0.9, 60, 3, 0.3));
        assertFalse("ahead and a little sideways", IntakeHold.rollsOut(0.7, 45, 25, 0.3));
    }

    /** The Auto of 25 Dec, 09:16: loads 4, drives off backwards for 3 s, the shooter starts on the way. */
    @Test
    public void onlyWithBallsInAndTheShooterOff() {
        IntakeHold hold = new IntakeHold();
        assertEquals("no ball", 0, hold.update(0, true, 0, -0.8, -20, 0, 0), 0);
        assertEquals("it loads, shoots or spits out", 0, hold.update(0.1, false, 4, -0.8, -20, 0, 0), 0);
        assertEquals(INTAKE_HOLD_POWER, hold.update(0.2, true, 4, -0.8, -20, 0, 0), 0);
        assertEquals("a little longer", INTAKE_HOLD_POWER, hold.update(0.2 + 0.9 * INTAKE_HOLD_S, true, 4, 0, 0, 0, 0), 0);
        assertEquals("then it stands", 0, hold.update(0.2 + 1.1 * INTAKE_HOLD_S, true, 4, 0, 0, 0, 0), 0);
        assertEquals(INTAKE_HOLD_POWER, hold.update(1.5, true, 4, -0.8, -20, 0, 0), 0);
        assertEquals("fast ahead: at once", 0, hold.update(1.6, true, 4, 0.9, 30, 0, 0), 0);
        hold.update(2, true, 4, -0.8, -20, 0, 0);
        assertEquals("the shooter is on: the gate is open", 0, hold.update(2.02, false, 4, -0.8, -20, 0, 0), 0);
        assertEquals("and off again: from the beginning", 0, hold.update(2.04, true, 4, 0, 0, 0, 0), 0);
    }
}
