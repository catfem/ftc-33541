package org.firstinspires.ftc.teamcode.control;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.*;

/** Who drives and which buttons count (team, 26 Dec 2026). */
public class PadsTest {

    private final Gamepad one = new Gamepad(), two = new Gamepad();
    private final Pads pads = new Pads();

    @Before public void connected() {
        one.setGamepadId(11);
        two.setGamepadId(22);
        loop();
    }

    private void loop() { pads.update(one, two, true); }

    /** START pressed for a moment and let go. */
    private void start(Gamepad g) {
        g.start = true;
        loop();
        loop();
        g.start = false;
        loop();
    }

    @Test public void gamepadOneOnlyDrives() {
        one.a = one.b = one.x = one.y = one.dpad_up = one.dpad_left = one.right_bumper = one.back = one.left_stick_button = true;
        one.left_stick_y = -1;
        one.right_trigger = 1;
        loop();
        assertSame("its real one rumbles", one, pads.driverPad());
        assertEquals(-1, pads.driver.left_stick_y, 0);
        assertEquals(1, pads.driver.right_trigger, 0);
        for (Gamepad g : new Gamepad[]{pads.report, pads.extra}) assertFalse(g.a || g.b || g.x || g.y || g.dpad_up || g.dpad_left || g.right_bumper || g.back || g.left_stick_button);
        start(one);
        assertFalse("its START does nothing while it drives", pads.isExchanged());
    }

    @Test public void gamepadTwoTakesOverAndGivesBack() {
        two.left_stick_y = -0.7f;
        loop();
        assertEquals(0, pads.driver.left_stick_y, 0);
        two.start = true;
        loop();
        assertFalse("only when it is let go", pads.isExchanged());
        two.start = false;
        loop();
        assertTrue(pads.isExchangedNow() && pads.isExchanged());
        assertEquals("its stick drives at once", -0.7, pads.driver.left_stick_y, 1e-6);
        assertSame(two, pads.driverPad());
        assertSame(one, pads.helperPad());
        loop();
        assertFalse("once", pads.isExchangedNow());
        one.a = true;
        loop();
        assertTrue("gamepad 1 reports now", pads.report.a);
        one.a = false;
        start(two);
        assertFalse("gives it back", pads.isExchanged());
        start(two);
        start(one);
        assertFalse("gamepad 1 takes it back", pads.isExchanged());
    }

    @Test public void everyStartBeginsWithGamepadOne() {
        start(two);
        assertTrue(pads.isExchanged());
        Pads next = new Pads();                              // TeleOp makes a new one at INIT
        next.update(one, two, false);
        two.start = true;
        next.update(one, two, false);
        two.start = false;
        next.update(one, two, false);
        assertFalse("not before START", next.isExchanged());
        two.start = true;
        next.update(one, two, false);
        next.update(one, two, true);                         // held into the run
        two.start = false;
        next.update(one, two, true);
        assertFalse(next.isExchanged());
        assertSame(one, next.driverPad());
    }

    /** START + A / B is how the Driver Station is told which gamepad it is: then the values stop, or another gamepad is there. */
    @Test public void pairingIsNoExchange() {
        for (int how = 0; how < 3; how++) {
            two.start = true;
            loop();
            if (how == 0) two.a = true;
            if (how == 1) two.b = true;
            if (how == 2) two.setGamepadId(Gamepad.ID_UNASSOCIATED);
            if (how < 2) loop();
            two.a = two.b = false;
            two.start = false;
            loop();
            assertFalse("" + how, pads.isExchanged());
            two.setGamepadId(22);
            loop();
        }
    }

    @Test public void whatIsStillHeldAtTheExchangeCountsOnlyAfterItWasLetGo() {
        two.right_trigger = 1;                               // the new driver's
        one.left_trigger = 1;                                // the old one loads, and is the helper then
        one.x = true;
        start(two);
        assertTrue(pads.isExchanged());
        assertEquals("no burst", 0, pads.driver.right_trigger, 0);
        assertFalse(pads.extra.x || pads.report.x);
        two.right_trigger = 0;
        one.x = false;
        loop();
        two.right_trigger = 1;
        one.x = true;                                        // the trigger never let go
        loop();
        assertEquals(1, pads.driver.right_trigger, 0);
        assertFalse(pads.extra.x || pads.report.x);
        one.x = false;
        one.left_trigger = 0;
        loop();
        one.left_trigger = 1;
        loop();
        one.x = true;
        loop();
        assertTrue(pads.extra.x && !pads.extraWas.x);
        one.right_trigger = one.left_trigger = 1;
        loop();
        assertTrue(pads.bothTriggers(false));
        start(two);
        assertFalse("both held by the old helper", pads.bothTriggers(false));
    }

    @Test public void withTheLeftTriggerHeldGamepadTwoHasTheOldButtons() {
        two.x = true;
        loop();
        assertTrue(pads.report.x);
        assertFalse(pads.extra.x);
        two.left_trigger = 1;                                // X was a mark: it doesn't move the flowers
        loop();
        assertFalse(pads.report.x || pads.extra.x);
        two.x = false;
        loop();
        two.x = true;
        loop();
        assertTrue(pads.extra.x && !pads.extraWas.x);
        assertFalse(pads.report.x);
        loop();
        assertTrue("one press", pads.extra.x && pads.extraWas.x);
        two.left_trigger = 0;                                // the trigger let go first: it isn't a mark now
        loop();
        assertFalse(pads.report.x || pads.extra.x);
        two.x = false;
        loop();
        two.x = true;
        two.left_trigger = 0.9f;                             // both in the same moment
        loop();
        assertTrue(pads.extra.x && !pads.extraWas.x);
        two.start = true;
        loop();
        two.start = false;
        loop();
        assertFalse("left trigger + START is the speed by distance", pads.isExchanged());
    }

    /** The SDK writes the values at any moment. All of one loop sees the same picture, and a press that comes in between is seen by the next one. */
    @Test public void aPressInTheMiddleOfALoopIsNotLost() {
        two.left_trigger = 1;
        loop();
        assertFalse(pads.extra.x);
        two.x = true;                                        // arrives after the loop looked
        assertFalse(pads.extra.x);
        loop();
        assertTrue(pads.extra.x && !pads.extraWas.x);
    }
}
