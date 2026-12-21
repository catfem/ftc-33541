package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.junit.Test;

import static org.junit.Assert.*;

public class DriverControlsTest {
    private final Gamepad pad = new Gamepad();
    private final DriverControls controls = new DriverControls();

    @Test public void stopWinsAndHeldBumperCannotRearm() {
        pad.a = pad.right_bumper = true;
        assertFalse(controls.read(pad));
        pad.a = false;
        assertFalse(controls.read(pad));
        pad.right_bumper = false;
        assertFalse(controls.read(pad));
        assertTrue(controls.stopped());

        pad.right_bumper = true;
        assertFalse(controls.read(pad)); // The re-arm frame still commands zero.
        assertFalse(controls.stopped());
        assertTrue(controls.read(pad));
    }

    @Test public void releasingAWhileDrivingCannotResumeMotion() {
        pad.left_stick_y = -1;
        pad.b = pad.a = true;
        assertFalse(controls.read(pad));
        pad.a = false;
        assertFalse(controls.read(pad));
        pad.right_bumper = true;
        assertFalse(controls.read(pad));
        pad.left_stick_y = 0;
        pad.b = false;
        assertFalse(controls.read(pad));
        assertTrue(controls.stopped());
        assertFalse(controls.previous.a);
        assertTrue(controls.previous.b);
    }

    @Test public void rearmRequiresAllMotionAndToggleInputsReleased() {
        pad.a = true;
        controls.read(pad);
        pad.a = false;
        pad.left_stick_x = 1;
        assertRearmBlocked();
        pad.left_stick_y = 1;
        assertRearmBlocked();
        pad.right_stick_x = 1;
        assertRearmBlocked();
        pad.right_stick_y = 1;
        assertRearmBlocked();
        pad.left_trigger = 1;
        assertRearmBlocked();
        pad.right_trigger = 1;
        assertRearmBlocked();
        pad.left_bumper = true;
        assertRearmBlocked();
        pad.b = true;
        assertRearmBlocked();
        pad.y = true;
        assertRearmBlocked();
        pad.x = true;
        assertRearmBlocked();
        pad.dpad_up = true;
        assertRearmBlocked();
        pad.dpad_down = true;
        assertRearmBlocked();
        pad.dpad_left = true;
        assertRearmBlocked();
        pad.dpad_right = true;
        assertRearmBlocked();
    }

    private void assertRearmBlocked() {
        pad.right_bumper = true;
        assertFalse(controls.read(pad));
        assertTrue(controls.stopped());
        pad.reset();
        assertFalse(controls.read(pad));
    }

    @Test public void sticksPreserveTestedSignsAndIgnoreDrift() {
        pad.left_stick_y = -1;
        pad.left_stick_x = 0.5f;
        pad.right_stick_x = -0.25f;
        assertTrue(controls.read(pad));
        assertEquals(1, controls.forward(), 0);
        assertEquals(-0.5, controls.strafe(), 0);
        assertEquals(0.25, controls.turn(), 0);
        pad.left_stick_y = pad.right_trigger = 0.02f;
        controls.read(pad);
        assertEquals(0, controls.forward(), 0);
        assertFalse(controls.feed());
    }
}
