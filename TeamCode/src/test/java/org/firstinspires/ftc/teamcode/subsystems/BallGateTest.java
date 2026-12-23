package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.junit.After;
import org.junit.Test;

import java.lang.reflect.Proxy;

/** ballin: holds closed, no power once it is open. */
public class BallGateTest {

    private double position = Double.NaN, now = 50;
    private int writes = 0;
    private boolean power = false;
    private final Servo servo = (Servo) Proxy.newProxyInstance(Servo.class.getClassLoader(), new Class<?>[]{Servo.class, PwmControl.class}, (p, m, a) -> {
        if (m.getName().equals("setPosition")) { position = (Double) a[0]; power = true; writes++; }
        if (m.getName().equals("setPwmEnable")) power = true;
        if (m.getName().equals("setPwmDisable")) power = false;
        return null;
    });

    private void run(BallGate gate, boolean open, boolean loading, double seconds) {
        for (double end = now + seconds; now < end; now += 0.02) gate.update(open, loading, now);
    }

    @After
    public void asOnTheRobot() { BALLIN_HOLD = true; }

    @Test
    public void holdsClosedAndRestsOpen() {
        BallGate gate = new BallGate(servo, now);
        assertEquals("closed at INIT", BALLIN_BRAKE, position, 0);
        run(gate, false, false, 30);
        run(gate, false, true, 30);
        assertTrue("the balls push against it", power);
        assertEquals("only sent on a change", 1, writes);
        run(gate, true, false, BALLIN_RELEASE_S - 0.05);
        assertEquals(BALLIN_OPEN, position, 0);
        assertTrue("still on its way", power);
        run(gate, true, false, 5);
        assertFalse(power);
        run(gate, false, false, 5);
        assertEquals(BALLIN_BRAKE, position, 0);
        assertTrue(power);
        assertEquals(3, writes);
    }

    @Test
    public void noPowerAtAllIfAskedTo() {
        BALLIN_HOLD = false;
        BallGate gate = new BallGate(servo, now);
        assertEquals("closed at INIT", BALLIN_BRAKE, position, 0);
        assertTrue(power);
        run(gate, false, false, BALLIN_RELEASE_S - 0.05);
        assertTrue("still on its way", power);
        run(gate, false, false, 60);
        assertFalse(power);
        assertEquals(1, writes);
        run(gate, true, false, 0.04);
        assertEquals(BALLIN_OPEN, position, 0);
        assertTrue(power);
        run(gate, true, false, 5);
        assertFalse(power);
        assertEquals(BALLIN_OPEN, position, 0);
        run(gate, false, false, 5);
        assertEquals(BALLIN_BRAKE, position, 0);
        assertFalse(power);
        assertEquals("only sent on a change", 3, writes);
    }

    @Test
    public void withoutPowerItClosesAgainWhenTheIntakeStarts() {
        BALLIN_HOLD = false;
        BallGate gate = new BallGate(servo, now);
        run(gate, false, false, 2);
        run(gate, false, true, 0.04);
        assertTrue("a pollen may have stood in its way", power);
        run(gate, false, true, 10);
        assertFalse("not while the intake runs on", power);
        assertEquals(2, writes);
        run(gate, true, false, 2);
        run(gate, true, true, 2);
        assertEquals("open stays open", BALLIN_OPEN, position, 0);
        assertEquals(3, writes);
    }

    @Test
    public void worksWithoutAServo() {
        BallGate none = new BallGate(null, now);
        run(none, true, true, 5);
        assertFalse(none.isAvailable());
    }
}
