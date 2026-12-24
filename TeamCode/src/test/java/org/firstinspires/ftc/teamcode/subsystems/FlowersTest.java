package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.calib.Item;

import java.lang.reflect.Proxy;

/** flower1 and flower2: up at START, opposite ways, hold when down, released when up. */
public class FlowersTest {

    /** What a servo was told; real = where its shaft goes (REVERSE counts from the other end, like the SDK). */
    private static class Fake {
        Servo.Direction direction;
        double position = Double.NaN;
        int writes = 0;
        boolean holds = false;
        final Servo servo = (Servo) Proxy.newProxyInstance(Servo.class.getClassLoader(),
                new Class<?>[]{Servo.class, PwmControl.class}, (p, m, a) -> {
            if (m.getName().equals("setDirection")) direction = (Servo.Direction) a[0];
            if (m.getName().equals("setPosition")) { position = (Double) a[0]; holds = true; writes++; }
            if (m.getName().equals("setPwmEnable")) holds = true;
            if (m.getName().equals("setPwmDisable")) holds = false;
            return null;
        });
        double real() { return direction == Servo.Direction.REVERSE ? 1 - position : position; }
    }

    private final Fake one = new Fake(), two = new Fake();

    private static void run(Flowers flowers, double from, double to) {
        for (double t = from; t < to; t += 0.02) flowers.update(t);
    }

    @Test
    public void upAtStartAndReleasedOnceThere() {
        Flowers flowers = new Flowers(one.servo, two.servo);
        assertEquals("nothing moves at INIT", 0, one.writes + two.writes);
        run(flowers, 100, 100 + FLOWER_RELEASE_S - 0.05);
        assertEquals(FLOWER_UP, one.position, 0);
        assertEquals(FLOWER_UP, two.position, 0);
        assertTrue("still on its way", one.holds && two.holds);
        run(flowers, 100 + FLOWER_RELEASE_S, 110);
        assertFalse(one.holds || two.holds);
        assertEquals("sent once", 2, one.writes + two.writes);
    }

    @Test
    public void downTheyHoldInOppositeDirections() {
        Flowers flowers = new Flowers(one.servo, two.servo);
        run(flowers, 100, 105);
        double from1 = one.real(), from2 = two.real();
        flowers.toggle(105);
        run(flowers, 105, 130);
        assertEquals(FLOWER_1_DOWN, one.position, 0);
        assertEquals(FLOWER_2_DOWN, two.position, 0);
        assertEquals("both at the same position (team, 24 Dec)", one.position, two.position, 0);
        assertTrue("Auto Calibrate can save it", Item.FLOWER_1.isBelievable(FLOWER_1_DOWN) && Item.FLOWER_2.isBelievable(FLOWER_2_DOWN));
        assertTrue(one.real() > from1);
        assertTrue(two.real() < from2);
        assertTrue("holds as long as it is down", one.holds && two.holds);
        flowers.toggle(130);
        assertTrue("driven up", one.holds && two.holds);
        run(flowers, 130, 132);
        assertEquals(from1, one.real(), 1e-9);
        assertFalse(one.holds || two.holds);
    }

    @Test
    public void downAgainBeforeTheReleaseStaysHeld() {
        Flowers flowers = new Flowers(one.servo, two.servo);
        flowers.toggle(100);
        flowers.toggle(101);
        run(flowers, 101, 101.3);
        flowers.toggle(101.3);
        run(flowers, 101.3, 110);
        assertEquals(FLOWER_1_DOWN, one.position, 0);
        assertTrue(one.holds && two.holds);
    }

    @Test
    public void aMissingServoIsLeftOut() {
        Flowers flowers = new Flowers(one.servo, (Servo) null);
        run(flowers, 100, 105);
        flowers.toggle(105);
        assertEquals(FLOWER_1_DOWN, one.position, 0);
        assertTrue(flowers.getStatus().contains("flower2"));
        assertFalse(flowers.getStatus().contains("flower1"));
    }
}
