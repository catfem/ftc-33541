package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.Test;

import java.lang.reflect.Proxy;

/** flower1 and flower2: 0 at START, always opposite ways. */
public class FlowersTest {

    /** What a servo was told; real = where its shaft goes (REVERSE counts from the other end, like the SDK). */
    private static class Fake {
        Servo.Direction direction;
        double position = Double.NaN;
        int writes = 0;
        final Servo servo = (Servo) Proxy.newProxyInstance(Servo.class.getClassLoader(), new Class<?>[]{Servo.class}, (p, m, a) -> {
            if (m.getName().equals("setDirection")) direction = (Servo.Direction) a[0];
            if (m.getName().equals("setPosition")) { position = (Double) a[0]; writes++; }
            return null;
        });
        double real() { return direction == Servo.Direction.REVERSE ? 1 - position : position; }
    }

    private final Fake one = new Fake(), two = new Fake();

    @Test
    public void nothingMovesBeforeStartAndThenBothGoToZeroOnce() {
        Flowers flowers = new Flowers(one.servo, two.servo);
        assertEquals(0, one.writes + two.writes);
        for (int i = 0; i < 5; i++) flowers.start();
        assertEquals(0, one.position, 0);
        assertEquals(0, two.position, 0);
        assertEquals(1, one.writes);
        assertEquals(1, two.writes);
    }

    @Test
    public void eachGoesToItsOwnPositionInOppositeDirections() {
        Flowers flowers = new Flowers(one.servo, two.servo);
        flowers.start();
        double from1 = one.real(), from2 = two.real();
        flowers.toggle();
        assertEquals(RobotConstants.FLOWER_1_MOVED, one.position, 0);
        assertEquals(RobotConstants.FLOWER_2_MOVED, two.position, 0);
        assertTrue(one.real() > from1);
        assertTrue(two.real() < from2);
        flowers.toggle();
        assertEquals(from1, one.real(), 1e-9);
        assertEquals(from2, two.real(), 1e-9);
    }

    @Test
    public void aMissingServoIsLeftOut() {
        Flowers flowers = new Flowers(one.servo, (Servo) null);
        flowers.start();
        flowers.toggle();
        assertEquals(2, one.writes);
        assertTrue(flowers.getStatus().contains("flower2"));
        assertTrue(!flowers.getStatus().contains("flower1"));
    }
}
