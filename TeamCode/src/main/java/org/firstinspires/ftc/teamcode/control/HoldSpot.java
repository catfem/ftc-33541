package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * The counter hit's spot: how far off it is the robot? (team, 22 Dec 2026)
 *
 * Measured with the pods' own count since the spot was set (PodCount). The position on the field gets
 * HOLD_FIELD_WEIGHT of it, as long as it is possible. Impossible (it leaped, it is outside the field, or it is
 * HOLD_FIELD_APART_IN away from what the pods counted): the pods' count alone. When it is possible again it
 * starts from where the pods say the robot is, so a leap never moves the spot.
 *
 * No hardware in here: the PC tests run it. Inches, radians, + = forward, left, counter-clockwise.
 */
public class HoldSpot {

    private double podX, podY, fieldX, fieldY;
    private boolean fieldUsed = false;
    private double forward = 0, left = 0;

    /** The spot is here: {x, y, heading} counted by the pods. The field position joins at the next update. */
    public void set(double[] pods) {
        podX = pods[0];
        podY = pods[1];
        fieldUsed = false;
        forward = left = 0;
    }

    /** @param pods, field  {x, y, heading} of the robot now    @param fieldPossible  the field position can be true */
    public void update(double[] pods, double[] field, boolean fieldPossible) {
        double c = Math.cos(pods[2]), s = Math.sin(pods[2]), ex = podX - pods[0], ey = podY - pods[1];
        forward = ex * c + ey * s;
        left = -ex * s + ey * c;
        if (!fieldPossible) {
            fieldUsed = false;
            return;
        }
        double cf = Math.cos(field[2]), sf = Math.sin(field[2]);
        if (fieldUsed) {
            double fx = fieldX - field[0], fy = fieldY - field[1];
            double apartF = fx * cf + fy * sf - forward, apartL = -fx * sf + fy * cf - left;
            if (Math.hypot(apartF, apartL) <= HOLD_FIELD_APART_IN) {
                forward += HOLD_FIELD_WEIGHT * apartF;
                left += HOLD_FIELD_WEIGHT * apartL;
                return;
            }
        }
        fieldX = field[0] + forward * cf - left * sf;                 // joins (again) where the pods say
        fieldY = field[1] + forward * sf + left * cf;
        fieldUsed = true;
    }

    /** To the spot, as the robot sees it: forward and left. */
    public double getForward() { return forward; }
    public double getLeft() { return left; }
    public boolean isFieldUsed() { return fieldUsed; }
}
