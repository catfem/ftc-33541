package org.firstinspires.ftc.teamcode.web;

/** Field-view placement of the Pinpoint origin, in field inches and degrees from +X. */
public final class FieldStart {
    public final int x, y, degrees;
    public final double heading;
    private final double cos, sin;

    private FieldStart(int x, int y, int degrees) {
        this.x = x;
        this.y = y;
        this.degrees = degrees;
        heading = Math.toRadians(degrees);
        cos = Math.cos(heading);
        sin = Math.sin(heading);
    }

    public static FieldStart parse(String value) {
        if (value == null) return null;
        String[] parts = value.split(",", -1);
        if (parts.length != 3) return null;
        try {
            int x = Integer.parseInt(parts[0]), y = Integer.parseInt(parts[1]);
            int h = Integer.parseInt(parts[2]);
            if (x < -72 || x > 72 || y < -72 || y > 72 || h < 0 || h >= 360) return null;
            return new FieldStart(x, y, h);
        } catch (NumberFormatException e) {
            return null;
        }
    }

    public double fieldX(double forward, double left) { return x + forward * cos - left * sin; }
    public double fieldY(double forward, double left) { return y + forward * sin + left * cos; }
}
