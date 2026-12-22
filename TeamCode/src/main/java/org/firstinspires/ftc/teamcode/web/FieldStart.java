package org.firstinspires.ftc.teamcode.web;

/** Where the robot stood at INIT (the Pinpoint's origin): field inches, degrees from +X. Placed on the page in whole numbers. */
public final class FieldStart {
    public final double x, y, heading;
    public final int degrees;
    private final double cos, sin;

    /** heading in radians */
    public FieldStart(double x, double y, double heading) {
        this.x = x;
        this.y = y;
        this.heading = heading;
        degrees = (int) ((Math.round(Math.toDegrees(heading)) % 360 + 360) % 360);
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
            return new FieldStart(x, y, Math.toRadians(h));
        } catch (NumberFormatException e) {
            return null;
        }
    }

    /** "x,y,degrees" as parse reads it. */
    public String text() { return Math.round(x) + "," + Math.round(y) + "," + degrees; }

    /** The same spot from the other alliance's side: half a turn around the field's middle. */
    public FieldStart turned() { return new FieldStart(0 - x, 0 - y, Math.toRadians((degrees + 180) % 360)); }

    public double fieldX(double forward, double left) { return x + forward * cos - left * sin; }
    public double fieldY(double forward, double left) { return y + forward * sin + left * cos; }
}
