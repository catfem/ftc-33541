package org.firstinspires.ftc.teamcode.control;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import org.firstinspires.ftc.teamcode.web.FieldStart;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * One auto: its name, where the robot stands at INIT, and what it does from there (PathPlan's text). Drawn from one alliance's
 * side; the other alliance gets it turned by half a turn around the field's middle, like the field itself.
 *
 * The page saves the team's own ones (tuning/AutoStore), READY are the ones that come with the code. Numbers: field inches, x
 * towards the audience, y towards blue, degrees from +x. No hardware in here.
 */
public final class Auto {

    /**
     * Drawn for red, checked in the simulator on every robot of PathSim. The main start is flat against the audience wall in front of the
     * hive: from there the 4 preloaded pollen go into the raised cell, with its 3 nectar that makes 7 and the hive tips.
     *
     * More tips (25 Dec 2026): every further one needs 7 pollen = 2 loads, and then the other cell is up.
     *  - 2 tips: garden corner, then the flower at the rear wall, both into the far cell. ~8 s are left, so it waits longer for full loads:
     *    up to 8 s at the flower (4 before; 25 Dec 13:45, the logs: 1 and 2 pollen in 4 s). With 4 in it goes on at once.
     *  - 3 tips, alone: the flower at the red wall, the one at the rear wall (far cell tips), 4 of the pollen that just fell out of it, the garden
     *    (near cell tips). That is more than Auto on most robots (simulated: the third tip on 1 of 6): it says so, and it can't park.
     *
     * At a flower (team, 25 Dec): turn to it 23 in away with the arms going down, stop, straight in to 12 in (there the arms' tips are at the
     * wall by the CAD), load, straight back out to 23 in, arms up. PathPlan adds the stop.
     */
    public static final List<Auto> READY = Collections.unmodifiableList(Arrays.asList(
            new Auto("Tip + park", "64,-13,180", "100s;-36,-59,180,h,42,-60", true),
            new Auto("Tip + garden + park", "64,-13,180", "100s;48,-57,0,h;61,-63,0,hiw1;-54,-20,10,hs,12,-40,-34,-58;-36,-59,10,h", true),
            new Auto("Tip + leave", "64,-13,180", "100s;44,-40,180,h", true),
            new Auto("Side start: tip + park", "46,-64,90", "100;50,-22,165,hs;-36,-59,180,h,34,-60", true),
            new Auto("Only shoot", "64,-13,180", "100s", true),
            new Auto("2 tips + park", "64,-13,180", "100s;48,-57,0,h;61,-63,0,hiw2;-52,-17,7,hs,6,-40,-30,-64;-46,-24,180,ha;-57,-24,180,hiaw8;-46,-24,180,ha;-53,-19,10,hs;-36,-59,20,h", true),
            new Auto("3 tips", "64,-13,180", "100s;24,-48,270,ha,39,-33;24,-57,270,hiaw3;24,-46,270,ha;-38,-37,47,hs,18,-47,3,-45;-46,-24,180,ha;-57,-24,180,hiaw3;-46,-24,180,ha;-48,-17,8,hs;"
                    + "-45,-15,12,hiw2;47,-46,133,hs,-34,-41,-13,-62;61,-62,10,hiw1;51,-49,134,hs", true)));

    public final String name, path;
    public final FieldStart start;
    /** It came with the code: it can't be changed or deleted. */
    public final boolean ready;

    private Auto(String name, String start, String path, boolean ready) {
        this(name, FieldStart.parse(start), path, ready);
    }

    private Auto(String name, FieldStart start, String path, boolean ready) {
        this.name = name;
        this.start = start;
        this.path = path;
        this.ready = ready;
    }

    /** From texts (the page, the saved file), null: that is not an auto. */
    public static Auto read(String name, String start, String path) {
        FieldStart from = FieldStart.parse(start);
        if (name == null || !name.matches("[A-Za-z0-9][A-Za-z0-9 +&:.()_-]{0,29}") || from == null || !PathPlan.isPath(path)) return null;
        return new Auto(name.trim(), from, path, false);
    }

    public boolean isBlue() { return start.y > 0; }

    /** The same auto for this alliance. */
    public Auto forAlliance(boolean blue) { return blue == isBlue() ? this : new Auto(name, start.turned(), PathPlan.turned(path), ready); }

    /** The same auto at this speed (percent). */
    public Auto atSpeed(int percent) { return new Auto(name, start, PathPlan.atSpeed(path, percent), ready); }

    /** Only the burst at the start, if it begins with one (for a robot that can't drive or doesn't know where it is), else null. */
    public Auto onlyShoot() {
        String speed = path.split(";")[0];
        return speed.endsWith("s") ? new Auto(name, start, speed, ready) : null;
    }

    public PathPlan plan() { return PathPlan.parse(path, start.x, start.y, start.heading); }

    /** What it scores if every pollen goes in. */
    public static String score(PathPlan plan) {
        String what = (plan.tips > 0 ? plan.tips == 1 ? "tip, " : plan.tips + " tips, " : "") + (plan.leaves ? "leave, " : "") + (plan.parks ? "park, " : "");
        return what.isEmpty() ? "0 points" : what.substring(0, what.length() - 2) + ": " + plan.points + " points";
    }

    /** How to put the robot on the field, in words a tape measure understands. */
    public String placement() {
        double[] reach = {ROBOT_FRONT_IN, ROBOT_LEFT_IN, ROBOT_BACK_IN, ROBOT_RIGHT_IN};
        String[] sides = {"front", "left side", "back", "right side"}, walls = {"audience wall", "blue wall", "rear wall", "red wall"};
        double half = FIELD_SIZE_IN / 2;
        if (start.degrees % 90 != 0) return String.format(Locale.US, "Stand it at x %.0f, y %.0f, facing %d degrees.", start.x, start.y, start.degrees);
        int turn = start.degrees / 90, wall = -1;                          // side k of the robot points at wall (k + turn) % 4
        double[] gap = new double[4];
        for (int w = 0; w < 4; w++) {
            double at = w == 0 ? start.x : w == 1 ? start.y : w == 2 ? -start.x : -start.y;
            gap[w] = half - at - reach[(w - turn + 4) % 4];
            if (gap[w] < 1.2 && (wall < 0 || gap[w] < gap[wall])) wall = w;
        }
        if (wall < 0) return String.format(Locale.US, "Stand it at x %.0f, y %.0f, facing the %s.", start.x, start.y, walls[turn]);
        // along the wall: from its middle or from the corner, whichever is nearer
        int a = (wall + 1) % 4, b = (wall + 3) % 4, near = gap[a] < gap[b] ? a : b;
        String side = sides[(near - turn + 4) % 4];
        double corner = gap[near], middle = Math.min(Math.abs(half - gap[a]), Math.abs(half - gap[b]));
        String to = String.format(Locale.US, "%.1f in from the %s", corner, walls[near]);
        if (middle < corner) {
            int m = Math.abs(half - gap[a]) < Math.abs(half - gap[b]) ? a : b;
            side = sides[(m - turn + 4) % 4];
            to = String.format(Locale.US, "%.1f in from the middle of that wall", middle);
        }
        return String.format(Locale.US, "%s flat against the %s, %s %s.", capital(sides[(wall - turn + 4) % 4]), walls[wall], side, to);
    }

    private static String capital(String text) { return Character.toUpperCase(text.charAt(0)) + text.substring(1); }
}
