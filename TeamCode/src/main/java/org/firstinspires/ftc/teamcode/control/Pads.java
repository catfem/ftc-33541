package org.firstinspires.ftc.teamcode.control;

import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * WHO DRIVES, AND WHICH BUTTONS COUNT (team, 26 Dec 2026: "Change the gp1 button, only keep LT LB RT and driving. Gp2 can take over exchange with Gp1
 * by pressing a button which is not used now. And they can be switched back too. But when inited the gp1 is always gp1.").
 *
 *  - The DRIVER's gamepad: both sticks, left trigger, left bumper, right trigger. Nothing else on it does anything.
 *  - The HELPER's gamepad: the reports (BallReport) and the hive, as gamepad 2 always had them. With its LEFT TRIGGER HELD the same buttons do
 *    what they did on gamepad 1 before (extra).
 *  - At INIT and at every START gamepad 1 is the driver's. START pressed alone (not START + A / B: that tells the Driver Station which gamepad
 *    it is) exchanges the two: on gamepad 2 always, to take over and to give back; on gamepad 1 only while gamepad 2 drives, to take back.
 *
 * What is still held from before an exchange counts only after it was let go once: no burst, no reversing, no report by accident. The new driver's sticks
 * work at once. The same for a button held while the helper presses or lets go of the left trigger.
 *
 * One picture of both gamepads per loop: the SDK writes new values into gamepad1 / gamepad2 at any moment, also in the middle of a loop, and a press
 * that came between looking at a button and keeping "how it was before" was lost.
 */
public class Pads {

    /** Never written to. */
    private static final Gamepad NOTHING = new Gamepad();
    private static final double PRESSED = 0.2, FIRM = 0.5;

    private final Gamepad[] real = new Gamepad[2];
    private final Gamepad[] now = {new Gamepad(), new Gamepad()}, was = {new Gamepad(), new Gamepad()};
    private int driving = 0;
    private boolean extraHeld = false, exchangedNow = false;
    private boolean driverWaits = false, helperWaits = false, helperWaitsAll = false;
    private final boolean[] startAlone = new boolean[2];
    private final int[] startId = new int[2];

    /** The driver's: only the sticks, the triggers and the left bumper are meant to be read. */
    public Gamepad driver = NOTHING;
    /** The helper's buttons for the reports and the hive; nothing pressed while the left trigger is held. */
    public Gamepad report = NOTHING;
    /** The helper's buttons while the left trigger is held, else nothing pressed; and the same one loop before. */
    public Gamepad extra = NOTHING, extraWas = NOTHING;

    /**
     * Once per loop, before anything reads a button.
     * @param mayExchange  false before START
     */
    public void update(Gamepad gamepad1, Gamepad gamepad2, boolean mayExchange) {
        real[0] = gamepad1;
        real[1] = gamepad2;
        extraWas = extra;                                    // that picture is kept: it is "was" now
        for (int k = 0; k < 2; k++) {
            Gamepad older = was[k];
            was[k] = now[k];
            now[k] = older;
            now[k].copy(real[k]);
        }
        exchangedNow = false;
        for (int k = 0; k < 2; k++) if (startLetGo(k, mayExchange) && (k == 1 || driving == 1)) exchangedNow = true;
        if (exchangedNow) {
            driving = 1 - driving;
            driverWaits = helperWaits = helperWaitsAll = true;
            extraWas = NOTHING;
        }

        Gamepad d = now[driving], h = now[1 - driving];
        if (driverWaits && d.left_trigger <= PRESSED && d.right_trigger <= PRESSED && !d.left_bumper) driverWaits = false;
        if (driverWaits) {
            d.left_trigger = d.right_trigger = 0;
            d.left_bumper = false;
        }
        driver = d;

        boolean buttons = anyButton(h), held = h.left_trigger > (extraHeld ? PRESSED : FIRM) && h.right_trigger <= PRESSED;
        if (held != extraHeld && buttons && anyButton(was[1 - driving])) helperWaits = true;
        extraHeld = held;
        if (helperWaits && !buttons && (!helperWaitsAll || h.left_trigger <= PRESSED && h.right_trigger <= PRESSED)) helperWaits = helperWaitsAll = false;
        report = helperWaits || held ? NOTHING : h;
        extra = helperWaits || !held ? NOTHING : h;
    }

    /** START was pressed and let go, and nothing else with it. The gamepad is still the same one (START + A / B gives it another number). */
    private boolean startLetGo(int k, boolean counts) {
        Gamepad n = now[k], w = was[k];
        if (n.start && !w.start) {
            startAlone[k] = true;
            startId[k] = n.getGamepadId();
        }
        if (!counts || n.a || n.b || n.left_trigger > PRESSED) startAlone[k] = false;
        boolean alone = !n.start && startAlone[k] && n.getGamepadId() == startId[k];
        if (!n.start) startAlone[k] = false;
        return alone;
    }

    private static boolean anyButton(Gamepad g) {
        return g.a || g.b || g.x || g.y || g.dpad_up || g.dpad_down || g.dpad_left || g.dpad_right || g.left_bumper || g.right_bumper
                || g.left_stick_button || g.right_stick_button || g.back || g.share || g.start;
    }

    /** Both of the helper's triggers pressed firmly. */
    public boolean bothTriggers(boolean alreadyDown) {
        Gamepad h = now[1 - driving];
        return !helperWaitsAll && Math.min(h.left_trigger, h.right_trigger) > (alreadyDown ? PRESSED : 0.7);
    }

    /** This loop the two were exchanged. */
    public boolean isExchangedNow() { return exchangedNow; }
    /** Gamepad 2 drives. */
    public boolean isExchanged() { return driving == 1; }
    /** The real ones, to let them rumble. */
    public Gamepad driverPad() { return real[driving]; }
    public Gamepad helperPad() { return real[1 - driving]; }
}
