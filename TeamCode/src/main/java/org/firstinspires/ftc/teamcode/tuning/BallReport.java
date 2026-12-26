package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotConstants;

import java.util.Arrays;
import java.util.Locale;

/**
 * GAMEPAD 2: report how pollen 1-4 of the last burst landed. This is the ONLY input the robot
 * learns from (BurstController.applyReport -> ShotWindow.learn). Gamepad 2 rumbles when a burst
 * is ready to report.
 *
 *   dpad left / right   select pollen 1..4
 *   dpad up / down      per-pollen control: the selected pollen's trim +/- POLLEN_TRIM_STEP rpm
 *   A                   IN    (scored)            } sets the selected pollen and
 *   X                   LOW   (short / under)     } jumps to the next one, so you
 *   Y                   HIGH  (long / over)       } can just press 4 buttons
 *   B                   MISS  (sideways / jam - not a speed problem, not learned)
 *   right bumper        SUBMIT -> learn (a second submit for the same burst replaces the first).
 *                       With nothing marked: ALL 4 IN, one press for the most common burst (team, 25 Dec 2026: "make it consistent learning";
 *                       until then 53 of 496 bursts were reported, five presses each). Only for a burst that has no report yet.
 *                       Fewer than 4 counted: those are written down as IN, but teach nothing.
 *                       Pressed before the robot has finished counting the burst (~0.7 s after the last pollen): kept until then.
 *   left bumper         clear the report
 *   share / back        UNDO: everything learned and adjusted goes back to how it was before the last reported burst;
 *                       again = before the one before that. No report yet: what the last burst adjusted by itself
 * Only a full burst teaches: 4 pollen counted, all 4 reported (B = MISS counts as reported).
 */
public class BallReport {

    public enum Status {
        NONE("---"), IN("IN"), LOW("LOW"), HIGH("HIGH"), MISS("MISS");
        public final String label;
        Status(String label) { this.label = label; }
    }

    public static final int BALLS = 4;

    private final Status[] balls = new Status[BALLS];
    private final Gamepad prev = new Gamepad();
    private int selected = 0, seenBurst = 0, reportedBurst = -1;
    private boolean learning = false;
    /** The marks belong to the burst that still runs; and RB was pressed for it already. */
    private boolean early = false, waiting = false;
    /** For the Driver Station: this run's bursts, and how many of them taught something. */
    private int bursts = 0, learnedReports = 0;
    private String lastAction = "Shoot a burst, then report pollen 1-4 here";

    public BallReport() {
        clear();
    }

    public void clear() {
        for (int i = 0; i < BALLS; i++) balls[i] = Status.NONE;
        selected = 0;
        early = waiting = false;
    }

    /**
     * One loop of gamepad 2.
     * @return the log stage of a report submitted this loop ("REPORT_burst3_IN/IN/LOW/---"), else null
     */
    public String update(Gamepad g, BurstController burst) { return update(g, g, burst); }

    /** The same with the buttons from one and the rumbling on another (control/Pads: the buttons are a picture of the gamepad). */
    public String update(Gamepad g, Gamepad rumbles, BurstController burst) {
        String submitted = null;
        boolean submit = false;
        if (learning && !burst.isLearning()) {               // what it learned, once it is done (beside the drive loop)
            learning = false;
            lastAction = burst.getLastAction();
        }
        if (burst.getBurstsDone() != seenBurst) {            // a new burst to report
            seenBurst = burst.getBurstsDone();
            submit = waiting;
            if (!early) clear();                             // marks for the burst before, never sent
            early = waiting = false;
            rumbles.rumble(300);
        }
        int live = burst.getLiveCount();
        if (early && live == 0) clear();                     // the shooter went off: that burst doesn't count
        if (g.dpad_right && !prev.dpad_right) selected = (selected + 1) % BALLS;
        if (g.dpad_left && !prev.dpad_left)   selected = (selected + BALLS - 1) % BALLS;

        if (g.dpad_up && !prev.dpad_up) {
            burst.adjustTrim(selected, RobotConstants.POLLEN_TRIM_STEP);
            lastAction = burst.getLastAction();
        }
        if (g.dpad_down && !prev.dpad_down) {
            burst.adjustTrim(selected, -RobotConstants.POLLEN_TRIM_STEP);
            lastAction = burst.getLastAction();
        }
        // not with START held: START + A / B is how the Driver Station assigns gamepads
        if (g.a && !prev.a && !g.start) mark(Status.IN, live);
        if (g.x && !prev.x) mark(Status.LOW, live);
        if (g.y && !prev.y) mark(Status.HIGH, live);
        if (g.b && !prev.b && !g.start) mark(Status.MISS, live);

        if (g.right_bumper && !prev.right_bumper) {
            // All 4 have left, only the count is not sure yet: the report is about them, not about the burst before.
            if (early || live == BALLS && nothingMarked()) {
                early = waiting = true;
                lastAction = "Report kept, the burst is still being counted";
            } else submit = true;
        }
        if (submit && nothingMarked()) {
            submit = false;
            if (seenBurst == 0) lastAction = "Shoot a burst first";
            else if (reportedBurst == seenBurst) lastAction = "Burst " + seenBurst + " has its report. To change it: mark all 4 again, then RB";
            else {
                Arrays.fill(balls, 0, burst.getLastCounted(), Status.IN);
                submit = true;
            }
        }
        if (submit) {
            reportedBurst = seenBurst;
            StringBuilder sb = new StringBuilder();
            for (Status s : balls) sb.append(sb.length() > 0 ? "/" : "").append(s.label);
            submitted = "REPORT_burst" + seenBurst + "_" + sb;
            burst.applyReport(balls.clone());
            lastAction = burst.getLastAction();
            learning = burst.isLearning();
            rumbles.rumbleBlips(2);
            clear();
        }
        if (g.left_bumper && !prev.left_bumper) {
            clear();
            lastAction = "Report cleared";
        }
        if ((g.share || g.back) && !(prev.share || prev.back)) {
            if (waiting) {                                   // takes back what was just pressed, not the burst before
                clear();
                lastAction = "Report cleared";
            } else {
                burst.undoReport();
                lastAction = burst.getLastAction();
            }
            rumbles.rumbleBlips(2);
        }
        bursts = burst.getBurstsDone();
        learnedReports = burst.getLearnedReports();
        prev.copy(g);
        return submitted;
    }

    private boolean nothingMarked() {
        for (Status s : balls) if (s != Status.NONE) return false;
        return true;
    }

    private void mark(Status s, int live) {
        // The first mark while the next burst runs: about that one, unless marks for the one before were started.
        if (live > 0 && nothingMarked() && (live == BALLS || reportedBurst == seenBurst)) early = true;
        balls[selected] = s;
        if (selected < BALLS - 1) selected++;
    }

    public void addTelemetry(Telemetry t) {
        StringBuilder sb = new StringBuilder("POLLEN (gp2):");
        for (int i = 0; i < BALLS; i++) {
            sb.append(i == selected ? " >" : "  ").append(i + 1).append(':').append(balls[i].label);
        }
        t.addLine(sb.toString());
        t.addLine("  ALL 4 IN: just RB  |  else A=in X=low Y=high B=miss, then RB");
        t.addLine("  dpad L/R=pollen U/D=its trim  LB=clear  SHARE=UNDO (again = one further back)");
        t.addLine(String.format(Locale.US, "  Learned from %d of %d bursts%s", learnedReports, bursts,
                bursts > 0 && reportedBurst != seenBurst ? "  -> burst " + seenBurst + " has no report yet" : ""));
        t.addLine("  Report: " + lastAction);
    }
}
