package org.firstinspires.ftc.teamcode.web;

import org.firstinspires.ftc.teamcode.tuning.AutoStore;
import org.junit.After;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

/** What the page asks for. */
public class FieldViewTest {

    @After public void clear() {
        AutoStore.testFile = null;
        FieldView.begin("test");
        FieldView.end();
        FieldView.setStart(null);
    }

    @Test public void aRunCanKnowItsOwnSpot() {
        FieldView.setStart(FieldStart.parse("60,-50,180"));
        FieldView.begin("TeleOp");
        assertEquals(60, FieldView.getStart().x, 0);
        FieldView.begin("TeleOp after Auto", new FieldStart(-36.5, -59, Math.PI));
        assertEquals(-36.5, FieldView.getStart().x, 0);
        String json = FieldView.json(-1, 0);
        assertTrue(json, json.contains("\"start\":{\"x\":60,\"y\":-50,\"h\":180}") && json.contains("\"at\":{\"x\":-36.5,"));
        FieldView.begin("TeleOp");
        assertEquals(60, FieldView.getStart().x, 0);
    }

    /** The next OpMode, before its START: the last run's spot is over, only the page still shows it. */
    @Test public void theLastRunsSpotEndsWithIt() {
        FieldView.begin("Auto", new FieldStart(-36.5, -59, Math.PI));
        FieldView.end();
        assertNull(FieldView.getStart());
        assertTrue(FieldView.json(-1, 0).contains("\"at\":{\"x\":-36.5,"));
        FieldView.setStart(FieldStart.parse("60,-50,180"));
        assertEquals(60, FieldView.getStart().x, 0);
    }

    @Test public void theListOfAutosAndAPlan() throws java.io.IOException {
        java.io.File none = java.io.File.createTempFile("autos", ".txt");                       // not the robot's list
        assertTrue(none.delete());
        AutoStore.testFile = none;
        AutoStore.load(true);
        String all = FieldView.autosJson();
        assertTrue(all, all.contains("\"name\":\"Tip + park\"") && all.contains("\"score\":\"tip, leave, park: 28 points\"") && all.contains("\"things\":[[0,-24.7,"));
        String plan = FieldView.planJson("64,-13,180", "100s;44,-40,180,h");
        assertTrue(plan, plan.contains("\"score\":\"tip, leave: 23 points\"") && plan.contains("\"parts\":[[3,0,2.") && plan.contains("\"play\":[[0,64,-13,180,0]"));
        String arms = FieldView.planJson("64,-13,180", "100;-46,-24,180,h,40,-55;-57,-24,180,ha");
        assertTrue(arms, arms.contains(",-57,-24,180,") && arms.contains(",180,1]"));           // the flower arms are down there
        assertNull(FieldView.planJson("64,-13", "100s"));
    }
}
