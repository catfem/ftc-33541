package org.firstinspires.ftc.teamcode.web;

import org.junit.After;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

/** The path in the page's data: it follows the INIT spot. */
public class FieldViewPathTest {

    @After public void clear() {
        FieldView.setStart(null);
        FieldView.setPath(null);
    }

    @Test public void thePathNeedsAnInitSpot() {
        assertTrue(!FieldView.json(0, 0).contains("\"path\""));
        FieldView.setPath("50;0,-50,180,h");
        assertNull(FieldView.getPath());
        assertTrue(FieldView.json(0, 0).contains("\"path\":{\"text\":\"50;0,-50,180,h\"}"));
        FieldView.setStart(FieldStart.parse("60,-50,180"));
        assertNotNull(FieldView.getPath());
        assertEquals(60, FieldView.getPath().length(), 0.1);
        assertTrue(FieldView.json(0, 0).contains("\"path\":{\"text\":\"50;0,-50,180,h\",\"in\":60,"));
        FieldView.setStart(FieldStart.parse("30,-50,180"));
        assertEquals(30, FieldView.getPath().length(), 0.1);
    }
}
