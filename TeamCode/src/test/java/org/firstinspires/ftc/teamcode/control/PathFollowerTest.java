package org.firstinspires.ftc.teamcode.control;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

/** Drives the paths of PathSim with simulated robots, and reads path texts. */
public class PathFollowerTest {

    private static final PathSim.Trouble NONE = new PathSim.Trouble();

    @Test public void ourRobotsDriveEveryPath() {
        for (String[] p : PathSim.PATHS) {
            PathPlan plan = PathSim.plan(p);
            for (PathSim.Robot r : PathSim.ALU) {
                PathSim.Result q = PathSim.drive(plan, r, NONE);
                String what = p[0] + ": " + q;
                assertEquals(what, PathFollower.State.DONE, q.state);
                assertTrue(what, q.end < 0.8 && q.endDeg < 3);
                assertTrue(what, q.worst < 3);
                assertTrue(what, q.seconds < 1.3 * plan.seconds + 0.5);
            }
        }
    }

    @Test public void theWoodenRobotsGetThereToo() {
        for (String[] p : PathSim.PATHS) {
            for (PathSim.Robot r : PathSim.WOOD) {
                PathSim.Result q = PathSim.drive(PathSim.plan(p), r, NONE);
                assertEquals(p[0] + ": " + q, PathFollower.State.DONE, q.state);
                assertTrue(p[0] + ": " + q, q.end < 1);
            }
        }
    }

    @Test public void goesOnWhenThePositionIsBack() {
        PathSim.Result q = PathSim.drive(PathSim.plan(PathSim.PATHS[9]), PathSim.ALU[0], PathSim.noPosition(1, 1.5));
        assertEquals(q.toString(), PathFollower.State.DONE, q.state);
        assertTrue(q.toString(), q.end < 1);
    }

    @Test public void stopsAtAWall() {
        PathPlan plan = PathPlan.parse("100;60,0,0,h", 0, 0, 0);
        PathSim.Result q = PathSim.drive(plan, PathSim.ALU[0], PathSim.wall(40));
        assertTrue(q.toString(), q.seconds > 6);                           // it tried again and again first
        assertEquals(q.toString(), PathFollower.State.BLOCKED, q.state);
        double[] last = q.trace.get(q.trace.size() - 1);
        assertEquals(0, Math.abs(last[7]) + Math.abs(last[8]) + Math.abs(last[9]), 0);       // motors off
    }

    @Test public void goesOnWhenTheWayIsFree() {
        PathSim.Trouble other = PathSim.wall(40);
        other.wallGone = 4;
        PathSim.Result q = PathSim.drive(PathPlan.parse("100;60,0,0,h", 0, 0, 0), PathSim.ALU[0], other);
        assertEquals(q.toString(), PathFollower.State.DONE, q.state);
        assertTrue(q.toString(), q.end < 1);
    }

    @Test public void slowPathsAreSlow() {
        String[] half = PathSim.PATHS[10];
        PathSim.Result q = PathSim.drive(PathSim.plan(half), PathSim.ALU[3], NONE);
        double top = 0;
        for (double[] t : q.trace) top = Math.max(top, t[4]);
        assertTrue("" + top, top < 45);
    }

    @Test public void readsOnlyGoodText() {
        assertTrue(PathPlan.isPath("50;40,-50,180,h"));
        assertTrue(PathPlan.isPath("100;40,-50,180,h;0,-55,0,f,10,10;-50,20,180,b,-30,-59,-33,-5"));
        for (String bad : new String[]{null, "", "50", "50;", "10;40,0,0,h", "101;40,0,0,h", "50;80,0,0,h", "50;40,0,360,h", "50;40,0,0,x", "50;40,0,0",
                "50;40,0,0,h,1", "50;40,0,0,h,1,2,3,4,5,6", "50;4.5,0,0,h", "NaN;40,0,0,h", "50;<b>,0,0,h"})
            assertFalse("" + bad, PathPlan.isPath(bad));
        StringBuilder many = new StringBuilder("50");
        for (int i = 0; i <= PathPlan.MAX_POINTS; i++) many.append(";").append(i).append(",0,0,h");
        assertFalse(PathPlan.isPath(many.toString()));
        assertNull(PathPlan.parse("50;", 0, 0, 0));
    }

    @Test public void warnsAboutTheHiveAndTheFlowers() {
        assertEquals("", PathPlan.parse("50;40,-50,180,h;0,-52,180,h", 60, -13, Math.PI).warning);
        String through = PathPlan.parse("50;0,-20,180,h", 60, -20, Math.PI).warning;
        assertTrue(through, through.contains("hive"));
        String flower = PathPlan.parse("50;24,-60,180,h", 60, -13, Math.PI).warning;
        assertTrue(flower, flower.contains("flower"));
        assertEquals("", PathPlan.parse("50;50,-13,180,h", 64, -13, Math.PI).warning);       // the usual INIT spots: no false alarm
        assertEquals("", PathPlan.parse("50;-50,13,0,h", -64, 13, 0).warning);
        // between the hives: free. Across them, or along beyond one: its frame is there
        assertTrue(PathPlan.parse("50;40,-25,180,h;0,-25,180,h", 64, -13, Math.PI).warning.contains("hive frame"));
        assertTrue(PathPlan.parse("50;0,-45,90,h;0,-20,90,h", 0, -60, Math.PI / 2).warning.contains("hive frame"));
        assertEquals("", PathPlan.parse("50;0,-13,180,h", 64, -13, Math.PI).warning);
        assertTrue(PathPlan.parse("50;75,0,180,h", 60, 0, Math.PI) == null);
        String wall = PathPlan.parse("50;70,-13,180,h", 60, -13, Math.PI).warning;
        assertTrue(wall, wall.contains("wall"));
    }

    @Test public void endsWhereThePathEnds() {
        PathPlan plan = PathPlan.parse("50;40,-50,90,h", 60, -13, Math.PI);
        assertNotNull(plan);
        assertEquals(Math.hypot(20, 37), plan.length(), 0.1);
        assertEquals(90, Math.toDegrees(PathPlan.wrap(plan.h[plan.n - 1])), 0.1);
    }
}
