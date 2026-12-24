package org.firstinspires.ftc.teamcode.web;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.lang.reflect.Proxy;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.stream.Collectors;
import java.util.stream.Stream;

import fi.iki.elonen.NanoHTTPD;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

/** Driving from the page: what stops the robot, and that nothing else can be driven with it. */
public class WebDriveTest {

    private long now = 1_000_000;
    private String pin, key;
    private int n = 0;

    @Before public void start() { pin = WebDrive.open(); }
    @After public void end() { WebDrive.close(); }

    private static Map<String, String> sticks(Object n, Object at, Object f, Object r, Object t) {
        Map<String, String> m = new HashMap<>();
        m.put("n", "" + n); m.put("at", "" + at); m.put("f", "" + f); m.put("r", "" + r); m.put("t", "" + t);
        return m;
    }
    private String join(String pin) {
        String a = WebDrive.ask("join", pin, null, new HashMap<>(), now);
        if (a.contains("\"key\":\"")) key = a.replaceAll(".*\"key\":\"([0-9a-f]+)\".*", "$1");
        return a;
    }
    /** The page sends it with the clock of an answer it got 30 ms ago. */
    private String drive(double f, double r, double t) { return WebDrive.ask("drive", null, key, sticks(++n, now - 30, f, r, t), now); }
    private void joinAndLetGo() { join(pin); drive(0, 0, 0); }
    private WebDrive.Sticks read() { return WebDrive.read(now); }

    @Test public void onlyWithThePinAndAfterLettingGo() {
        assertNull(read());
        String other = pin.equals("0000") ? "0001" : "0000";
        assertTrue(join(other).contains("not the PIN"));
        assertTrue(drive(1, 0, 0).contains("\"key\":null"));
        assertNull(read());
        assertTrue(join(pin).contains("Let go of all keys first"));
        drive(1, 0, 0);                                   // W was held already
        assertNull(read());
        drive(0, 0, 0);
        assertTrue(read().isStill());
        assertTrue(drive(0.5, 0, -0.2).contains("You drive"));
        assertEquals(0.5, read().forward, 0);
        assertEquals(-0.2, read().turn, 0);
    }

    @Test public void guessingThePinTakesForever() {
        String other = pin.equals("0000") ? "0001" : "0000";
        for (int i = 0; i < WebDrive.WRONG_PINS; i++) assertTrue(join(other).contains("not the PIN"));
        assertTrue(join(pin).contains("Too many wrong PINs"));
        now += WebDrive.LOCK_MS;
        assertTrue(join(pin).contains("\"key\":\""));
    }

    @Test public void stopsWithoutFreshCommands() {
        joinAndLetGo();
        drive(1, 0, 0);
        now += RobotConstants.WEB_DRIVE_TIMEOUT_MS;       // since it joined
        assertNotNull(read());
        now += 1;
        assertNull(read());
        assertTrue(WebDrive.describe(now).startsWith("STOPPED"));
        drive(1, 0, 0);                                   // back, W still held: not without letting go
        assertNull(read());
        drive(0, 0, 0);
        drive(1, 0, 0);
        assertNotNull(read());
        now += WebDrive.GONE_MS + 1;
        assertNull(read());
        assertTrue(drive(0, 0, 0).contains("Stopped: no connection"));
        drive(1, 0, 0);
        assertNull(read());
    }

    @Test public void aCommandThatHungInTheWifiMovesNothing() {
        joinAndLetGo();
        drive(0.3, 0, 0);
        long sent = now;
        now += 100;
        drive(0, 0, 0);
        WebDrive.ask("drive", null, key, sticks(n - 1, sent, 1, 0, 0), now);           // passed by a newer one
        assertTrue(read().isStill());
        WebDrive.ask("drive", null, key, sticks(++n, now - 900, 1, 0, 0), now);        // the newest, but old
        assertNull(read());
        WebDrive.ask("drive", null, key, sticks(++n, now + 5000, 1, 0, 0), now);       // from the future
        assertNull(read());
    }

    @Test public void anybodyCanStopIt() {
        joinAndLetGo();
        drive(1, 0, 0);
        WebDrive.ask("stop", null, null, new HashMap<>(), now);
        assertNull(read());
        assertTrue(drive(0, 0, 0).contains("Stopped: STOP on the page"));
        drive(1, 0, 0);
        assertNull(read());
        joinAndLetGo();
        n = 0;
        WebDrive.stop("B on gamepad 1");
        assertNull(read());
        assertTrue(WebDrive.describe(now).contains("B on gamepad 1"));
    }

    @Test public void gamepadOneWins() {
        joinAndLetGo();
        drive(1, 0, 0);
        WebDrive.padDrives(now);
        assertNull(read());
        assertTrue(drive(1, 0, 0).contains("Gamepad 1 drives"));
        now += 350;
        drive(1, 0, 0);
        assertNull("still held", read());
        drive(0, 0, 0);
        drive(1, 0, 0);
        assertNotNull(read());
    }

    @Test public void oneComputerAtATime() {
        joinAndLetGo();
        drive(1, 0, 0);
        String first = key;
        assertTrue(join(pin).contains("Another computer drives"));
        assertEquals(first, key);
        assertNotNull(read());
        now += WebDrive.GONE_MS + 1;
        join(pin);
        assertFalse(first.equals(key));
        assertTrue(WebDrive.ask("drive", null, first, sticks(99, now, 1, 0, 0), now).contains("Another computer drives now"));
        assertNull(read());
    }

    @Test public void nonsenseMovesNothing() {
        joinAndLetGo();
        for (Object bad : new Object[]{"NaN", "Infinity", "", "x", "1e999"}) {
            WebDrive.ask("drive", null, key, sticks(++n, now, bad, 0, 0), now);
            assertTrue("" + bad, read().isStill());
        }
        WebDrive.ask("drive", null, key, new HashMap<>(), now);
        WebDrive.ask(null, null, key, new HashMap<>(), now);
        assertTrue(read().isStill());
        drive(50, 0, -7);
        assertEquals(1, read().forward, 1e-9);
        assertEquals(-1, read().turn, 0);
        drive(1, 1, 0);
        assertEquals(1, Math.hypot(read().forward, read().right), 1e-9);
    }

    @Test public void closedWithTheOpMode() {
        joinAndLetGo();
        drive(1, 0, 0);
        WebDrive.close();
        assertNull(read());
        assertTrue(drive(1, 0, 0).contains("on the Driver Station first"));
        assertTrue(join(pin).contains("\"open\":false"));
        assertNull(read());
        String was = key;
        WebDrive.open();
        assertTrue("an old key", WebDrive.ask("drive", null, was, sticks(1, now, 0, 0, 0), now).contains("Give the PIN"));
    }

    @Test public void upInThePicture() {
        double[] a = new WebDrive.Sticks(1, 0, 0, Double.NaN).toRobot(2);               // the robot's front, however it stands
        assertEquals(1, a[0], 0);
        assertEquals(0, a[1], 0);
        double[][] want = {{Math.PI / 2, 1, 0}, {0, 0, -1}, {Math.PI, 0, 1}, {-Math.PI / 2, -1, 0}};   // it looks up, right, left, down
        for (double[] w : want) {
            double[] b = new WebDrive.Sticks(1, 0, 0, Math.PI / 2).toRobot(w[0]);
            assertEquals(w[1], b[0], 1e-9);
            assertEquals(w[2], b[1], 1e-9);
        }
    }

    /** Computer driving is not allowed at an event: the match OpModes must not know it. */
    @Test public void onlyItsOwnOpModeKnowsIt() throws IOException {
        File src = new File("src/main/java");
        assertTrue(src.getAbsolutePath(), src.isDirectory());
        List<String> know = new ArrayList<>();
        try (Stream<Path> all = Files.walk(src.toPath())) {
            for (Path p : all.filter(q -> q.toString().endsWith(".java")).collect(Collectors.toList()))
                if (new String(Files.readAllBytes(p), StandardCharsets.UTF_8).matches("(?s).*\\bWebDrive\\.(?!java).*")) know.add(p.getFileName().toString());
        }
        know.sort(null);
        assertEquals(Arrays.asList("ComputerDrive33541.java", "FieldViewWeb.java"), know);
    }

    private static NanoHTTPD.Response serve(NanoHTTPD.Method method, Map<String, String> head, Map<String, String> ask) throws IOException {
        NanoHTTPD.IHTTPSession s = (NanoHTTPD.IHTTPSession) Proxy.newProxyInstance(WebDriveTest.class.getClassLoader(), new Class<?>[]{NanoHTTPD.IHTTPSession.class},
                (p, m, a) -> m.getName().equals("getMethod") ? method : m.getName().equals("getHeaders") ? head : m.getName().equals("getParms") ? ask : null);
        return FieldViewWeb.serve("/drive", s, null, null);
    }

    @Test public void onlyOurPageCanAsk() throws IOException {
        Map<String, String> ask = new HashMap<>(), head = new HashMap<>();
        ask.put("op", "join");
        head.put("x-33541-pin", pin);
        assertEquals(NanoHTTPD.Response.Status.FORBIDDEN, serve(NanoHTTPD.Method.POST, head, ask).getStatus());     // another web site can't send our header
        head.put("x-33541-start", "1");
        assertEquals(NanoHTTPD.Response.Status.BAD_REQUEST, serve(NanoHTTPD.Method.GET, head, ask).getStatus());
        assertTrue(WebDrive.describe(WebDrive.now()).startsWith("nobody"));
        assertEquals(NanoHTTPD.Response.Status.OK, serve(NanoHTTPD.Method.POST, head, ask).getStatus());
        assertTrue(WebDrive.describe(WebDrive.now()).startsWith("connected"));
    }
}
