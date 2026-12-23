package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.After;
import org.junit.Test;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.net.InetAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;

/** The camera rests between OpModes (CameraRest), against a small fake Limelight. */
public class CameraRestTest {

    private static final int REST = RobotConstants.LL_REST_SKIP;

    /** Answers POST /update-throttle and remembers what it was told. */
    private static class FakeCamera extends Thread {
        final ServerSocket server;
        final List<String> told = Collections.synchronizedList(new ArrayList<>());
        final String answer;
        final int slowMs;

        FakeCamera(int port, String answer, int slowMs) throws IOException {
            server = new ServerSocket(port, 20, InetAddress.getByName("127.0.0.1"));
            this.answer = answer;
            this.slowMs = slowMs;
            setDaemon(true);
            start();
        }

        @Override
        public void run() {
            while (!server.isClosed()) {
                try (Socket s = server.accept()) {
                    InputStream in = s.getInputStream();
                    String head = "";
                    while (!head.endsWith("\r\n\r\n")) head += (char) in.read();
                    int length = Integer.parseInt(head.replaceAll("(?is).*content-length: *(\\d+).*", "$1"));
                    ByteArrayOutputStream body = new ByteArrayOutputStream();
                    for (int i = 0; i < length; i++) body.write(in.read());
                    Thread.sleep(slowMs);
                    told.add(head.split(" ")[0] + " " + head.split(" ")[1] + " " + body.toString("UTF-8"));
                    s.getOutputStream().write(("HTTP/1.1 " + answer + "\r\nContent-Length: 0\r\nConnection: close\r\n\r\n").getBytes("UTF-8"));
                } catch (Exception ignored) {
                    // closed
                }
            }
        }

        String address() { return "http://127.0.0.1:" + server.getLocalPort(); }
        String last() { return told.isEmpty() ? "" : told.get(told.size() - 1); }
    }

    private FakeCamera camera;

    @After
    public void close() throws IOException { if (camera != null) camera.server.close(); }

    private interface Check { boolean ok(); }

    private static void soon(String what, Check check) throws InterruptedException {
        for (int i = 0; i < 400; i++) {
            if (check.ok()) return;
            Thread.sleep(10);
        }
        throw new AssertionError(what);
    }

    @Test
    public void restsAndWakes() throws Exception {
        camera = new FakeCamera(0, "200 OK", 0);
        CameraRest rest = new CameraRest(camera.address(), 50);
        AtomicInteger pipeline = new AtomicInteger();
        rest.rest();
        soon("rests", () -> camera.last().equals("POST /update-throttle " + REST));
        assertEquals(0, pipeline.get());
        rest.wake(pipeline::incrementAndGet);
        soon("awake", () -> camera.last().equals("POST /update-throttle 0") && pipeline.get() == 1 && rest.describe().isEmpty());
        Thread.sleep(200);
        assertEquals("asked once each", 2, camera.told.size());
        assertEquals(1, pipeline.get());
    }

    @Test
    public void theRobotNeverWaitsAndTheLastWishCounts() throws Exception {
        camera = new FakeCamera(0, "200 OK", 300);
        CameraRest rest = new CameraRest(camera.address(), 50);
        for (int i = 0; i < 6; i++) {
            long t = System.nanoTime();
            rest.rest();
            rest.wake(null);
            assertTrue("back at once", System.nanoTime() - t < 100_000_000L);
            Thread.sleep(70);
        }
        soon("awake at last", () -> rest.describe().isEmpty() && camera.last().endsWith(" 0"));
        Thread.sleep(500);
        assertTrue(camera.last().endsWith(" 0"));
    }

    @Test
    public void aCameraThatStartsLaterIsAskedAgain() throws Exception {
        ServerSocket free = new ServerSocket(0, 1, InetAddress.getByName("127.0.0.1"));
        int port = free.getLocalPort();
        free.close();
        CameraRest rest = new CameraRest("http://127.0.0.1:" + port, 50);
        AtomicInteger pipeline = new AtomicInteger();
        rest.wake(pipeline::incrementAndGet);
        Thread.sleep(300);
        assertEquals(" | waking up", rest.describe());
        assertEquals(0, pipeline.get());
        camera = new FakeCamera(port, "200 OK", 0);
        soon("found", () -> camera.last().endsWith(" 0") && pipeline.get() == 1 && rest.describe().isEmpty());
    }

    @Test
    public void aCameraThatDoesNotKnowItGoesOnAsBefore() throws Exception {
        camera = new FakeCamera(0, "404 Not Found", 0);
        CameraRest rest = new CameraRest(camera.address(), 20);
        AtomicInteger pipeline = new AtomicInteger();
        rest.wake(pipeline::incrementAndGet);
        soon("pipeline", () -> pipeline.get() == 1);
        Thread.sleep(200);
        assertEquals("asked once", 1, camera.told.size());
        assertTrue(rest.describe().contains("can't rest"));
    }

    @Test
    public void withoutAnAddressOnlyThePipelineIsSet() throws Exception {
        CameraRest rest = new CameraRest(null, 20);
        AtomicInteger pipeline = new AtomicInteger();
        rest.rest();
        rest.wake(pipeline::incrementAndGet);
        soon("pipeline", () -> pipeline.get() == 1);
    }

    @Test
    public void onlyNewPicturesOfAnAwakeCameraCount() {
        CameraRest rest = new CameraRest(null, 20);
        rest.wake(null);
        double t = 100;
        assertFalse("none yet", rest.isFresh(Double.NaN, t));
        assertFalse("left from the rest, seconds old", rest.isFresh(5000, t += 0.02));
        for (int i = 0; i < 60; i++) assertFalse("the same one again", rest.isFresh(5000, t += 0.02));
        assertFalse("the first after it", rest.isFresh(7000, t += 0.02));
        for (int i = 1; i < 50; i++) {
            assertTrue(rest.isFresh(7000 + 21 * i, t += 0.02));
            assertFalse(rest.isFresh(7000 + 21 * i, t += 0.005));
        }
    }

    @Test
    public void aCameraThatStaysSilentIsWokenAgain() throws Exception {
        camera = new FakeCamera(0, "200 OK", 0);
        CameraRest rest = new CameraRest(camera.address(), 20);
        rest.wake(null);
        soon("awake", () -> camera.told.size() == 1 && rest.describe().isEmpty());
        for (double t = 0; t < 2.9; t += 0.02) rest.isFresh(5000, t);
        Thread.sleep(100);
        assertEquals(1, camera.told.size());
        for (double t = 2.9; t < 3.5; t += 0.02) rest.isFresh(5000, t);
        soon("asked again", () -> camera.told.size() == 2 && camera.last().endsWith(" 0"));
    }

    @Test
    public void theAddressComesFromTheConfiguration() {
        assertEquals("http://172.29.0.27:5807", CameraRest.addressIn("EthernetOverUsb:eth0:172.29.0.27"));
        assertNull(CameraRest.addressIn("somewhere"));
        assertNull(CameraRest.addressIn(null));
    }
}
