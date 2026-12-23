package org.firstinspires.ftc.teamcode.subsystems;

import android.content.Context;

import com.qualcomm.ftccommon.FtcEventLoop;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;

import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;

import java.io.IOException;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * The camera rests while no OpMode runs (team, 23 Dec 2026: it was over 80 C, and its mount is PLA, soft from about 60 C).
 *
 * Resting = the Limelight skips LL_REST_SKIP pictures after every one it works on (its own "throttle" setting, /update-throttle, made for
 * this). It rests as soon as no OpMode is active, also after the robot is turned on, and works fully again from INIT. An OpMode that
 * doesn't use the position (motor test ...) lets it rest on.
 *
 * All of it happens in a thread of its own: the robot never waits for the camera. What was asked for last counts, it is asked again
 * until the camera has answered, and once more if no pictures come (isFresh). A Limelight that doesn't know the setting just goes on as before.
 */
public class CameraRest {

    private static final int PORT = 5807, CONNECT_MS = 300, ANSWER_MS = 2000;
    private static final double GIVE_UP_S = 90, SILENT_S = 3, AWAKE_S = 0.25;

    private final String address;
    private final int retryMs;
    private boolean rest = false, done = true, knows = true;
    private Runnable whenAwake = null;
    private long askedNs = 0;
    private Thread thread = null;

    private double picture = Double.NaN, pictureT = Double.NaN, silentT = Double.NaN;

    /** @param address "http://ip:port", null = not known: it never rests */
    CameraRest(String address, int retryMs) {
        this.address = address;
        this.retryMs = retryMs;
    }

    /** Let it rest. Returns at once. */
    public synchronized void rest() {
        whenAwake = null;
        ask(true);
    }

    /** It is needed: full speed. Returns at once; whenAwake (null = nothing) runs in the thread as soon as the camera has answered. */
    public synchronized void wake(Runnable whenAwake) {
        this.whenAwake = whenAwake;
        picture = pictureT = silentT = Double.NaN;
        ask(false);
    }

    private void ask(boolean rest) {
        if (address == null) {
            if (!rest && whenAwake != null) start(whenAwake);
            return;
        }
        this.rest = rest;
        done = false;
        askedNs = System.nanoTime();
        if (thread == null) thread = start(this::work);
        else notifyAll();
    }

    private static Thread start(Runnable what) {
        Thread t = new Thread(what, "camera rest");
        t.setDaemon(true);
        t.start();
        return t;
    }

    private void work() {
        while (true) {
            boolean ask;
            synchronized (this) {
                if (done) {
                    thread = null;
                    return;
                }
                ask = rest;
            }
            int answer = post(ask ? LL_REST_SKIP : 0);
            Runnable then = null;
            synchronized (this) {
                if (ask != rest) continue;                                      // the other was asked for meanwhile
                if (answer > 0) {
                    done = true;
                    knows = answer < 400;
                    then = whenAwake;
                    whenAwake = null;
                } else if (rest && System.nanoTime() - askedNs > GIVE_UP_S * 1e9) {
                    done = true;                                                // no camera there
                } else {
                    try {
                        wait(retryMs);
                    } catch (InterruptedException e) {
                        done = true;
                    }
                }
            }
            if (then != null) {
                try {
                    then.run();
                } catch (RuntimeException ignored) {
                    // the camera went away: isFresh asks again
                }
            }
        }
    }

    /** @return the camera's answer (200 = done), or -1 if there is none */
    private int post(int skip) {
        HttpURLConnection c = null;
        try {
            c = (HttpURLConnection) new URL(address + "/update-throttle").openConnection();
            c.setConnectTimeout(CONNECT_MS);
            c.setReadTimeout(ANSWER_MS);
            c.setRequestMethod("POST");
            c.setDoOutput(true);
            c.setRequestProperty("Content-Type", "application/json");
            try (OutputStream out = c.getOutputStream()) {
                out.write(Integer.toString(skip).getBytes("UTF-8"));
            }
            return c.getResponseCode();
        } catch (IOException | RuntimeException e) {
            return -1;
        } finally {
            if (c != null) c.disconnect();
        }
    }

    /**
     * Every loop of an OpMode, with the newest picture's own time (NaN = none yet). The SDK can't tell: it gives an old picture a new
     * time every time it asks for it.
     * @return a new picture, and the one before came just now. The first after a rest can be seconds old, so it doesn't count.
     */
    public boolean isFresh(double picture, double now) {
        if (Double.isNaN(silentT)) silentT = now;
        if (Double.isNaN(picture) || picture == this.picture) {
            if (now - silentT > SILENT_S) {                                      // plugged in again, or it still rests
                silentT = now;
                synchronized (this) {
                    if (done && knows) ask(false);
                }
            }
            return false;
        }
        boolean awake = now - pictureT < AWAKE_S;                                // false for the first (NaN)
        this.picture = picture;
        pictureT = silentT = now;
        return awake;
    }

    /** For the Driver Station: "" = all right. */
    public synchronized String describe() {
        if (LL_REST_SKIP > 0 && (address == null || !knows)) return " | it can't rest between OpModes: unplug it when it isn't used, it gets hot";
        return !done && !rest ? " | waking up" : "";
    }

    // ------------------------------------------------------------------ on the robot

    private static CameraRest known = null;
    /** Kept here: the SDK itself forgets a listener that nobody holds. */
    private static OpModeManagerNotifier.Notifications listener = null;

    /** The one for this camera, the same in every OpMode. */
    public static synchronized CameraRest of(Limelight3A camera) {
        String address = LL_REST_SKIP > 0 ? addressIn(camera.getConnectionInfo()) : null;
        if (known == null || !String.valueOf(address).equals(String.valueOf(known.address))) known = new CameraRest(address, 1000);
        return known;
    }

    /** "EthernetOverUsb:eth0:172.29.0.27" -> "http://172.29.0.27:5807" */
    static String addressIn(String connection) {
        Matcher m = Pattern.compile("(\\d{1,3}(?:\\.\\d{1,3}){3})$").matcher(connection == null ? "" : connection.trim());
        return m.find() ? "http://" + m.group(1) + ":" + PORT : null;
    }

    /** The SDK calls this when the robot starts. When no OpMode runs its own "Stop Robot" does: the camera rests. */
    @OnCreateEventLoop
    public static void attach(Context context, FtcEventLoop eventLoop) {
        final OpModeManagerImpl manager = eventLoop.getOpModeManager();
        listener = new OpModeManagerNotifier.Notifications() {
            @Override
            public void onOpModePreInit(OpMode opMode) {
                if (!OpModeManager.DEFAULT_OP_MODE_NAME.equals(manager.getActiveOpModeName())) return;
                try {
                    Limelight3A camera = manager.getHardwareMap().tryGet(Limelight3A.class, LIMELIGHT_NAME);
                    if (camera != null) of(camera).rest();
                } catch (RuntimeException ignored) {
                    // never a reason to stop the robot
                }
            }
            @Override public void onOpModePreStart(OpMode opMode) { }
            @Override public void onOpModePostStop(OpMode opMode) { }
        };
        manager.registerListener(listener);
    }
}
