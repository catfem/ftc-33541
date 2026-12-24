package org.firstinspires.ftc.teamcode.web;

import android.content.Context;
import android.content.SharedPreferences;

import com.qualcomm.robotcore.util.WebHandlerManager;

import org.firstinspires.ftc.ftccommon.external.WebHandlerRegistrar;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.control.Auto;
import org.firstinspires.ftc.teamcode.tuning.AutoStore;

import java.io.ByteArrayInputStream;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.Charset;
import java.util.Map;

import fi.iki.elonen.NanoHTTPD;

/**
 * The field web page, on the Control Hub's OWN web server (the one that serves its
 * "Manage" page on port 8080: nothing new is installed, no new port is opened):
 *   http://192.168.43.1:8080/33541        the page (assets/fieldview33541.html)
 *   http://192.168.43.1:8080/33541/pose   its live data (FieldView.json), asked ~20 times a second
 *   .../33541/autos, /33541/plan          the list of autos, and what the robot makes of one while it is drawn
 *   .../33541/drive                       driving from the page (WebDrive)
 * It saves on the hub: the autos and which one is chosen (tuning/AutoStore), and where the robot stands at INIT for TeleOp
 * (/start). Nothing here moves the robot, but /drive while the OpMode "33541: Computer Drive" runs: "33541 Auto" drives an auto, after START
 * on the Driver Station.
 * Join the robot's Wi-Fi with a laptop or phone first. HOME / PRACTICE ONLY: see
 * RobotConstants.FIELD_VIEW_WEB (R704 of the competition manual). The robot never sends
 * anything by itself: only an open page asks.
 */
public final class FieldViewWeb {

    public static final String PAGE = "/33541";
    static final String ASSET = "fieldview33541.html";

    /** Where the INIT spot is kept. */
    interface Saved {
        String get(String key);
        /** null = remove; false = it couldn't be written. */
        boolean put(String key, String value);
    }
    interface Page { InputStream open() throws IOException; }

    private static byte[] page;

    private FieldViewWeb() { }

    /** Called by the SDK when the robot controller's web server starts. */
    @WebHandlerRegistrar
    public static void attachWebServer(Context context, WebHandlerManager manager) {
        final Context app = context.getApplicationContext() != null ? context.getApplicationContext() : context;
        SharedPreferences prefs = app.getSharedPreferences("33541_field_view", Context.MODE_PRIVATE);
        Saved saved = new Saved() {
            @Override public String get(String key) { return prefs.getString(key, null); }
            @Override public boolean put(String key, String value) {
                return (value == null ? prefs.edit().remove(key) : prefs.edit().putString(key, value)).commit();
            }
        };
        begin(saved);
        for (String end : new String[]{"", "/", "/pose", "/autos", "/plan", "/start", "/drive"})
            manager.register(PAGE + end, session -> serve(end, session, saved, () -> app.getAssets().open(ASSET)));
    }

    static void begin(Saved saved) {
        FieldView.setStart(FieldStart.parse(saved.get("start")));
        // the one path of before 23 Dec is an auto now
        Auto old = Auto.read("My path", saved.get("start"), saved.get("path"));
        if (old != null && AutoStore.save(old, null)) saved.put("path", null);
    }

    static NanoHTTPD.Response serve(String end, NanoHTTPD.IHTTPSession session, Saved saved, Page source) throws IOException {
        if (!RobotConstants.FIELD_VIEW_WEB)
            return answer(NanoHTTPD.Response.Status.FORBIDDEN, "33541 field view is OFF (RobotConstants.FIELD_VIEW_WEB = false)");
        boolean post = session.getMethod() == NanoHTTPD.Method.POST;
        // Only our page sends this header; another web site can't.
        if (post && !"1".equals(session.getHeaders().get("x-33541-start"))) return answer(NanoHTTPD.Response.Status.FORBIDDEN, "Use the field view");
        Map<String, String> ask = session.getParms();
        switch (end) {
            case "/pose":
                String q = session.getQueryParameterString();
                return data("application/json", FieldView.json((int) param(q, "run", -1), param(q, "since", 0)).getBytes(UTF8));
            case "/plan":
                String plan = FieldView.planJson(ask.get("start"), ask.get("path"));
                return plan == null ? answer(NanoHTTPD.Response.Status.BAD_REQUEST, "Not an auto") : data("application/json", plan.getBytes(UTF8));
            case "/autos":
                String wrong = post ? change(ask) : null;
                return wrong != null ? answer(NanoHTTPD.Response.Status.BAD_REQUEST, wrong) : data("application/json", FieldView.autosJson().getBytes(UTF8));
            case "/start":
                return post ? saveStart(ask.get("point"), saved) : answer(NanoHTTPD.Response.Status.BAD_REQUEST, "POST only");
            case "/drive":
                if (!post) return answer(NanoHTTPD.Response.Status.BAD_REQUEST, "POST only");
                Map<String, String> head = session.getHeaders();
                return data("application/json", WebDrive.ask(ask.get("op"), head.get("x-33541-pin"), head.get("x-33541-key"), ask, WebDrive.now()).getBytes(UTF8));
            default:
                return servePage(source);
        }
    }

    /** One change to the autos: op = save, delete or choose. Returns what is wrong with it, or null. */
    private static String change(Map<String, String> ask) {
        String op = String.valueOf(ask.get("op")), name = ask.get("name");
        switch (op) {
            case "save":
                Auto auto = Auto.read(name, ask.get("start"), ask.get("path"));
                if (auto == null) return "Not an auto (letters, numbers and + & : . ( ) - in the name)";
                return AutoStore.save(auto, ask.get("old")) ? null : "That name is taken, or the list is full";
            case "delete":
                return AutoStore.delete(name) ? null : "That one can't be deleted";
            case "choose":
                return AutoStore.choose(name, "1".equals(ask.get("blue")), (int) param("d=" + ask.get("delay"), "d", 0)) ? null : "No such auto";
            default:
                return "Unknown";
        }
    }

    private static NanoHTTPD.Response saveStart(String value, Saved saved) {
        FieldStart placement = FieldStart.parse(value);
        boolean clear = "clear".equals(value);
        if (placement == null && !clear) return answer(NanoHTTPD.Response.Status.BAD_REQUEST, "Invalid INIT pose");
        if (!saved.put("start", clear ? null : value)) return answer(NanoHTTPD.Response.Status.INTERNAL_ERROR, "Could not save placement");
        FieldView.setStart(placement);
        return answer(NanoHTTPD.Response.Status.OK, "OK");
    }

    private static final Charset UTF8 = Charset.forName("UTF-8");

    private static NanoHTTPD.Response answer(NanoHTTPD.Response.Status status, String text) {
        return NanoHTTPD.newFixedLengthResponse(status, NanoHTTPD.MIME_PLAINTEXT, text);
    }

    private static NanoHTTPD.Response data(String type, byte[] bytes) {
        NanoHTTPD.Response r = NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.OK, type, new ByteArrayInputStream(bytes), bytes.length);
        r.addHeader("Cache-Control", "no-store");
        return r;
    }

    /** For the PC preview: read the page again. */
    static void forgetPage() { page = null; }

    private static NanoHTTPD.Response servePage(Page source) throws IOException {
        byte[] html = page;
        if (html == null) {
            try (InputStream in = source.open()) {
                ByteArrayOutputStream out = new ByteArrayOutputStream();
                byte[] buf = new byte[8192];
                for (int k; (k = in.read(buf)) > 0; ) out.write(buf, 0, k);
                html = out.toByteArray();
            }
            page = html;
        }
        return data("text/html; charset=utf-8", html);
    }

    /** A whole-number query parameter ("run=3&since=120"), or def. */
    static long param(String q, String name, long def) {
        if (q == null) return def;
        for (String part : q.split("&")) {
            int eq = part.indexOf('=');
            if (eq > 0 && part.substring(0, eq).equals(name)) {
                try {
                    return Long.parseLong(part.substring(eq + 1).trim());
                } catch (NumberFormatException e) {
                    return def;
                }
            }
        }
        return def;
    }
}
