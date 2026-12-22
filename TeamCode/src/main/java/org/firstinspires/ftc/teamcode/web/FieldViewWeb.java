package org.firstinspires.ftc.teamcode.web;

import android.content.Context;
import android.content.SharedPreferences;

import com.qualcomm.robotcore.util.WebHandlerManager;

import org.firstinspires.ftc.ftccommon.external.WebHandlerRegistrar;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.control.PathPlan;

import java.io.ByteArrayInputStream;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.Charset;

import fi.iki.elonen.NanoHTTPD;

/**
 * The live field view page, on the Control Hub's OWN web server (the one that serves its
 * "Manage" page on port 8080: nothing new is installed, no new port is opened):
 *   http://192.168.43.1:8080/33541        the page (assets/fieldview33541.html)
 *   http://192.168.43.1:8080/33541/pose   its data (FieldView.json), asked ~20 times a second
 * It saves two things on the hub: where the robot stands at INIT (/start) and the path drawn on the field (/path,
 * control/PathPlan). Neither moves the robot: only "33541 Auto: Drive Path" drives the path, after START on the Driver Station.
 * Join the robot's Wi-Fi with a laptop or phone first. HOME / PRACTICE ONLY: see
 * RobotConstants.FIELD_VIEW_WEB (R704 of the competition manual). The robot never sends
 * anything by itself: only an open page asks.
 */
public final class FieldViewWeb {

    public static final String PAGE = "/33541";
    public static final String DATA = "/33541/pose";
    static final String ASSET = "fieldview33541.html";

    private static byte[] page;

    private FieldViewWeb() { }

    /** Called by the SDK when the robot controller's web server starts. */
    @WebHandlerRegistrar
    public static void attachWebServer(Context context, WebHandlerManager manager) {
        final Context app = context.getApplicationContext() != null ? context.getApplicationContext() : context;
        SharedPreferences prefs = app.getSharedPreferences("33541_field_view", Context.MODE_PRIVATE);
        FieldView.setStart(FieldStart.parse(prefs.getString("start", null)));
        String path = prefs.getString("path", null);
        FieldView.setPath(PathPlan.isPath(path) ? path : null);
        manager.register(PAGE, session -> servePage(app));
        manager.register(PAGE + "/", session -> servePage(app));
        manager.register(DATA, FieldViewWeb::serveData);
        manager.register(PAGE + "/start", session -> saveStart(session, prefs));
        manager.register(PAGE + "/path", session -> savePath(session, prefs));
    }

    private static synchronized NanoHTTPD.Response saveStart(NanoHTTPD.IHTTPSession session, SharedPreferences prefs) {
        if (!RobotConstants.FIELD_VIEW_WEB) return off();
        if (!fromPage(session)) return answer(NanoHTTPD.Response.Status.FORBIDDEN, "Use the field view");
        String value = session.getParms().get("point");
        FieldStart placement = FieldStart.parse(value);
        if (placement == null && !"clear".equals(value))
            return answer(NanoHTTPD.Response.Status.BAD_REQUEST, "Invalid INIT pose");
        // An older browser can offer its saved placement once. A newer hub choice (even Clear) wins.
        if (!"1".equals(session.getParms().get("legacy")) || !prefs.contains("start")) {
            if (!prefs.edit().putString("start", value).commit())
                return answer(NanoHTTPD.Response.Status.INTERNAL_ERROR, "Could not save placement");
            FieldView.setStart(placement);
        }
        return NanoHTTPD.newFixedLengthResponse("OK");
    }

    /** The path drawn on the page (PathPlan's text), "clear" = none. A running OpMode keeps the one it started with. */
    private static synchronized NanoHTTPD.Response savePath(NanoHTTPD.IHTTPSession session, SharedPreferences prefs) {
        if (!RobotConstants.FIELD_VIEW_WEB) return off();
        if (!fromPage(session)) return answer(NanoHTTPD.Response.Status.FORBIDDEN, "Use the field view");
        String text = session.getParms().get("points");
        boolean clear = "clear".equals(text);
        if (!clear && !PathPlan.isPath(text)) return answer(NanoHTTPD.Response.Status.BAD_REQUEST, "Not a path");
        if (!(clear ? prefs.edit().remove("path") : prefs.edit().putString("path", text)).commit())
            return answer(NanoHTTPD.Response.Status.INTERNAL_ERROR, "Could not save the path");
        FieldView.setPath(clear ? null : text);
        return NanoHTTPD.newFixedLengthResponse("OK");
    }

    /** Only our page sends this header; another web site can't. */
    private static boolean fromPage(NanoHTTPD.IHTTPSession session) {
        return session.getMethod() == NanoHTTPD.Method.POST && "1".equals(session.getHeaders().get("x-33541-start"));
    }

    private static NanoHTTPD.Response answer(NanoHTTPD.Response.Status status, String text) {
        return NanoHTTPD.newFixedLengthResponse(status, NanoHTTPD.MIME_PLAINTEXT, text);
    }

    private static NanoHTTPD.Response servePage(Context c) throws IOException {
        if (!RobotConstants.FIELD_VIEW_WEB) return off();
        byte[] html = page;
        if (html == null) {
            try (InputStream in = c.getAssets().open(ASSET)) {
                ByteArrayOutputStream out = new ByteArrayOutputStream();
                byte[] buf = new byte[8192];
                for (int k; (k = in.read(buf)) > 0; ) out.write(buf, 0, k);
                html = out.toByteArray();
            }
            page = html;
        }
        NanoHTTPD.Response r = NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.OK,
                "text/html; charset=utf-8", new ByteArrayInputStream(html), html.length);
        r.addHeader("Cache-Control", "no-store");
        return r;
    }

    private static NanoHTTPD.Response serveData(NanoHTTPD.IHTTPSession session) {
        if (!RobotConstants.FIELD_VIEW_WEB) return off();
        String q = session.getQueryParameterString();
        byte[] json = FieldView.json((int) param(q, "run", -1), param(q, "since", 0))
                .getBytes(Charset.forName("UTF-8"));
        NanoHTTPD.Response r = NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.OK,
                "application/json", new ByteArrayInputStream(json), json.length);
        r.addHeader("Cache-Control", "no-store");
        return r;
    }

    private static NanoHTTPD.Response off() {
        return NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.FORBIDDEN, NanoHTTPD.MIME_PLAINTEXT,
                "33541 field view is OFF (RobotConstants.FIELD_VIEW_WEB = false)");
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
