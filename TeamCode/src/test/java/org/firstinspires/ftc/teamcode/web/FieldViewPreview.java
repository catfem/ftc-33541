package org.firstinspires.ftc.teamcode.web;

import org.firstinspires.ftc.teamcode.control.Auto;
import org.firstinspires.ftc.teamcode.control.CalibSim;
import org.firstinspires.ftc.teamcode.control.PathSim;
import org.firstinspires.ftc.teamcode.subsystems.ShotZone;
import org.firstinspires.ftc.teamcode.subsystems.StatusLight;
import org.firstinspires.ftc.teamcode.tuning.AutoStore;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import fi.iki.elonen.NanoHTTPD;

/**
 * The field web page on a PC, without the robot: the same page, answered by the same code (FieldViewWeb). Not a test.
 *
 *   gradlew.bat :TeamCode:fieldViewPreview                                 the simulated robot (PathSim) drives the chosen auto again and again
 *   gradlew.bat :TeamCode:fieldViewPreview --args="C:/logs/33541_....csv"  replays a log: a path, or a shooter log of TeleOp
 *   gradlew.bat :TeamCode:fieldViewPreview --args="drive"                  the Drive tab with a simulated robot; its PIN is printed here
 *
 * Then http://127.0.0.1:8033/33541 (only this PC can open it). Autos saved here are in build/preview/autos.txt, never on the robot.
 */
public final class FieldViewPreview extends NanoHTTPD {

    private static final Map<String, String> SAVED = new HashMap<>();
    private static final FieldViewWeb.Saved STORE = new FieldViewWeb.Saved() {
        @Override public String get(String key) { return SAVED.get(key); }
        @Override public boolean put(String key, String value) { SAVED.put(key, value); return true; }
    };
    private static File page;

    private FieldViewPreview() { super("127.0.0.1", 8033); }

    @Override public Response serve(IHTTPSession session) {
        String uri = session.getUri();
        try {
            if (uri.startsWith(FieldViewWeb.PAGE)) {
                FieldViewWeb.forgetPage();                                 // so a changed page shows after a reload
                return FieldViewWeb.serve(uri.substring(FieldViewWeb.PAGE.length()), session, STORE, () -> Files.newInputStream(page.toPath()));
            }
        } catch (IOException e) {
            return newFixedLengthResponse(e.toString());
        }
        return newFixedLengthResponse(Response.Status.NOT_FOUND, MIME_PLAINTEXT, "try " + FieldViewWeb.PAGE);
    }

    public static void main(String[] args) throws Exception {
        File module = new File("src/main/assets").exists() ? new File(".") : new File("TeamCode");
        page = new File(module, "src/main/assets/" + FieldViewWeb.ASSET);
        File dir = new File(module, "build/preview");
        if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("can't make " + dir);
        AutoStore.testFile = new File(dir, "autos.txt");
        AutoStore.load(true);
        FieldViewWeb.begin(STORE);
        new FieldViewPreview().start(NanoHTTPD.SOCKET_READ_TIMEOUT, true);
        System.out.println("http://127.0.0.1:8033" + FieldViewWeb.PAGE + "   (Ctrl+C ends it)");
        while (true) {
            if (args.length > 0 && args[0].equals("drive")) computerDrives();
            else if (args.length > 0) replay(new File(args[0]));
            else drive(AutoStore.getChosen());
            Thread.sleep(4000);
        }
    }

    private static void drive(Auto auto) throws InterruptedException {
        List<double[]> rows = new ArrayList<>();
        List<String> doing = new ArrayList<>();
        PathSim.play(auto, rows, doing);
        FieldView.begin("33541 Auto: " + auto.name + (auto.isBlue() ? " (blue)" : " (red)"), auto.start);
        show(rows, doing, auto);
    }

    private static void computerDrives() throws InterruptedException {
        CalibSim robot = new CalibSim(0, 0, 0);
        double x0 = robot.b[0], y0 = robot.b[1];
        System.out.println("PIN " + WebDrive.open());
        FieldView.begin(WebDrive.OPMODE);
        for (long begin = System.nanoTime(); ; ) {
            WebDrive.Sticks s = WebDrive.read(WebDrive.now());
            double[] b = robot.b, way = s == null ? new double[2] : s.toRobot(b[2]);
            robot.drive(way[0], way[1], s == null ? 0 : s.turn);
            robot.loop();
            FieldView.publish(true, true, true, false, (b[0] - x0) / 0.0254, (b[1] - y0) / 0.0254, b[2], Math.hypot(b[3], b[4]) / 0.0254, b[5], WebDrive.describe(WebDrive.now()));
            FieldView.setRobot(12.6, -1, null);
            double early = robot.t - (System.nanoTime() - begin) * 1e-9;
            if (early > 0) Thread.sleep((long) (early * 1000));
        }
    }

    private static void replay(File log) throws IOException, InterruptedException {
        List<double[]> rows = new ArrayList<>();
        List<String> doing = new ArrayList<>();
        int[] at = null;
        for (String line : Files.readAllLines(log.toPath())) {
            List<String> f = Arrays.asList(line.split(",", -1));
            if (at == null) {
                if (f.contains("heading")) at = new int[]{f.indexOf("t"), f.indexOf("x"), f.indexOf("y"), f.indexOf("heading"), Math.max(f.indexOf("drive"), f.indexOf("doing"))};
                continue;
            }
            try {
                double[] row = new double[4];
                for (int i = 0; i < 4; i++) row[i] = Double.parseDouble(f.get(at[i]));
                if (Double.isNaN(row[0] + row[1] + row[2] + row[3])) continue;
                rows.add(row);
                doing.add(at[4] < 0 ? "" : f.get(at[4]));
            } catch (RuntimeException e) { /* a row without a position, or cut off */ }
        }
        if (rows.isEmpty()) throw new IOException("no t, x, y, heading in " + log);
        // Auto logs are in field inches, a TeleOp log counts from its INIT spot
        boolean field = log.getName().contains("_path_");
        FieldView.begin("replay: " + log.getName(), field ? new FieldStart(0, 0, 0) : null);
        show(rows, doing, null);
    }

    private static void show(List<double[]> rows, List<String> doing, Auto auto) throws InterruptedException {
        long begin = System.nanoTime();
        double[] last = rows.get(0);
        for (int i = 0; i < rows.size(); i++) {
            double[] q = rows.get(i);
            double left = q[0] - rows.get(0)[0] - (System.nanoTime() - begin) * 1e-9;
            if (left > 0) Thread.sleep((long) (left * 1000));
            double dt = Math.max(1e-3, q[0] - last[0]), h = Math.toRadians(q[3]), x = q[1], y = q[2];
            boolean inZone = false;
            if (auto != null) {                                            // from the INIT spot, as the robot counts
                double dx = x - auto.start.x, dy = y - auto.start.y, c = Math.cos(auto.start.heading), s = Math.sin(auto.start.heading);
                x = dx * c + dy * s;
                y = -dx * s + dy * c;
                boolean red = !auto.isBlue();
                ShotZone zone = ShotZone.at(!red, q[1], q[2], h);
                inZone = zone.inZone;
                FieldView.setShot(zone.inZone ? "green" : "red", zone.inZone ? "GREEN: in the zone" : "RED: no shot from here", doing.get(i).equals("SHOOTING"), zone);
                h -= auto.start.heading;
            }
            FieldView.publish(true, true, true, false, x, y, h, Math.hypot(q[1] - last[1], q[2] - last[2]) / dt, Math.toRadians(q[3] - last[3]) / dt, doing.get(i));
            int balls = auto == null ? -1 : doing.get(i).equals("SHOOTING") ? 2 : 4;
            FieldView.setRobot(12.6, balls, balls < 4 ? StatusLight.Sign.SHOOT : inZone ? StatusLight.Sign.FULL_SHOOT : StatusLight.Sign.FULL);
            last = q;
        }
        FieldView.end();
    }
}
