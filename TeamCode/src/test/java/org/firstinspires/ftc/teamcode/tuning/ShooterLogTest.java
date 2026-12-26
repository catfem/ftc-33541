package org.firstinspires.ftc.teamcode.tuning;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Random;

/** The log line: every column has its value, and the numbers read as String.format wrote them. */
public class ShooterLogTest {

    @Rule public final TemporaryFolder dir = new TemporaryFolder();

    @Test
    public void numbersAsBefore() {
        Random random = new Random(33541);
        double[] size = {0.001, 0.1, 1, 30, 6000};
        for (int i = 0; i < 200000; i++) {
            double v = random.nextGaussian() * size[i % size.length];
            int decimals = i % 5 == 4 ? 0 : i % 5;
            String now = new CsvLine().add(v, decimals).toString(), was = String.format(Locale.US, "%." + decimals + "f", v);
            if (was.matches("-[0.]+")) was = was.substring(1);
            if (!now.equals(was)) assertEquals(v + " -> " + now, Double.parseDouble(was), Double.parseDouble(now), 1.01 * Math.pow(10, -decimals));   // a tie
            assertEquals(v + " -> " + now, decimals == 0 ? -1 : now.length() - decimals - 1, now.indexOf('.'));
        }
        CsvLine line = new CsvLine();
        assertEquals("NaN,-0.05,7.0060,0,12,-3,1,TELEOP", line.clear().add(Double.NaN, 2).add(-0.05, 2).add(7.006, 4).add(-0.2, 0).add(12.4, 0).add(-3).add(true).add("TELEOP").toString());
        assertEquals("used again", "0.99", line.clear().add(0.99, 2).toString());
    }

    @Test
    public void everyColumnHasItsValue() throws Exception {
        ShooterLog log = new ShooterLog(dir.getRoot());
        log.log(0, "TELEOP", 0, 13, 0, 0, false, 0, 0, Double.NaN, Double.NaN, false, Double.NaN, 0);           // nothing set yet
        log.setExtra(12.9, 5.27, 45.25, -4.48, 115.1, "HOLDING spot (0.0 in off), braking");
        log.setSupply(1200, 1, 0.5);
        log.setDrive(0.48, 0.25, 0.27);
        log.setSpeeds(new double[]{-3.253, 4.32, 25.21, 4.55, 25.1});
        log.setFixes(new double[]{1, 2, 3, 4});
        log.setCamera(new double[]{50.1, -20.2, 179.5, 0.3, 2, 1});
        log.setBalls(new int[]{300, 36, 52, 11}, 4);
        log.setMatch(true, new double[]{15.76, -12.75}, new double[]{50.5, -20.25, Math.PI}, "FULL_SHOOT");
        log.setHive(-1, 3);
        log.log(21.4856, "TELEOP", 0.91234, 12.5751, 4321.04, 4400, true, 7, 2, 4286, 4261, true, 97, 1);
        log.close();

        List<String> lines = Files.readAllLines(log.getFile().toPath(), StandardCharsets.UTF_8);
        List<String> names = Arrays.asList(lines.get(0).split(","));
        assertEquals(3, lines.size());
        assertEquals("without anything set too", names.size(), lines.get(1).split(",", -1).length);
        String[] v = lines.get(2).split(",", -1);
        assertEquals(names.size(), v.length);
        String[][] wanted = {{"t", "21.4856"}, {"stage", "TELEOP"}, {"power", "0.9123"}, {"volts", "12.575"}, {"rpm", "4321.0"}, {"target", "4400"}, {"feeding", "1"},
                {"burst", "7"}, {"hits", "2"}, {"exit", "4286.0"}, {"aim", "4261.0"}, {"dist", "1"}, {"gap", "97"}, {"supply", "1"}, {"vread", "12.900"}, {"amps", "5.27"},
                {"x", "45.25"}, {"y", "-4.48"}, {"heading", "115.1"}, {"drive", "HOLDING spot (0.0 in off); braking"}, {"supply_rpm", "1200"}, {"supply_power", "1.00"},
                {"cmd_forward", "0.48"}, {"cmd_right", "0.25"}, {"cmd_turn", "0.27"}, {"turn_rate", "-3.253"}, {"vx", "4.32"}, {"vy", "25.21"}, {"pp_vx", "4.55"},
                {"pp_vy", "25.10"}, {"predict_x", "1.00"}, {"predict_y", "2.00"}, {"wall_x", "3.00"}, {"wall_y", "4.00"}, {"color_near", "300"}, {"color_red", "36"},
                {"color_green", "52"}, {"color_blue", "11"}, {"balls", "4"}, {"intake", "0.50"}, {"cam_x", "50.10"}, {"cam_y", "-20.20"}, {"cam_deg", "179.5"},
                {"cam_high", "0.30"}, {"cam_tags", "2"}, {"on_field", "1"}, {"gate", "1"}, {"cell_x", "15.8"}, {"cell_y", "-12.8"}, {"field_x", "50.50"},
                {"field_y", "-20.25"}, {"field_deg", "180.0"}, {"light", "FULL_SHOOT"}, {"hive_up", "-1"}, {"tips", "3"}};
        for (String[] w : wanted) {
            assertTrue(w[0], names.contains(w[0]));
            assertEquals(w[0], w[1], v[names.indexOf(w[0])]);
        }
        assertEquals("all of them looked at", wanted.length, names.size());
    }
}
