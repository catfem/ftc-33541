package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.broadcom.BroadcomColorSensor.Gain;
import com.qualcomm.hardware.broadcom.BroadcomColorSensor.LEDCurrent;
import com.qualcomm.hardware.broadcom.BroadcomColorSensor.LEDPulseModulation;
import com.qualcomm.hardware.broadcom.BroadcomColorSensor.LSMeasurementRate;
import com.qualcomm.hardware.broadcom.BroadcomColorSensor.LSResolution;
import com.qualcomm.hardware.broadcom.BroadcomColorSensor.MainStatus;
import com.qualcomm.hardware.broadcom.BroadcomColorSensor.PSMeasurementRate;
import com.qualcomm.hardware.broadcom.BroadcomColorSensor.PSResolution;
import com.qualcomm.hardware.broadcom.BroadcomColorSensor.Register;
import com.qualcomm.hardware.lynx.LynxI2cDeviceSynch;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * REV Color Sensor V3 "color" at the intake (team, 22 Dec 2026): tells BallCounter what rolls past it, so the robot knows
 * how many balls it holds and which. In TeleOp it only watches: no motor follows it.
 *
 * A ball is past the sensor in 20-70 ms. The SDK sets the sensor to measure every 100 ms, and the TeleOp loop takes about
 * 26 ms: in the simulation that saw no load right. So here the sensor measures every 6 ms (color 25 ms), and a thread of
 * its own reads it every COLOR_PERIOD_S. The thread lives only while the intake runs (and COAST_S longer), never during a
 * burst: shooting has the hub to itself. While the intake only holds the balls in (IntakeHold) it looks every COLOR_KEEP_PERIOD_S.
 *
 * Optional: missing from the configuration, or not answering, the rest of the robot still works.
 */
public class BallSensor {

    private static final double COAST_S = 0.3;
    private static final int BYTES = 15;                 // MAIN_STATUS to LS_DATA_RED

    private final RevColorSensorV3 sensor;
    private final BallCounter counter = new BallCounter();   // locked by itself: the loop and the thread both use it
    private Thread reader;
    private volatile boolean wanted = false, quiet = false;
    private boolean keeping = false;
    private volatile int direction = 0, bad = 0;
    private volatile long updateNs;
    private volatile int[] now = new int[4];             // reflection, red, green, blue
    private volatile int readings = 0;
    private long ranNs = 0;
    private boolean ran = false;
    private BufferedWriter log;

    public BallSensor(HardwareMap hw) {
        sensor = hw.tryGet(RevColorSensorV3.class, COLOR_SENSOR);
        if (sensor == null) return;
        if (sensor.getDeviceClient() instanceof LynxI2cDeviceSynch)
            ((LynxI2cDeviceSynch) sensor.getDeviceClient()).setBusSpeed(LynxI2cDeviceSynch.BusSpeed.FAST_400K);
        if (read()) setUp();
        else bad = 5;                                    // silent: the thread asks again once a second
    }

    /** Every loop: the intake's power, and whether the shooter is on. */
    public void update(double intakePower, boolean shooterOn) { update(intakePower, shooterOn, false); }

    /** always = also read with the intake off (Color Sensor Test). */
    public void update(double intakePower, boolean shooterOn, boolean always) {
        if (sensor == null) return;
        long t = System.nanoTime();
        updateNs = t;
        direction = (int) Math.signum(intakePower);
        if (direction != 0 && !keeping) { ranNs = t; ran = true; }
        quiet = keeping && !(ran && (t - ranNs) * 1e-9 < COAST_S);       // just loaded: a ball may still be rolling in
        wanted = always || direction != 0 || ran && !shooterOn && (t - ranNs) * 1e-9 < COAST_S;
        if (wanted && (reader == null || !reader.isAlive())) {
            reader = new Thread(this::readOn, "33541 ball sensor");
            reader.setDaemon(true);
            reader.start();
        }
    }

    /** The intake runs only to keep the balls in while the robot drives (IntakeHold): before update(). */
    public void setKeeping(boolean keeping) { this.keeping = keeping; }

    /** The thread. Ends by itself when the intake stops, or when no loop calls update() any more. */
    private void readOn() {
        while (wanted && System.nanoTime() - updateNs < 500_000_000L) {
            long start = System.nanoTime();
            boolean silent = bad >= 5;
            boolean ok = read();
            if (ok && silent) setUp();                   // back: it may have lost its power
            double left = (quiet ? COLOR_KEEP_PERIOD_S : COLOR_PERIOD_S) - (System.nanoTime() - start) * 1e-9;
            try {
                // A silent sensor only once a second (hammering a silent Pinpoint hung the hub, 19 Dec).
                Thread.sleep(bad >= 5 ? 1000 : Math.max(2, Math.round(left * 1000)));
            } catch (InterruptedException e) {
                return;
            }
        }
    }

    private boolean read() {
        byte[] d;
        long t = System.nanoTime();
        try {
            d = sensor.read(Register.MAIN_STATUS, BYTES);
        } catch (RuntimeException e) {
            d = null;
        }
        int[] v = d == null || d.length < BYTES ? null : values(d);
        if (v == null) {
            bad++;
            return false;
        }
        bad = 0;
        if ((d[0] & MainStatus.POWER_ON_STATUS.bVal) != 0) setUp();      // it just got its power (back)
        now = v;
        readings++;
        synchronized (counter) {
            counter.setKeeping(quiet);
            counter.update(t * 1e-9, v[0], v[1], v[2], v[3], direction);
            if (log != null) write(t, v);
        }
        return true;
    }

    /** {reflection, red, green, blue} from the registers MAIN_STATUS to LS_DATA_RED; null = all zeros, no answer. */
    static int[] values(byte[] d) {
        int any = 0;
        for (byte b : d) any |= b;
        if (any == 0) return null;
        return new int[]{(d[1] & 0xFF | (d[2] & 0xFF) << 8) & 0x7FF, color(d, 12), color(d, 6), color(d, 9)};
    }

    private static int color(byte[] d, int i) { return d[i] & 0xFF | (d[i + 1] & 0xFF) << 8 | (d[i + 2] & 0x0F) << 16; }

    /** The SDK's settings, but measuring as fast as the sensor can. */
    private void setUp() {
        try {
            sensor.write8(Register.PS_LED, LEDPulseModulation.LED_PULSE_60kHz.bVal << 4 | LEDCurrent.CURRENT_125mA.bVal);
            sensor.write8(Register.PS_PULSES, 32);
            sensor.write8(Register.PS_MEAS_RATE, PSResolution.R11BIT.bVal << 3 | PSMeasurementRate.R6_25ms.bVal);
            sensor.write8(Register.LS_MEAS_RATE, LSResolution.R16BIT.bVal << 4 | LSMeasurementRate.R25ms.bVal);
            sensor.write8(Register.LS_GAIN, Gain.GAIN_3.bVal);
            sensor.write8(Register.MAIN_CTRL, 0x07);         // distance, light and color on
        } catch (RuntimeException e) {
            bad = 5;
        }
    }

    /** How many pollen this burst has shot so far: they left the robot. */
    public void setFired(int hits) { synchronized (counter) { counter.setFired(hits); } }

    public int size() { synchronized (counter) { return counter.size(); } }
    public boolean has(BallCounter.Ball ball) { synchronized (counter) { return counter.has(ball); } }
    public boolean isInFront() { synchronized (counter) { return counter.isInFront(); } }
    public BallCounter.Ball getLast() { synchronized (counter) { return counter.getLast(); } }
    /** The last reading: reflection (0 to 2047), red, green, blue. */
    public int[] getReading() { return now; }
    public int getReadings() { return readings; }
    public boolean isReading() { return reader != null && reader.isAlive() && bad == 0; }

    /** Driver Station line. */
    public String getStatus() {
        if (sensor == null) return "no \"" + COLOR_SENSOR + "\" (REV Color Sensor V3) in the configuration";
        if (bad >= 5) return "!! the color sensor doesn't answer: check its cable";
        synchronized (counter) {
            return counter + (counter.size() > 0 ? ": " + counter.list() : "");
        }
    }

    // ------------------------------------------------------------------ every reading in a file (Color Sensor Test)

    public String startLog(File dir) {
        //noinspection ResultOfMethodCallIgnored
        dir.mkdirs();
        String name = "33541_color_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + ".csv";
        synchronized (counter) {
            try {
                log = new BufferedWriter(new FileWriter(new File(dir, name)), 1 << 16);
                log.write("t,near,red,green,blue,direction,in_front,balls,last\n");
            } catch (IOException e) {
                log = null;
                return "no log: " + e.getMessage();
            }
        }
        return name;
    }

    private void write(long t, int[] v) {
        try {
            log.write(String.format(Locale.US, "%.4f,%d,%d,%d,%d,%d,%d,%d,%s\n", t * 1e-9, v[0], v[1], v[2], v[3], direction,
                    counter.isInFront() ? 1 : 0, counter.size(), counter.getLast()));
        } catch (IOException e) {
            log = null;
        }
    }

    public void stopLog() {
        synchronized (counter) {
            if (log == null) return;
            try {
                log.close();
            } catch (IOException ignored) { }
            log = null;
        }
    }
}
