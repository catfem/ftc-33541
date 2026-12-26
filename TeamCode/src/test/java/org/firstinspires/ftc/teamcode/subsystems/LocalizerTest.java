package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;

import org.firstinspires.ftc.teamcode.tuning.OdometryStore;
import org.firstinspires.ftc.teamcode.tuning.SafeFile;
import org.junit.After;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.File;
import java.lang.reflect.Proxy;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

/** The Pinpoint at INIT, with the SDK's own driver on a simulated I2C bus. In real time: the Localizer has its own clock. */
public class LocalizerTest {

    private static final int VERSION = 2, CONTROL = 4, RESET = 2;
    @Rule public final TemporaryFolder folder = new TemporaryFolder();
    private final boolean checked = OdometryStore.checked, setUp = OdometryStore.setUp;

    private volatile boolean answers = true;
    private volatile int asked = 0, resets = 0;
    /** So many reads of the position come back empty. */
    private volatile int empty = 0;
    /** What it counted since Auto (mm, rad). */
    private volatile float x = 30 * 25.4f, y = 5 * 25.4f, heading = (float) (Math.PI / 2);

    /** Silent = zeros, as the SDK hands them out. */
    private final I2cDeviceSynchSimple bus = (I2cDeviceSynchSimple) Proxy.newProxyInstance(I2cDeviceSynchSimple.class.getClassLoader(), new Class<?>[]{I2cDeviceSynchSimple.class}, (p, m, a) -> {
        switch (m.getName()) {
            case "read":
                boolean version = (Integer) a[0] == VERSION;
                if (version) asked++;
                ByteBuffer b = ByteBuffer.allocate((Integer) a[1]).order(ByteOrder.LITTLE_ENDIAN);
                if (!answers || !version && empty-- > 0) return b.array();
                if (version) b.putInt(2);
                else b.putInt(1).putInt(700).putInt(0).putInt(0).putFloat(x).putFloat(y).putFloat(heading);          // ready
                return b.array();
            case "write":
                if ((Integer) a[0] == CONTROL && ((byte[]) a[1])[0] == RESET) {
                    resets++;
                    x = y = heading = 0;
                }
                return null;
            case "getConnectionInfo":
                return "bus 1";
            default:
                return null;
        }
    });

    /** Nothing but what is put in (the SDK's tryGet asks Android when it finds nothing). */
    private static HardwareMap configuration() {
        return new HardwareMap(null, null) {
            @Override public <T> T tryGet(Class<? extends T> type, String name) { return null; }
        };
    }

    private Localizer init() {
        HardwareMap hw = configuration();
        hw.put("pinpoint", new GoBildaPinpointDriver(bus, false) {
            @Override protected void initializeIfNecessary() { }     // it only sets the bus speed
        });
        return new Localizer(hw);
    }

    /** Between INIT and START, 50 times a second. @return it answered in this time */
    private static boolean waiting(Localizer loc, double seconds) throws InterruptedException {
        boolean answered = false;
        for (long end = System.nanoTime() + (long) (seconds * 1e9); System.nanoTime() < end; Thread.sleep(20)) {
            answered |= loc.askAgain();
            loc.update();
        }
        return answered;
    }

    @Before public void aSavedSetup() throws Exception {
        SafeFile.folder = folder.getRoot();
        SafeFile.write(new File(folder.getRoot(), "33541_odometry.txt"), "setup=pinpoint3\ndirections=checked\n");
    }

    @After public void asBefore() {
        SafeFile.folder = null;
        OdometryStore.checked = checked;
        OdometryStore.setUp = setUp;
    }

    /** 26 Dec 2026, 02:13:30: it missed the one question at INIT, and Auto stood without a position. */
    @Test public void aSilentPinpointIsAskedAgainBeforeStart() throws Exception {
        CarriedPose.save(new double[]{10, -50, Math.PI}, new double[]{30, 5, Math.PI / 2}, true, System.nanoTime());
        answers = false;
        Localizer loc = init();
        assertEquals(1, asked);
        assertFalse(waiting(loc, 2.5));
        assertEquals("once a second, never in a row", 3, asked);
        assertFalse(loc.hasPose());
        assertNull(loc.getCarried());
        assertTrue(loc.describe(), loc.describe().contains("'pinpoint' (bus 1) does NOT ANSWER"));

        answers = true;
        assertTrue(waiting(loc, 1.2));
        assertTrue(loc.hasPose());
        assertEquals("the robot stands at 0, 0 now", 0, Math.hypot(loc.getOdomX(), loc.getOdomY()), 1e-6);
        assertEquals(1, resets);
        assertFalse(loc.describe(), loc.describe().contains("NO"));
        assertNotNull("and TeleOp knows where Auto ended", loc.getCarried());
        assertEquals(10, loc.getCarried().x, 0.01);
        int before = asked;
        assertFalse(waiting(loc, 1.2));
        assertEquals(before, asked);
        assertEquals("set up once", 1, resets);
        loc.stop();
    }

    /** Review, 26 Dec: one empty read at INIT, then the reset, and where Auto ended was lost. */
    @Test public void anEmptyReadAtInitDoesNotLoseWhereAutoEnded() {
        for (int k = 0; k <= 4; k++) {
            x = 30 * 25.4f;
            y = 5 * 25.4f;
            heading = (float) (Math.PI / 2);
            empty = k;
            CarriedPose.save(new double[]{10, -50, Math.PI}, new double[]{30, 5, Math.PI / 2}, true, System.nanoTime());
            Localizer loc = init();
            assertNotNull(k + " empty reads", loc.getCarried());
            assertEquals(10, loc.getCarried().x, 0.01);
            assertEquals(-50, loc.getCarried().y, 0.01);
            assertEquals("and it is reset once", k + 1, resets);
            loc.stop();
        }
        empty = 1000;
        long start = System.nanoTime();
        Localizer loc = init();
        assertNull(loc.getCarried());
        assertTrue("it doesn't wait for ever", System.nanoTime() - start < 1e9);
        loc.stop();
        empty = 0;
    }

    @Test public void onlyASilentOneIsAskedAgain() throws Exception {
        Localizer loc = init();
        assertFalse(waiting(loc, 1.2));
        assertTrue(loc.hasPose());
        assertEquals(1, asked);
        assertEquals(1, resets);
        loc.stop();

        Localizer none = new Localizer(configuration());
        assertFalse(waiting(none, 1.1));
        assertTrue(none.describe(), none.describe().contains("no goBILDA Pinpoint in the configuration"));
    }
}
