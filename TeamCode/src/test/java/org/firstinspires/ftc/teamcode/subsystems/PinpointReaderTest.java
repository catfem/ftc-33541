package org.firstinspires.ftc.teamcode.subsystems;

import org.junit.After;
import org.junit.Test;

import java.util.concurrent.atomic.AtomicInteger;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

/** The Pinpoint is read in its own thread: the loop never waits, and a silent one is left alone. */
public class PinpointReaderTest {

    private final AtomicInteger reads = new AtomicInteger();
    private volatile boolean answers = true;
    private final PinpointReader reader = new PinpointReader(this::slowRead, () -> System.nanoTime() * 1e-9);

    private void slowRead(PinpointReader.Reading r) {
        sleep(10);
        r.x = reads.incrementAndGet();
        r.ok = answers;
    }

    private static void sleep(long ms) {
        try { Thread.sleep(ms); } catch (InterruptedException e) { throw new RuntimeException(e); }
    }

    @After public void end() { reader.stop(); }

    @Test public void theLoopNeverWaits() {
        reader.get();                                    // starts the thread
        long waited = 0;
        PinpointReader.Reading last = null;
        int seen = 0;
        for (int i = 0; i < 60; i++) {
            long t = System.nanoTime();
            PinpointReader.Reading r = reader.get();
            waited += System.nanoTime() - t;
            if (r != null && r != last) {
                seen++;
                if (last != null) assertTrue(r.number > last.number && r.t > last.t && r.x > last.x);
                last = r;
            }
            sleep(5);
        }
        assertNotNull(last);
        assertTrue("60 asks waited " + waited / 1e6 + " ms", waited < 60e6);
        assertTrue(seen + " readings in 0.3 s", seen >= 5);
    }

    @Test public void aSilentPinpointIsLeftAlone() {
        answers = false;
        for (long t0 = System.nanoTime(); System.nanoTime() - t0 < 400e6; ) { reader.get(); sleep(5); }     // 0.4 s: 5 misses, then once a second
        assertEquals(PinpointReader.MISSES, reads.get());
        assertEquals(PinpointReader.MISSES, reader.getMisses());
        assertFalse(reader.get().ok);
    }

    @Test public void nothingIsReadAfterStop() {
        for (int i = 0; i < 10; i++) { reader.get(); sleep(5); }
        reader.stop();
        int n = reads.get();
        sleep(60);
        assertEquals(n, reads.get());
        for (int i = 0; i < 20; i++) { reader.get(); sleep(5); }     // asked again: it goes on
        assertTrue(reads.get() > n);
    }

    @Test public void aReadThatFailsIsAMiss() {
        PinpointReader broken = new PinpointReader(r -> { throw new IllegalStateException(); }, () -> 1);
        broken.readOnce();
        assertEquals(1, broken.getAllMisses());
        PinpointReader nan = new PinpointReader(r -> { r.ok = true; r.h = Double.NaN; }, () -> 1);
        nan.readOnce();
        assertEquals(1, nan.getMisses());
    }
}
