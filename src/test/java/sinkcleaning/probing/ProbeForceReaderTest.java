package sinkcleaning.probing;

import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.BooleanSupplier;
import org.junit.Test;
import static org.junit.Assert.*;

public class ProbeForceReaderTest {
    private static void await(BooleanSupplier done) throws Exception {
        long deadline = System.nanoTime() + TimeUnit.SECONDS.toNanos(3);
        while (!done.getAsBoolean() && System.nanoTime() < deadline) Thread.sleep(5);
        assertTrue("Timed out waiting for optional reader", done.getAsBoolean());
    }

    @Test public void setupDoesNotReadRobotAndHealthyValuesKeepTheirOrder() throws Exception {
        AtomicInteger calls = new AtomicInteger();
        Thread startup = Thread.currentThread();
        try (ProbeForceReader reader = new ProbeForceReader(System.nanoTime(), () -> {
            assertNotSame(startup, Thread.currentThread());
            calls.incrementAndGet();
            return new double[] {1, 2, 3, 4, 5, 6};
        })) {
            assertEquals(0, calls.get());
            assertNull(reader.latest());
            reader.start();
            await(() -> reader.latest() != null);
            ProbeForceReader.Reading reading = reader.latest();
            assertArrayEquals(new double[] {1, 2, 3, 4, 5, 6}, reading.values, 0.);
            assertTrue(reading.t >= 0.);
        }
    }

    @Test public void unavailableSensorDoesNotThrowIntoStartupOrPointCapture() throws Exception {
        AtomicInteger calls = new AtomicInteger();
        try (ProbeForceReader reader = new ProbeForceReader(System.nanoTime(), () -> {
            calls.incrementAndGet();
            throw new NoSuchMethodError("Sensor unavailable");
        })) {
            reader.start();
            await(() -> reader.status().getAsJsonObject("disabled").has("extForce"));
            assertNull(reader.latest());
            assertEquals(1, calls.get());
        }
    }

    @Test public void stuckSensorCannotHoldStartupOrSavingAndIsNotRetried() throws Exception {
        CountDownLatch entered = new CountDownLatch(1), release = new CountDownLatch(1);
        AtomicInteger calls = new AtomicInteger();
        ProbeForceReader reader = new ProbeForceReader(System.nanoTime(), () -> {
            calls.incrementAndGet();
            entered.countDown();
            while (true) {
                try { release.await(); break; } catch (InterruptedException ignored) { }
            }
            return new double[6];
        });
        try {
            reader.start(); // must return while the sensor call remains blocked
            assertTrue(entered.await(2, TimeUnit.SECONDS));
            assertNull(reader.latest());
            await(() -> reader.status().getAsJsonObject("disabled").has("extForce"));
            long start = System.nanoTime();
            reader.close();
            assertTrue(TimeUnit.NANOSECONDS.toMillis(System.nanoTime() - start) < 1000);
            assertEquals(1, calls.get());
        } finally { release.countDown(); reader.close(); }
    }
}
