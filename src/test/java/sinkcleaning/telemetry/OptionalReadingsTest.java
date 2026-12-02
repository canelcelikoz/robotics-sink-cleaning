package sinkcleaning.telemetry;

import com.google.gson.*;
import java.io.*;
import java.util.concurrent.*;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.BooleanSupplier;
import java.util.regex.*;
import org.junit.Test;
import static org.junit.Assert.*;

public class OptionalReadingsTest {
    private static void await(BooleanSupplier done) throws Exception {
        long deadline = System.nanoTime() + TimeUnit.SECONDS.toNanos(3);
        while (!done.getAsBoolean() && System.nanoTime() < deadline) Thread.sleep(5);
        assertTrue("Timed out waiting for test condition", done.getAsBoolean());
    }

    @Test public void unavailableChannelsDoNotDropJointsOrOtherMeasurements() throws Exception {
        StringWriter log = new StringWriter();
        AtomicInteger failures = new AtomicInteger();
        try (OptionalReadings reads = new OptionalReadings(log, System.nanoTime())) {
            reads.add("missing", 15, () -> { failures.incrementAndGet(); throw new UnsupportedOperationException("absent"); });
            reads.add("oldSdk", 15, () -> { throw new NoSuchMethodError("not installed"); });
            reads.add("null", 15, () -> null);
            reads.add("invalid", 15, () -> new JsonPrimitive(Double.NaN));
            reads.add("working", 15, () -> OptionalReadings.numbers(1., 2.));
            reads.start();
            await(() -> reads.snapshot().has("working"));
            assertEquals(4, reads.status().getAsJsonObject("disabled").size());
            assertEquals(1, failures.get());
            JsonObject row = Task11Telemetry.sample(.1, new double[7], reads.snapshot());
            assertEquals(7, row.getAsJsonArray("q").size());
            assertTrue(row.get("torque").isJsonNull());
            for (String line : log.toString().split("\n")) {
                JsonObject event = JsonParser.parseString(line).getAsJsonObject();
                if (!event.get("channel").getAsString().equals("working")) {
                    assertTrue(event.get("value").isJsonNull());
                    assertTrue(event.has("error"));
                }
            }
        }
    }

    @Test public void uninterruptibleGetterRetiresLaneAndDoesNotBlockCloseOrJointSamples() throws Exception {
        CountDownLatch release = new CountDownLatch(1);
        AtomicInteger hungCalls = new AtomicInteger();
        AtomicInteger laterCalls = new AtomicInteger();
        OptionalReadings reads = new OptionalReadings(new StringWriter(), System.nanoTime());
        reads.add("torque", 15, () -> OptionalReadings.numbers(new double[7]));
        reads.add("hung", 15, () -> {
            hungCalls.incrementAndGet();
            while (true) {
                try { release.await(); break; } catch (InterruptedException ignored) { }
            }
            return new JsonPrimitive(1);
        });
        reads.add("later", 15, () -> { laterCalls.incrementAndGet(); return new JsonPrimitive(1); });
        try {
            reads.start();
            await(() -> reads.status().getAsJsonObject("disabled").has("hung"));
            assertFalse(reads.snapshot().has("torque")); // no stale cached values after lane timeout
            for (int i = 0; i < 10; i++) {
                JsonObject row = Task11Telemetry.sample(i * .015, new double[7], reads.snapshot());
                assertEquals(7, row.getAsJsonArray("q").size());
                assertTrue(row.get("torque").isJsonNull());
            }
            long start = System.nanoTime();
            reads.close();
            assertTrue(TimeUnit.NANOSECONDS.toMillis(System.nanoTime() - start) < 1000);
            assertEquals(1, hungCalls.get());
            assertEquals(0, laterCalls.get());
        } finally { release.countDown(); reads.close(); }
    }

    @Test public void saveCanCloseWhileSensorIsStillInFlight() throws Exception {
        CountDownLatch entered = new CountDownLatch(1);
        CountDownLatch release = new CountDownLatch(1);
        OptionalReadings reads = new OptionalReadings(new StringWriter(), System.nanoTime());
        reads.add("blocked", 15, () -> {
            entered.countDown();
            while (true) {
                try { release.await(); break; } catch (InterruptedException ignored) { }
            }
            return new JsonPrimitive(1);
        });
        try {
            reads.start();
            assertTrue(entered.await(2, TimeUnit.SECONDS));
            long start = System.nanoTime();
            reads.close();
            assertTrue(TimeUnit.NANOSECONDS.toMillis(System.nanoTime() - start) < 1000);
        } finally { release.countDown(); reads.close(); }
    }

    @Test public void staleOptionalValuesBecomeNullAndReplayFindsOnlyMeasuredJoints() {
        JsonObject latest = new JsonObject();
        JsonObject event = new JsonObject();
        event.addProperty("t", 1.);
        event.add("value", OptionalReadings.numbers(new double[7]));
        latest.add("torque", event);
        double[] joints = {.1, .2, .3, .4, .5, .6, .7};
        JsonObject fresh = Task11Telemetry.sample(1.1, joints, latest);
        JsonObject stale = Task11Telemetry.sample(1.3, joints, latest);
        assertEquals(7, fresh.getAsJsonArray("torque").size());
        assertEquals(1., fresh.getAsJsonObject("telemetryTimes").get("torque").getAsDouble(), 0.);
        assertTrue(stale.get("torque").isJsonNull());
        assertTrue(stale.getAsJsonObject("telemetryTimes").get("torque").isJsonNull());
        String json = "{\"samples\":[" + fresh + "," + stale + "]}";
        assertEquals(2, JsonParser.parseString(json).getAsJsonObject().getAsJsonArray("samples").size());
        // Same q-only reader contract as the unchanged Task 10.
        Matcher m = Pattern.compile("\"q\"\\s*:\\s*\\[([^\\]]*)\\]").matcher(json);
        int count = 0;
        while (m.find()) {
            String[] values = m.group(1).split(",");
            assertEquals(7, values.length);
            for (int i = 0; i < 7; i++) assertEquals(joints[i], Double.parseDouble(values[i]), 0.);
            count++;
        }
        assertEquals(2, count);
    }

    @Test public void malformedRequiredJointsAreRejected() {
        for (double[] invalid : new double[][] {new double[6], {Double.NaN, 0, 0, 0, 0, 0, 0}}) {
            try {
                Task11Telemetry.sample(0, invalid, new JsonObject());
                fail("Accepted unusable measured joints");
            } catch (IllegalArgumentException expected) { }
        }
    }

    @Test public void diskFailureIsReportedSeparatelyFromSensorAvailability() throws Exception {
        Writer broken = new Writer() {
            public void write(char[] chars, int offset, int count) throws IOException { throw new IOException("disk full"); }
            public void flush() { }
            public void close() { }
        };
        try (OptionalReadings reads = new OptionalReadings(broken, System.nanoTime())) {
            reads.add("healthySensor", 15, () -> new JsonPrimitive(1));
            reads.start();
            await(() -> !reads.status().get("failure").isJsonNull());
            assertTrue(reads.status().get("failure").getAsString().contains("disk full"));
            assertEquals(0, reads.status().getAsJsonObject("disabled").size());
        }
    }
}
