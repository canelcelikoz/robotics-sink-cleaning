package sinkcleaning.probing;

import com.google.gson.JsonObject;
import java.io.IOException;
import java.io.Writer;
import java.util.concurrent.Callable;
import sinkcleaning.telemetry.OptionalReadings;

/** Optional informational force must never be awaited on the guiding/startup thread. */
public final class ProbeForceReader implements AutoCloseable {
    private final long origin;
    private final OptionalReadings readings;

    public ProbeForceReader(long origin, Callable<double[]> getter) {
        this.origin = origin;
        // Task 12 stores force alongside captured points; keep no duplicate in-memory journal.
        readings = new OptionalReadings(new Writer() {
            public void write(char[] chars, int offset, int count) { }
            public void flush() { }
            public void close() { }
        }, origin);
        readings.add("extForce", 15, () -> {
            double[] values = getter.call();
            if (values == null || values.length != 6) throw new IllegalStateException("Expected six force/torque values");
            return OptionalReadings.numbers(values);
        });
    }

    public void start() { readings.start(); }

    /** A cached reading only. No robot calls or waits occur here. */
    public Reading latest() {
        JsonObject snapshot = readings.snapshot();
        if (!snapshot.has("extForce")) return null;
        JsonObject event = snapshot.getAsJsonObject("extForce");
        double t = event.get("t").getAsDouble();
        if ((System.nanoTime() - origin) * 1e-9 - t > .25) return null;
        double[] values = new double[6];
        for (int i = 0; i < values.length; i++) values[i] = event.getAsJsonArray("value").get(i).getAsDouble();
        return new Reading(t, values);
    }

    public JsonObject status() { return readings.status(); }
    @Override public void close() throws IOException { readings.close(); }

    public static final class Reading {
        public final double t;
        public final double[] values;
        private Reading(double t, double[] values) { this.t = t; this.values = values; }
    }
}
