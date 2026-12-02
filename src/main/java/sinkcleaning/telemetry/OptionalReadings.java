package sinkcleaning.telemetry;

import com.google.gson.*;
import java.io.*;
import java.util.*;
import java.util.concurrent.*;

/** One bounded SDK worker. A stuck call retires the lane; it is never replaced. */
public final class OptionalReadings implements AutoCloseable {
    private static final long TIMEOUT_MS = 100;
    private final Writer output;
    private final long origin;
    private final List<Channel> channels = new ArrayList<>();
    private final Map<String, JsonObject> latest = new LinkedHashMap<>();
    private final Map<String, String> disabled = new LinkedHashMap<>();
    private final ExecutorService worker = Executors.newSingleThreadExecutor(r -> {
        Thread t = new Thread(r, "task11-optional-sdk"); t.setDaemon(true); return t;
    });
    private volatile boolean running;
    private volatile String failure;
    private Thread monitor;
    private boolean closed;

    public OptionalReadings(Writer output, long origin) { this.output = output; this.origin = origin; }

    public void add(String name, long periodMs, Callable<JsonElement> read) {
        if (monitor != null) throw new IllegalStateException("Already started");
        channels.add(new Channel(name, periodMs, read));
    }

    public void start() {
        running = true;
        monitor = new Thread(this::poll, "task11-optional-monitor");
        monitor.setDaemon(true);
        monitor.start();
    }

    private void poll() {
        try {
            while (running) {
                for (Channel channel : channels) {
                    if (!running) break;
                    long now = System.nanoTime();
                    if (channel.done || now < channel.next) continue;
                    long began = now;
                    Future<JsonElement> task = worker.submit(() -> {
                        JsonElement value = channel.read.call();
                        validate(value);
                        return value.deepCopy();
                    });
                    JsonObject event = new JsonObject();
                    event.addProperty("channel", channel.name);
                    event.addProperty("t", (began - origin) * 1e-9);
                    try {
                        event.add("value", task.get(TIMEOUT_MS, TimeUnit.MILLISECONDS));
                    } catch (ExecutionException error) {
                        Throwable cause = error.getCause();
                        if (!(cause instanceof Exception) && !(cause instanceof LinkageError)) {
                            throw new IllegalStateException("Unexpected optional-worker failure", cause);
                        }
                        channel.done = true;
                        unavailable(channel.name, cause.toString());
                        event.add("value", JsonNull.INSTANCE);
                        event.addProperty("error", cause.toString());
                    } catch (TimeoutException error) {
                        // Interrupt is only a request: never launch another worker against a stuck SDK.
                        task.cancel(true);
                        String reason = "Optional SDK read exceeded 100 ms: " + channel.name
                                + "; optional lane stopped, joint recording continues";
                        for (Channel c : channels) if (!c.done) unavailable(c.name, reason);
                        event.add("value", JsonNull.INSTANCE);
                        event.addProperty("error", reason);
                        running = false;
                    }
                    event.addProperty("read_seconds", (System.nanoTime() - began) * 1e-9);
                    publish(channel.name, event);
                    if (channel.periodMs == 0) channel.done = true;
                    channel.next = System.nanoTime() + TimeUnit.MILLISECONDS.toNanos(channel.periodMs);
                }
                if (running) Thread.sleep(2);
            }
        } catch (InterruptedException stopped) {
            Thread.currentThread().interrupt();
        } catch (Exception | LinkageError error) {
            failure = error.toString();
            System.err.println("Optional telemetry stopped: " + failure);
        } finally {
            running = false;
            worker.shutdownNow();
        }
    }

    private synchronized void unavailable(String name, String reason) {
        disabled.put(name, reason);
        latest.remove(name);
        System.err.println("Optional channel unavailable: " + name + ": " + reason);
    }

    private synchronized void publish(String name, JsonObject event) throws IOException {
        if (closed) return;
        output.write(event.toString());
        output.write('\n');
        output.flush();
        if (!event.get("value").isJsonNull()) latest.put(name, event);
    }

    /** Values and their read-start timestamps are copied together, never a hardware-atomic snapshot. */
    public synchronized JsonObject snapshot() {
        JsonObject copy = new JsonObject();
        latest.forEach((name, event) -> copy.add(name, event.deepCopy()));
        return copy;
    }

    public synchronized JsonObject status() {
        JsonObject result = new JsonObject();
        result.addProperty("running", running);
        result.addProperty("failure", failure);
        JsonObject missing = new JsonObject();
        disabled.forEach(missing::addProperty);
        result.add("disabled", missing);
        return result;
    }

    @Override public void close() throws IOException {
        running = false;
        if (monitor != null) {
            monitor.interrupt();
            try { monitor.join(300); }
            catch (InterruptedException e) { Thread.currentThread().interrupt(); }
        }
        worker.shutdownNow();
        synchronized (this) {
            if (!closed) { closed = true; output.close(); }
        }
    }

    public static JsonArray numbers(int[] values) {
        JsonArray array = new JsonArray();
        for (int value : values) array.add(value);
        return array;
    }

    public static JsonArray numbers(double... values) {
        JsonArray array = new JsonArray();
        for (double value : values) {
            if (!Double.isFinite(value)) throw new IllegalArgumentException("Nonfinite reading");
            array.add(value);
        }
        return array;
    }

    private static void validate(JsonElement value) {
        if (value == null || value.isJsonNull()) throw new IllegalStateException("No sensor value");
        if (value.isJsonArray()) {
            if (value.getAsJsonArray().size() == 0) throw new IllegalStateException("Empty sensor value");
            for (JsonElement child : value.getAsJsonArray()) validate(child);
        } else if (value.isJsonObject()) {
            for (Map.Entry<String, JsonElement> entry : value.getAsJsonObject().entrySet()) validate(entry.getValue());
        } else if (value.getAsJsonPrimitive().isNumber() && !Double.isFinite(value.getAsDouble())) {
            throw new IllegalArgumentException("Nonfinite reading");
        }
    }

    private static final class Channel {
        final String name;
        final long periodMs;
        final Callable<JsonElement> read;
        long next;
        boolean done;
        Channel(String name, long periodMs, Callable<JsonElement> read) {
            this.name = name; this.periodMs = periodMs; this.read = read;
        }
    }
}
