package sinkcleaning.probing;

import java.util.concurrent.atomic.AtomicBoolean;
import java.util.function.BooleanSupplier;
import java.util.function.IntSupplier;

/** Read-only readiness check followed by one course guiding attempt; no controller recovery. */
public final class ProbeGuiding {
    private final BooleanSupplier paused, stopped;
    private final IntSupplier activeMotions;
    private final Runnable guide;
    private final AtomicBoolean busy = new AtomicBoolean();
    private volatile String message = "Guiding not requested";

    public ProbeGuiding(BooleanSupplier paused, IntSupplier activeMotions,
                        BooleanSupplier stopped, Runnable guide) {
        this.paused = paused;
        this.activeMotions = activeMotions;
        this.stopped = stopped;
        this.guide = guide;
    }

    public String message() { return message; }

    public void request() {
        if (stopped.getAsBoolean() || !busy.compareAndSet(false, true)) return;
        Thread worker = new Thread(() -> {
            boolean submitted = false;
            try {
                report("Checking execution state; no motion submitted");
                if (paused.getAsBoolean()) {
                    report("Execution PAUSED: guiding not submitted. Resolve the controller state, then click START GUIDING.");
                    return;
                }
                if (activeMotions.getAsInt() != 0) {
                    report("Other motion containers active: guiding not submitted.");
                    return;
                }
                if (stopped.getAsBoolean()) return;
                // This flag remains set even if submission fails: a pending controller motion is possible.
                submitted = true;
                report("Requesting Task 11 gravity compensation at the CURRENT pose (no approach)");
                guide.run();
                report("Guiding loop returned. No automatic restart; stop/save before restarting the application.");
            } catch (RuntimeException | LinkageError error) {
                report((submitted ? "Guiding failed; no automatic retry: " : "State check failed; no motion submitted: ") + error);
                error.printStackTrace();
            } finally {
                if (!submitted) busy.set(false);
            }
        }, "task12-guiding");
        worker.setDaemon(true);
        worker.start();
    }

    private void report(String text) {
        message = text;
        System.out.println(text);
    }
}
