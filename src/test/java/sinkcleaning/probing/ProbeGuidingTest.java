package sinkcleaning.probing;

import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.BooleanSupplier;
import org.junit.Test;
import static org.junit.Assert.*;

public class ProbeGuidingTest {
    private static void await(BooleanSupplier done) throws Exception {
        long deadline = System.nanoTime() + TimeUnit.SECONDS.toNanos(3);
        while (!done.getAsBoolean() && System.nanoTime() < deadline) Thread.sleep(5);
        assertTrue("Timed out waiting for guiding state", done.getAsBoolean());
    }

    @Test public void pausedStartupSubmitsNothingAndRequiresExplicitRetry() throws Exception {
        AtomicBoolean paused = new AtomicBoolean(true);
        AtomicInteger guide = new AtomicInteger();
        ProbeGuiding control = new ProbeGuiding(paused::get, () -> 0, () -> false, guide::incrementAndGet);
        control.request();
        await(() -> control.message().contains("PAUSED"));
        assertEquals(0, guide.get());
        paused.set(false);
        Thread.sleep(30);
        assertEquals(0, guide.get()); // clearing the state alone never triggers motion
        control.request();
        await(() -> guide.get() == 1);
    }

    @Test public void activeContainersAndStopPreventSubmission() throws Exception {
        AtomicInteger guide = new AtomicInteger();
        ProbeGuiding active = new ProbeGuiding(() -> false, () -> 1, () -> false, guide::incrementAndGet);
        active.request();
        await(() -> active.message().contains("Other motion"));
        ProbeGuiding stopped = new ProbeGuiding(() -> { fail("Read after stop"); return false; },
                () -> 0, () -> true, guide::incrementAndGet);
        stopped.request();
        assertEquals(0, guide.get());
    }

    @Test public void stuckReadDoesNotBlockCallerOrSpawnReplacementAndStopWins() throws Exception {
        CountDownLatch entered = new CountDownLatch(1), release = new CountDownLatch(1);
        AtomicInteger checks = new AtomicInteger(), guide = new AtomicInteger();
        AtomicBoolean stopped = new AtomicBoolean();
        ProbeGuiding control = new ProbeGuiding(() -> {
            checks.incrementAndGet(); entered.countDown();
            try { release.await(); } catch (InterruptedException e) { throw new RuntimeException(e); }
            return false;
        }, () -> 0, stopped::get, guide::incrementAndGet);
        try {
            control.request();
            assertTrue(entered.await(2, TimeUnit.SECONDS));
            for (int i = 0; i < 10; i++) control.request();
            assertEquals(1, checks.get());
            stopped.set(true);
        } finally { release.countDown(); }
        Thread.sleep(30);
        assertEquals(0, guide.get());
    }

    @Test public void failedSubmissionIsNotRetriedBecauseControllerWorkMayRemain() throws Exception {
        AtomicInteger calls = new AtomicInteger();
        ProbeGuiding control = new ProbeGuiding(() -> false, () -> 0, () -> false, () -> {
            calls.incrementAndGet(); throw new IllegalStateException("motion submission failed");
        });
        control.request();
        await(() -> control.message().startsWith("Guiding failed"));
        for (int i = 0; i < 10; i++) control.request();
        assertEquals(1, calls.get());
    }

    @Test public void unknownExecutionStateDoesNotSubmitMotion() throws Exception {
        AtomicInteger calls = new AtomicInteger();
        ProbeGuiding control = new ProbeGuiding(() -> { throw new IllegalStateException("state unavailable"); },
                () -> 0, () -> false, calls::incrementAndGet);
        control.request();
        await(() -> control.message().startsWith("State check failed"));
        assertEquals(0, calls.get());
    }
}
