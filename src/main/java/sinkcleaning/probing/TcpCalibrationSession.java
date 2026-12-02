package sinkcleaning.probing;

import com.google.gson.*;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.*;
import java.util.*;
import java.util.concurrent.TimeUnit;

/** Six flange captures from the existing sampler, followed by an offline Python fit. */
public final class TcpCalibrationSession {
    public static final String[] ORIENTATIONS = {"upright", "tilt forward", "tilt back",
            "tilt left", "tilt right", "tilt and turn"};
    private final Path project;
    private final List<Path> selected = new ArrayList<>();
    private Path folder;
    private int sequence;
    private long requestedAt;
    private boolean pending, fitting;
    private String message = "Keep the ball centre at one fixed seat throughout all six poses.";
    private String result = "";

    public TcpCalibrationSession(Path project) { this.project = project.toAbsolutePath(); }

    public synchronized int count() { return selected.size(); }
    public synchronized boolean pending() { return pending; }
    public synchronized boolean fitting() { return fitting; }
    public synchronized String message() { return message; }
    public synchronized String result() { return result; }
    public synchronized Path folder() { return folder; }

    public synchronized void requestCapture(long now) {
        if (fitting || pending || selected.size() == 6) return;
        pending = true;
        requestedAt = now;
        message = "Waiting for a fresh flange reading...";
    }

    public synchronized void expire(long now) {
        if (pending && now - requestedAt > TimeUnit.SECONDS.toNanos(2)) {
            pending = false;
            message = "No fresh flange data received. Check the connection, then capture again.";
        }
    }

    /** Called only by the sampler. A read begun before the click cannot satisfy the request. */
    public synchronized void offer(double[] pose, long readStart, long readEnd, long now) {
        expire(now);
        if (!pending || readStart < requestedAt) return;
        if (now - readEnd > TimeUnit.MILLISECONDS.toNanos(250)
                || readEnd - readStart > TimeUnit.MILLISECONDS.toNanos(250)) return;
        pending = false;
        try {
            if (pose == null || pose.length != 6) throw new IOException("Expected six flange pose values");
            for (double value : pose) if (!Double.isFinite(value)) throw new IOException("Invalid flange pose");
            if (folder == null) {
                Path base = project.resolve("data/tcp-calibrations");
                Files.createDirectories(base);
                folder = Files.createTempDirectory(base, "tcp-");
            }
            Path file = folder.resolve(String.format(Locale.ROOT, "pose-%03d.frm", ++sequence));
            StringBuilder line = new StringBuilder();
            for (double value : pose) line.append(String.format(Locale.ROOT, "%.9f ", value));
            line.append('\n');
            Files.write(file, line.toString().getBytes(StandardCharsets.UTF_8), StandardOpenOption.CREATE_NEW);
            selected.add(file);
            try { saveSelection(); }
            catch (IOException e) { selected.remove(selected.size() - 1); throw e; }
            result = "";
            message = "Saved pose " + selected.size() + "/6: " + ORIENTATIONS[selected.size() - 1]
                    + (selected.size() == 6 ? ". Ready to calculate." : ". Move to the next orientation.");
        } catch (IOException | RuntimeException error) {
            message = "Capture not accepted: " + error.getMessage();
        }
    }

    public synchronized void cancelPending() { pending = false; }

    public synchronized void undo() {
        if (fitting) return;
        pending = false;
        if (selected.isEmpty()) return;
        Path removed = selected.remove(selected.size() - 1);
        try { saveSelection(); }
        catch (IOException error) {
            selected.add(removed);
            message = "Could not save Undo: " + error.getMessage();
            return;
        }
        result = "";
        message = "Last selection removed. Raw capture is preserved on disk.";
    }

    public synchronized void reset() {
        if (fitting) return;
        selected.clear(); folder = null; sequence = 0; pending = false; result = "";
        message = "New calibration. Previous files are preserved. Keep the ball in one fixed seat.";
    }

    private void saveSelection() throws IOException {
        JsonObject metadata = new JsonObject();
        metadata.addProperty("recordedFrame", "robot flange relative to robot root");
        metadata.addProperty("units", "X Y Z mm, A B C degrees");
        metadata.addProperty("appliedToRobot", false);
        JsonArray files = new JsonArray();
        for (Path path : selected) files.add(path.getFileName().toString());
        metadata.add("selectedFiles", files);
        Path temp = Files.createTempFile(folder, "selection-", ".tmp");
        Files.write(temp, metadata.toString().getBytes(StandardCharsets.UTF_8));
        Files.move(temp, folder.resolve("selection.json"), StandardCopyOption.REPLACE_EXISTING);
    }

    public synchronized void calculate() {
        if (fitting || pending || selected.size() != 6) return;
        fitting = true;
        message = "Calculating from saved poses (no robot connection)...";
        final List<Path> frames = new ArrayList<>(selected);
        final Path outputFolder = folder;
        Thread worker = new Thread(() -> {
            try {
                String text = runFit(project, frames, outputFolder);
                synchronized (this) { result = text; message = "Calculation finished. Review the result below; nothing was applied."; }
            } catch (Exception error) {
                synchronized (this) { result = "Calculation failed: " + error.getMessage(); message = "Raw poses are saved. Fix the problem and calculate again."; }
            } finally { synchronized (this) { fitting = false; } }
        }, "task12-tcp-fit");
        worker.setDaemon(true);
        worker.start();
    }

    /** Only saved-frame arguments are passed; never launch the Python live-reader branch. */
    static String runFit(Path project, List<Path> frames, Path folder) throws Exception {
        if (frames.size() != 6) throw new IllegalArgumentException("Exactly six frames are required");
        Path python = project.resolve(System.getProperty("os.name").startsWith("Windows")
                ? ".venv/Scripts/python.exe" : ".venv/bin/python");
        Path script = project.resolve("scripts/fit_tcp_calibration.py");
        if (!Files.isRegularFile(python) || !Files.isRegularFile(script))
            throw new IOException("Set the working directory to iiwa-test and run uv sync --locked first.");
        List<String> command = new ArrayList<>();
        command.add(python.toString()); command.add(script.toString());
        Path log = Files.createTempFile(folder, "fit-", ".txt");
        Path geometry = folder.resolve(log.getFileName().toString().replace(".txt", "-PROBEBALL.json"));
        command.add("--output"); command.add(geometry.toString());
        for (Path path : frames) command.add(path.toAbsolutePath().toString());
        Process child = new ProcessBuilder(command).directory(project.toFile())
                .redirectErrorStream(true).redirectOutput(log.toFile()).start();
        try {
            if (!child.waitFor(30, TimeUnit.SECONDS)) throw new IOException("Python fit timed out; see " + log);
            String text = new String(Files.readAllBytes(log), StandardCharsets.UTF_8);
            return (child.exitValue() == 0 ? "FIT ACCEPTED\n" : "FIT REJECTED / FAILED\n")
                    + text + "\nSaved report: " + log + "\nNot applied to the robot.";
        } finally { if (child.isAlive()) child.destroyForcibly(); }
    }
}
