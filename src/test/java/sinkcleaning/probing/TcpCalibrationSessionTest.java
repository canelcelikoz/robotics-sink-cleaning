package sinkcleaning.probing;

import com.google.gson.*;
import java.nio.charset.StandardCharsets;
import java.nio.file.*;
import java.util.*;
import java.util.concurrent.TimeUnit;
import org.junit.*;
import org.junit.rules.TemporaryFolder;
import static org.junit.Assert.*;

public class TcpCalibrationSessionTest {
    @Rule public TemporaryFolder temp = new TemporaryFolder();

    private void capture(TcpCalibrationSession session, double[] pose, long now) {
        session.requestCapture(now);
        session.offer(pose, now + 1, now + 2, now + 3);
    }

    @Test public void capturesRequireAFreshReadAfterTheClickAndTimeoutDoesNotQueueLaterCapture() throws Exception {
        TcpCalibrationSession session = new TcpCalibrationSession(temp.getRoot().toPath());
        long start = System.nanoTime();
        session.requestCapture(start);
        session.offer(new double[6], start - 1, start + 1, start + 2);
        assertEquals(0, session.count());
        session.offer(new double[6], start + 1, start + TimeUnit.SECONDS.toNanos(1), start + TimeUnit.SECONDS.toNanos(1));
        assertEquals(0, session.count()); // slow read is not a fresh capture
        session.expire(start + TimeUnit.SECONDS.toNanos(3));
        session.offer(new double[6], start + TimeUnit.SECONDS.toNanos(4), start + TimeUnit.SECONDS.toNanos(4), start + TimeUnit.SECONDS.toNanos(4));
        assertEquals(0, session.count());
        assertFalse(session.pending());
        capture(session, new double[6], start + TimeUnit.SECONDS.toNanos(5));
        assertEquals(1, session.count());
    }

    @Test public void sixPosesArePersistedAndUndoResetNeverOverwriteOriginalCaptures() throws Exception {
        TcpCalibrationSession session = new TcpCalibrationSession(temp.getRoot().toPath());
        for (int i = 0; i < 7; i++) capture(session, new double[] {i, 1, 2, 3, 4, 5}, System.nanoTime());
        assertEquals(6, session.count());
        Path firstFolder = session.folder();
        assertTrue(Files.isRegularFile(firstFolder.resolve("pose-001.frm")));
        byte[] first = Files.readAllBytes(firstFolder.resolve("pose-006.frm"));
        session.undo();
        assertEquals(5, session.count());
        capture(session, new double[] {99, 1, 2, 3, 4, 5}, System.nanoTime());
        assertArrayEquals(first, Files.readAllBytes(firstFolder.resolve("pose-006.frm")));
        JsonArray chosen = JsonParser.parseString(new String(Files.readAllBytes(firstFolder.resolve("selection.json")), StandardCharsets.UTF_8))
                .getAsJsonObject().getAsJsonArray("selectedFiles");
        assertEquals(6, chosen.size());
        assertEquals("pose-007.frm", chosen.get(5).getAsString());
        session.reset();
        capture(session, new double[6], System.nanoTime());
        assertNotEquals(firstFolder, session.folder());
        assertTrue(Files.isRegularFile(firstFolder.resolve("pose-006.frm")));
    }

    @Test public void invalidPoseOrUnwritableOutputDoesNotAdvanceCounter() throws Exception {
        TcpCalibrationSession session = new TcpCalibrationSession(temp.getRoot().toPath());
        capture(session, new double[] {Double.NaN, 0, 0, 0, 0, 0}, System.nanoTime());
        assertEquals(0, session.count());
        Files.write(temp.getRoot().toPath().resolve("data"), new byte[] {1});
        capture(session, new double[6], System.nanoTime());
        assertEquals(0, session.count());
        assertTrue(session.message().startsWith("Capture not accepted"));
    }

    @Test public void pythonFitUsesOnlySavedFramesAndRecoversKnownFlangeOffsets() throws Exception {
        Path project = Paths.get("").toAbsolutePath();
        // This integration check requires the local environment installed by uv sync --locked.
        assertTrue("Run uv sync --locked", Files.isRegularFile(project.resolve("calibrate_tcp_xy.py")));
        Path folder = temp.newFolder("fit").toPath();
        List<Path> frames = syntheticFrames(folder);
        String report = TcpCalibrationSession.runFit(project, frames, folder);
        assertTrue(report, report.startsWith("FIT ACCEPTED"));
        assertTrue(report, report.contains("X = +12.00, Y = -5.00"));
        assertTrue(report, report.contains("Not applied to the robot"));
        try (DirectoryStream<Path> outputs = Files.newDirectoryStream(folder, "*-PROBEBALL.json")) {
            JsonObject saved = JsonParser.parseString(new String(Files.readAllBytes(outputs.iterator().next()), StandardCharsets.UTF_8)).getAsJsonObject();
            assertEquals("PROBEBALL", saved.get("name").getAsString());
            assertTrue(saved.get("accepted").getAsBoolean());
            assertEquals(202., saved.getAsJsonArray("tcp_xyz_mm").get(2).getAsDouble(), 1e-6);
            assertFalse(saved.get("applied_to_robot").getAsBoolean());
        }
        for (Path file : frames) Files.write(file, "0 0 0 0 0 0\n".getBytes(StandardCharsets.UTF_8));
        report = TcpCalibrationSession.runFit(project, frames, folder);
        assertTrue(report, report.startsWith("FIT REJECTED"));
        assertTrue(report, report.contains("record larger tilts"));
    }

    @Test public void missingPythonIsReportedWithoutLosingCapturedPoses() throws Exception {
        TcpCalibrationSession session = new TcpCalibrationSession(temp.getRoot().toPath());
        for (int i = 0; i < 6; i++) capture(session, new double[6], System.nanoTime());
        session.calculate();
        long until = System.nanoTime() + TimeUnit.SECONDS.toNanos(3);
        while (session.fitting() && System.nanoTime() < until) Thread.sleep(5);
        assertFalse(session.fitting());
        assertTrue(session.result(), session.result().contains("uv sync --locked"));
        assertEquals(6, session.count());
        assertTrue(Files.isRegularFile(session.folder().resolve("pose-006.frm")));
    }

    private List<Path> syntheticFrames(Path folder) throws Exception {
        double[][] orientations = {{0,0,0}, {0,25,0}, {0,-25,0}, {0,0,25}, {0,0,-25}, {30,20,20}};
        List<Path> files = new ArrayList<>();
        for (int i = 0; i < 6; i++) {
            double a = Math.toRadians(orientations[i][0]), b = Math.toRadians(orientations[i][1]), c = Math.toRadians(orientations[i][2]);
            // Independent direct rotation of the known [12,-5,202] mm flange offset.
            double x1 = 12, y1 = -5*Math.cos(c)-202*Math.sin(c), z1 = -5*Math.sin(c)+202*Math.cos(c);
            double x2 = x1*Math.cos(b)+z1*Math.sin(b), y2 = y1, z2 = -x1*Math.sin(b)+z1*Math.cos(b);
            double x3 = x2*Math.cos(a)-y2*Math.sin(a), y3 = x2*Math.sin(a)+y2*Math.cos(a);
            String row = String.format(Locale.ROOT, "%.9f %.9f %.9f %.9f %.9f %.9f\n",
                    400-x3, 100-y3, 300-z2, orientations[i][0], orientations[i][1], orientations[i][2]);
            Path file = folder.resolve("F"+i+".frm");
            Files.write(file, row.getBytes(StandardCharsets.UTF_8)); files.add(file);
        }
        return files;
    }
}
