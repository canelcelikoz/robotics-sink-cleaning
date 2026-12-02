package exercises;

import java.awt.BorderLayout;
import java.awt.event.ActionEvent;
import java.awt.event.ActionListener;
import java.awt.event.WindowAdapter;
import java.awt.event.WindowEvent;
import java.io.BufferedWriter;
import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import com.google.gson.*;
import sinkcleaning.telemetry.OptionalReadings;
import sinkcleaning.telemetry.Task11Telemetry;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Date;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;

import javax.swing.JButton;
import javax.swing.JFrame;
import javax.swing.JLabel;
import javax.swing.SwingConstants;
import javax.swing.Timer;

import com.kuka.common.ThreadUtil;
import com.kuka.roboticsAPI.RoboticsAPIContext;
import com.kuka.roboticsAPI.applicationModel.RoboticsAPIApplication;
import com.kuka.roboticsAPI.deviceModel.LBR;
import com.kuka.roboticsAPI.geometricModel.Tool;

import robot.SunriseConnector;
import utility.DataHandler;
import utility.SingleInstanceChecker;

/**
 * Task 11: record joints plus best-effort Sunrise telemetry. See docs/task11-telemetry.md.
 * Guiding retains goFront() and the existing course gravity-compensation loop.
 * The trajectory retains t/q for Task 10. Optional data is timestamped separately.
 */
public class Task_11_RecordFullData extends RoboticsAPIApplication {

    private static final int SAMPLE_MS = 15;
    /** safety limit so that the program can never record forever */
    private static final int MAX_SECONDS = 600;

    public Task_11_RecordFullData(RoboticsAPIContext context) {
        super(context);
    }

    public static void main(String[] args) {
        RoboticsAPIContext.useGracefulInitialization(true);

        // check if another robot application is already running
        new SingleInstanceChecker().start();

        // initialization
        Task_11_RecordFullData app = new Task_11_RecordFullData(
                RoboticsAPIContext.createFromResource(Task_11_RecordFullData.class, "RoboticsAPI.config.xml"));

        SunriseConnector.initialize(app);

        app.run();
    }

    LBR robot;
    Tool tool;

    private volatile boolean stopRequested = false;
    private final AtomicBoolean finishing = new AtomicBoolean(false);
    private final List<JsonObject> samples = Collections.synchronizedList(new ArrayList<JsonObject>());
    private JFrame stopWindow;
    private OptionalReadings telemetry;
    private Path telemetryPath;
    private Thread sampler;
    private volatile String recordingError;
    private volatile boolean saveFailed;

    /** Small always-on-top window with a STOP button and a running timer. */
    private JFrame createStopWindow(final long t0) {
        final JFrame frame = new JFrame("Recording trajectory");
        frame.setDefaultCloseOperation(JFrame.DO_NOTHING_ON_CLOSE);
        frame.setAlwaysOnTop(true);
        frame.setSize(320, 160);
        frame.setLocation(450, 200);
        frame.setLayout(new BorderLayout());

        final JLabel label = new JLabel("Recording... 0 s", SwingConstants.CENTER);
        frame.add(label, BorderLayout.CENTER);

        JButton stop = new JButton("STOP RECORDING");
        stop.addActionListener(new ActionListener() {
            @Override
            public void actionPerformed(ActionEvent e) {
                requestFinish();
            }
        });
        frame.add(stop, BorderLayout.SOUTH);

        frame.addWindowListener(new WindowAdapter() {
            @Override
            public void windowClosing(WindowEvent e) {
                requestFinish();
            }
        });

        new Timer(200, new ActionListener() {
            @Override
            public void actionPerformed(ActionEvent e) {
                label.setText("Recording... " + (System.currentTimeMillis() - t0) / 1000 + " s (" + samples.size()
                        + " samples)");
            }
        }).start();

        frame.setVisible(true);
        return frame;
    }

    /** Runs in its own thread, so it can never be blocked by the robot-control loop. */
    private void requestFinish() {
        stopRequested = true;
        new Thread(new Runnable() {
            @Override
            public void run() {
                finish();
            }
        }).start();
    }

    private void finish() {
        if (!finishing.compareAndSet(false, true))
            return;
        stopRequested = true;
        // Bounded wait: Stop/save must work even when a controller getter never returns.
        if (sampler != null && sampler != Thread.currentThread()) {
            try { sampler.join(300); }
            catch (InterruptedException e) { Thread.currentThread().interrupt(); }
            if (sampler.isAlive()) recordingError = "Joint sampler did not finish within 300 ms; saved completed samples";
        }
        if (telemetry != null) {
            try { telemetry.close(); }
            catch (IOException e) { recordingError = "Telemetry close failed: " + e; saveFailed = true; }
        }
        List<JsonObject> snapshot;
        synchronized (samples) { snapshot = new ArrayList<JsonObject>(samples); }
        System.out.println("Recording stopped, " + snapshot.size() + " samples.");
        saveJson(snapshot);
        if (stopWindow != null)
            stopWindow.dispose();
        System.exit(saveFailed || recordingError != null ? 1 : 0);
    }

    @Override
    public void run() {
        robot = SunriseConnector.getRobot();
        tool = SunriseConnector.getTool();
        System.out.println("Starting " + this.getClass().getSimpleName());

        // move to a crane position
        SunriseConnector.goFront();

        final long t0 = System.currentTimeMillis();
        final long origin = System.nanoTime();
        try {
            Path folder = new File(DataHandler.DataPath + "/trajectories").toPath();
            Files.createDirectories(folder);
            String stamp = new SimpleDateFormat("yyyy-MM-dd_HH-mm-ss").format(new Date());
            telemetryPath = Files.createTempFile(folder, "traj_" + stamp + "_", ".telemetry.jsonl");
            telemetry = new OptionalReadings(Files.newBufferedWriter(telemetryPath, StandardCharsets.UTF_8), origin);
            new Task11Telemetry(telemetry, robot, tool);
            telemetry.start();
        } catch (IOException e) {
            // File errors are not mistaken for unavailable robot sensors.
            throw new IllegalStateException("Cannot open recording output", e);
        }
        stopWindow = createStopWindow(t0);

        /** sampler thread: records the joint positions every SAMPLE_MS */
        sampler = new Thread(new Runnable() {
            @Override
            public void run() {
                while (!stopRequested) {
                    try {
                        double time = (System.nanoTime() - origin) * 1e-9;
                        double[] joints = robot.getCurrentJointPosition().get();
                        double jointReadSeconds = (System.nanoTime() - origin) * 1e-9 - time;
                        JsonObject row = Task11Telemetry.sample(time, joints, telemetry.snapshot());
                        row.addProperty("jointReadSeconds", jointReadSeconds);
                        synchronized (samples) {
                            if (!stopRequested) samples.add(row);
                        }
                    } catch (RuntimeException | LinkageError e) {
                        recordingError = "Required joint recording failed: " + e;
                        System.err.println(recordingError);
                        requestFinish();
                        break;
                    }
                    ThreadUtil.milliSleep(SAMPLE_MS);
                }
            }
        });
        sampler.setDaemon(true);
        sampler.start();

        /** watchdog: stop automatically after MAX_SECONDS */
        Thread watchdog = new Thread(new Runnable() {
            @Override
            public void run() {
                ThreadUtil.milliSleep(MAX_SECONDS * 1000);
                System.out.println("Max recording time reached.");
                requestFinish();
            }
        });
        watchdog.setDaemon(true);
        watchdog.start();

        System.out.println(">>> Recording started. Guide the robot by hand. Click STOP RECORDING to finish. <<<");

        // start gravity compensation (same as Task 1; runs until the program exits)
        SunriseConnector.gravCompImpedanceLoop();

        /** only reached if the loop ever returns */
        finish();
    }

    private void saveJson(List<JsonObject> data) {
        if (telemetryPath == null) { saveFailed = true; return; }
        String filename = telemetryPath.getFileName().toString().replace(".telemetry.jsonl", ".json");
        Path output = telemetryPath.resolveSibling(filename);
        JsonObject metadata = new JsonObject();
        metadata.addProperty("name", filename.substring(0, filename.length() - 5));
        metadata.addProperty("schema", 2);
        metadata.addProperty("unit", "rad");
        metadata.addProperty("sampleMs", SAMPLE_MS);
        metadata.addProperty("clock", "local monotonic seconds; SDK ns timestamps use a separate clock");
        metadata.addProperty("fields", "q=A1..A7 rad; tcp=XYZ mm,ABC deg, SDK default reference; torque/extTorque=Nm; extForce=Tx,Ty,Tz Nm,Fx,Fy,Fz N, legacy sensor convention; optional fields are cached, see telemetryTimes");
        metadata.addProperty("telemetryFile", telemetryPath.getFileName().toString());
        metadata.addProperty("telemetryFields", "poses=XYZ mm,ABC deg; Base=root frame; tcpWrenchBase/wrenchInaccuracy=Tx,Ty,Tz Nm,Fx,Fy,Fz N about TCP in robot root; temperatures=C; see docs/task11-telemetry.md");
        metadata.addProperty("recordingError", recordingError);
        metadata.add("telemetryStatus", telemetry.status());
        metadata.addProperty("jointRecordingComplete", recordingError == null);
        try (BufferedWriter w = Files.newBufferedWriter(output, StandardCharsets.UTF_8, StandardOpenOption.CREATE_NEW)) {
            String header = metadata.toString();
            w.write(header.substring(0, header.length() - 1));
            w.write(",\n\"samples\":[\n");
            for (int i = 0; i < data.size(); i++) {
                if (i > 0) w.write(",\n");
                w.write(data.get(i).toString());
            }
            w.write("\n]}\n");
        } catch (IOException e) {
            saveFailed = true;
            System.err.println("Could not write trajectory: " + e);
            return;
        }
        System.out.println("Trajectory written to '" + output + "'; telemetry: " + telemetryPath);
    }
}
