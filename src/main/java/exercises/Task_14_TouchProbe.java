package exercises;

import java.awt.BorderLayout;
import java.awt.GraphicsEnvironment;
import java.awt.event.WindowAdapter;
import java.awt.event.WindowEvent;
import java.io.BufferedWriter;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.Arrays;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.TimeoutException;
import java.util.concurrent.atomic.AtomicBoolean;
import javax.swing.JButton;
import javax.swing.JFrame;
import javax.swing.JLabel;
import javax.swing.JOptionPane;
import javax.swing.SwingUtilities;

import com.kuka.roboticsAPI.RoboticsAPIContext;
import com.kuka.roboticsAPI.applicationModel.RoboticsAPIApplication;
import com.kuka.roboticsAPI.conditionModel.ForceCondition;
import com.kuka.roboticsAPI.conditionModel.ICondition;
import com.kuka.roboticsAPI.conditionModel.JointTorqueCondition;
import com.kuka.roboticsAPI.controllerModel.sunrise.SunriseController;
import com.kuka.roboticsAPI.deviceModel.JointEnum;
import com.kuka.roboticsAPI.deviceModel.LBR;
import com.kuka.roboticsAPI.deviceModel.OperationMode;
import com.kuka.roboticsAPI.geometricModel.CartDOF;
import com.kuka.roboticsAPI.geometricModel.Frame;
import com.kuka.roboticsAPI.geometricModel.ObjectFrame;
import com.kuka.roboticsAPI.geometricModel.Tool;
import com.kuka.roboticsAPI.geometricModel.math.Vector;
import com.kuka.roboticsAPI.motionModel.BasicMotions;
import com.kuka.roboticsAPI.motionModel.IMotionContainer;
import com.kuka.roboticsAPI.motionModel.controlModeModel.CartesianImpedanceControlMode;
import com.kuka.roboticsAPI.sensorModel.ForceSensorData;
import sinkcleaning.probing.TouchProbe;
import sinkcleaning.probing.TouchProbe.Sample;

/** Hardware entry point. See docs/touch-probing.md before commissioning. No automatic approach. */
public class Task_14_TouchProbe extends RoboticsAPIApplication {
    private final AtomicBoolean stopped = new AtomicBoolean(false);
    private volatile IMotionContainer active;
    private JFrame window;

    public Task_14_TouchProbe(RoboticsAPIContext context) { super(context); }

    public static void main(String[] args) {
        if (GraphicsEnvironment.isHeadless())
            throw new IllegalStateException("Task 14 requires its operator confirmation and STOP window");
        RoboticsAPIContext.useGracefulInitialization(true);
        RoboticsAPIContext context = RoboticsAPIContext.createFromResource(
                Task_14_TouchProbe.class, "RoboticsAPI.config.xml");
        Task_14_TouchProbe app = new Task_14_TouchProbe(context);
        // Do not initialize the legacy ControlGUI: its ABORT resumes/acknowledges errors.
        // Do not start SingleInstanceChecker: it terminates other apps instead of refusing overlap.
        try { app.run(); }
        finally { context.dispose(); }
    }

    @Override public void run() {
        TouchProbe.Result result = new TouchProbe.Result();
        try {
            if (!confirmSetup()) return;
            Path directory = Paths.get("data", "probing");
            Files.createDirectories(directory);
            Path output = Files.createTempFile(directory, "probe-", ".csv");
            // Open and flush before any motion: an unwritable destination prevents probing.
            try (BufferedWriter log = Files.newBufferedWriter(output, StandardCharsets.UTF_8)) {
                log.write("# Task14; world XYZ mm, ABC rad; forces N; joints rad; external torques Nm\n");
                log.write("# tool=EXERCISE_TOOL/TCP; travel_mm=10; speed_mm_s=1; contact_N=3; guard_N=5; uncertainty_N=2\n");
                log.write("stage,time_ms,x_mm,y_mm,z_mm,a_rad,b_rad,c_rad,fx_N,fy_N,fz_N,ux_N,uy_N,uz_N,q1,q2,q3,q4,q5,q6,q7,t1_Nm,t2_Nm,t3_Nm,t4_Nm,t5_Nm,t6_Nm,t7_Nm\n");
                log.flush();
                SunriseHardware hardware = null;
                try {
                    hardware = new SunriseHardware();
                    showStopWindow();
                    TouchProbe.run(hardware, result);
                } catch (Exception e) {
                    stopped.set(true);
                    cancelActive();
                    result.status = "ABORTED";
                    result.detail = e.toString();
                } finally {
                    writeSample(log, "start", result.start);
                    writeSample(log, "stopped", result.stopped);
                    writeSample(log, "released", result.released);
                    if (hardware != null) {
                        writeSample(log, "last_observed", hardware.lastSample);
                        log.write("# observed_samples=" + hardware.sampleCount
                                + "; max_polled_force_N=" + hardware.maxPolledForce + "\n");
                    }
                    log.write("# status=" + result.status + "; force_break=" + result.forceBreak + "\n");
                    log.write("# detail=" + result.detail.replace('\n', ' ').replace('\r', ' ') + "\n");
                    log.flush();
                }
            }
            System.out.println(result.status + ": " + result.detail + "\nSaved " + output.toAbsolutePath());
            final String message = result.status + "\n" + result.detail + "\n" + output.toAbsolutePath()
                    + "\nNo more motion will be sent. Recover/reposition using the lab procedure.";
            SwingUtilities.invokeAndWait(() -> JOptionPane.showMessageDialog(window, message));
        } catch (Exception e) {
            stopped.set(true);
            cancelActive();
            System.err.println("Task 14 stopped: " + e);
        } finally {
            if (window != null) SwingUtilities.invokeLater(() -> window.dispose());
        }
    }

    private boolean confirmSetup() throws Exception {
        AtomicBoolean confirmed = new AtomicBoolean(false);
        SwingUtilities.invokeAndWait(() -> {
            Object[] choices = {"Cancel", "Confirm setup and probe once"};
            int choice = JOptionPane.showOptionDialog(null,
                    "Task 14: supervised touch probe - unvalidated on hardware.\n"
                    + "Close ALL other robot apps; use T1 with the lab operator and enabling switch.\n"
                    + "Verify EXERCISE_TOOL TCP, mass/CoM and a suitable calibrated probe tip.\n"
                    + "Manually position in free space just above ONE point; hands clear.\n"
                    + "Verify world -Z points down, the 10 mm descent and 2 mm upward release are clear.\n"
                    + "Motion: 1 mm/s, stop at 3 N estimated force; release only after credible contact.\n"
                    + "This is not a guaranteed force limit. Keep the hardware stop available.\n"
                    + "The enabling switch must stay held during the one-second precheck and probe.",
                    "Verify probe setup", JOptionPane.DEFAULT_OPTION, JOptionPane.WARNING_MESSAGE,
                    null, choices, choices[0]);
            confirmed.set(choice == 1);
        });
        return confirmed.get();
    }

    private void showStopWindow() throws Exception {
        SwingUtilities.invokeAndWait(() -> {
            window = new JFrame("Task 14 - one probe");
            window.setDefaultCloseOperation(JFrame.DO_NOTHING_ON_CLOSE);
            window.add(new JLabel("  Probing at 1 mm/s. Hardware stop remains primary.  "), BorderLayout.CENTER);
            JButton stop = new JButton("STOP - cancel probe, no resume");
            stop.addActionListener(e -> requestStop());
            window.add(stop, BorderLayout.SOUTH);
            window.addWindowListener(new WindowAdapter() {
                @Override public void windowClosing(WindowEvent e) { requestStop(); }
            });
            window.pack();
            window.setAlwaysOnTop(true);
            window.setVisible(true);
        });
    }

    private void requestStop() {
        stopped.set(true); // Latch immediately; a late-arriving motion is cancelled by moveZ too.
        Thread cancel = new Thread(this::cancelActive, "probe-cancel");
        cancel.setDaemon(true);
        cancel.start();
    }

    private void cancelActive() {
        IMotionContainer motion = active;
        if (motion != null) {
            try { motion.cancel(); }
            catch (RuntimeException e) { System.err.println("Cancellation not confirmed; use hardware stop: " + e); }
        }
    }

    private final class SunriseHardware implements TouchProbe.Hardware {
        private final LBR robot;
        private final SunriseController controller;
        private final Tool tool;
        private final ObjectFrame tcp;
        private Frame measured;
        private Sample lastSample;
        private int sampleCount;
        private double maxPolledForce;

        SunriseHardware() {
            controller = (SunriseController) getContext().getDefaultController();
            robot = getContext().getDeviceFromType(LBR.class);
            checkReady();
            // Same tool/template and TCP as the supplied course connector; no config edits.
            tool = getApplicationData().createFromTemplate("EXERCISE_TOOL");
            tool.attachTo(robot.getFlange());
            tool.setDefaultMotionFrame(tool.getFrame("/TCP"));
            tcp = tool.getDefaultMotionFrame();
        }

        @Override public void checkReady() {
            checkRunning();
            if (controller.getExecutionService().getActiveContainerCount() != 0)
                throw new IllegalStateException("Another motion is active; close other robot apps first");
        }

        private void checkRunning() {
            if (stopped.get() || Thread.currentThread().isInterrupted())
                throw new IllegalStateException("Operator stop/interruption latched");
            if (controller.getExecutionService().isPaused() || !robot.isReadyToMove())
                throw new IllegalStateException("Controller paused or not ready; no automatic resume");
            if (robot.getOperationMode() != OperationMode.T1)
                throw new IllegalStateException("Task 14 only permits T1 mode");
        }

        @Override public Sample read() {
            measured = robot.getCurrentCartesianPosition(tcp, robot.getRootFrame());
            ForceSensorData force = robot.getExternalForceTorque(tcp, robot.getRootFrame());
            lastSample = new Sample(new double[] {measured.getX(), measured.getY(), measured.getZ(),
                    measured.getAlphaRad(), measured.getBetaRad(), measured.getGammaRad()},
                    xyz(force.getForce()), xyz(force.getForceInaccuracy()),
                    robot.getCurrentJointPosition().get(), robot.getExternalTorque().getTorqueValues());
            sampleCount++;
            double magnitude = TouchProbe.norm(lastSample.force);
            if (Double.isFinite(magnitude)) maxPolledForce = Math.max(maxPolledForce, magnitude);
            return lastSample;
        }

        @Override public void delay() {
            try { Thread.sleep(50); }
            catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                throw new IllegalStateException("Interrupted", e);
            }
        }

        @Override public boolean moveZ(double targetZ, double threshold, long timeoutMillis) {
            checkReady();
            Sample previous = lastSample;
            Sample origin = read();
            TouchProbe.checkSample(origin);
            TouchProbe.checkPosition(previous, origin, 0.5, 0.5);
            double dz = targetZ - origin.pose[2];
            if (!Double.isFinite(dz) || dz < -TouchProbe.TRAVEL_MM - 0.5
                    || dz > TouchProbe.RELEASE_MM + 0.5)
                throw new IllegalStateException("Target outside the short probe/release range");
            if (threshold == TouchProbe.CONTACT_N && (dz >= 0 || TouchProbe.norm(origin.force) >= 1.0))
                throw new IllegalStateException("Probe start changed or is already loaded");
            if (threshold == TouchProbe.GUARD_N && dz <= 0)
                throw new IllegalStateException("Release must point upwards");
            Frame target = measured.copyWithRedundancy();
            target.setZ(targetZ);
            ForceCondition force = ForceCondition.createSpatialForceCondition(tcp, robot.getRootFrame(),
                    threshold, TouchProbe.INACCURACY_N);
            ICondition jointGuard = null;
            for (JointEnum joint : new JointEnum[] {JointEnum.J1, JointEnum.J2, JointEnum.J3,
                    JointEnum.J4, JointEnum.J5, JointEnum.J6, JointEnum.J7}) {
                ICondition condition = new JointTorqueCondition(joint, -TouchProbe.JOINT_GUARD_NM,
                        TouchProbe.JOINT_GUARD_NM);
                jointGuard = jointGuard == null ? condition : jointGuard.or(condition);
            }
            CartesianImpedanceControlMode mode = new CartesianImpedanceControlMode();
            mode.parametrize(CartDOF.TRANSL).setStiffness(1000);
            mode.parametrize(CartDOF.ROT).setStiffness(100);
            mode.parametrize(CartDOF.ALL).setDamping(0.9);
            mode.setNullSpaceStiffness(0);
            mode.setNullSpaceDamping(0.7);
            // Symmetric limits avoid dependence on TCP orientation. No added pushing force.
            mode.setMaxControlForce(5, 5, 5, 2, 2, 2, true);
            mode.setMaxPathDeviation(5, 5, 5, Math.toRadians(2), Math.toRadians(2), Math.toRadians(2));
            mode.setMaxCartesianVelocity(3, 3, 3, 0.05, 0.05, 0.05);
            mode.useMeasuredValuesForNextMotion();
            long deadline = System.nanoTime() + TimeUnit.MILLISECONDS.toNanos(timeoutMillis);
            try {
                checkRunning();
                active = tool.moveAsync(BasicMotions.lin(target).setCartVelocity(TouchProbe.SPEED_MM_S)
                        .setCartAcceleration(5).setMode(mode).breakWhen(force).breakWhen(jointGuard));
                while (true) {
                    checkRunning();
                    if (System.nanoTime() >= deadline) throw new IllegalStateException("Motion timed out");
                    Sample now = read();
                    TouchProbe.checkSample(now);
                    TouchProbe.checkPosition(origin, now, Math.max(0, origin.pose[2] - targetZ) + 0.5,
                            Math.max(0, targetZ - origin.pose[2]) + 0.5);
                    try {
                        active.await(20, TimeUnit.MILLISECONDS); // throws for cancellation/invalid/external stop
                        break;
                    } catch (TimeoutException pending) { /* bounded wait; recheck guards */ }
                }
                active.validate();
                checkRunning();
                if (active.hasError() || active.hasFired(jointGuard))
                    throw new IllegalStateException("Motion error or joint torque guard");
                boolean touched = active.hasFired(force);
                if (active.getFiredBreakConditionInfo() != null && !touched)
                    throw new IllegalStateException("Unrecognised break condition");
                active = null;
                return touched;
            } catch (RuntimeException e) {
                stopped.set(true);
                cancelActive();
                throw e;
            }
        }
    }

    private static double[] xyz(Vector v) { return new double[] {v.getX(), v.getY(), v.getZ()}; }

    private static void writeSample(BufferedWriter writer, String stage, Sample sample) throws IOException {
        if (sample == null) return;
        writer.write(stage + "," + sample.timeMillis);
        for (double[] values : Arrays.asList(sample.pose, sample.force, sample.uncertainty,
                sample.joints, sample.externalTorques)) {
            for (double value : values) writer.write("," + value);
        }
        writer.newLine();
    }
}
