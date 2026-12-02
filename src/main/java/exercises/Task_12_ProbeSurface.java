package exercises;

import java.awt.BasicStroke;
import java.awt.BorderLayout;
import java.awt.Color;
import java.awt.Dimension;
import java.awt.Font;
import java.awt.Graphics;
import java.awt.Graphics2D;
import java.awt.GridLayout;
import java.awt.RenderingHints;
import java.awt.event.ActionEvent;
import java.awt.event.ActionListener;
import java.awt.event.WindowAdapter;
import java.awt.event.WindowEvent;
import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.atomic.AtomicBoolean;

import javax.swing.JButton;
import javax.swing.JFrame;
import javax.swing.JLabel;
import javax.swing.JPanel;
import javax.swing.SwingConstants;
import javax.swing.Timer;

import com.kuka.common.ThreadUtil;
import com.kuka.roboticsAPI.RoboticsAPIContext;
import com.kuka.roboticsAPI.applicationModel.RoboticsAPIApplication;
import com.kuka.roboticsAPI.controllerModel.sunrise.ISafetyState;
import com.kuka.roboticsAPI.deviceModel.JointPosition;
import com.kuka.roboticsAPI.deviceModel.LBR;
import com.kuka.roboticsAPI.geometricModel.Frame;
import com.kuka.roboticsAPI.geometricModel.Tool;
import com.kuka.roboticsAPI.sensorModel.ForceSensorData;
import sinkcleaning.probing.ProbeForceReader;
import sinkcleaning.probing.ProbeGuiding;
import sinkcleaning.probing.TcpCalibrationSession;
import sinkcleaning.probing.TcpCalibrationDialog;
import java.nio.file.Paths;

import robot.SunriseConnector;
import utility.DataHandler;
import utility.SingleInstanceChecker;

/**
 * Task 12: measure the sink surface with a probe (for building a mesh), with a live view of the measured surface.
 *
 * Guiding uses the Task 11 gravity-compensation loop at the CURRENT pose, without goFront().
 * One person guides the probe tip over the sink, the other person uses the window on the laptop:
 *
 *   POINTS ON / OFF     ON = the probe tip touches the surface, points are stored.
 *                       Switch OFF before you lift the probe or move to another place.
 *   SAVE DRAIN          put the probe tip in the middle of the drain and click (several clicks are averaged later)
 *   SAVE SINGLE POINT   stores one extra surface point (useful for corners and edges); used for the mesh
 *   SAVE PIVOT POINT    probe length calibration, NOT used for the mesh: keep the tip in one small dent, tilt the
 *                       robot into 8-10 different orientations and click once in each
 *   UNDO                removes the last 50 points (e.g. after you forgot to switch OFF)
 *   STOP + SAVE         writes the file and exits
 *
 * Live view (updated 5 times per second):
 *   TOP VIEW            the measured surface seen from above, in 1 cm cells. Colour = height (blue low, red high).
 *                       Grey area = not measured yet. The robot base is at the bottom of the picture.
 *   FRONT VIEW          the same points seen from the robot (left/right vs. height): shows the bowl profile.
 *   white cross         current probe tip, also when points are OFF
 *   "covered"           measured area in cm^2 (number of 1 cm cells with at least one point)
 *
 * A point is only stored if the tip moved at least MIN_STEP_MM since the last stored point, so standing still does
 * not create thousands of identical points.
 *
 * Output: data/probe/sink_mesh_yyyy-MM-dd_HH-mm-ss.json (new file each time, never overwritten). All points of one
 * run are in this one file; the "kind" of every point says what it is.
 *
 * Per point:
 *   t        time since start [s]
 *   kind     "surface" (POINTS ON), "single" (SAVE SINGLE POINT), "drain" (SAVE DRAIN), "pivot" (SAVE PIVOT POINT)
 *   q        7 joint angles A1..A7 [rad]          -> tip can be recomputed later for any probe length
 *   tcp      TCP pose of PROBEBALL [X, Y, Z in mm, A, B, C in degrees] (robot base frame)
 *   flange   flange pose [X, Y, Z in mm, A, B, C in degrees] (robot base frame)
 *   extForce estimated external load [Tx, Ty, Tz in Nm, Fx, Fy, Fz in N] (only for information: the hand that guides
 *            the robot also creates external force, so this is NOT a reliable contact signal)
 *
 * IMPORTANT: the initial TCP of PROBEBALL is 223.7 mm along the flange z axis. If the probe tip is somewhere else, write the
 * real distance (flange to tip centre) into PROBE_TIP_MM. The live view then shows the real tip, and the file stores
 * the value, so the tip can also be corrected later from the flange pose.
 */
public class Task_12_ProbeSurface extends RoboticsAPIApplication {

    private static final int SAMPLE_MS = 15;
    /** store a new point only after the tip moved this far [mm] */
    private static final double MIN_STEP_MM = 2.0;
    /** safety limit so that the program can never record forever */
    private static final int MAX_SECONDS = 1800;
    /** real distance from the flange to the probe tip centre along flange z [mm]; measure it with a ruler */
    private static final double PROBE_TIP_MM = 223.7;
    /** radius of the probe tip ball [mm]; 0 for a sharp tip */
    private static final double PROBE_TIP_RADIUS_MM = 0.0;
    /** start of the file name */
    private static final String FILE_PREFIX = "sink_mesh";
    /** cell size of the live view [mm] */
    private static final double CELL_MM = 10.0;

    public Task_12_ProbeSurface(RoboticsAPIContext context) {
        super(context);
    }

    public static void main(String[] args) {
        RoboticsAPIContext.useGracefulInitialization(true);

        // check if another robot application is already running
        new SingleInstanceChecker().start();

        // initialization
        Task_12_ProbeSurface app = new Task_12_ProbeSurface(
                RoboticsAPIContext.createFromResource(Task_12_ProbeSurface.class, "RoboticsAPI.config.xml"));

        SunriseConnector.initialize(app, "PROBEBALL");

        app.run();
    }

    /** one stored point */
    private static class Point {
        double t;
        String kind;
        double[] q = new double[7];
        double[] tcp = new double[6];
        double[] flange = new double[6];
        long flangeReadStart, flangeReadEnd;
        double[] extForce; // null when optional force is unavailable
        Double extForceReadTime;
        /** probe tip position X, Y, Z [mm] in the robot base frame (uses PROBE_TIP_MM) */
        double[] tip = new double[3];
    }

    LBR robot;
    Tool tool;
    private ProbeForceReader forceReader;
    private ProbeGuiding guiding;
    private TcpCalibrationSession calibration;
    private volatile boolean calibrationOpen;
    private volatile String cachedRobotState = "Controller state not read yet";

    private volatile boolean stopRequested = false;
    private volatile boolean pointsOn = false;
    private volatile boolean drainRequested = false;
    private volatile boolean singleRequested = false;
    private volatile boolean pivotRequested = false;
    private volatile double lastForceN = Double.NaN;
    /** current tip position, also when points are OFF */
    private volatile double[] currentTip = null;

    private final AtomicBoolean finishing = new AtomicBoolean(false);
    /** all stored points; every access is synchronized on this list */
    private final List<Point> points = new ArrayList<Point>();
    private JFrame window;

    @Override
    public void run() {
        robot = SunriseConnector.getRobot();
        tool = SunriseConnector.getTool();
        System.out.println("Starting " + this.getClass().getSimpleName());
        System.out.println("Tool PROBEBALL: mass 0.8128 kg; TCP [0,0,223.7] mm; CoM [0,0,150] mm ESTIMATED.");

        final long t0 = System.currentTimeMillis();
        final long origin = System.nanoTime();
        calibration = new TcpCalibrationSession(Paths.get(""));
        guiding = new ProbeGuiding(
                () -> SunriseConnector.getCabinet().getExecutionService().isPaused(),
                () -> SunriseConnector.getCabinet().getExecutionService().getActiveContainerCount(),
                () -> stopRequested, SunriseConnector::gravCompImpedanceLoop);
        // open the window FIRST, so it is visible even if the robot is still moving or waiting
        window = createWindow(t0);
        System.out.println("Window 'Probe the sink' is open.");

        System.out.println("Starting at the current pose. No goFront, automatic resume, or error acknowledgement.");
        forceReader = new ProbeForceReader(origin, () -> {
            ForceSensorData fd = robot.getSensorForExternalForce().getSensorData();
            return new double[] {fd.getTorque().getX(), fd.getTorque().getY(), fd.getTorque().getZ(),
                    fd.getForce().getX(), fd.getForce().getY(), fd.getForce().getZ()};
        });
        forceReader.start();
        startStateMonitor();

        /** sampler thread */
        Thread sampler = new Thread(new Runnable() {
            @Override
            public void run() {
                double[] last = null;
                while (!stopRequested) {
                    try {
                        Point p = readPoint(origin);
                        lastForceN = p.extForce == null ? Double.NaN : norm3(p.extForce, 3);
                        currentTip = p.tip;

                        if (calibrationOpen) {
                            calibration.offer(p.flange, p.flangeReadStart, p.flangeReadEnd, System.nanoTime());
                            drainRequested = singleRequested = pivotRequested = false;
                            last = null;
                        } else if (drainRequested) {
                            drainRequested = false;
                            p.kind = "drain";
                            add(p);
                            System.out.println("Drain point saved: " + fmt(p.tip, 1));
                        } else if (pivotRequested) {
                            pivotRequested = false;
                            p.kind = "pivot";
                            add(p);
                            System.out.println("Pivot point saved (flange): " + fmt(p.flange, 1));
                        } else if (singleRequested) {
                            singleRequested = false;
                            p.kind = "single";
                            add(p);
                            System.out.println("Single point saved: " + fmt(p.tip, 1));
                        } else if (pointsOn) {
                            if (last == null || dist3(last, p.tip) >= MIN_STEP_MM) {
                                p.kind = "surface";
                                add(p);
                                last = p.tip;
                            }
                        } else {
                            last = null;
                        }
                    } catch (RuntimeException e) {
                        System.err.println("Sampling error: " + e);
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
                ThreadUtil.milliSleep(MAX_SECONDS * 1000L);
                System.out.println("Max recording time reached.");
                requestFinish();
            }
        });
        watchdog.setDaemon(true);
        watchdog.start();

        guiding.request();
        // If paused, capture/Stop remain available. START GUIDING retries only on an explicit click.
    }

    /** Keep SDK state getters off Swing's event thread; at most one read worker exists. */
    private void startStateMonitor() {
        Thread monitor = new Thread(() -> {
            while (!stopRequested) {
                cachedRobotState = "Reading controller state...";
                cachedRobotState = robotState();
                ThreadUtil.milliSleep(1000);
            }
        }, "task12-state");
        monitor.setDaemon(true);
        monitor.start();
    }

    /** one line with everything that can keep the robot from moving */
    private String robotState() {
        StringBuilder sb = new StringBuilder();
        try {
            ISafetyState st = robot.getSafetyState();
            sb.append("mode ").append(st.getOperationMode());
            sb.append(" · enabling ").append(st.getEnablingDeviceState());
            sb.append(" · safety stop ").append(st.getSafetyStopSignal());
            sb.append(" · e-stop ").append(st.getEmergencyStopInt());
        } catch (RuntimeException e) {
            sb.append("safety state unknown (").append(e.getMessage()).append(")");
        }
        try {
            sb.append(" · paused ").append(SunriseConnector.getCabinet().getExecutionService().isPaused());
        } catch (RuntimeException e) {
            // ignore
        }
        return sb.toString();
    }

    private void add(Point p) {
        synchronized (points) {
            points.add(p);
        }
    }

    private Point readPoint(long origin) {
        Point p = new Point();
        p.t = (System.nanoTime() - origin) * 1e-9;
        JointPosition jp = robot.getCurrentJointPosition();
        for (int i = 0; i < 7; i++)
            p.q[i] = jp.get(i);
        toArray(SunriseConnector.getTcpFrame(), p.tcp);
        p.flangeReadStart = System.nanoTime();
        Frame fl = robot.getCurrentCartesianPosition(robot.getFlange(), robot.getRootFrame());
        p.flangeReadEnd = System.nanoTime();
        toArray(fl, p.flange);
        p.tip = tipFromFlange(fl, PROBE_TIP_MM);
        ProbeForceReader.Reading force = forceReader.latest();
        if (force != null) {
            p.extForce = force.values;
            p.extForceReadTime = force.t;
        }
        return p;
    }

    /** flange position + length along the flange z axis. KUKA A,B,C: R = Rz(A) * Ry(B) * Rx(C); z axis = 3rd column. */
    private static double[] tipFromFlange(Frame f, double lengthMm) {
        double a = f.getAlphaRad(), b = f.getBetaRad(), c = f.getGammaRad();
        double zx = Math.cos(a) * Math.sin(b) * Math.cos(c) + Math.sin(a) * Math.sin(c);
        double zy = Math.sin(a) * Math.sin(b) * Math.cos(c) - Math.cos(a) * Math.sin(c);
        double zz = Math.cos(b) * Math.cos(c);
        return new double[] {f.getX() + lengthMm * zx, f.getY() + lengthMm * zy, f.getZ() + lengthMm * zz};
    }

    private static void toArray(Frame f, double[] out) {
        out[0] = f.getX();
        out[1] = f.getY();
        out[2] = f.getZ();
        out[3] = Math.toDegrees(f.getAlphaRad());
        out[4] = Math.toDegrees(f.getBetaRad());
        out[5] = Math.toDegrees(f.getGammaRad());
    }

    private static double dist3(double[] a, double[] b) {
        double dx = a[0] - b[0], dy = a[1] - b[1], dz = a[2] - b[2];
        return Math.sqrt(dx * dx + dy * dy + dz * dz);
    }

    private static double norm3(double[] a, int from) {
        return Math.sqrt(a[from] * a[from] + a[from + 1] * a[from + 1] + a[from + 2] * a[from + 2]);
    }

    // ------------------------------------------------------------------ window

    private JFrame createWindow(final long t0) {
        final JFrame frame = new JFrame("Probe the sink");
        frame.setDefaultCloseOperation(JFrame.DO_NOTHING_ON_CLOSE);
        frame.setAlwaysOnTop(true);
        frame.setSize(900, 760);
        frame.setLocation(150, 80);
        frame.setLayout(new BorderLayout());

        final JLabel status = new JLabel("", SwingConstants.CENTER);
        status.setFont(status.getFont().deriveFont(Font.BOLD, 15f));
        frame.add(status, BorderLayout.NORTH);

        final LiveView view = new LiveView();
        final JLabel stateLabel = new JLabel(" ", SwingConstants.LEFT);
        stateLabel.setFont(stateLabel.getFont().deriveFont(12f));
        JPanel center = new JPanel(new BorderLayout());
        center.add(view, BorderLayout.CENTER);
        center.add(stateLabel, BorderLayout.SOUTH);
        frame.add(center, BorderLayout.CENTER);

        JPanel buttons = new JPanel(new GridLayout(0, 1, 6, 6));
        buttons.setPreferredSize(new Dimension(230, 400));

        JButton startGuiding = new JButton("START GUIDING");
        startGuiding.addActionListener(e -> guiding.request());
        buttons.add(startGuiding);

        final JButton toggle = new JButton("POINTS: OFF");
        toggle.setFont(toggle.getFont().deriveFont(Font.BOLD, 16f));
        toggle.setOpaque(true);
        toggle.setBackground(new Color(220, 80, 80));
        toggle.addActionListener(new ActionListener() {
            @Override
            public void actionPerformed(ActionEvent e) {
                pointsOn = !pointsOn;
                toggle.setText(pointsOn ? "POINTS: ON" : "POINTS: OFF");
                toggle.setBackground(pointsOn ? new Color(80, 190, 90) : new Color(220, 80, 80));
                System.out.println(pointsOn ? "Points ON" : "Points OFF");
            }
        });
        buttons.add(toggle);

        JButton drain = new JButton("SAVE DRAIN");
        drain.addActionListener(new ActionListener() {
            @Override
            public void actionPerformed(ActionEvent e) {
                drainRequested = true;
            }
        });
        buttons.add(drain);

        JButton single = new JButton("SAVE SINGLE POINT");
        single.addActionListener(new ActionListener() {
            @Override
            public void actionPerformed(ActionEvent e) {
                singleRequested = true;
            }
        });
        buttons.add(single);

        JButton pivot = new JButton("SAVE PIVOT POINT");
        pivot.addActionListener(new ActionListener() {
            @Override
            public void actionPerformed(ActionEvent e) {
                pivotRequested = true;
            }
        });
        buttons.add(pivot);

        JButton undo = new JButton("UNDO LAST 50 POINTS");
        undo.addActionListener(new ActionListener() {
            @Override
            public void actionPerformed(ActionEvent e) {
                synchronized (points) {
                    int n = Math.min(50, points.size());
                    for (int i = 0; i < n; i++)
                        points.remove(points.size() - 1);
                }
                System.out.println("Removed last points, now " + size());
            }
        });
        buttons.add(undo);

        JButton reset = new JButton("RESET VIEW ZOOM");
        reset.addActionListener(new ActionListener() {
            @Override
            public void actionPerformed(ActionEvent e) {
                view.resetZoom();
            }
        });
        buttons.add(reset);

        JButton stop = new JButton("STOP + SAVE");
        stop.addActionListener(new ActionListener() {
            @Override
            public void actionPerformed(ActionEvent e) {
                requestFinish();
            }
        });
        buttons.add(stop);

        JButton calibrate = new JButton("TCP CALIBRATION (6 POSES)");
        final JButton[] meshControls = {toggle, drain, single, pivot, undo};
        calibrate.addActionListener(e -> {
            if (calibrationOpen) return;
            pointsOn = false;
            drainRequested = singleRequested = pivotRequested = false;
            toggle.setText("POINTS: OFF");
            toggle.setBackground(new Color(220, 80, 80));
            calibrationOpen = true;
            for (JButton button : meshControls) button.setEnabled(false);
            calibrate.setEnabled(false);
            new TcpCalibrationDialog(frame, calibration, () -> {
                calibrationOpen = false;
                for (JButton button : meshControls) button.setEnabled(true);
                calibrate.setEnabled(true);
            }).setVisible(true);
        });
        buttons.add(calibrate);

        frame.add(buttons, BorderLayout.EAST);

        frame.addWindowListener(new WindowAdapter() {
            @Override
            public void windowClosing(WindowEvent e) {
                requestFinish();
            }
        });

        new Timer(200, new ActionListener() {
            @Override
            public void actionPerformed(ActionEvent e) {
                List<Point> copy = snapshot();
                int surface = 0, drains = 0, singles = 0, pivots = 0;
                for (Point p : copy) {
                    if ("drain".equals(p.kind)) drains++;
                    else if ("single".equals(p.kind)) singles++;
                    else if ("pivot".equals(p.kind)) pivots++;
                    else surface++;
                }
                int cells = view.update(copy, currentTip);
                if (robot != null)
                    stateLabel.setText(" " + guiding.message() + " | " + cachedRobotState);
                status.setText(String.format(Locale.US,
                        "<html><center>%d s &nbsp;·&nbsp; points %d &nbsp;·&nbsp; drain %d &nbsp;·&nbsp; single %d &nbsp;·&nbsp; pivot %d"
                                + "<br>covered: %d cm² &nbsp;·&nbsp; |F| = %s</center></html>",
                        (System.currentTimeMillis() - t0) / 1000, surface, drains, singles, pivots,
                        Math.round(cells * CELL_MM * CELL_MM / 100.0),
                        Double.isFinite(lastForceN) ? String.format(Locale.US, "%.1f N", lastForceN) : "unavailable"));
            }
        }).start();

        frame.setVisible(true);
        return frame;
    }

    private List<Point> snapshot() {
        synchronized (points) {
            return new ArrayList<Point>(points);
        }
    }

    private int size() {
        synchronized (points) {
            return points.size();
        }
    }

    /**
     * Live view: top view (left) and front view (right).
     *
     * Robot base frame: X forward (away from the robot), Y to the left, Z up. Both views are drawn as seen by a person
     * standing behind the robot: robot at the bottom of the top view, left is left.
     */
    private static class LiveView extends JPanel {
        private static final long serialVersionUID = 1L;

        private List<Point> pts = new ArrayList<Point>();
        private double[] tip = null;
        /** top view cells: key -> {sumZ, count} */
        private final Map<Long, double[]> cells = new HashMap<Long, double[]>();
        /** fixed view bounds once there are points; reset with resetZoom() */
        private double minX, maxX, minY, maxY, minZ, maxZ;
        private boolean haveBounds = false;

        LiveView() {
            setBackground(new Color(30, 34, 42));
        }

        void resetZoom() {
            haveBounds = false;
            repaint();
        }

        /** returns the number of covered cells */
        int update(List<Point> newPts, double[] newTip) {
            pts = newPts;
            tip = newTip;
            cells.clear();
            for (Point p : pts) {
                if (!"surface".equals(p.kind) && !"single".equals(p.kind))
                    continue;
                long key = key(p.tip[0], p.tip[1]);
                double[] c = cells.get(key);
                if (c == null)
                    cells.put(key, new double[] {p.tip[2], 1});
                else {
                    c[0] += p.tip[2];
                    c[1] += 1;
                }
            }
            updateBounds();
            repaint();
            return cells.size();
        }

        private static long key(double x, double y) {
            long ix = (long) Math.floor(x / CELL_MM);
            long iy = (long) Math.floor(y / CELL_MM);
            return (ix << 32) ^ (iy & 0xffffffffL);
        }

        private void updateBounds() {
            double x0 = Double.MAX_VALUE, x1 = -Double.MAX_VALUE, y0 = Double.MAX_VALUE, y1 = -Double.MAX_VALUE;
            double z0 = Double.MAX_VALUE, z1 = -Double.MAX_VALUE;
            int used = 0;
            for (Point p : pts) {
                if ("pivot".equals(p.kind))
                    continue;
                used++;
                x0 = Math.min(x0, p.tip[0]); x1 = Math.max(x1, p.tip[0]);
                y0 = Math.min(y0, p.tip[1]); y1 = Math.max(y1, p.tip[1]);
                z0 = Math.min(z0, p.tip[2]); z1 = Math.max(z1, p.tip[2]);
            }
            if (used == 0) {
                if (tip == null)
                    return;
                x0 = x1 = tip[0]; y0 = y1 = tip[1]; z0 = z1 = tip[2];
            }
            double m = 100; // margin [mm], so the view does not jump with every new point
            if (!haveBounds) {
                minX = x0 - m; maxX = x1 + m; minY = y0 - m; maxY = y1 + m; minZ = z0 - 50; maxZ = z1 + 50;
                haveBounds = true;
            } else {
                // only grow, never shrink
                if (x0 < minX) minX = x0 - m;
                if (x1 > maxX) maxX = x1 + m;
                if (y0 < minY) minY = y0 - m;
                if (y1 > maxY) maxY = y1 + m;
                if (z0 < minZ) minZ = z0 - 50;
                if (z1 > maxZ) maxZ = z1 + 50;
            }
        }

        /** blue (low) -> green -> red (high) */
        private Color heightColor(double z, double zLow, double zHigh) {
            double v = zHigh > zLow ? (z - zLow) / (zHigh - zLow) : 0.5;
            v = Math.max(0, Math.min(1, v));
            float hue = (float) (0.66 * (1 - v));
            return Color.getHSBColor(hue, 0.85f, 0.95f);
        }

        @Override
        protected void paintComponent(Graphics g0) {
            super.paintComponent(g0);
            Graphics2D g = (Graphics2D) g0;
            g.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);
            int w = getWidth(), h = getHeight();
            int gap = 12, legendH = 26, labelH = 18;
            int panelW = w - 2 * gap;
            int availH = h - legendH - 2 * gap - 2 * labelH - gap;
            int panelH1 = (int) (availH * 0.62), panelH2 = availH - panelH1;

            g.setColor(Color.WHITE);
            g.drawString("TOP VIEW (robot at the bottom)", gap, gap + 12);

            int top = gap + labelH;
            if (!haveBounds) {
                g.drawString("Switch POINTS: ON and touch the sink surface.", gap, top + 30);
                return;
            }

            // height range of the measured cells for the colours
            double zLow = Double.MAX_VALUE, zHigh = -Double.MAX_VALUE;
            for (double[] c : cells.values()) {
                double z = c[0] / c[1];
                zLow = Math.min(zLow, z);
                zHigh = Math.max(zHigh, z);
            }

            // ---------- top view: screen right = -Y, screen up = +X
            double spanY = maxY - minY, spanX = maxX - minX;
            double s1 = Math.min(panelW / spanY, panelH1 / spanX);
            int ox1 = gap + (int) ((panelW - spanY * s1) / 2), oy1 = top;
            g.setColor(new Color(50, 55, 66));
            g.fillRect(ox1, oy1, (int) (spanY * s1), (int) (spanX * s1));
            int cellPx = Math.max(1, (int) Math.ceil(CELL_MM * s1));
            for (Map.Entry<Long, double[]> e : cells.entrySet()) {
                long k = e.getKey();
                long ix = k >> 32;
                long iy = (int) (k & 0xffffffffL);
                double cx = ix * CELL_MM, cy = iy * CELL_MM;
                int px = ox1 + (int) ((maxY - (cy + CELL_MM)) * s1);
                int py = oy1 + (int) ((maxX - (cx + CELL_MM)) * s1);
                g.setColor(heightColor(e.getValue()[0] / e.getValue()[1], zLow, zHigh));
                g.fillRect(px, py, cellPx, cellPx);
            }
            drawMarkers(g, true, ox1, oy1, s1);

            // ---------- front view: screen right = -Y, screen up = +Z
            double spanZ = maxZ - minZ;
            double s2 = Math.min(panelW / spanY, panelH2 / spanZ);
            g.setColor(Color.WHITE);
            g.drawString("FRONT VIEW (seen from the robot: left/right vs. height)", gap, top + panelH1 + gap + 12);
            int ox2 = gap + (int) ((panelW - spanY * s2) / 2), oy2 = top + panelH1 + gap + labelH;
            g.setColor(new Color(50, 55, 66));
            g.fillRect(ox2, oy2, (int) (spanY * s2), (int) (spanZ * s2));
            for (Point p : pts) {
                if (!"surface".equals(p.kind) && !"single".equals(p.kind))
                    continue;
                int px = ox2 + (int) ((maxY - p.tip[1]) * s2);
                int py = oy2 + (int) ((maxZ - p.tip[2]) * s2);
                g.setColor(heightColor(p.tip[2], zLow, zHigh));
                g.fillRect(px - 1, py - 1, 3, 3);
            }
            drawMarkers(g, false, ox2, oy2, s2);

            // ---------- legend
            int ly = h - legendH;
            g.setColor(Color.WHITE);
            g.drawString("low", gap, ly + 14);
            for (int i = 0; i < 200; i++) {
                g.setColor(heightColor(i, 0, 199));
                g.fillRect(gap + 35 + i, ly + 4, 1, 12);
            }
            g.setColor(Color.WHITE);
            g.drawString("high", gap + 245, ly + 14);
            if (zHigh >= zLow)
                g.drawString(String.format(Locale.US, "%.0f ... %.0f mm  ·  grey = not measured  ·  "
                        + "cross = tip  ·  yellow = drain", zLow, zHigh), gap + 290, ly + 14);
        }

        private void drawMarkers(Graphics2D g, boolean topView, int ox, int oy, double s) {
            // drain points
            g.setColor(Color.YELLOW);
            for (Point p : pts) {
                if (!"drain".equals(p.kind))
                    continue;
                int[] xy = toScreen(p.tip, topView, ox, oy, s);
                g.fillOval(xy[0] - 5, xy[1] - 5, 10, 10);
            }
            // current tip
            if (tip != null) {
                int[] xy = toScreen(tip, topView, ox, oy, s);
                g.setColor(Color.WHITE);
                g.setStroke(new BasicStroke(2f));
                g.drawLine(xy[0] - 8, xy[1], xy[0] + 8, xy[1]);
                g.drawLine(xy[0], xy[1] - 8, xy[0], xy[1] + 8);
                g.setStroke(new BasicStroke(1f));
            }
        }

        private int[] toScreen(double[] p, boolean topView, int ox, int oy, double s) {
            int px = ox + (int) ((maxY - p[1]) * s);
            int py = topView ? oy + (int) ((maxX - p[0]) * s) : oy + (int) ((maxZ - p[2]) * s);
            return new int[] {px, py};
        }
    }

    // ------------------------------------------------------------------ finish + save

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
        if (calibration != null) calibration.cancelPending();
        if (forceReader != null) {
            try { forceReader.close(); }
            catch (IOException e) { System.err.println("Closing optional force reader: " + e); }
        }
        List<Point> copy = snapshot();
        System.out.println("Probing stopped, " + copy.size() + " points.");
        saveJson(copy);
        if (window != null)
            window.dispose();
        System.exit(0);
    }

    private static String fmt(double[] a, int decimals) {
        if (a == null) return "null";
        StringBuilder sb = new StringBuilder("[");
        String f = "%." + decimals + "f";
        for (int i = 0; i < a.length; i++) {
            if (i > 0)
                sb.append(", ");
            sb.append(String.format(Locale.US, f, a[i]));
        }
        return sb.append("]").toString();
    }

    private void saveJson(List<Point> data) {
        File dir = new File(DataHandler.DataPath + "/probe");
        dir.mkdirs();
        String stamp = new SimpleDateFormat("yyyy-MM-dd_HH-mm-ss").format(new Date());
        String name = FILE_PREFIX + "_" + stamp;
        File out = new File(dir, name + ".json");
        int n = 2;
        while (out.exists()) { // never overwrite an existing recording
            name = FILE_PREFIX + "_" + stamp + "_" + n++;
            out = new File(dir, name + ".json");
        }
        try (BufferedWriter w = new BufferedWriter(
                new OutputStreamWriter(new FileOutputStream(out), StandardCharsets.UTF_8))) {
            w.write("{\n");
            w.write("  \"name\": \"" + name + "\",\n");
            w.write("  \"toolTcpMm\": 223.7,\n");
            w.write("  \"toolTemplate\": \"PROBEBALL\", \"loadStatus\": \"estimated CoM [0,0,150] mm; mass 0.8128 kg\",\n");
            w.write(String.format(Locale.US, "  \"probeTipMm\": %.3f,\n", PROBE_TIP_MM));
            w.write(String.format(Locale.US, "  \"probeTipRadiusMm\": %.3f,\n", PROBE_TIP_RADIUS_MM));
            w.write(String.format(Locale.US, "  \"minStepMm\": %.3f,\n", MIN_STEP_MM));
            w.write("  \"fields\": \"kind=surface|single (mesh) | drain (origin) | pivot (probe length calibration, not for the mesh); q=joint angles A1..A7 [rad]; "
                    + "tip=probe tip X,Y,Z [mm] (flange + probeTipMm along flange z); "
                    + "tcp=X,Y,Z [mm],A,B,C [deg] of PROBEBALL TCP; flange=X,Y,Z [mm],A,B,C [deg]; "
                    + "extForce=Tx,Ty,Tz [Nm],Fx,Fy,Fz [N] (includes the guiding hand); all in the robot base frame\",\n");
            w.write("  \"forceStatus\": " + (forceReader == null ? "null" : forceReader.status()) + ",\n");
            w.write("  \"points\": [\n");
            for (int s = 0; s < data.size(); s++) {
                Point p = data.get(s);
                StringBuilder sb = new StringBuilder("    {\"t\": ");
                sb.append(String.format(Locale.US, "%.3f", p.t));
                sb.append(", \"kind\": \"").append(p.kind).append("\"");
                sb.append(", \"tip\": ").append(fmt(p.tip, 3));
                sb.append(", \"q\": ").append(fmt(p.q, 5));
                sb.append(", \"tcp\": ").append(fmt(p.tcp, 3));
                sb.append(", \"flange\": ").append(fmt(p.flange, 3));
                sb.append(", \"extForce\": ").append(fmt(p.extForce, 3));
                sb.append(", \"extForceReadTime\": ").append(p.extForceReadTime == null ? "null" : p.extForceReadTime);
                sb.append("}").append(s < data.size() - 1 ? ",\n" : "\n");
                w.write(sb.toString());
            }
            w.write("  ]\n}\n");
            System.out.println("Probe points written to '" + out.getPath() + "'");
        } catch (IOException e) {
            System.err.println("Could not write probe file: " + e.getMessage());
        }
    }
}