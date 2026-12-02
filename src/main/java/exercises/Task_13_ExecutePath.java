package exercises;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.List;

import javax.swing.JOptionPane;

import com.kuka.roboticsAPI.RoboticsAPIContext;
import com.kuka.roboticsAPI.applicationModel.RoboticsAPIApplication;
import com.kuka.roboticsAPI.deviceModel.LBR;
import com.kuka.roboticsAPI.geometricModel.CartDOF;
import com.kuka.roboticsAPI.geometricModel.Frame;
import com.kuka.roboticsAPI.geometricModel.ObjectFrame;
import com.kuka.roboticsAPI.motionModel.BasicMotions;
import com.kuka.roboticsAPI.motionModel.Spline;
import com.kuka.roboticsAPI.motionModel.SplineMotionCP;
import com.kuka.roboticsAPI.motionModel.controlModeModel.CartesianImpedanceControlMode;

import robot.SunriseConnector;
import utility.DataHandler;
import utility.SingleInstanceChecker;

/**
 * Task 13: the robot follows a cleaning path that was drawn on the sink mesh with python/sink_path_tool.py.
 *
 * Input: the newest *.csv file in data/paths/ (written by sink_path_tool.py, key O, as ..._best_path.csv).
 * Every row is one point of the path in the robot base frame:
 *   x_mm, y_mm, z_mm   point where the bottom of the sponge touches the sink
 *   a_rad, b_rad, c_rad sponge orientation (KUKA A, B, C): sponge z axis points INTO the surface
 *   near_faucet         1 = too close to the faucet -> the program refuses to run
 *
 * What the robot does:
 *   1. slow PTP to a point APPROACH_MM above the first path point
 *   2. straight down to the first point (+ LIFT_MM)
 *   3. the whole path as one spline, in Cartesian impedance (soft like a spring) with a force limit
 *   4. straight up APPROACH_MM
 *
 * FIRST RUN: keep LIFT_MM = 30. Then the robot does the whole path 3 cm ABOVE the sink, without touching it.
 * Only when that looks right, set LIFT_MM = 0 (touch) and maybe PRESS_MM = 3 (press a little).
 *
 * The robot moves by itself: T1, hold the enabling switch, keep a hand near the emergency stop.
 * The path is checked against the faucet in sink_path_tool.py, but the ARM is not checked for collisions and the
 * joint limits are not checked: watch the first run closely and stop it if the arm comes close to anything.
 */
public class Task_13_ExecutePath extends RoboticsAPIApplication {

    /** flange -> bottom centre of the sponge along the flange z axis [mm]; measure it with a ruler */
    private static final double SPONGE_TCP_MM = 202.0;
    /** run the path this far above the surface [mm]; 30 for the first test, 0 to touch */
    private static final double LIFT_MM = 30.0;
    /** target this far INTO the surface [mm] when LIFT_MM = 0; with Z stiffness 500 N/m, 3 mm ~ 1.5 N */
    private static final double PRESS_MM = 0.0;
    /** start and end this far above the path [mm] */
    private static final double APPROACH_MM = 60.0;
    /** speed along the path [mm/s] */
    private static final double PATH_VEL_MM_S = 30.0;
    /** keep a path point only every MIN_STEP_MM [mm] (thousands of tiny spline segments are slow) */
    private static final double MIN_STEP_MM = 10.0;

    public Task_13_ExecutePath(RoboticsAPIContext context) {
        super(context);
    }

    public static void main(String[] args) {
        RoboticsAPIContext.useGracefulInitialization(true);
        new SingleInstanceChecker().start();
        Task_13_ExecutePath app = new Task_13_ExecutePath(
                RoboticsAPIContext.createFromResource(Task_13_ExecutePath.class, "RoboticsAPI.config.xml"));
        SunriseConnector.initialize(app);
        app.run();
    }

    LBR robot;

    @Override
    public void run() {
        robot = SunriseConnector.getRobot();
        System.out.println("Starting " + getClass().getSimpleName());

        File file = newestCsv(new File(DataHandler.DataPath + "/paths"));
        if (file == null) {
            System.err.println("No .csv file in " + DataHandler.DataPath + "/paths/. Copy ..._best_path.csv there.");
            System.exit(1);
        }
        List<double[]> pts = load(file);
        System.out.println("Path file: " + file.getPath() + " (" + pts.size() + " points after thinning)");
        if (pts.size() < 2) {
            System.err.println("Not enough points.");
            System.exit(1);
        }
        for (double[] p : pts) {
            if (p[6] > 0.5) {
                System.err.println("The path comes too close to the faucet. Draw a new path in sink_path_tool.py.");
                System.exit(1);
            }
        }

        double offset = LIFT_MM > 0 ? LIFT_MM : -PRESS_MM;
        String mode = LIFT_MM > 0 ? String.format("%.0f mm ABOVE the sink (no contact)", LIFT_MM)
                : String.format("ON the sink (press %.0f mm)", PRESS_MM);
        int ok = JOptionPane.showConfirmDialog(null,
                "The robot will now follow the path " + mode + ".\n" + pts.size() + " points, "
                        + String.format("%.0f mm/s", PATH_VEL_MM_S) + ".\n\nT1, hold the enabling switch, "
                        + "hand near the emergency stop.\nStart?",
                "Task 13: execute path", JOptionPane.OK_CANCEL_OPTION, JOptionPane.WARNING_MESSAGE);
        if (ok != JOptionPane.OK_OPTION) {
            System.out.println("Cancelled.");
            System.exit(0);
        }

        ObjectFrame flange = robot.getFlange();
        try {
            // 1. above the first point, 2. down to the first point
            double[] s = pts.get(0);
            System.out.println("Moving above the first point...");
            flange.move(BasicMotions.ptp(flangeFrame(s, offset + APPROACH_MM)).setJointVelocityRel(0.1));
            flange.move(BasicMotions.lin(flangeFrame(s, offset)).setCartVelocity(20));

            // 3. the path as one spline in Cartesian impedance
            SplineMotionCP<?>[] segs = new SplineMotionCP<?>[pts.size() - 1];
            for (int i = 1; i < pts.size(); i++)
                segs[i - 1] = BasicMotions.spl(flangeFrame(pts.get(i), offset));
            Spline spline = new Spline(segs).setCartVelocity(PATH_VEL_MM_S);

            CartesianImpedanceControlMode spring = new CartesianImpedanceControlMode();
            spring.parametrize(CartDOF.X, CartDOF.Y).setStiffness(1500.0);
            spring.parametrize(CartDOF.Z).setStiffness(500.0); // flange z = sponge z = into the surface
            spring.parametrize(CartDOF.ROT).setStiffness(150.0);
            spring.setMaxControlForce(25, 25, 25, 5, 5, 5, true); // stops the motion if the spring force gets larger

            System.out.println("Following the path...");
            flange.move(spline.setMode(spring));

            // 4. up
            double[] e = pts.get(pts.size() - 1);
            flange.move(BasicMotions.lin(flangeFrame(e, offset + APPROACH_MM)).setCartVelocity(20));
            System.out.println("Done.");
        } catch (RuntimeException ex) {
            System.err.println("Motion stopped: " + ex);
            System.err.println("If it says the target is not reachable: the path is outside the robot's reach or a "
                    + "joint limit. Move the robot closer or draw the path differently.");
        }
        System.exit(0);
    }

    /**
     * Flange pose for a sponge pose. The sponge sits SPONGE_TCP_MM along the flange z axis, so
     * flange = point - (SPONGE_TCP_MM + offset) * z, with the same orientation as the sponge.
     * offset > 0 lifts the sponge away from the surface, offset < 0 pushes it in.
     */
    private Frame flangeFrame(double[] p, double offset) {
        double a = p[3], b = p[4], c = p[5];
        // z axis of R = Rz(a) * Ry(b) * Rx(c): third column
        double zx = Math.cos(a) * Math.sin(b) * Math.cos(c) + Math.sin(a) * Math.sin(c);
        double zy = Math.sin(a) * Math.sin(b) * Math.cos(c) - Math.cos(a) * Math.sin(c);
        double zz = Math.cos(b) * Math.cos(c);
        double d = SPONGE_TCP_MM + offset;
        return new Frame(robot.getRootFrame(), p[0] - d * zx, p[1] - d * zy, p[2] - d * zz, a, b, c);
    }

    private static File newestCsv(File dir) {
        File[] files = dir.listFiles();
        if (files == null)
            return null;
        List<File> csv = new ArrayList<File>();
        for (File f : files)
            if (f.getName().endsWith(".csv"))
                csv.add(f);
        if (csv.isEmpty())
            return null;
        File[] arr = csv.toArray(new File[0]);
        Arrays.sort(arr, new Comparator<File>() {
            @Override
            public int compare(File f1, File f2) {
                return Long.compare(f2.lastModified(), f1.lastModified());
            }
        });
        return arr[0];
    }

    /** reads x,y,z,a,b,c,near_faucet and keeps a point only if it moved >= MIN_STEP_MM (always keeps the last) */
    private static List<double[]> load(File file) {
        List<double[]> all = new ArrayList<double[]>();
        BufferedReader r = null;
        try {
            r = new BufferedReader(new FileReader(file));
            r.readLine(); // header
            String line;
            while ((line = r.readLine()) != null) {
                String[] c = line.trim().split(",");
                if (c.length < 7)
                    continue;
                double[] p = new double[7];
                for (int i = 0; i < 7; i++)
                    p[i] = Double.parseDouble(c[i]);
                all.add(p);
            }
        } catch (IOException e) {
            System.err.println("Could not read " + file + ": " + e.getMessage());
        } finally {
            try {
                if (r != null)
                    r.close();
            } catch (IOException e) {
                // ignore
            }
        }
        List<double[]> out = new ArrayList<double[]>();
        double[] last = null;
        for (double[] p : all) {
            if (last == null || Math.sqrt(sq(p[0] - last[0]) + sq(p[1] - last[1]) + sq(p[2] - last[2])) >= MIN_STEP_MM
                    || p[6] > 0.5) {
                out.add(p);
                last = p;
            }
        }
        if (!all.isEmpty() && out.get(out.size() - 1) != all.get(all.size() - 1))
            out.add(all.get(all.size() - 1));
        return out;
    }

    private static double sq(double v) {
        return v * v;
    }
}