package exercises;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.Random;

import utility.DataHandler;

/**
 * Task 17: makes a FAKE sink measurement, WITHOUT the robot.
 *
 * It writes a file in the same format as Task_12 (data/probe/sink_mesh_FAKE_<shape>_<date_time>.json), as if
 * somebody had traced the sink with the probe. Use it to test python/sink_path_tool.py and the whole chain
 * before you have a real measurement:
 *
 *   1. run Task_17 (no robot needed, no network needed; it just writes the file and stops)
 *   2. python3.11 python/sink_path_tool.py data/probe/sink_mesh_FAKE_sink_....json --faucet -215 0 150 18 120
 *
 * Change the settings below to get another shape or another position.
 *
 * Frames and units (same as Task_12): mm, robot base frame. The drain is at DRAIN_MM; the shapes are built around
 * it (x forward from the robot, y left, z up).
 */
public class Task_17_FakeMesh {

    /** "sink" (60 x 48 cm half-round sink, faucet at x=-215 y=0), "bowl" (round bowl) or "flat" (tilted plate) */
    private static final String SHAPE = "sink";
    /** drain position in the robot base frame [mm] */
    private static final double[] DRAIN_MM = {550.0, 0.0, 300.0};
    /** measuring noise [mm] */
    private static final double NOISE_MM = 0.7;
    /** true: leave 3 unmeasured holes (like places you forgot to probe) */
    private static final boolean GAPS = false;
    /** distance between two traced lanes [mm] */
    private static final double LANE_MM = 15.0;

    public static void main(String[] args) {
        Random rng = new Random(1);
        List<double[]> holes = new ArrayList<double[]>();
        if (GAPS)
            for (int i = 0; i < 3; i++)
                holes.add(new double[] {uniform(rng, -120, 120), uniform(rng, -150, 150)});

        List<double[]> surface = new ArrayList<double[]>();
        int lane = 0;
        for (double x = -270; x < 230; x += LANE_MM, lane++) {
            for (int j = 0; j < 310; j++) {
                double y = (lane % 2 == 0) ? -310 + 2.0 * j : 310 - 2.0 * j;  // zig-zag like a person
                double xx = x + 2.0 * rng.nextGaussian();                      // the hand is not perfectly straight
                Double z = height(SHAPE, xx, y);
                if (z == null || inHole(holes, xx, y))
                    continue;
                surface.add(new double[] {DRAIN_MM[0] + xx + NOISE_MM * rng.nextGaussian(),
                        DRAIN_MM[1] + y + NOISE_MM * rng.nextGaussian(), DRAIN_MM[2] + z + NOISE_MM * rng.nextGaussian()});
            }
        }

        File dir = new File(DataHandler.DataPath + "/probe");
        dir.mkdirs();
        String stamp = new SimpleDateFormat("yyyy-MM-dd_HH-mm-ss").format(new Date());
        String name = "sink_mesh_FAKE_" + SHAPE + "_" + stamp;
        File out = new File(dir, name + ".json");
        try (BufferedWriter w = new BufferedWriter(
                new OutputStreamWriter(new FileOutputStream(out), StandardCharsets.UTF_8))) {
            w.write("{\n");
            w.write("  \"name\": \"" + name + "\",\n");
            w.write("  \"fake\": true,\n");
            w.write("  \"shape\": \"" + SHAPE + "\",\n");
            w.write("  \"probeTipMm\": 223.7,\n");
            w.write("  \"fields\": \"FAKE data made by Task_17_FakeMesh (no robot); kind=surface|drain; "
                    + "tip=probe tip X,Y,Z [mm] in the robot base frame\",\n");
            w.write("  \"points\": [\n");
            double t = 0;
            // three SAVE DRAIN clicks, slightly different
            for (int i = 0; i < 3; i++) {
                double[] d = {DRAIN_MM[0] + 0.5 * rng.nextGaussian(), DRAIN_MM[1] + 0.5 * rng.nextGaussian(),
                        DRAIN_MM[2] + 0.5 * rng.nextGaussian()};
                w.write(point(t, "drain", d) + ",\n");
                t += 1.0;
            }
            for (int i = 0; i < surface.size(); i++) {
                t += 0.03;
                w.write(point(t, "surface", surface.get(i)) + (i < surface.size() - 1 ? ",\n" : "\n"));
            }
            w.write("  ]\n}\n");
        } catch (IOException e) {
            System.err.println("Could not write " + out + ": " + e.getMessage());
            System.exit(1);
        }
        System.out.println("Fake " + SHAPE + " written to '" + out.getPath() + "': " + surface.size()
                + " surface points + 3 drain points, drain at " + DRAIN_MM[0] + ", " + DRAIN_MM[1] + ", " + DRAIN_MM[2]
                + " mm");
    }

    /** surface height above the drain [mm], or null if (x, y) is not on the object */
    private static Double height(String shape, double x, double y) {
        if ("flat".equals(shape)) {
            if (Math.abs(x) > 150 || Math.abs(y) > 200)
                return null;
            return 0.05 * x;
        }
        if ("bowl".equals(shape)) {
            double r = Math.hypot(x, y) / 200.0;
            if (r > 1.15)
                return null;
            return 120 * Math.pow(Math.min(r, 1.0), 2);
        }
        // half-round sink, 60 x 48 cm: straight back edge (faucet deck) at x = -260, round front up to x = +220,
        // bowl 33 x 46 cm and 15 cm deep around the drain (x = y = 0), rim / deck 150 mm above the drain
        if (x < -260 || Math.abs(y) > 300)
            return null;
        if (x > -40 && Math.hypot((x + 40) / 260.0, y / 300.0) > 1.0)
            return null;
        double rb = Math.hypot(x / 165.0, y / 230.0);
        if (rb < 1.0)
            return 150.0 * (1.0 - Math.pow(1.0 - rb * rb, 0.7)); // steep walls, round bottom, drain lowest
        return 150.0;
    }

    private static boolean inHole(List<double[]> holes, double x, double y) {
        for (double[] h : holes)
            if (Math.hypot(x - h[0], y - h[1]) < 40)
                return true;
        return false;
    }

    private static double uniform(Random rng, double lo, double hi) {
        return lo + (hi - lo) * rng.nextDouble();
    }

    private static String point(double t, String kind, double[] p) {
        return String.format(Locale.US, "    {\"t\": %.3f, \"kind\": \"%s\", \"tip\": [%.3f, %.3f, %.3f]}", t, kind,
                p[0], p[1], p[2]);
    }
}