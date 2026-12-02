package sinkcleaning.probing;

/** One supervised probe. Numbers are conservative trial settings, not certified safety limits. */
public final class TouchProbe {
    public static final double TRAVEL_MM = 10.0;
    public static final double RELEASE_MM = 2.0;
    public static final double SPEED_MM_S = 1.0;
    public static final double CONTACT_N = 3.0;
    public static final double GUARD_N = 5.0;
    public static final double INACCURACY_N = 2.0;
    public static final double JOINT_GUARD_NM = 5.0;
    public static final int PREFLIGHT_SAMPLES = 20;

    public static final class Sample {
        public final long timeMillis;
        /** World XYZ [mm], ABC [rad]; external force and uncertainty in world axes. */
        public final double[] pose, force, uncertainty, joints, externalTorques;

        public Sample(double[] pose, double[] force, double[] uncertainty,
                double[] joints, double[] externalTorques) {
            this.timeMillis = System.currentTimeMillis();
            this.pose = pose.clone();
            this.force = force.clone();
            this.uncertainty = uncertainty.clone();
            this.joints = joints.clone();
            this.externalTorques = externalTorques.clone();
        }
    }

    public interface Hardware {
        void checkReady();
        Sample read();
        void delay();
        /** Move only world Z, preserving the last measured pose's XY/orientation/redundancy.
         * Return true only for the supplied force break. Throw on all other stops/errors. */
        boolean moveZ(double targetZ, double forceThreshold, long timeoutMillis);
    }

    public static final class Result {
        public String status = "ABORTED";
        public String detail = "Probe did not complete";
        public Sample start, stopped, released;
        public boolean forceBreak;
    }

    private TouchProbe() { }

    /** Keeps partial evidence on failures; never retries or sends recovery motion after an exception. */
    public static void run(Hardware hardware, Result result) {
        Sample first = null;
        for (int i = 0; i < PREFLIGHT_SAMPLES; i++) {
            hardware.checkReady();
            Sample sample = hardware.read();
            checkSample(sample);
            require(norm(sample.force) < 1.0, "Initial load >= 1 N; check tool/load and free space");
            for (double t : sample.externalTorques)
                require(Math.abs(t) < 2.0, "Initial joint load >= 2 Nm");
            if (first == null) first = sample;
            checkPosition(first, sample, 0.5, 0.5);
            result.start = sample;
            hardware.delay();
        }
        hardware.checkReady();
        result.forceBreak = hardware.moveZ(result.start.pose[2] - TRAVEL_MM, CONTACT_N, 20000);
        result.stopped = hardware.read();
        checkSample(result.stopped);
        checkPosition(result.start, result.stopped, TRAVEL_MM + 0.5, 0.5);
        if (!result.forceBreak) {
            result.status = "NO_CONTACT";
            result.detail = "Travel ended without force break; no surface point and no retry";
            return;
        }
        // A force break can also mean excessive estimator uncertainty or sideways contact.
        // Keep the raw stop, but do not label it as geometry or attempt blind recovery.
        require(result.stopped.force[2] >= 2.0
                && Math.hypot(result.stopped.force[0], result.stopped.force[1]) <= 1.5,
                "Force break is not a credible upward surface reaction; inspect raw stop");
        require(result.start.pose[2] - result.stopped.pose[2] >= 0.2,
                "Immediate contact/preload; reposition before another probe");
        hardware.checkReady();
        // Release from the ACTUAL stop, not the unachieved downward target.
        boolean releaseBreak = hardware.moveZ(result.stopped.pose[2] + RELEASE_MM, GUARD_N, 6000);
        result.released = hardware.read();
        checkSample(result.released);
        checkPosition(result.stopped, result.released, 0.5, RELEASE_MM + 0.5);
        require(!releaseBreak, "Release force guard fired; no further motion");
        require(result.released.pose[2] - result.stopped.pose[2] >= RELEASE_MM - 0.5,
                "Release did not reach clearance");
        require(norm(result.released.force) < 1.0, "Load remains after release; operator recovery needed");
        result.status = "CONTACT_CANDIDATE";
        result.detail = "Measured TCP after force stop; not exact first contact or calibrated surface geometry";
    }

    public static void checkSample(Sample s) {
        require(s != null, "Missing sample");
        finite(s.pose, 6);
        finite(s.force, 3);
        finite(s.uncertainty, 3);
        finite(s.joints, 7);
        finite(s.externalTorques, 7);
        require(norm(s.force) < GUARD_N, "External force guard reached");
        for (double u : s.uncertainty)
            require(u >= 0 && u < INACCURACY_N, "Force estimate is unreliable");
        for (double t : s.externalTorques)
            require(Math.abs(t) < JOINT_GUARD_NM, "External joint torque guard reached");
    }

    public static void checkPosition(Sample start, Sample now, double down, double up) {
        require(Math.hypot(now.pose[0] - start.pose[0], now.pose[1] - start.pose[1]) <= 1.0,
                "TCP moved sideways by more than 1 mm");
        double dz = now.pose[2] - start.pose[2];
        require(dz >= -down && dz <= up, "TCP left the bounded vertical probe region");
        for (int i = 3; i < 6; i++) {
            double delta = now.pose[i] - start.pose[i];
            require(Math.abs(Math.atan2(Math.sin(delta), Math.cos(delta))) <= Math.toRadians(1),
                    "TCP orientation changed by more than 1 degree");
        }
    }

    public static double norm(double[] xyz) {
        return Math.hypot(Math.hypot(xyz[0], xyz[1]), xyz[2]);
    }

    private static void finite(double[] values, int length) {
        require(values.length == length, "Wrong sample dimension");
        for (double v : values) require(Double.isFinite(v), "Non-finite sensor value");
    }

    private static void require(boolean condition, String reason) {
        if (!condition) throw new IllegalStateException(reason);
    }
}
