#!/usr/bin/env python3
"""Capture six KUKA poses and fit the ball-centre TCP. Run with --help for setup."""

from __future__ import annotations

import argparse
import os
import subprocess
from dataclasses import dataclass
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

PIVOT_FRAMES = 6
PIVOT_NOISE = 0.1  # mm, the minimum position noise assumed by the fit
PIVOT_PRECISION = 0.5  # mm, the maximum accepted standard deviation per axis
PIVOT_RESIDUAL = 1.0  # mm, the upper limit on the distance from a fitted centre to the seat
SEAT_INSTRUCTIONS = (
    "Use the station's hand-guiding controls. Keep the ball seated at one fixed point, "
    "for example in a rigidly fixed washer. Use the same tool setup throughout."
)
POSE_INSTRUCTIONS = (
    "upright",
    "tilt forward by about 20–30°",
    "tilt back by about 20–30°",
    "tilt left by about 20–30°",
    "tilt right by about 20–30°",
    "tilt and turn about the vertical",
)

# Run the Sunrise pose reader with the station's Java SDK. It only reads flange poses.
SUNRISE_READER = """\
import com.kuka.roboticsAPI.RoboticsAPIContext;
import com.kuka.roboticsAPI.deviceModel.LBR;
import com.kuka.roboticsAPI.geometricModel.Frame;
import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.File;
import java.io.InputStreamReader;
import java.nio.file.Files;
import java.nio.file.Paths;
import java.util.Locale;

public class FlangePoseReader {
    public static void main(String[] args) throws Exception {
        RoboticsAPIContext context =
            RoboticsAPIContext.createFromFile(FlangePoseReader.class, new File(args[0]));
        try (BufferedWriter poses = Files.newBufferedWriter(Paths.get(args[1]))) {
            LBR robot = context.getDeviceFromType(LBR.class);
            if (robot == null) {
                throw new IllegalStateException("No LBR robot found in the controller configuration.");
            }
            BufferedReader terminal = new BufferedReader(new InputStreamReader(System.in));
            for (int index = 2; index < args.length; index++) {
                System.out.printf(
                    "Pose %d/%d (%s). Let go, wait for the arm to settle, then press Enter. ",
                    index - 1, args.length - 2, args[index]);
                System.out.flush();
                if (terminal.readLine() == null) {
                    throw new IllegalStateException("Input closed before all poses were captured.");
                }
                Frame pose = robot.getCurrentCartesianPosition(robot.getFlange());
                String row = String.format(Locale.ROOT, "%.9f %.9f %.9f %.9f %.9f %.9f",
                    pose.getX(), pose.getY(), pose.getZ(), Math.toDegrees(pose.getAlphaRad()),
                    Math.toDegrees(pose.getBetaRad()), Math.toDegrees(pose.getGammaRad()));
                poses.write(row);
                poses.newLine();
                System.out.println("  Captured flange pose [mm, deg]: " + row);
            }
        } finally {
            context.dispose();
        }
    }
}
"""


def rotation_abc(a: float, b: float, c: float) -> np.ndarray:
    """KUKA's A B C [deg]: about z, then the new y, then the new x."""
    a, b, c = np.radians([a, b, c])
    rz = np.array([[np.cos(a), -np.sin(a), 0.0], [np.sin(a), np.cos(a), 0.0], [0.0, 0.0, 1.0]])
    ry = np.array([[np.cos(b), 0.0, np.sin(b)], [0.0, 1.0, 0.0], [-np.sin(b), 0.0, np.cos(b)]])
    rx = np.array([[1.0, 0.0, 0.0], [0.0, np.cos(c), -np.sin(c)], [0.0, np.sin(c), np.cos(c)]])
    return rz @ ry @ rx


@dataclass(frozen=True, eq=False)
class PivotFit:
    """A TCP calibration from frames with the ball resting in one seat at different tilts."""

    correction: np.ndarray  # mm, displacement from the recorded frame origin along its axes
    seat: np.ndarray  # mm, ball centre in robot base coordinates
    residuals: np.ndarray  # mm, per frame
    precision: np.ndarray  # mm, one standard deviation per correction component
    spread: float  # deg, largest tilt between two frames

    @property
    def ok(self) -> bool:
        return (
            len(self.residuals) >= 5
            and self.residuals.max() < PIVOT_RESIDUAL
            and self.precision.max() <= PIVOT_PRECISION
        )

    def flange_tcp(self, reference_xyz, reference_abc) -> np.ndarray:
        """Express the ball centre in flange coordinates from the recorded frame's tool transform."""
        return reference_xyz + rotation_abc(*reference_abc) @ self.correction


def pivot_fit(poses, noise: float = PIVOT_NOISE) -> PivotFit:
    """Fit the fixed seat and the displacement d from each recorded pose: p_i + R_i @ d = seat.

    Estimate precision from the least-squares covariance using the residual scatter, with
    a floor of `noise`. A fit about just one tilt axis leaves a component undetermined.
    """
    poses = np.asarray(poses, dtype=float)
    rotations = np.array([rotation_abc(*pose[3:6]) for pose in poses])
    system = np.vstack([np.hstack([rotation, -np.eye(3)]) for rotation in rotations])
    rhs = -poses[:, :3].ravel()
    solution = np.linalg.lstsq(system, rhs, rcond=None)[0]
    correction, seat = solution[:3], solution[3:]

    residuals = np.linalg.norm(poses[:, :3] + rotations @ correction - seat, axis=1)
    _, singular, vt = np.linalg.svd(system, full_matrices=False)
    if singular[-1] < 1e-9 * singular[0]:
        precision = np.full(3, np.inf)
    else:
        scatter = np.sqrt(np.sum((system @ solution - rhs) ** 2) / max(len(rhs) - 6, 1))
        precision = max(float(scatter), noise) * np.sqrt(np.diag((vt.T / singular**2) @ vt)[:3])

    axes = rotations[:, :, 2]
    spread = float(np.degrees(np.arccos(np.clip(axes @ axes.T, -1.0, 1.0))).max())
    return PivotFit(correction, seat, residuals, precision, spread)


def pose_vector(values) -> np.ndarray:
    values = np.asarray(values, dtype=float)
    if values.shape != (6,) or not np.isfinite(values).all():
        raise ValueError("expected six finite values: X Y Z in mm and A B C in degrees")
    return values


def capture_poses(config: Path, classpath: str) -> list[np.ndarray]:
    if not config.is_file():
        raise ValueError(f"Sunrise controller configuration file not found: {config}")

    java_home = os.environ.get("JAVA_HOME")
    java = str(Path(java_home) / "bin" / "java") if java_home else "java"
    javac = str(Path(java_home) / "bin" / "javac") if java_home else "javac"
    with TemporaryDirectory(prefix="tcp-calibration-") as directory:
        work_dir = Path(directory)
        source = work_dir / "FlangePoseReader.java"
        capture = work_dir / "flange_poses.txt"
        source.write_text(SUNRISE_READER, encoding="utf-8")

        try:
            subprocess.run([javac, "-cp", classpath, "-d", directory, str(source)], check=True)
        except subprocess.CalledProcessError as error:
            raise RuntimeError("Could not compile the pose reader. Check the Sunrise SDK Java classpath.") from error

        runtime_classpath = os.pathsep.join((directory, str(config.resolve().parent), classpath))
        print(SEAT_INSTRUCTIONS, flush=True)
        try:
            subprocess.run(
                [java, "-cp", runtime_classpath, "FlangePoseReader", str(config.resolve()), str(capture),
                 *POSE_INSTRUCTIONS],
                check=True,
            )
        except subprocess.CalledProcessError as error:
            raise RuntimeError("Pose capture failed. Check the Java error, controller configuration and network.") from error
        finally:
            print("End hand-guiding using the station controls.")

        poses = [pose_vector(line.split()) for line in capture.read_text(encoding="utf-8").splitlines()]
    if len(poses) != PIVOT_FRAMES:
        raise RuntimeError(f"Expected {PIVOT_FRAMES} captured poses. Received {len(poses)}.")
    return poses


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Compute flange-relative X/Y offsets in mm for the ball-centre TCP.",
        epilog="Live capture example: --sunrise-config /path/to/RoboticsAPI.config.xml "
        "--classpath '/path/to/sunrise-java/lib/*'",
    )
    parser.add_argument(
        "frames", nargs="*", type=Path,
        help="six saved KUKA .frm files for an offline fit. Omit for live capture on Enter",
    )
    parser.add_argument(
        "--sunrise-config", type=Path,
        help="station's Sunrise RoboticsAPI.config.xml for live flange-pose capture",
    )
    parser.add_argument(
        "--classpath",
        help="Java classpath containing the matching Sunrise RoboticsAPI SDK and its runtime dependencies",
    )
    parser.add_argument(
        "--reference", nargs=6, type=float,
        metavar=("X", "Y", "Z", "A", "B", "C"),
        help="flange-to-TCP transform used for saved files (mm and degrees). Omit for saved flange poses",
    )
    args = parser.parse_args(argv)
    if args.frames and len(args.frames) != PIVOT_FRAMES:
        parser.error(f"provide exactly {PIVOT_FRAMES} frame files")
    if args.reference is not None and not args.frames:
        parser.error("Use --reference with saved frames. Live capture reads flange poses directly.")
    if not args.frames and (args.sunrise_config is None or not args.classpath):
        parser.error("live capture requires --sunrise-config and --classpath")

    try:
        reference = np.zeros(6)
        if args.frames:
            if args.reference is not None:
                reference = pose_vector(args.reference)
            print("Flange-to-recorded-frame reference [mm, deg]:", *reference)
            poses = []
            for path in args.frames:
                try:
                    first_line = path.read_text().partition("\n")[0]
                    poses.append(pose_vector(first_line.split()))
                except (OSError, ValueError) as error:
                    parser.error(f"{path}: {error}")
        else:
            poses = capture_poses(args.sunrise_config, args.classpath)
    except (EOFError, KeyboardInterrupt):
        parser.exit(1, "\nCalibration cancelled.\n")
    except FileNotFoundError as error:
        parser.exit(1, f"Could not start Java. Install a JDK and set JAVA_HOME or put java and javac on PATH. {error}\n")
    except (OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f"Calibration stopped. {error}\n")

    fit = pivot_fit(poses)
    residuals = ", ".join(f"{residual:.2f}" for residual in fit.residuals)
    precision = ", ".join(f"{value:.2f}" for value in fit.precision)
    print(f"Seat residuals by pose [mm]: {residuals}")
    print(f"Fit standard deviations in the recorded X/Y/Z axes [mm]: {precision}")
    if not fit.ok:
        if fit.residuals.max() >= PIVOT_RESIDUAL:
            parser.exit(1, "Fit rejected. Check that the ball stayed seated and verify the entered poses.\n")
        parser.exit(1, "Fit rejected. Record larger tilts about different axes.\n")

    tcp = fit.flange_tcp(reference[:3], reference[3:])
    print(f"TCP offset from flange [mm]: X = {tcp[0]:+.2f}, Y = {tcp[1]:+.2f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
