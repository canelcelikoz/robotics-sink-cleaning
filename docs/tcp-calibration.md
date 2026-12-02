# TCP calibration inside Task 12

Run `exercises.Task_12_ProbeSurface` with `iiwa-test` as the working directory.
Task 12 selects the `PROBEBALL` Sunrise tool template and requests the existing
course guiding loop at the current pose. There is no `goFront()` approach.

1. Use **START GUIDING** if the initial request was refused and the controller
   state has since been resolved. Confirm the arm is actually guidable.
2. Click **TCP CALIBRATION (6 POSES)**. Sink-point capture is turned off while
   this modeless panel is open; guiding stays in the same Java application.
3. Keep the ball centre in one fixed seat. Follow the prompts: upright,
   forward, back, left, right, then tilt-and-turn. Hold still and click
   **Capture pose** once at each orientation.
4. After six captures, click **Calculate offsets**. The Python fit runs offline
   from the saved flange poses, with no second robot connection.
5. Review the accepted/rejected result, residuals, precision and X/Y/Z offsets.
   **Undo last** changes the selection without deleting raw captures;
   **New calibration** starts a separate folder.
6. **Back to probing** closes the panel. Calculated offsets are saved but are
   not automatically applied to the robot or its load settings.

Each capture is saved immediately under `data/tcp-calibrations/tcp-*/`.
`selection.json` lists the six selected `.frm` files. Every fit produces a text
report and a `fit-*-PROBEBALL.json` result with name, accepted flag, fitted TCP,
input files and fit quality. Rejected fits have `tcp_xyz_mm: null`.
Capture requires a flange read started after the click; reads older/slower than
250 ms are not used, and a request expires after two seconds without fresh data.

## Selected PROBEBALL tool

`src/main/resources/RoboticsAPI.data.xml` defines `PROBEBALL`; Task 12 explicitly
selects it through the connector's named-tool overload. Other exercises retain
their previous default tool. Initial values:

| Parameter | Value | Basis |
| --- | --- | --- |
| Mass, including screw mount | 0.8128 kg | User-supplied photo |
| TCP XYZ | [0, 0, 223.7] mm | Photo Z; provisional zero X/Y pending pivot fit |
| Centre of mass XYZ | [0, 0, 150] mm | User-authorized rough estimate toward the heavier ball |
| Inertia components | [0, 0, 0] kg m² | Course template convention, not measured physical inertia |

The estimate is labelled in XML, reference JSON, console output and probe logs.
It is configured, not left pending. It has not been validated on hardware.
The pivot fit estimates all three TCP coordinates independently; the photo's
223.7 mm Z is shown for comparison, not forced into the result. TCP calibration
does not identify centre of mass or inertia.

## Python environment and standalone script

`calibrate_tcp_xy.py` is an unchanged copy of the supplied Downloads script.
Python 3.12.12 and NumPy 1.26.4 are installed in the ignored `.venv`; dependency
versions are recorded in `pyproject.toml` and `uv.lock`. Reinstall with `uv sync --locked`.

From this project folder:

```sh
./run_calibration.sh --help
./run_calibration.sh --live
```

`--live` connects using this project's Sunrise configuration and captures six
flange poses on Enter. It does not enable hand-guiding or update the robot TCP.
Use the station's established guiding procedure. The script prints the fitted
flange-relative X/Y offsets; review the fit before applying any calibration.
No live capture was run during installation.

For six saved frames instead:

```sh
./run_calibration.sh F0.frm F1.frm F2.frm F3.frm F4.frm F5.frm
```

Use `--reference X Y Z A B C` for files saved at a tool TCP rather than the flange.
Supply the actual flange-to-recorded-frame transform in mm/degrees; do not assume
that the course TCP or probe attachment is unchanged. The supplied script reads
XYZ/ABC in mm/degrees from the first line of each frame file.

## Java setup

The launcher reuses the existing provisioned Java 17 JDK. Its machine-local path
is in `.tools/calibration-java-home.txt`. The full Sunrise runtime classpath,
including JAXB and logging dependencies, is in `.tools/calibration-classpath.txt`.
These machine-local files, the SDK and installed tools are excluded from Git.

If the JDK or project moves, update the JDK path file and regenerate the classpath
using `calibrationClasspath` with the project's working Gradle/JDK installation.
This task resolves dependencies only; it does not connect to the robot.

Offline verification: Python help/import, compilation of the embedded Java pose
reader against the supplied SDK, an exact synthetic six-pose fit, and rejection
of a synthetic fit without orientation diversity. These checks do not validate
hardware access or a physical TCP calibration.

## Integrated-workflow validation

Lab compilation and 19 tests passed, including fresh-capture/timeout handling,
persistence across Undo/Reset, disk/invalid-data errors, missing Python, and the
Java-to-Python six-frame fit. Synthetic data recovered [12, -5, 202] mm and
orientation-degenerate data was rejected. The PROBEBALL XML/Task 12 selection
was checked. Shared-workspace Java checks passed separately. No robot connection
or motion was executed for these checks.
