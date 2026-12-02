# Task 14: supervised sink touch probing

Entry point: `exercises.Task_14_TouchProbe`. Based on the same course SDK, configuration and `EXERCISE_TOOL/TCP` used by the lab Tasks 10/11. Existing exercises and robot configuration are unchanged.

## Proposed hardware procedure

This is an **uncommissioned hardware routine**, not a validated safety function. Touch detection necessarily applies some force. The 3 N setting is an estimated-force trigger, not a guaranteed maximum contact force; stopping latency, inertia, calibration and contact compliance affect the peak. The impedance control-force cap is a separate controller setting, not a certified external-force limit.

1. With the course supervisor, verify the actual probe TCP/contact tip, mass, centre of mass, world axes, tool attachment and controller safety configuration. The supplied tool has TCP Z = 202 mm; do not assume that describes a new tip or sponge. Resolve the project's documented robot/topology discrepancy before commissioning. Use a known, robust test surface before the sink.
2. Close other robot programs, including Tasks 10/11. Use **T1** and the lab enabling-switch/emergency-stop procedure. Task 14 checks T1, readiness, pause state and active motions; another client must not command the robot concurrently.
3. Jog/teach manually to free space just above ONE desired point with a fixed, suitable tool orientation. Verify **world -Z is downward**, the full 10 mm approach is acceptable, and 2 mm upward from contact is clear. Nothing automatically goes home, approaches from a saved pose or traverses the sink.
4. In IntelliJ, run `exercises.Task_14_TouchProbe.main` with the lab project as working directory. Review the confirmation dialog, keep hands clear, and maintain the enabling switch during the precheck and probe. This is a hardware entry point, not `scripts/run.py exercise 14`.
5. The robot samples the unloaded state for approximately one second, descends once, and stops on a controller force break. A credible upward reaction permits a 2 mm upward release from the **measured stop**, at the same slow speed. The result is displayed and written to a new `data/probing/probe-*.csv` file.
6. If it reports `ABORTED` or `NO_CONTACT`, inspect the cause and recover using the lab procedure. It sends no retries or automatic error recovery. A stopped tool may still be touching the surface. Do not simply increase force/uncertainty limits to get past a refusal.
7. Reposition manually and start another run for the next point. Collect multiple XY locations for a sparse height map. Automatic raster scanning, side-wall probing, fitting a surface and applying a sink coordinate transform are not implemented.

The dedicated STOP button and closing its window latch cancellation; they never resume or acknowledge controller errors. This network/software stop is supplementary to the hardware stop. The original connector's control GUI is deliberately not started because its ABORT handler resumes execution before cancelling. No robot motion has been run as part of implementation.

## Trial parameters and guards

| Setting | Initial value |
| --- | --- |
| Downward target travel | 10 mm maximum from the start |
| LIN speed / acceleration | 1 mm/s / 5 mm/s²; no blending |
| Contact break | Spatial external force magnitude 3 N, controller-side |
| Force-estimate uncertainty | Each component strictly below 2 N; also supplied to the force condition |
| Unloaded precheck | Force magnitude below 1 N; each external joint torque below 2 Nm |
| Additional joint guard | ±5 Nm on J1–J7, controller-side |
| Cartesian impedance | 1000 N/m translation, 100 Nm/rad rotation; damping 0.9 |
| Maximum control force / torque | 5 N / 2 Nm per axis, stop enabled; no added control force |
| Impedance deviation / velocity stop | 5 mm, 2° / 3 mm/s, 0.05 rad/s per axis |
| Software position checks | XY drift ≤1 mm, orientation drift ≤1°; vertical allowance 0.5 mm beyond target |
| Release | 2 mm in world +Z from actual stop, with 5 N spatial break |
| Software timeouts | 20 s descent, 6 s release; no retries |

Force breaks can fire for **estimation uncertainty**, not just contact (see the bundled KUKA Javadoc for `ForceCondition` and `ForceSensorData`). Therefore the stopped reading must still have valid uncertainty, total force below 5 N, upward Fz ≥2 N and lateral force ≤1.5 N. Immediate stops within 0.2 mm of the starting Z are rejected. After release, the measured travel must be at least 1.5 mm and force below 1 N. Any failure remains `ABORTED` with available raw readings.

The software polls sensor/state checks between bounded motion waits. Network or SDK calls can themselves block; neither polling nor the timeout replaces controller safety monitoring. Controller-side force/joint/impedance guards remain part of the commanded motion. A stop request never queues a later recovery motion.

## What is recorded

CSV rows `start`, `stopped`, `released` contain timestamps, measured TCP XYZ in world millimetres, ABC in radians, world external force/uncertainty, seven joint angles and external torques. Header comments record settings, result and stop reason. Files are created uniquely and checked writable before motion; available samples are written after the motion/release sequence, so interruption or power loss can leave an incomplete file. A file without a final status is incomplete.

`last_observed` preserves the most recent complete reading, including during an aborted movement; it is not necessarily a stopped pose. `max_polled_force_N` is the maximum of the software readings, not a continuous peak-force measurement.

`CONTACT_CANDIDATE` means the force break and release passed these checks. The recorded point is the **measured TCP after stopping**, not the commanded lower endpoint or an event-synchronous first-contact pose. Pose/force reads are sequential. Probe radius, TCP offset, stopping distance and deformation must be accounted for before treating samples as surface geometry. A sponge compresses and gives a contact patch, so it is a poor precision geometry probe. A released/side/uncertainty/error row is not a new surface point.

## Keep the lab copy synchronized

This repository is the maintained source. From its root:

```sh
# Check only (nonzero exit if any copy differs).
uv run --locked scripts/sync_touch_probe.py /Users/canelcelikoz/Vorlesungen/praktikum/iiwa-test

# Initial copy. Later updates refuse to overwrite differing lab files.
uv run --locked scripts/sync_touch_probe.py /Users/canelcelikoz/Vorlesungen/praktikum/iiwa-test --push

# After reviewing/bringing any lab edits back into this repository:
uv run --locked scripts/sync_touch_probe.py /Users/canelcelikoz/Vorlesungen/praktikum/iiwa-test --push --overwrite
```

Only Task 14, `sinkcleaning/probing/TouchProbe.java`, and this guide are copied. The sync is explicit, not a background watcher; Tasks 10/11 and robot configuration are never copied over. `TouchProbe.java` uses only the JDK, and Task 14 needs only the lab's existing KUKA SDK, with no new library dependency.

## Tested versus outstanding

Checked locally on 2 December 2026:

- `uv run --locked scripts/run.py build`: compilation and local SDK-object check passed; no robot connection.
- `uv run --locked scripts/check_java.py`: 39 Java tests passed, including 15 probe sequencing/failure tests; simulator classpath compiled, without a physics run.
- `uv run --locked pytest -q`: 31 Python tests passed, including sync overwrite protection.
- Separate `iiwa-test` project: `compileJava` passed using the repository's provisioned JDK/Gradle and the lab project's own SDK/dependencies. Task 14 Java sources are ASCII-compatible with its existing compiler defaults. The SDK reports a deprecation warning for explicitly starting impedance motion from measured values.
- Task 14, its helper and this guide match byte-for-byte in both locations after explicit sync.

Offline tests exercise the motion sequence and rejected conditions with a fake backend; they do not model forces, controller timing or robot dynamics. The simulation adapter has not been extended for this routine's complete safety/quality checks, so simulation is not claimed as validation. Tool calibration, sensor noise/uncertainty, real peak force, stop/release behaviour and geometry accuracy still require supervised lab commissioning.
