# Task 15: compare measured sink points with the mesh

Run `exercises.Task_15_CheckSinkMesh.main()` in IntelliJ, with `iiwa-test` as the working directory. Opening the window does not connect to the robot. Use program argument `--preview` to inspect the interface with clearly labelled synthetic points and no robot connection.

## Collect a survey

1. Select the configured tool. The lab copy defaults to `EXERCISE_TOO`, matching its Tasks 10/11 connector; the main repository defaults to `EXERCISE_TOOL` when the former is absent. Click **Connect robot**. Review the displayed mass, centre of mass and TCP. The checkbox means the actual contact tip is the configured TCP; the program cannot determine this for you.
2. Position the tip using the course's supervised T1 procedure. **Start soft guiding** explicitly requests the same zero-stiffness, damping-0.7 PTP loop used by Task 11, starting at the current joints. **STOP guiding** latches a stop and cancels this session's motions. There is no initial `goFront`, mesh-following motion, automatic resume, error acknowledgement or retry. Close other robot applications before connecting.
3. Use the viewer to identify rim references: **A** is the faucet-side centre (+X), **C** the opposite centre (-X), **B/D** the two ends of the long axis (+Y/-Y). These are the mesh's outer edge, not its inner bowl lip. Mark the matching locations on the actual rim. Keep B/D correspondence consistent; the top view shows the axes unambiguously.
4. Put the tip at a reference, hold it still, select A/B/C/D and click **Capture selected reference**. Capture at least three, preferably all four. Recapturing a letter replaces its earlier sample. A rigid least-squares fit aligns model coordinates to robot-root coordinates without rescaling the mesh. The displayed **rim alignment RMS** measures disagreement at these references.
5. At other locations on the bottom and slopes, hold the tip still and click **Capture surface point**. Start with one cross-section. These independent points appear as cyan dots. Orange lines connect each dot to the nearest point on a mesh triangle. The table and surface summary show unsigned gaps in millimetres. Rim references are excluded from those statistics. Any alignment change recomputes all gaps.
6. Use **Top**, **X / Z**, **Y / Z**, or drag the 3D view to inspect the differences. Select a table row to highlight its dot. Remove a mistaken capture with **Remove selected point**. Use **New survey** if the sink or robot base has moved; do not combine points measured in different placements.

A sparse set of points checks only those locations. Gap magnitude combines surface mismatch, reference alignment and measurement error. It is not a clearance guarantee or a force measurement. A compressed sponge/contact patch is not a precise point probe. The GUI's STOP is a network/software request; use the lab stop procedure if submission/cancellation remains pending. Closing the window is refused while SDK reads or guiding are outstanding.

## Files and geometry

Each capture/removal saves `data/mesh-surveys/survey-*/survey.properties` atomically, followed by `points.csv`. The folder also contains the mesh and available configuration snapshots. **Open saved survey** inspects a survey without connecting; it does not resume a hardware session. **Save survey copy** saves to a new folder, including after a write failure. **Export CSV** writes a portable comparison table.

The saved survey retains raw root-frame XYZ (mm), ABC and seven joints (radians), timestamp, sequential-read duration, reference identity, tool/TCP details, mesh SHA-256 and setup notes. The CSV includes aligned model XYZ, nearest-surface XYZ, gap and separate reference residuals. Slow reads exceeding 1.5 seconds are rejected rather than labelled fresh. Captures are operator-marked points, not automated first-contact detection; Task 14 is separate.

`src/main/resources/sink-survey/bowl.obj` is a millimetre export of the existing `simulation/adapter/sink.py` bowl: upper convex-hull faces of its 96 wedges, plus the 32-triangle floor. Its header records the source SHA-256. It has 224 triangles, origin at rim centre, +X toward the faucet, 460 mm X span, 600 mm Y span and 125 mm depth. Faucet, underside, drain decoration, wall and pedestal are excluded from bowl-distance calculations. The simulator's example world placement is not used as calibration. This is a fixed snapshot of the existing procedural mesh, not a reconstruction of the physical sink.

## Implementation and checks

Maintained sources are `Task_15_CheckSinkMesh.java`, `sinkcleaning/survey/*.java`, this guide and `sink-survey/bowl.obj` in the robotics-sink-cleaning repository. Matching copies are installed in the requested `iiwa-test` project. No changes are needed to Tasks 10/11, their connector, robot configuration or the supplied SDK. Only JDK/Sunrise classes are needed in the lab project.

Offline tests cover rotated/translated registration (including planar references and 180-degree rotations), rejection of collinear references, scale mismatch remaining visible, triangle interior/edge/vertex distances, known bowl distances, independent surface statistics, reference replacement, saving/reopening, and mesh-hash mismatch rejection. The synthetic interface preview is rendered and visually inspected. These are software checks; no robot connection or hardware motion is performed during implementation.

Checked on 2 December 2026: `uv run --locked scripts/run.py build` passed; `uv run --locked scripts/check_java.py` passed all 49 Java tests (10 survey tests); the lab project compiled against its own SDK and resources. Its headless synthetic preview rendered successfully, including the `EXERCISE_TOO` default. The seven installed Task 15 source/resource/guide files match the maintained copies byte-for-byte.
