# Task 11 optional telemetry

## Backup

The original lab project had no Git repository. Its source/configuration baseline
is saved locally in commit `d6efc77`, tag `task11-before-telemetry`, before editing
Task 11. No remote backup/push was made. SDK installations and recordings stay out
of Git. To inspect the exact old Task 11:

```sh
git show task11-before-telemetry:src/main/java/exercises/Task_11_RecordFullData.java
```

## Recording

Run `exercises.Task_11_RecordFullData` as before. Its `goFront()` and course
gravity-compensation calls, selected tool and controller configuration are unchanged.
Reload Gradle in IntelliJ to resolve the added Gson dependency.

Each take has two files in `data/trajectories` with the same unique stem:

- `.json`: measured joint path, compatible with Task 10's existing `q` reader;
  legacy `tcp`, `torque`, `extTorque`, `extForce` fields; availability summary.
- `.telemetry.jsonl`: one record per optional read, flushed immediately, with
  channel, read-start `t`, `read_seconds`, and value or null/error.

Keep both files. Task 10 continues to replay only the joint path.

| Target interval | Readings |
| --- | --- |
| 15 ms, independent joint sampler | Seven measured joint angles, monotonic time, joint read duration |
| At least 15 ms between optional reads of a channel | TCP pose; measured/external joint torques; original external-force sensor; explicit TCP wrench in robot-root coordinates |
| At least 100 ms | Commanded joints/TCP; measured flange/TCP in robot root; E1/status/turn; wrench uncertainty; SDK torque/wrench timestamps |
| At least 1 s | Individual safety/enabling/reference states; mastering; active motion; execution paused/stopped/mode/container count; program override; joint/drive temperatures |
| Once | Robot/controller/tool names; TCP offset from flange; configured tool mass/centre of mass/inertia; configured joint limits; torque-sensor limits |

These are interval targets, not guaranteed rates. Reads are sequential inside
the optional worker and are not synchronized to the joint sampler. Each trajectory
row's legacy optional fields contain the latest successful reading and its
`telemetryTimes` timestamp. Values older than 250 ms, not yet read, or disabled
are `null`. The sidecar preserves every successful optional read, including ones
between joint samples. `t` is local monotonic seconds; SDK nanosecond timestamps
belong to a separate controller clock. Timestamp/uncertainty channels describe
the most recently read corresponding torque/wrench object.

Units: joints/E1 radians; poses XYZ millimetres and ABC degrees; torques Nm;
forces N; temperatures SDK Celsius; mass kg; inertia kg m². Wrench arrays retain
the original order **Tx, Ty, Tz, Fx, Fy, Fz**. `tcpWrenchBase` and its uncertainty
are expressed in robot root with moment about TCP. `extForce` preserves the old
`getSensorForExternalForce().getSensorData()` convention; its frame is not
silently reinterpreted as TCP. `tcp` keeps the original SDK default reference;
`tcpBase`, `commandedTcpBase`, and `flangeBase` explicitly use robot root.
Configured load/offset data is not a measurement of the actual attachment.

## Unavailable readings

Exceptions, absent SDK methods, null/empty values and nonfinite numbers disable
only that optional channel for the take. Its reason is logged once; other
channels and measured joints continue. No unavailable reading is replaced by zero.

One SDK worker handles all optional calls. If a call exceeds 100 ms, the optional
lane is retired for the rest of the take, with no replacement worker or queued
retries. Live optional values are cleared; joint sampling remains on its own
thread. SDK/controller shared locks could still affect joint reads on hardware.
Stop/save waits only 300 ms for the joint sampler and 300 ms for the optional
monitor; it does not wait for a stuck SDK getter to return. Interrupting a getter
does not prove the controller call was cancelled.

Missing required joint readings stop recording and save completed samples with
`recordingError`. Disk errors are reported separately, not called missing sensors.
Joint samples are held in memory until Stop/save as before; the sidecar is streamed.
Existing stop/exit behavior is not a validated physical robot stop.

## Offline validation

The actual lab project compiles with its supplied Sunrise SDK and Java 8 bytecode
using the provisioned Java 17 and shared Gradle 8.14.3 launcher. Six automated
tests passed: independent missing channels, missing SDK methods/null/NaN, a getter
that ignores interruption, stopping with an in-flight getter, stale-value handling
and Task 10's q-reader contract, malformed joints, and distinct disk failure reporting
(some cases share a test).

The shared workspace commands `uv run --locked scripts/check_java.py` and
`uv run --locked scripts/run.py build` also passed; those check the separate shared
project, not this lab entry point. No robot connection or hardware motion was run.
Actual channel availability, timing and concurrent SDK-read behavior remain to be
checked in a supervised lab recording.
