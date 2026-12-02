# Task 12 guiding from the current pose

## Observed hardware evidence

On 2 December 2026 the supplied console showed `isPaused()` reporting true,
then `resumeExecution(OnPath)` throwing `TRANSITION_DOES_NOT_EXIST_ERROR`.
This proves the resume request failed; it does not establish why execution was
paused or that a previous application caused it. The next call in that version
was automatic `acknowledgeError()`, which had no before/after logging.

## Current change

Task 12 contains no approach (`goFront`), automatic resume, error acknowledgement,
or controller-queue clearing. It requests the same course gravity-compensation
loop as Task 11, using the current joint pose as that loop's target.

Startup makes one background readiness check. If execution is paused, other
motion containers are active, or state cannot be read, it submits no guiding
motion and leaves the capture window open. After the trained operator resolves
the controller state using the lab procedure, **START GUIDING** makes a new
check. Unpausing alone does not queue or automatically start a refused request.
A pending check or guiding call cannot spawn a duplicate worker. After a guiding
submission error, no retry is offered within that process because controller work
may remain. Stop/save before restarting; application exit is not proof of a
physical controller stop.

Controller state is read by one background worker, never Swing's event thread.
If a read stalls, the window shows `Reading controller state...`; Stop/save does
not wait for that worker. The existing shared RobotControl panel is unchanged.

The replacement file had reintroduced synchronous optional-force reads. These
again use the bounded `ProbeForceReader`: unavailable or stale force becomes null,
with `extForceReadTime` for successful cached values and `forceStatus` in the saved
file. This is informational force, not an isolated sponge-contact measurement.
Joint/pose readings remain required for point capture. Task 12 now selects the user-requested PROBEBALL template, including the explicitly
authorized initial load estimate; see [TCP calibration](tcp-calibration.md).

## Validation

Lab compilation and 14 offline tests passed, including five guiding-state tests:
paused startup and explicit retry, active-motion/stop refusal, a stuck state
getter without replacement workers, failed submission without retry, and unknown
state without motion. The existing nine telemetry tests also passed.
`uv run --locked scripts/check_java.py` checks the separate shared workspace.
No robot connection or physical guiding was executed for this validation.

The **TCP CALIBRATION (6 POSES)** panel captures flange frames from this same
session, then runs the supplied pivot-fit mathematics offline. It does not
open another robot connection or alter guiding parameters when calculating.
