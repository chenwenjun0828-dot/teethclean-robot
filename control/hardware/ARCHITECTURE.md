# Architecture

The protocol carries SI units: radians, metres, seconds, newtons, and
newton-metres. Control policies own limits and fault handling; backends only
translate commands and samples. A hardware deployment must supply a transport
to `URRobotBackend`, making the real connection explicit and testable.

The separate ROS 1 trajectory bridge also lives here: `ros_export` owns offline
conversion and interpolation audits, `trajectory_contract` owns the portable
bundle, `ros_runner` owns the action lifecycle and guards, and `ros1_trajectory`
owns ROS communication. It consumes the saved timed curve without MoveIt
replanning. It does not implement the point-command `HardwareBackend` protocol:
an entire action, controller progress and an independent watchdog have different
lifecycle requirements. `__main__` is the explicit user entry point; normal
simulation pipelines never construct the ROS backend.

`standalone_pack` statically flattens the authoritative contract, runner, ROS
transport and `standalone_runtime` into one readable Python delivery. It packs
original export bytes and deployment configuration into one versioned JSON by
default. The optional plain format emits only joint names and timed joint points;
the paired script holds editable site configuration and fixed TCP/phase/source
reference data. `standalone_plain` reconstructs the same JointTrajectory and
provides the shared runner's optional input adapter, leaving the original bundle
loader and project CLI defaults intact. Source bytes/snapshots are verified at
build time; runtime separately checks the plain JSON, reference binding and
script integrity. Original source hashes remain provenance; explicit new binding
fields prevent an existing bundle approval from silently authorizing migration.
Only the standalone entry injects the developer-approved geometry replay gate;
the project CLI retains full source checks. The shared runner accepts an explicit
source gate and a pre-send input integrity callback, while state/force/watchdog
guards remain shared. Source restrictions waived by standalone replay are logged,
never rewritten as successful validation. The user-requested delivery is under
`control/employment/2026_11_16/`; generated files are rebuilt rather than edited.

Standalone speed selection scales the saved curve in memory before constructing
the ROS backend. The shared runner's optional curve transform returns a curve,
offline blockers and report details; both the goal and monitoring use that curve.
The original source/authorization checks still bind the original bytes. Speedup
requires explicit site joint velocity/acceleration limits, checked with the same
Bernstein bounds used by the exporter, now owned by `trajectory_contract`.
ROS timestamps and monitor references share the rounded nanosecond clock;
wall-clock guards and force thresholds do not scale. Full-policy retiming is
blocked pending a new audit/export. The original project CLI uses no transform.

`standalone_keyboard` owns Linux terminal lifecycle and thread-safe start/stop
events, with no robot communication. The standalone execute entry can inject it
into the shared runner; other callers retain their previous behavior. The runner
maintains pre-start state checks/heartbeats, rechecks authorization and input
integrity after S, and uses the existing cancel/stop/velocity confirmation for
Space or detected input failures. Operator termination is recorded separately
from successful trajectory completion. Keyboard mode never retimes the curve.

The current dated delivery selects the explicitly approved minimal MoveIt backend.
`moveit_runtime` reads only plain joint points, uses the workstation's existing
MoveIt group/model/controller configuration, and sends one ExecuteTrajectory action.
This is the action used by MoveGroupCommander.execute; using its client directly
keeps per-goal result and cancellation status available without blocking keyboard
monitoring. Completion checks final joints
and fresh stopped state; cancellation additionally requires a terminal action and
new stopped samples. No TCP/phase/source data arrays or deployment dictionary are
embedded. The builder includes only the needed shared numerical/message helpers
and keyboard code. This client accepts any compatible plain JSON selected by
path, without a trajectory binding or script/trajectory SHA256 validation.
It parses one byte snapshot and compares input bytes before sending to detect
changes during this run. Reports identify the actual input path and do not claim
source verification for arbitrary selected files. Original protected builders and the
project CLI defaults remain available. The minimal client does not claim the
protected backend's force/TCP/watchdog monitoring or contact validation.

The approved Cartesian-start extension adds `moveit_alignment`: read-only FK and
Cartesian-path service requests, MoveIt retiming, model joint bounds and sampled
quintic FK checks. The runtime owns the alignment/main two-goal lifecycle. S
authorizes both stages; only confirmed arrival and stopped state allow the main
goal. A cancellable planning worker cannot send goals, and late results are
discarded. Both motion stages reuse the existing cancellation/stop confirmation.
Already-at-start execution sends only the main goal. `check` remains read-only
and reports `alignment_required` for a mismatched start. `--no-auto-start` retains
the former refusal behavior. Connection waiting is separate from state freshness.
The builder flattens the helper into the same code-only delivery; no new trajectory
data or project dependency is embedded. Straight motion is for the configured tip
link, default tool0, and does not imply an offset physical TCP also moves straight.
Alignment joint-rate parameterization follows MoveIt's settings and defaults;
the client does not require explicit joint acceleration limits or repeat its own
joint-rate audit for alignment. The report records this delegation. Existing
explicit joint-rate checks for main-trajectory speedup remain independent.

The MoveIt client's optional `--sample-points` uses `MoveItPoints.resampled`
to evaluate q/dq/ddq on its original quintic curve at uniform time samples,
including exact endpoints, before applying speed scaling. The default keeps
every original point. The final sampled curve is shared by transport and speedup
checks; resampling does not inherit the original export's interpolation audit.
Full-policy sources require a new audit/export. The direct JSON visualization
entry `planning.visualization.json_replay` calls the same sampler and compares
the reconstructed sent path with the original using existing FK and playback
helpers. It reads no planning output and shows no unregistered default jaw.

The ROS-free `ur_rtde` standalone backend (`ur_rtde_runtime.py`, built with
`standalone_pack --backend ur_rtde --format plain`) shares `PlainPoints` with
`moveit_runtime.py` and mirrors the same `inspect`/`check`/`execute`,
`--auto-start`/`--no-auto-start`, `--keyboard` (Linux TTY and Windows console
via `msvcrt`) and stop-confirmation lifecycle. `check` connects only to
`RTDEReceiveInterface` and never instantiates `RTDEControlInterface`. `execute`
reorders joints explicitly to `UR_JOINTS`, evaluates the saved quintic spline at
fixed `control_dt_s` (default 0.002 s) via `servoJ`, monitors RTDE connectivity,
robot/safety modes and joint tracking error, and confirms stop via `servoStop`
and `stopScript`. Optional `--auto-start` uses a rest-to-rest joint-space
quintic spline without environment collision checking and records that fact in
the run report. The generated `ur7e_ur_rtde_trajectory_executor.py` is AST-verified
to contain zero ROS or repository imports.
