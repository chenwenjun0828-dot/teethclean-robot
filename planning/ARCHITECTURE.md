# Planning Architecture

`--cycle` opts into the session-specific `cycle_config` and `pipeline.run_cycles` path.
`motion_planning.mandibular_cycle` consumes one PreparedRegion per sweep and preserves
each trace clock. The side manifest binds three stopped sweeps; `cycle_validation`
rebuilds their references before simulation JSON export. Partial checks never assemble.
This contract is distinct from a single-region `load_verified` plan. The compatibility
tool `outer_cycle` delegates to the same implementation.

The package root contains the planning CLI, Config, pipeline and session adapter.
Regional/local orientation construction lives in `pose_search.regional`.
Commands run the implementation modules directly: `visualization.view`,
`visualization.sweep_preview`, `motion_planning.timing` and `motion_planning.execution`.
The one static diagnostic command supports optional `--out`; otherwise it writes
inside the plan directory. Root forwarding modules have been removed.

Geometry export uses `--export-geometry-only`, JSON `export_geometry_only` and
the matching `pipeline.run` keyword. It stops before pose search; the separate
`check_mode=geometry_only` still plans reachability without collision/dynamics.
The old export option/key is no longer accepted. Saved report status names are
unchanged. The pipeline shares local request/export metadata; `plan_sweep` owns
its stage report, and the pipeline adds provenance and changing query counts.
Reusable experiments and browser checks remain in `tools/`; see its README.

New runtime configurations omit the retired two-angle and retreat-distance fields.
Saved configurations validate those values at the loading boundary, preserving
request/report/geometry consistency checks. Retiming historical sources carries
their existing legacy values as provenance, outside the runtime Config.

Regional pose construction exposes only `simple`, `local_surface` and
`continuous`, matching the interactive viewer. The first two retain their
per-angle bounded corrections; continuous retains prescribed local angles.
The extra wrist-preference optimizer and its independent world-rotation
reference have been retired. `Config.from_saved` accepts historical fixed-policy
metadata but rejects additional policies. `motion_planning.contract` rejects
retired references in either request/report or the artifact directory before
scene restoration, retiming or new export. Old adjusted plans must be replanned;
their rotations are never silently reinterpreted as the requested angles.

`infrastructure.joint_motion` computes complete-cycle range and total variation
from polynomial derivative roots, including interiors, without angle wrapping;
monotone trace clocks preserve the geometric cubic's total variation. Source,
replay, retiming and controller quintic export use the same optional limits.

`infrastructure.posture.ArmPosture` owns the shared FK height constraint against
configured gravity. Search nodes/edges and actual timed source/export audits
use the same shoulder/elbow/first-wrist body origins. `arm_posture=any` retains
legacy behavior; explicit `elbow_up` never falls back silently. Configuration
provenance binds the choice, and posture failures remain distinct from contacts.

Planning consumes a validated `perception.regions.PreparedRegion` and produces one continuous,
collision-audited robot trajectory.

```text
PreparedRegion
  -> pose_search (fixed regional pose and connected IK)
  -> motion_planning (approach, trace, retreat, timing, audit)
  -> planning_report.json + trajectory.npz
```

When `--perception-session` is supplied, the session loader keeps the
`controller_base` contract explicit and anchors it to MuJoCo `ur_base` with
the fixed ROS base-frame adapter. It also restores the capture-time robot
joint observation:

```text
T_world_controller_base = T_world_ur_base @ Rz(pi)
T_world_scan = T_world_controller_base @ T_controller_base_scan
```

`T_controller_base_scan` is audited using the explicit optical publication
format introduced with session `20261130_162655`:
`T_controller_base_wrist3 @ T_wrist3_color_optical @
T_color_optical_depth_optical @ T_depth_optical_scan`. Both jaws use the
published `_rigid` scan pose. Perception checks the complete, unmixed layout,
source hashes and SDK extrinsics; it does not apply a second optical conversion.
The publication version `session_published_optical_chain_v1` is saved and checked
on replay. Only `color_optical` is accepted by the session API/CLI.
Degree-only joint records are converted to radians and checked against the FK
report. This publication still lacks independent live-TF/accuracy verification.

The explicit `--session-camera-frame` argument belongs to the session adapter,
not the generic planning Config. Legacy stream-frame packages, `declared`, old
interpretation versions and unversioned replay are rejected with a regeneration
message. Planning uses the same effective scan pose for both jaw bodies and the
selected PreparedRegion, without converting published base points again.

Session records retain both published and effective chains, the interpretation
version and dependency fingerprints. Replay checks both jaw poses, chain matrices,
sources, the controller-base anchor, adapter and capture joints against
reconstruction. Session assets retain `robot_execution_allowed=false`. The optical preview
example is `config/planning_session_optical_preview.json`; it exports geometry only
and makes no reachability or collision claim.

New `geometry.json` source paths are relative to that file with `path_base` set
to `manifest`. The execution loader resolves this base before checking source
hashes. Historical absolute geometry paths retain their previous interpretation.

Curve fitting, tooth assignment, endpoint trimming and source continuity across tooth boundaries are perception
responsibilities. The planner never rebuilds those objects and rejects a missing or changed perception
artifact through its file fingerprints.

`simple` is the default pose policy: a regional fixed angle tuple followed by bounded ±5 degree corrections
when the nominal pose is blocked. `local_surface` uses each position's local tooth normal and projected world
gravity, with the same bounded corrections relative to that local frame. `continuous` prescribes strict local
angles without correction search. All policies use the
same IK graph, full-tool collision checker and trajectory validation.

By default, new regional trajectories use `straight_tcp_home_return_v1`: TCP entry from
`FK(robot.home)` to the first trace pose, then return from the final trace pose
to exactly the original joint state. Positions are world-frame lines in meters;
rotations follow shortest-path Slerp. Fixed endpoint IK and a connected layered
search are implemented in `infrastructure/transfer.py`; `motion_planning/free_motion.py`
fits C2 quintic joint polynomials, stretches their clock to meet rate limits, and
refines only free segments when their timed FK deviates from the reference.
Intermediate free nodes do not stop; phase endpoints stop. There is no offset,
normal retreat or RRT fallback in this regional policy.

Schema 8 request/report records fingerprint `transfer_reference.json`.
Validation, preview, execution loading and retiming check the actual interpolant
against its finite line, monotonic progress, Slerp and fixed joint endpoints.
This is sampled verification at the existing interpolation tolerances, not an
analytic continuous-line certificate. Retiming retains normalized free-polynomial
coefficients and scales each complete free segment uniformly. Legacy plans retain
their saved curves and validation rules; `retreat_mm` remains a legacy field only.
Full mode retains collision/dynamics gates; geometry-only outputs stay non-executable.

An explicit `return_mode=joint_home` selects
`straight_tcp_entry_joint_home_return_v1`. Entry and the cleaning spline remain
unchanged; only the return uses q(u)=q0+(10u^3-15u^4+6u^5)(qh-q0), with radians
and u in [0,1]. `free_motion.prepare_joint_return` uses the existing uniform
retimer and checks full-mode nodes and edges. The final actual-interpolant audit
still applies. The return reference declares `reference_kind=joint_quintic` and
`orientation=joint_fk`; its audit checks the independent joint reference,
monotonicity, limits, stopped derivatives and original rate caps. It does not
claim Cartesian linearity. The entry retains the Cartesian audit. Reference
fingerprints, policy and saved return mode must agree in report/request/load;
legacy straight references remain readable. The export adapter also publishes
its conservative angular-speed bound for the same return audit. No automatic
fallback changes the selected policy.

ROS export stores time in integer nanoseconds. It preserves the exact joint
positions and zero velocity/acceleration at stopped phase endpoints before
rounding their times. The controller audit maps reference waypoint times to
their emitted nanosecond clocks (maximum rounding 0.5 ns), so it checks the
actual stopped waypoint rather than a nearby point on a high-jerk curve.
Interior FK/reference tolerances and rate limits remain unchanged.

All planning CLI commands accept `--params config/<command>.json` through the shared
`pipeline.parameters` loader. It derives validation from each command's argparse schema,
merges defaults < JSON < explicit CLI, and resolves JSON paths relative to the project root.
Required paths may come from JSON; cross-source conflicts are checked after merging.
This changes command configuration only, not the saved `PreparedRegion` or trajectory contracts.

`check_mode=self_collision` is an explicit partial validation mode. The
`SelfCollisionChecker` reuses the sampled joint-edge traversal and unchanged
MuJoCo active collision masks/proxies, accepting only robot/robot contact pairs
as failures. It never claims dental clearance or execution readiness. Validation
and ROS export replay their actual interpolants; no dynamics run is implied.

`motion_planning.start` owns `front_center` planned homes: retained outer-front
arc midpoint plus outward offset in world metres, with the midpoint orientation
and no cleaning standoff added. It shares candidate banks across anchor trials
and uses the existing global IK graph with entry/return boundary predicates.
Failed boundaries are scoped to one anchor. Capture joints remain immutable;
the fingerprinted `start_reference.json` is independently recomputed and restores
`Robot.home` for preview, audit, retiming and export. Default `capture` is unchanged.
The offline MoveIt plain pack may explicitly accept a self-verified source only
after the exported interpolant passes self checks. Protected runtime gates and
full execution loading continue to reject these partial sources.
