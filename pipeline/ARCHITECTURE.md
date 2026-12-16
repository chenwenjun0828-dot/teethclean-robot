# Architecture

`pipeline.real_robot` starts at a published optical session and never invokes
simulation capture or a live transport. Its `sources` module checks session and
plan identity. The workflow runs planning and ROS export independently for each
of four standoffs. Delivery validates one shared script against all four plain
point files before publishing the directory. The explicit self-collision test
always has a separate, unverified destination. See [usage](real_robot/README.md).

The pipeline owns orchestration and stage lifecycle only. Perception produces a
registered gingival topology, planning converts that topology into a validated
joint trajectory, and control executes the trajectory with collision and
tracking guards. `pipeline.run` calls the perception entry directly, then uses
`pipeline.tracking` to connect the prepared region to planning and control.

The persistent output contract is `pipeline_report.json` plus stage-owned
artifacts. `--no-output` uses the same stage calls with a temporary workspace;
`--dry-run` stops after validating the jaw, scan, model, and registration
configuration, mandatory regional dataset and matching prediction provenance.

`pipeline.parameters` loads an explicit `--params` JSON using the CLI argument
schema. File values override program defaults; explicit CLI options override
file values. Types, choices, unknown keys and cross-source mutual exclusions
are checked before `run_pipeline`. Relative JSON paths use the project root.
The existing `--config` camera/registration selector and CLI remain unchanged.
Python options after the stable prefixes of `run_pipeline` (jaw, scan, config,
output) and `run_tracking` (registration directory, jaw) are keyword-only.
Retired path-index, collision-mode and GIF parameters are removed; tracking also
omits the unused prediction-directory parameter. Regional selection uses region,
mesh collision policy is fixed, and check_mode still controls validation scope.
Existing report fields, including the fixed mesh policy metadata, are retained.
The unused PipelineReport class and empty stage/tool packages are retired;
OutputPolicy still validates mutually exclusive output modes. Scene setup and
mouth/jaw updates retain their existing shared implementations.

OutputPolicy now lives in pipeline.parameters alongside shared CLI parameter
loading; the former pipeline.contracts module is removed. Pipeline reuses the
shared --params registration. Local report metadata is assembled once for dry
runs and persistent reports, keeping their distinct fields and save stages.
Tracking shares failure-detail extraction while retaining separate geometry-only
and executable-result gates and their original error messages.

`run_pipeline` and `run_tracking` default to regional fixed orientation with
bounded five-degree corrections (`planning_mode=simple`). Perception creates
continuous region contracts before tracking. Tracking passes the selected
`PreparedRegion` to `planning.pipeline.run`; geometry construction belongs to
perception, while pose search, IK, timing and auditing belong to planning.
The explicit `continuous` mode retains local gravity/normal orientations.
After planning, tracking requires an executable result and
rechecks the saved continuous reference and one-sweep contract before starting
control. Planning or contract failure stops execution. Temporary runs use the
same fixed-angle configuration; dry runs and persistent reports identify the
continuous workflow.

`tilt_deg` and `tilt_azimuth_deg` pass through the same pipeline/tracking calls
into the planner's `Config`, including temporary runs. Dry-run and persistent
reports include both values. Pipeline validates them before starting perception;
planning owns the local orientation convention and independent replay checks.
