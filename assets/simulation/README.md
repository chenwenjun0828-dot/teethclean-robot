# Simulation Assets

`scene_ur7e_dental.xml` is the active MuJoCo scene. Its relative includes use
the adjacent robot, teeth, dental-chair, and mouth-opening files. Keep these
relative paths together when copying a simulation asset set.

The reference jaw placement now comes from session `20261130_162655` and hand-eye
label `30`. The jaws retain independent scan poses at the current robot mount.
Their scan origins in world metres are `[1.260393167955, -0.683438294028,
0.917653776165]` (mandibular) and `[1.266902667621, -0.684113867087,
0.944216626357]` (maxillary). Zero jaw-opening means this measured reference;
an explicit opening is synthetic. `global_dental_camera` follows the lower jaw
while preserving its former relative view and FOV. It is a synthetic camera,
not the measured D405 pose. Capture/register the jaws separately because their
scan frames differ. Session loading restores capture joints; the raw scene
retains robot home. Old trajectories require new planning and validation.
See [integration verification](../../docs/integration/2026-11-30-recalibrated-teeth-simulation.md).

The default `robot_mount` position is
`[0.6959828478597841, -0.9912957693238451, 0.77]` metres in world coordinates.
This moves the arm horizontally 150 mm toward the dental model from the former
`[0.815, -0.9, 0.77]` position, preserving mount height and rotation. The position
is defined in the scene XML, so native MuJoCo, `pipeline.run`, and standalone
planning share it unless an entry point explicitly restores or overrides a
saved mount position. Jaw opening and planning sample spacing are independent
settings. Changing the scene requires new planning and validation for execution.

The active scaler is the complete developer-supplied 1124 assembly (2026-11-30),
stored as `robot/assets/end_scaler.stl` and `../source_cad/robot/end_scaler.stl`.
Both files preserve the supplied bytes (SHA256
`69ba7b70332c8119e575f08a41a6e1653957de005b36eebc46e9770797ace7a9`).
It includes the sensor housing, bracket and scaler. One `end_scaler_link` is
attached directly to `wrist_3_link` at `attachment_site`; the separate former
force-sensor body and geometry are no longer instantiated.

CAD coordinates are millimetres. The original maximum-Z face is at
119.499885559 mm, with circular centre `[0.154937802, 0.153591910]` mm.
The body frame equals the flange frame. CAD X is flange +X; CAD Y and Z are
reversed (180 degrees about X), so the assembly extends along flange +Z.

The initial measured-TCP fit uniformly scaled the complete assembly by
`s=0.9698647568888262` about
the flange origin from its initial face-flush, centred installation. It is
then translated within that plane by `[0.0002822439324166922,
-0.0022647089153549533, 0]` m. The maximum-Z face remains at flange Z=0;
the circular mounting centre is now offset by 2.282229 mm. A raw 75 mm
diameter becomes 72.739857 mm. This is an approved simulation geometry fit,
not an independently verified physical assembly or bolt-hole alignment.

The source STL bytes remain unchanged. MJCF applies the same loaded geometry
to rendering and FCL collision checks: mesh scale is
`[0.0009698647568888262, 0.0009698647568888262, 0.0009698647568888262]`,
geom translation is `[0.0001319752183132264, -0.0021157455344361542,
0.11589872745600162]` m, and geom quaternion is `[0, 1, 0, 0]` (wxyz).
No former sensor/tool mounting offsets are added.

For that fit, the TCP is the measured flange position `[-0.00658, -0.00209, 0.22947]` m,
aligned with the fitted mesh tip. Its quaternion remains
`[0.5, 0.5, -0.5, 0.5]`: TCP +X follows the straight shaft (flange +Z),
TCP +Y is flange -X, and TCP +Z is flange -Y. Position calibration alone
does not establish UR TCP orientation. The chosen radial direction and
flange-axis correspondence remain simulation conventions pending physical
verification. The 1 mm working sphere and all collision protections are retained.

The named force/torque sensors remain at the virtual reference
`[0, 0, 0.0275]` m in flange coordinates; this is not a calibrated measurement
plane for the new physical sensor. The approximate camera retains its former
flange pose even though the mesh housing is scaled/translated. These references
are not automatically recalibrated from the fitted mesh. The former two fixed payload inertias are combined into 0.56 kg
using the parallel-axis theorem; these are legacy simulation parameters, not
measured new-assembly inertia. Joint, base and jaw transforms are unchanged.
The geometric fit does not rescale the legacy payload inertia or imply measured
mass/density. Old trajectories require new planning and validation. See the
[initial installation](../../docs/superpowers/specs/2026-11-30-scaler-top-plane-mount-design.md)
and [approved measured-TCP fit](../../docs/superpowers/specs/2026-11-30-scaler-measured-tcp-scale-alignment-design.md).

## Adjust the model for another TCP

The current authoritative parameters are the mesh scale, geom position and
`scaler_tcp` position in `robot/ur7e_with_tool.xml`; the numerical example above
records the initial fit. Input XYZ in **millimetres, in the UR flange frame**
corresponding to model `attachment_site`. Z must be positive. Run from the
project root using the existing environment:

```powershell
# Preview: produces comparison.png and report.json without changing assets.
.\.venv\Scripts\python.exe -m assets.tools.fit_tool_tcp --tcp-mm -6.58 -2.09 229.47 --out outputs/tcp_preview_001
# Apply the validated fit and update the robot XML manifest entry.
.\.venv\Scripts\python.exe -m assets.tools.fit_tool_tcp --tcp-mm -6.58 -2.09 229.47 --apply --out outputs/tcp_apply_001
```

Use a new/empty output directory each time. `--root` selects another project
copy if needed; the default resolves to this repository, independent of the
current working directory. No hardware is contacted.

The utility first verifies the currently installed mesh tip and flange plane,
then uniformly scales about flange Z=0 and translates only within that plane.
It updates the same loaded geometry for visualization and collision checking,
preserves source STL bytes and all frame rotations, and leaves the approximate
camera, virtual force reference and legacy inertia unchanged. Applying the
same target again is a byte-preserving no-op. Failed writes/reloads restore
the files touched by the operation; concurrent edits cause refusal.

The report records requested XYZ, old/new parameters, fit ratio and planar
translation, geometry errors and the unchanged 1 mm contact partition policy.
A point fit is not physical CAD/installation verification, and it does not
calibrate TCP orientation or certify a motion. Replan after changing the model.

Regression entry: `.\.venv\Scripts\python.exe -m unittest tests.test_tool_tcp_fit -q`.
