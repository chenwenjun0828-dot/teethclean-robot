# Perception

Perception converts a scene point cloud or colored oral scan into a registered
scene, ordered gingival topology, and optional tooth-instance labels.

| Module | Responsibility |
| --- | --- |
| `infrastructure/` | Shared transforms, camera geometry, polylines and artifact IO |
| `acquisition/` | RealSense D405 live preview, frame freeze, ROI cropping, offline recrop and SDK extrinsics |
| `simulation/` | MuJoCo RGB-D snapshots and capture provenance |
| `registration/` | Configuration, scan/camera registration (automatic, manual real-cloud 3-scale ICP, dual-jaw overlay), registered paths and evaluation |
| `coordinate_conversion/` | UR7e nominal FK, eye-on-hand `color_optical` transform chain, bounded SVD rigidization and optical session assembly |
| `gingival_extraction/` | Colored-scan gingival margin extraction |
| `tooth_segmentation/` | Prediction verification and instance cleanup |
| `regions/` | Ordered source datasets, region names and continuous regional geometry |
| `sessions/` | Published optical package loading, capture joints and chain audits |

The root keeps `workflow.py` as the cross-module entry point. Module-specific
implementation lives under the directories above.

The main workflow is `perception.workflow.perceive_gingival_line`. Its output
is a `PerceptionResult` containing the scan-to-world transform, registration
directory, topology path, capture metadata, and prepared continuous regions.
`regions` owns tooth assignment, surface planes, curve fitting, endpoint trims
and source continuity. Planning receives `PreparedRegion` and never rebuilds these
curves. Distances in mesh and topology
files are millimetres; transforms used by planning are metres.

The [project guide](../README.md#3-单独运行-perception) contains independently runnable
extraction, simulated acquisition, registration and region-export commands.

![Simulated RGB, depth and dental point cloud](../docs/images/simulation_capture.png)

![Registration overlay from the same simulation](../docs/images/registration.png)

Real D405 eye-on-hand acquisition, manual 3-scale ICP registration, UR7e nominal FK and
automatic `color_optical` session assembly are provided by `perception.acquisition`,
`perception.registration.manual_real` and `perception.coordinate_conversion` (orchestrated
by `pipeline.real_robot`). `perception.sessions` loads published optical packages without
connecting to hardware. Fixed external-camera calibration (`eye-to-hand` / `T_base_camera_m`)
remains retired and rejected. Calibration assets under `assets/calibration/` and published
sessions under `assets/perception/sessions/` remain required.

Generic point-cloud registration and `registration/evaluation.py` remain available.
Saved captures can still be checked and registered in camera coordinates; the
retired fixed-camera Base configuration is explicitly rejected. The simulation
workflow still captures MuJoCo RGB-D frames.

The old root imports have been removed. Import camera capture from
`perception.simulation.camera`, registered gingival paths from
`perception.registration.paths`, regional datasets from `perception.regions.sources`,
and published packages from `perception.sessions`. Function names, CLI arguments,
units and JSON/NPZ formats are unchanged. Basic geometry and region names can be
imported without loading the simulator or full region construction.

Saved regional manifests are loaded through `PreparedRegion.load_from_manifest()`;
tracking uses the same loader when restoring from disk, so manifest-relative paths
resolve independently of the working directory and retain artifact/source checks.
`RegisteredPaths` no longer carries the unused `sampling_spacing_m` field; curve
and planning sampling still use their existing, separate parameters.

Region preparation shares validation and construction between single/batch APIs.
Batch output uses one shared jaw mesh; standalone saves keep their own mesh.
Formal geometry files are separate from optional tooth-mesh diagnostics, requested
with `perception.regions --diagnostics` or the corresponding Python argument.
Existing standalone/shared manifests remain readable; see [region exports](regions/README.md).

Useful isolated commands include `python -m perception.registration --help` and
`python -m perception.tooth_segmentation --help`. The gingival extractor is
also directly callable as `extract_gingival_line(scan, output_dir, jaw)`.

Export the merged mandibular six-region snapshot independently:

```powershell
.\.venv\Scripts\python.exe -m perception.regions --out outputs/perception/my_regions
.\.venv\Scripts\python.exe -m planning --perception-result outputs/perception/my_regions/outer_front --out outputs/planning/my_front
```

The second command uses the chosen planning angles and still requires all motion
checks to pass. Six-region input is mandatory and must match the jaw and scan hash;
there is no extracted-topology fallback. Only complete regional endpoints are trimmed,
with no per-tooth trimming or synthetic bridges. `--world-from-scan` attaches a
registered transform in metres. See [current cleanup notes](../docs/integration/2026-11-11-six-region-cleanup.md).
