# Architecture

`registration` aligns the camera capture with the scan and records the method,
landmarks, transform, and input fingerprints. `gingival_extraction` converts
the colored scan into an ordered point-and-edge topology and exports a
visualisable OBJ/CSV result. `tooth_segmentation` validates CrossTooth output,
cleans disconnected instances, and supplies tooth labels for regional
assignment and surface support. It does not construct the regional curves.

`regions` owns all gingival geometry construction: assignment, surface planes,
curve fitting, regional endpoint trims and source continuity. It emits separate `PreparedRegion`
objects and `perception_region.json` manifests, with registered transforms,
source fingerprints and continuous positions/normals. It has no dependency on
planning or control. The merged six-region snapshot retains its old-camera
inverse transform only to recover scan-local points. Current registration is
applied independently. Different regions are never connected here.

`regions.preprocessing` creates a single scan/prediction snapshot per preparation
call. Read-only mesh and face arrays, instance labels, spatial queries and the arch
fit are reused within a batch; each region computes its own curve and support.
Source checks remain active and there is no persistent cache. New region/geometry
JSON paths are relative to their containing manifest, using an explicit
`path_base`; runtime reports retain resolved paths.

Single and batch preparation share input normalization, validation and geometry
construction. Batch publication follows successful construction, writes one
shared jaw mesh, checks sources again, and then publishes the manifest. Standalone
region saves keep a local mesh. Formal geometry export and optional tooth-mesh
diagnostics are separate; planning uses the same formal geometry writer.
Each `SweepPath` reuses identical B-spline instances without changing saved records.

`infrastructure.transforms.validate_transform` is the sole rigid-matrix validator.
`infrastructure.camera_geometry` binds camera tolerances and `regions.io` exposes
the regional defaults. `regions.names.REGION_ORDER` is the only name/order definition.
The regions package exports its existing contract API on demand, so importing
names or source data does not initialize regional construction.

`sessions.loader` accepts the explicit optical publication format introduced with
`20261130_162655`. It audits wrist3/color-optical/depth-optical/scan factors,
SDK extrinsics, the published rigid matrix and source fingerprints. Legacy
stream-frame packages, `declared` and unversioned replay are retired. The
published optical version and live-TF-unverified status are retained.

Real-camera acquisition and calibration code is maintained externally.
The independent D405 CLI, SDK adapter and fixed external-camera calibration
branch have been removed. `assets/calibration/` and the published session data
remain unchanged. Generic capture loading, point-cloud registration and error
evaluation remain available; the registration workflow rejects retired fixed
camera Base configuration and does not produce Base coordinates from it.

`simulation.camera` owns MuJoCo capture and snapshot persistence. Generic
capture loading, hashes and JSON/point-cloud IO belong to `infrastructure.io`;
registration and evaluation do not import the renderer for these operations.
`registration.config` handles the existing camera/registration settings.
The capture registration service directly accepts its public Python parameters;
CLI argument containers are not part of the business flow.

`infrastructure.polylines` reads CSV/OBJ points and edges and supplies ordering,
length and nearest-segment distance operations. `registration.paths` composes
registration and camera metadata into `RegisteredPaths` in world metres.
`regions.sources` recovers the ordered regional scan-local sources, while
`registration.regional` adapts those sources to a new simulated capture.
Only `workflow.py` remains at the root as the stage orchestration entry point.
Byte hashing, source fingerprints and JSON writing have one implementation in
`infrastructure.io`; existing region/plan import names refer to that implementation.

The workflow passes only explicit files and dataclasses between stages. Every
stage writes a human-readable JSON report plus its visual result when an output
directory is supplied. The pipeline's temporary output policy can remove these
files after a complete simulation run.
