# Continuous Gingival Regions

This package emits `PreparedRegion` from the ordered six-region source in
`assets/regional_paths/<jaw>/`. It owns the regional B-spline, tooth assignment,
area-weighted surface normals and whole-region endpoint trimming. Planning
consumes that reference without changing its geometry.

`names.py` defines the sole six-region name/order tuple. `sources.py` validates
and reads the existing source dataset. The public package API is loaded on
demand; source/name imports do not initialize geometry construction.

```powershell
.\.venv\Scripts\python.exe -m perception.regions --out outputs/perception/my_regions
```

The default export contains all six independent regions in source order:
`outer_left`, `outer_front`, `outer_right`, `inner_right`, `inner_front`,
`inner_left`. Repeat `--region` to select individual regions.
Explicit region selections must be nonempty and contain no duplicates. Both
preparation APIs validate inputs through the same path and refuse nonempty output
directories before preprocessing. Single-region preparation still uses `cfg.region`;
batch preparation with no selection still uses all six regions.
`--world-from-scan` attaches the current registered transform in metres.
`--trim-mm` defaults to 1 mm at each end of the entire regional curve.

Tooth boundaries partition orientation support along the same curve; they do
not cut the path or add connectors. Coverage reports separate the complete
regional length, retained length and endpoint loss. Synthetic bridge length is
always zero. Different regions are not connected automatically.

The dataset jaw and scan hash, prediction files and prediction hash must match.
Both mandibular and maxillary datasets are present. Missing or mismatched data fails
explicitly; extracted-topology fallback and three-region aliases were removed.

`PreparedRegion.save()` writes source/artifact hashes and the registered transform.
`PreparedRegion.load()` rejects changed sources, changed artifacts and retired
region references. Source and diagnostic PLY meshes use millimetres;
`region_mesh.npz` vertices, continuous positions and registered world transforms
use metres. Shared surface fitting lives in `surface.py`.

Batch exports write one `shared/region_mesh.npz`. Each region manifest references
it through the existing `artifact_paths` field and includes its hash. Regions keep
their own geometry, tooth planes, labels, lookup and continuous-line artifacts.
`prepare_region(..., output=...)` and `PreparedRegion.save()` retain a standalone
`region_mesh.npz` beside that region's manifest. Both layouts remain loadable.

Formal export no longer writes per-tooth inspection PLYs and source-face lists
by default. Request these explicitly:

```powershell
.\.venv\Scripts\python.exe -m perception.regions --out outputs/perception/inspection --diagnostics
```

Batch diagnostics appear once under `shared/teeth/`. Python callers can use
`diagnostics=True` in preparation/save APIs, or call
`geometry.export_tooth_meshes(output)` directly. Planning's existing geometry
save call writes formal inputs without regenerating these diagnostic meshes.

One `prepare_regions()` call reads and cleans the scan/prediction once, sharing
read-only face geometry and spatial queries across the selected regions.
`prepare_region()` uses the same implementation for an independent single region.
There is no cache across calls; source fingerprints are checked during preparation
and before publishing the batch manifest. Curve fitting and surface support remain
independent per region. The current maxillary `inner_left` default preparation
fails the tooth 3 retained-coverage check; the published 1130 session is a separate
validated input and this optimization does not lower that threshold.
All selected regions are constructed and checked before batch export. Sources
are checked again after writing regions and before publishing the batch manifest.
Repeated B-spline definitions share an instance within each `SweepPath`; interval
metadata, saved records and sampling/derivative behavior are unchanged.

New region manifests and `geometry.json` use `path_base: "manifest"` with paths
relative to the containing JSON. Move inputs and exports together while preserving
their relative layout; inputs on another Windows volume require relocation before
export. Loading resolves these paths independently of the working directory.
Historical absolute-path outputs remain readable. Runtime reports keep resolved
paths and saving does not modify their contents.

Regression command (run from the repository root):
`.\.venv\Scripts\python.exe -m unittest tests.test_perception_consolidation tests.test_perception_regions -q`
Additional shared IO/export/curve checks:
`.\.venv\Scripts\python.exe -m unittest tests.test_perception_simplification -q`.
