# Perception infrastructure

Shared abilities used by multiple perception stages:

| File | Interface and units |
| --- | --- |
| `transforms.py` | Validate finite rigid 4x4 matrices with explicit tolerances; translation units belong to the caller |
| `camera_geometry.py` | Camera intrinsics, depth projection and coordinate conversion; depth is m, public camera points are mm, world positions are m |
| `polylines.py` | Read CSV XYZ and OBJ edges, order chains, measure length and nearest-segment distances in the supplied coordinate units |
| `io.py` | Streaming byte hashes, source fingerprints, NumPy/Path-aware JSON, capture integrity checks and point-cloud IO |

These modules do not depend on perception business stages, planning or control.
Camera mathematics, polylines and transform validation do not import MuJoCo or
a hardware SDK. Hash/JSON imports also stay free of Open3D and Pillow; these are
loaded only for point-cloud or capture-image IO. `regions.io` retains its public
`dump` and `fingerprint` names by importing this shared implementation.

`polylines.read_xyz()` requires two finite points by default; registration's
`load_line_csv()` uses the same reader with a one-point minimum. Units and the
minimum-point contracts stay explicit at the call site.

Run geometry and capture regressions from the project root:

```powershell
.\.venv\Scripts\python.exe -m unittest tests.test_perception_frames tests.test_global_rgbd -q
```
