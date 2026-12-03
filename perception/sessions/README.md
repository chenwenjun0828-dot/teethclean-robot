# Published optical sessions

Public imports come from `perception.sessions`; `loader.py` owns the implementation.

```python
from perception.sessions import DEFAULT_SESSION, load_session_region

loaded = load_session_region(DEFAULT_SESSION, jaw='mandibular', region='outer_front')
prepared = loaded.prepared
```

Run from the project root when using the relative `DEFAULT_SESSION` path.
The loader accepts explicit optical publications such as `20261130_162655` and
verifies capture joints, SDK optical extrinsics, calibration/registration chains,
published region coordinates and source fingerprints. All chain translations and
Base positions use m. Local `PreparedRegion` curves remain in scan coordinates;
the published Base points must not be transformed to Base a second time.

Use `SessionRegion.with_world_base` to attach the checked controller-Base result
to a simulation world. A session loads saved assets without connecting to a
camera or robot. Source or geometry changes fail explicitly; retired frame
policies and unversioned replay stay rejected. Live TF and execution readiness
are not certified by loading a package.

```powershell
.\.venv\Scripts\python.exe -m unittest tests.test_perception_session -q
```
