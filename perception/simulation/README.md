# Simulated capture

`camera.py` owns `capture_rgbd`, depth/ROI selection and `save_capture` for MuJoCo.
It receives an existing model/data pair and returns synchronized RGB, depth and
segmentation arrays. Rendering imports MuJoCo when called; no hardware is opened.

Depth arrays use m, exported camera point clouds use mm, and the camera-to-world
matrix in metadata uses m. Snapshot files, hashes, source-line provenance and
the separate `evaluation/` ground-truth files retain their existing formats.
Registration estimates do not consume these ground-truth matrices.

Read saved snapshots through `perception.infrastructure.io.load_capture`.
Load settings through `perception.registration.config.load_config`.
The overall workflow remains `perception.workflow.perceive_gingival_line`.

Regression command from the project root:

```powershell
.\.venv\Scripts\python.exe -m unittest tests.test_global_rgbd tests.test_modular_pipeline -q
```
