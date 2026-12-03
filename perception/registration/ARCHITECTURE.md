# Architecture

Registration accepts a camera point cloud and a matching scan mesh. Manual
landmarks or the automatic FPFH/RANSAC/ICP path estimate a scan-to-camera rigid
transform. The workflow combines this with camera pose metadata to produce a
scan-to-world transform in metres, while keeping registration residuals and
input fingerprints in its JSON report.

The independent fixed external-camera calibration branch is retired. The workflow
rejects its old configuration rather than emitting unaudited Base coordinates.
Real camera data reaches planning through published optical sessions; generic
saved-capture registration in camera coordinates and error evaluation remain.

`config.py` resolves the existing camera/registration settings without importing
the renderer or algorithms. `paths.py` turns registered line artifacts into
world-metre `RegisteredPaths`; its point/edge operations come from
`infrastructure.polylines`. `regional.py` adapts the ordered regional sources
to a new simulated capture. Common file IO stays in `infrastructure.io`, so
offline registration and evaluation do not import simulation capture.
