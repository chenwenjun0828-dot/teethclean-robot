# Architecture

`load_prediction` verifies source-file fingerprints and original mesh indexing.
`face_neighbours` identifies shared-edge face adjacency, excluding open rims
and non-manifold edges. `clean_instances` retains the largest accepted
area-connected patch per model class. `perception.regions` uses those labels
for regional tooth assignment and surface support; its curves come from the
matching six-region source dataset rather than per-tooth arc extraction.

All distances are millimetres. Face labels use `0` for background and positive
local class identifiers for teeth. The module does not assign clinical FDI
identifiers. The isolated CLI validates an existing prediction without running
network inference; regional geometry construction owns the subsequent cleanup.
