# Pose Search

`pose_search` consumes a continuous path emitted by `perception.regions` and selects one connected IK branch.
It does not fit, split, trim or connect gingival curves.

`regional.py` owns the shared regional-fixed/local-surface orientation policies;
`constraints.py` owns pose construction and `continuous.py` owns connected IK search.

Pose construction uses the outward normal and gravity: `tool_rotation(normal, tilt_deg=15.,
roll_deg=0., tilt_azimuth_deg=0., *, gravity=...)` and
`pose_at(point, normal, roll, world, cfg)`. Remove the old tangent argument from Python
calls; the rotation and standoff conventions are unchanged.

The supported pose tuple is:

```text
[fixed_z_angle, fixed_y_azimuth, tool_x_flip]
```

The `simple` planner first tries a constant regional orientation. If the full path is not collision-free or
reachable, it searches bounded corrections of ±5 degrees for each angle and then uses smooth local corrections.
Every selected pose still passes joint-step, orientation-step, full-tool collision and trajectory audits.

`local_surface` applies the same bounded search relative to the local tooth surface frame at each position.
Corrections never accumulate along the path. `continuous` keeps strict local surface angles without correction
search. All three modes use the same IK graph and motion-planning validation.
