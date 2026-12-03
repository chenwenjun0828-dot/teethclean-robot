# Tooth Segmentation

This package validates saved CrossTooth face predictions and retains the
largest accepted area-connected patch for each predicted tooth instance.
It does not train or run a segmentation network.

Input: a source mesh and a prediction directory containing `summary.json`,
`segmentation.ply`, and `prediction.npz`. Output: validated labels,
probabilities, cleaned face labels, and instance-cleanup records for regional
tooth assignment and surface support. Regional curves are constructed from the
matching six-region source dataset by `perception.regions`.

Run an isolated validation with:

```text
python -m perception.tooth_segmentation --prediction-dir <directory> --scan <mesh.ply>
```

The command only validates the prediction and prints a compact JSON result.
