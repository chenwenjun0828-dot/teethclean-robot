"""Export eight saved mandibular simulations as offline, unverified joint samples."""
import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

from control.hardware.cycle_export import join_points
from control.hardware.ros_export import export_points
from control.hardware.standalone_plain import POINT_FIELDS, PlainPoints
from control.hardware.trajectory_contract import read_json, write_json
from planning.cycle_config import SIDES
from planning.motion_planning.diagnostic_replay import load_diagnostic


def export_path(root, stage, name):
    _, _, _, plans, _ = load_diagnostic(root, name)
    curve = join_points([export_points(plan) for plan in plans])
    folder = stage/name if name in SIDES else stage/'regions'/name
    folder.mkdir(parents=True)
    path = folder/'trajectory.json'
    payload = dict(joint_names=curve.names, points=[{key: p[key] for key in POINT_FIELDS}
                                                   for p in curve.record['points']])
    write_json(path, payload)
    saved = PlainPoints(read_json(path))
    if (saved.record != payload or saved.q[0].tolist() != plans[0].joints[0].tolist()
            or saved.q[-1].tolist() != plans[-1].joints[-1].tolist()
            or round(saved.duration*1e9) != sum(round(p.duration*1e9) for p in plans)):
        raise ValueError('Joint trajectory round-trip mismatch: '+name)
    print(path.relative_to(stage), len(saved.times), f'{saved.duration:.9f} s', flush=True)


def export_batch(root, output):
    if output.exists():
        raise FileExistsError(f'Use a new output directory: {output}')
    output.parent.mkdir(parents=True, exist_ok=True)
    # Publish only after all eight files have been read back successfully.
    with TemporaryDirectory(dir=output.parent) as tmp:
        stage = Path(tmp)/'offline_unverified'
        for side, regions in SIDES.items():
            export_path(root, stage, side)
            for region in regions:
                export_path(root, stage, region)
        stage.rename(output)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plans', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    export_batch(args.plans, args.out)
    print('Offline simulation samples only; not hardware validated:', args.out)
