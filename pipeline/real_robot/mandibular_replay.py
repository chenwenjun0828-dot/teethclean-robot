"""Offline TCP diagnostics and MuJoCo replay; never publish controller points."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from datetime import datetime
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

from control.position import execute
from planning.cycle_config import SIDES
from planning.infrastructure.io import dump, fingerprint
from planning.motion_planning.diagnostic_replay import load_diagnostic


def simulate(job):
    root, dest, name, headless = job
    regions = list(SIDES[name]) if name in SIDES else [name]
    out = dest/name
    out.mkdir(parents=True)
    summary = dict(name=name, simulation_only=True, hardware_execution_ready=False,
                   collision_scope='robot_self_and_mandibular', status='failed', runs=[])
    try:
        model, state, checker, plans, handoffs = load_diagnostic(root, name)
        summary['handoffs'] = handoffs
        elapsed = 0.
        segments = []
        for region, plan in zip(regions, plans):
            folder = out/region
            folder.mkdir()
            run = execute(model, state, plan, checker, folder, headless=headless)
            if run['status'] != 'completed' or not run['minimum_actual_clearance_mm'] > 0:
                raise RuntimeError('Failed simulation: '+region)
            summary['runs'].append(dict(region=region, **run))
            print(name, region, run['minimum_actual_clearance_mm'], flush=True)
            trace = plan.constant_trace
            for phase, a, b in [('entry', 0, trace.start), ('trace', trace.start, trace.end),
                                ('exit', trace.end, len(plan.phases))]:
                t = np.unique(np.r_[plan.times[a:b+1], np.arange(plan.times[a], plan.times[b], .02)])
                poses = np.stack([checker.robot.fk(plan.sample(x)['q']) for x in t])
                segments.append(dict(region=region, phase=phase, time_s=t+elapsed,
                                     xyz_mm=poses[:,:3,3]*1000,
                                     quat_xyzw=Rotation.from_matrix(poses[:,:3,:3]).as_quat()))
            elapsed += plan.duration
        path = out/(name+'.simulation_only.json')
        dump(path, dict(summary, status='completed', frame='planning_world', duration_s=elapsed,
                        inputs=fingerprint(root/'inputs.json'), segments=segments))
        summary.update(status='completed', preview=fingerprint(path), duration_s=elapsed)
    except (ValueError, RuntimeError, KeyError, OSError) as exc:
        summary['error'] = str(exc)
        print(name, exc, flush=True)
    dump(out/'report.json', summary)
    return summary


def replay(root, dest, workers, only=None):
    names = [only] if only else [*SIDES, *(r for side in SIDES.values() for r in side)]
    dest.mkdir(parents=True, exist_ok=False)
    if only:
        rows = [simulate((root, dest, only, False))]
    else:
        with ProcessPoolExecutor(max_workers=workers) as pool:
            rows = list(pool.map(simulate, [(root, dest, n, True) for n in names]))
    dump(dest/'summary.json', dict(simulation_only=True, hardware_execution_ready=False, paths=rows))
    if any(r['status'] != 'completed' for r in rows):
        raise RuntimeError('Incomplete simulation; see summary.json')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plans', type=Path, required=True)
    parser.add_argument('--out', type=Path, help='New output directory; optional with --view')
    parser.add_argument('--view', choices=[*SIDES, *(r for side in SIDES.values() for r in side)])
    parser.add_argument('--workers', type=int, choices=range(1,9), default=3)
    args = parser.parse_args()
    if args.out is None:
        if not args.view:
            parser.error('--out is required for batch replay')
        args.out = args.plans/'views'/f'{args.view}_{datetime.now():%Y%m%d_%H%M%S_%f}'
    print('Replay output:', args.out, flush=True)
    replay(args.plans, args.out, args.workers, args.view)
