"""Plan and validate the six mandibular regions, then build one simulation path."""
import argparse
import json
import os
import gc
import multiprocessing
from concurrent.futures import ProcessPoolExecutor
from time import perf_counter
from pathlib import Path

import numpy as np

from perception.regions.config import REGION_ORDER
from perception.sessions import DEFAULT_SESSION
from planning.config import Config, SweepOptions
from planning.pipeline import run
from planning.session import build_session_simulation


def _concat(plans, reports, output):
    if len(plans) != len(REGION_ORDER):
        raise RuntimeError('A complete six-region path requires every region to pass')
    times, joints, phases, teeth, regions = [], [], [], [], []
    offset = 0.0
    for index, (plan, report) in enumerate(zip(plans, reports)):
        if not report.get('execution_ready'):
            raise RuntimeError(f"Region {report.get('region')} is not execution-ready")
        if index and not np.allclose(plans[index-1].joints[-1], plan.joints[0], atol=1e-8, rtol=0):
            raise RuntimeError(f"Region junction before {report.get('region')} is not the same validated rest pose")
        start = 1 if index else 0
        local = plan.times[start:] + offset
        times.append(local)
        joints.append(plan.joints[start:])
        phases.append(plan.phases)
        teeth.append(plan.teeth)
        regions.append(np.full(len(plan.phases), report['region'], dtype='U32'))
        offset = float(local[-1])
    times = np.concatenate(times)
    joints = np.concatenate(joints)
    phases = np.concatenate(phases)
    teeth = np.concatenate(teeth)
    regions = np.concatenate(regions)
    if np.any(np.diff(times) <= 0):
        raise RuntimeError('Concatenated path has non-increasing time')
    np.savez_compressed(output/'six_region_path.npz', times=times, joints=joints,
                        phases=phases, teeth=teeth, regions=regions)
    return {'status': 'six_region_path_ready', 'regions': list(REGION_ORDER),
            'waypoints': int(len(joints)), 'duration_s': float(times[-1]),
            'trajectory_file': str((output/'six_region_path.npz').name),
            'robot_execution_allowed': False}


def _json_default(value):
    if isinstance(value, Path):
        return str(value)
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, (np.integer, np.floating)):
        return value.item()
    raise TypeError(f'Unsupported JSON value: {type(value).__name__}')


def main(argv=None):
    started = perf_counter()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--workers', type=int, choices=(1, 2), default=1)
    parser.add_argument('--session', type=Path, default=DEFAULT_SESSION)
    parser.add_argument('--probe-budget', type=int, default=18, help='Angles per offset at mandatory probes; 0 disables pre-screening')
    parser.add_argument('--probes-only', action='store_true', help='Evaluate independent poses, never export a trajectory')
    parser.add_argument('--jaw-opening-deg', type=float)
    args = parser.parse_args(argv)
    if args.probe_budget < int(args.probes_only):
        parser.error('Invalid probe budget')
    if args.jaw_opening_deg is not None:
        parser.error('Measured sessions already define both jaw transforms')
    if args.out.exists() and any(args.out.iterdir()):
        raise ValueError('Use a new empty output directory')
    args.out.mkdir(parents=True, exist_ok=True)

    workers = args.workers
    if workers > 1 and Path('/proc/meminfo').exists():
        available = next(int(line.split()[1]) for line in Path('/proc/meminfo').read_text().splitlines()
                         if line.startswith('MemAvailable:'))
        if available < 3*1024**2:
            print('Low available memory; using one worker', flush=True)
            workers = 1
    if workers == 1:
        results = _plan_group(args, REGION_ORDER)
    else:
        limits = dict(OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1')
        original = {key: os.environ.get(key) for key in limits}
        with ProcessPoolExecutor(max_workers=workers, mp_context=multiprocessing.get_context('spawn'),
                                 initializer=_init_worker) as pool:
            try:
                os.environ.update(limits)
                jobs = [pool.submit(_plan_group, args, (region,)) for region in REGION_ORDER]
            finally:
                for key, value in original.items():
                    if value is None:
                        os.environ.pop(key, None)
                    else:
                        os.environ[key] = value
            results = {k: v for job in jobs for k, v in job.result().items()}
    reports = [results[r][1] for r in REGION_ORDER]
    plans = [results[r][0] for r in REGION_ORDER if results[r][0] is not None]
    return _summarize(args, reports, plans, workers, started)


def _init_worker():
    # Owned by this spawned process only; never shared across concurrent jobs.
    multiprocessing.current_process().jaw_cache = {}


def _plan_group(args, regions):
    results = {}
    jaw_cache = getattr(multiprocessing.current_process(), 'jaw_cache', {})
    for region in regions:
        # Collect search closures and native FCL objects before loading the next scene.
        gc.collect()
        started = perf_counter()
        print('Starting', region, flush=True)
        cfg = Config(region=region, planning_mode='local_surface', motion_mode='contact',
                     standoff_mm=0., tilt_deg=15., speed_mm_s=1., transfer_speed_mm_s=150.,
                     pose_spacing_mm=.05, pose_probe_budget=args.probe_budget, probes_only=args.probes_only,
                     adaptive_angle_limit_deg=20., adaptive_angle_step_deg=5.)
        region_out = args.out/region
        try:
            region_data, model, data, base, jaws, region_info = build_session_simulation(
                args.session, 'mandibular', region)
            prepared = region_data.with_world_base(base)
            if not np.allclose(prepared.world_from_scan, jaws['mandibular'], atol=1e-10, rtol=0):
                raise ValueError('Mandibular world transform mismatch')
            plan, report = run(prepared, region_out, cfg, model_data=(model, data),
                                     world_from_scan=jaws['mandibular'],
                                     sweep_options=SweepOptions(fixed_roll_deg=0.),
                                     jaw_opening_deg=args.jaw_opening_deg,
                                     session_info=region_info, jaw_cache=jaw_cache)[1:3]
            del model, data, prepared, region_data
        except (RuntimeError, ValueError, OSError) as error:
            report = {'region': region, 'status': 'failed', 'execution_ready': False,
                      'error': str(error)}
            plan = None
        report['region_wall_s'] = perf_counter()-started
        if os.name == 'posix':
            import resource
            report['worker_maxrss_native'] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        probes = report.get('local_surface_orientation', {}).get('probe_results', [])
        if probes:
            report['probe_counts'] = dict(total=len(probes), feasible=sum(p['feasible'] for p in probes),
                                          zero_offset=sum(p.get('offset_mm') == 0 for p in probes))
            print(region, report['probe_counts'], flush=True)
        print(region, report.get('status'), round(report['region_wall_s'], 2), 's', flush=True)
        if plan is None or not report.get('execution_ready'):
            report['unplanned'] = True
            plan = None
        results[region] = plan, report
        (args.out/(region+'.json')).write_text(json.dumps(dict(region=region, status=report['status'],
            elapsed_s=report['region_wall_s'], probes=report.get('probe_counts'))), encoding='utf-8')
    return results


def _summarize(args, reports, plans, workers, started):
    summary = {'status': 'incomplete', 'regions': list(REGION_ORDER), 'reports': reports,
               'planned_regions': [r['region'] for r in reports if r.get('execution_ready')],
               'unplanned_regions': [r['region'] for r in reports if r.get('unplanned')],
               'skipped_regions': [r['region'] for r in reports if r.get('skipped')],
               'robot_execution_allowed': False}
    if args.probes_only:
        summary['status'] = 'probes_only'
    elif len(plans) == len(REGION_ORDER):
        from planning.motion_planning.execution import load_verified
        try:
            verified = [load_verified(args.out/region)[2] for region in REGION_ORDER]
            summary.update(_concat(verified, reports, args.out))
        except (ValueError, RuntimeError, OSError) as error:
            summary['assembly_error'] = str(error)
    summary.update(workers=workers, batch_wall_s=perf_counter()-started)
    (args.out/'summary.json').write_text(json.dumps(summary, indent=2, default=_json_default), encoding='utf-8')
    print(summary['status'], len(plans), '/', len(REGION_ORDER), args.out/'summary.json',
          f"{summary['batch_wall_s']:.2f} s, workers={workers}")
    if args.probes_only and all(r.get('status') == 'probes_only' for r in reports):
        return 0
    return 0 if summary['status'] == 'six_region_path_ready' else 2


if __name__ == '__main__':
    raise SystemExit(main())
