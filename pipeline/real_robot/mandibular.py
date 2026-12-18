"""Plan eight simulation-only round trips for the measured 1217 lower jaw."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

from planning.cycle_config import SIDES, cycle_parameters
from planning.infrastructure.io import dump, fingerprint
from planning.motion_planning.mandibular_cycle import model_sources
from planning.motion_planning.mandibular_diagnostic import prepare


def settings(path):
    cfg = json.loads(path.read_text())
    table = json.loads(Path(cfg['region_params']).read_text())
    if set(table) != set().union(*SIDES.values()):
        raise ValueError('Expected six mandibular regions')
    return cfg, {side: cycle_parameters(side, {r:table[r] for r in regions},
                         speed_mm_s=cfg['speed_mm_s'], transfer_speed_mm_s=cfg['transfer_speed_mm_s'])
                 for side, regions in SIDES.items()}


def plan_region(job):
    cfg, params, region, output = job
    folder = output/'regions'/region
    folder.mkdir(parents=True)
    report = dict(region=region, simulation_only=True, hardware_execution_ready=False,
                  robot_execution_allowed=False, status='failed', collision_scope='robot_self_and_mandibular',
                  sources=model_sources(), parameters=params['regions'][region], segments={})
    try:
        session, _, _, _, plans = prepare(Path(cfg['session']).resolve(), cfg['tcp_flange_mm'], params, region)
        report['session'] = session
        for key, plan, audit in plans:
            file = folder/(key+'.diagnostic.npz')
            plan.save(file)
            report['segments'][key] = dict(plan=fingerprint(file), audit=audit, duration_s=plan.duration)
            dump(folder/'report.json', report)
            print(region, key, plan.duration, audit['minimum_clearance_mm'], flush=True)
        report['status'] = 'planned'
    except (ValueError, RuntimeError) as exc:
        report['error'] = str(exc)
        print(region, exc, flush=True)
    dump(folder/'report.json', report)
    return report['status']


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--params', type=Path, default=Path('config/mandibular_1217.json'))
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--workers', type=int, choices=range(1,7), default=3)
    args = parser.parse_args()
    cfg, sides = settings(args.params)
    output = args.out.resolve()
    output.mkdir(parents=True, exist_ok=False)
    dump(output/'inputs.json', dict(config=cfg, source=fingerprint(args.params),
         regions=fingerprint(cfg['region_params']), simulation_only=True, hardware_execution_ready=False))
    jobs = [(cfg, params, region, output) for params in sides.values() for region in params['regions']]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        status = list(pool.map(plan_region, jobs))
    if status != ['planned']*6:
        raise RuntimeError('Incomplete diagnostic plans; see region reports')


if __name__ == '__main__':
    main()
