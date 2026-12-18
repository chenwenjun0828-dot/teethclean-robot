"""Test mandatory outer sweep positions before attempting continuous IK."""
import argparse
from collections import Counter
from itertools import product
from pathlib import Path

import numpy as np

from perception.sessions import DEFAULT_SESSION
from planning.config import Config
from planning.infrastructure.collision import CollisionChecker
from planning.infrastructure.io import dump
from planning.infrastructure.robot import Robot
from planning.infrastructure.scaler_tip import INSTALLED_MESH, ScalerScreen
from planning.infrastructure.target_surface import TargetSurface
from planning.pose_search.constraints import pose_at
from planning.pose_search.outer_profile import OUTER_ANGLES
from planning.session import build_session_simulation


# Mandatory sites found in the 20261130_162655 outer sweep, in reference mm.
REQUESTS = {
    'outer_left': (OUTER_ANGLES['outer_left'], (27.,)),
    'outer_front': (OUTER_ANGLES['outer_front'], (51.75,)),
    'outer_right': (OUTER_ANGLES['outer_right'], (33., 54.)),
}


def probe(screen, cfg, angles, s, step):
    target = screen.target
    path = target.path
    point, normal = path.evaluate(s), path.normal(s)
    counts = Counter()
    grid = np.arange(-20., 20.01, step)
    for delta in product(grid, repeat=3):
        cfg.tilt_deg, cfg.tilt_azimuth_deg, flip = np.add(angles, delta)
        tcp = pose_at(point, None, normal, flip, screen.transform, cfg)
        veto = screen.veto(tcp, 'trace', s)
        if not veto:
            veto = 'requires_full_check' if screen.robot.solutions(tcp) else 'no_ik'
        counts[veto] += 1
    return dict(parameter_mm=s*1000, tooth=target.tooth_at('trace', s),
                candidates=sum(counts.values()), counts=dict(counts))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--region', choices=REQUESTS, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    region = args.region
    angles, sites = REQUESTS[region]
    data, model, state, _, jaws, session = build_session_simulation(DEFAULT_SESSION, region=region)
    checker = CollisionChecker(Robot(model, state), jaws)
    target = TargetSurface(data.prepared)
    screen = ScalerScreen(checker, target)
    cfg = Config(region=region, planning_mode='local_surface', standoff_mm=1.)
    results = []
    for site in sites:
        row = probe(screen, cfg, angles, site*.001, 2.5)
        print(row, flush=True)
        results.append(row)
    dump(args.out/'screen.json', dict(region=region, session=session, angles_deg=angles,
         target_digest=target.digest, tool_digest=INSTALLED_MESH, standoff_mm=cfg.standoff_mm,
         step_deg=2.5, limit_deg=20, sites=results, simulation_only=True, execution_ready=False,
         status='blocked_on_grid' if any(not r['counts'].get('requires_full_check') for r in results)
         else 'requires_full_check'))


if __name__ == '__main__':
    main()
