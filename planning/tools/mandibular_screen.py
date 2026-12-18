"""Freeze and screen six mandibular regions; no trajectories or execution."""
import argparse
from pathlib import Path

from perception.regions.config import REGION_ORDER
from perception.sessions import DEFAULT_SESSION, load_session_region
from planning.config import Config
from planning.infrastructure.collision import CollisionChecker
from planning.infrastructure.io import ROOT, dump, fingerprint
from planning.infrastructure.robot import Robot
from planning.infrastructure.target_surface import TargetSurface, TargetScreen
from planning.pose_search.target_screen import candidates, screen, tip_frame
from planning.session import build_session_simulation


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    out = parser.parse_args().out
    out.mkdir(parents=True, exist_ok=False)
    _, model, data, _, transforms, _ = build_session_simulation(DEFAULT_SESSION)
    world = transforms['mandibular']
    settings = dict(planning_mode='continuous', standoff_mm=0., speed_mm_s=1.,
                    transfer_speed_mm_s=150., check_mode='full', pose_spacing_mm=.05)
    checker = CollisionChecker(Robot(model, data), transforms, contact_policy=Config(**settings).tool_contact_policy())
    tip = tip_frame(checker)
    targets, requests = {}, []
    for region in REGION_ORDER:
        prepared = load_session_region(DEFAULT_SESSION, region=region).prepared
        targets[region] = TargetSurface(prepared)
        for index, candidate in enumerate(candidates(prepared.reference, world, tip)):
            requests.append(dict(candidate, region=region, index=index, target_hash=targets[region].digest))
    dump(out/'candidates.json', dict(session=str(DEFAULT_SESSION), tip_frame_tcp=tip, settings=settings,
         tool=fingerprint(ROOT/'assets/simulation/robot/assets/end_scaler.stl'), requests=requests))
    results = []
    for region, target in targets.items():
        probe = TargetScreen(checker, target)
        for request in requests:
            if region != request['region']:
                continue
            folder = out/region/str(request['index'])
            folder.mkdir(parents=True)
            alpha, beta, gamma = request['pose_angles_deg']
            cfg = Config(region=region, tilt_deg=alpha, tilt_azimuth_deg=beta, **settings)
            result = screen(probe, world, tip, cfg, gamma)
            record = dict(request, **result, execution_ready=False, full_validation=False)
            dump(folder/'screen.json', record)
            results.append(record)
            print(region, request['index'], result['status'], flush=True)
    dump(out/'summary.json', dict(stage='necessary_conditions_only', results=results))


if __name__ == '__main__':
    main()
