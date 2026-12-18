"""Offline only: test both parsers and quintic bounds without publishing points."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .cycle_export import join_points
from .cycle_rates import refine_rates
from .ros_export import export_points
from .trajectory_contract import JointTrajectory, SCHEMA, UNITS, UR_JOINTS, write_json


def inspect_rates(job):
    from planning.config import Config
    from planning.motion_planning.diagnostic_replay import load_diagnostic
    root, name = job
    result = dict(name=name, simulation_only=True, hardware_execution_ready=False, motion_sent=False,
                  scope='parser and joint bounds only', passed=False)
    try:
        _, _, checker, plans, _ = load_diagnostic(root, name)
        robot = checker.robot
        plain = join_points([export_points(plan) for plan in plans])
        if plain.names != UR_JOINTS or ['ur_'+n for n in plain.names] != list(robot.joint_names):
            raise ValueError('Unexpected joint order')
        points = plain.record['points']
        for point, q in zip(points, plain.q):
            tcp = robot.fk(q)
            point['tcp_pose'] = np.r_[tcp[:3,3], Rotation.from_matrix(tcp[:3,:3]).as_quat()].tolist()
        phases = []
        start_ns = 0
        for plan in plans:
            trace = plan.constant_trace
            for phase, index in [('transfer',trace.start), ('trace',trace.end), ('retreat',-1)]:
                end = (start_ns+round(plan.times[index]*1e9))/1e9
                phases.append(dict(name=phase, start_s=phases[-1]['end_s'] if phases else 0., end_s=end))
            start_ns += round(plan.duration*1e9)
        curve = JointTrajectory(dict(plain.record, schema=SCHEMA, units=UNITS, phases=phases))
        cfg = Config()
        limits = dict(velocity=[cfg.joint_speed_rad_s]*6, acceleration=[cfg.joint_accel_rad_s2]*6)
        refined, audit = refine_rates(curve, limits, robot, np.arange(6))
        result.update(audit, samples=len(refined.times), duration_s=refined.duration)
    except (ValueError, RuntimeError) as exc:
        result['error'] = str(exc)
    print(name, result.get('error',result['passed']), flush=True)
    return result


if __name__ == '__main__':
    from planning.cycle_config import SIDES
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plans', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    names = [*SIDES, *(r for regions in SIDES.values() for r in regions)]
    with ProcessPoolExecutor(max_workers=3) as pool:
        rows = list(pool.map(inspect_rates, [(args.plans, name) for name in names]))
    write_json(args.out/'rate_report.json', rows)
    if not all(row['passed'] for row in rows):
        raise SystemExit(1)
