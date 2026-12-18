"""Reconstruct an audited simulation cycle from its original inputs."""
from dataclasses import asdict
import json
from pathlib import Path

import numpy as np

from planning.cycle_config import SIDES, cycle_parameters, region_config
from planning.infrastructure.io import fingerprint, verify_fingerprints
from planning.infrastructure.robot import Robot
from planning.infrastructure.trajectory import Trajectory
from planning.pose_search.outer_profile import profile
from perception.sessions import DEFAULT_SESSION
from planning.session import rebuild_session_simulation
from .mandibular_cycle import validate_segment
from .outer_sweep import validate_cycle


def load_completed(root):
    summary = json.loads((root/'summary.json').read_text())
    sim = json.loads((root/'simulation_summary.json').read_text())
    params = json.loads((root/'cycle_parameters.json').read_text())
    side = params['side']
    regions = list(SIDES[side])
    if (params != cycle_parameters(side, params['regions'], speed_mm_s=params['speed_mm_s'],
                                   transfer_speed_mm_s=params['transfer_speed_mm_s'])
            or summary['cycle'] != params or summary['kind'] != side+'_single_pass'
            or summary['execution_ready'] is not False or summary['simulation_only'] is not True
            or summary['robot_execution_allowed'] is not False
            or sim != dict(summary, status='completed', reports=sim['reports'])
            or [s['region'] for s in summary['segments']] != regions
            or [r['region'] for r in sim['reports']] != regions):
        raise ValueError('Incomplete or inconsistent cycle')
    plans = []
    for item, result in zip(summary['segments'], sim['reports']):
        region = item['region']
        folder = root/region/'0'
        audit = json.loads((folder/'audit.json').read_text())
        execution = json.loads((folder/'execution_report.json').read_text())
        validate_segment(folder, params, region, audit)
        verify_fingerprints([audit['tool'], audit['reference']])
        cfg = region_config(params, region)
        if (item['start'] != 0 or fingerprint(folder/'audit.json')['sha256'] != item['audit_sha256']
                or audit['trajectory'] != fingerprint(folder/'preview.npz')
                or audit['region'] != region or audit['session']['region'] != region
                or Path(audit['session']['session_root']).resolve() != DEFAULT_SESSION.resolve()
                or audit['session']['robot_execution_allowed'] is not False
                or audit['config'] != json.loads(json.dumps(asdict(cfg)))
                or audit['execution_ready'] or not audit['simulation_only'] or not audit['non_contact']
                or not audit['audit']['passed'] or not audit['audit']['collision_checked']
                or not audit['audit']['minimum_clearance_mm'] > 0
                or result != dict(execution, region=region) or result['status'] != 'completed'
                or not result['simulation_only'] or not result['minimum_actual_clearance_mm'] > 0):
            raise ValueError('Invalid cycle evidence: '+region)
        data, model, state, _, jaws, _ = rebuild_session_simulation(audit['session'])
        if plans and any(not np.array_equal(jaws[k], v) for k,v in previous.items()):
            raise ValueError('Cycle jaw transforms changed')
        previous = jaws
        plan = Trajectory.load(folder/'trajectory.npz')
        ss = data.prepared.reference.samples(cfg.pose_spacing_mm*.001)
        angles = params['regions'][region]['pose_angles_deg']
        refs = [profile(region,s,cfg.standoff_mm) for s in ss]
        with np.load(folder/'reference.npz') as ref:
            if (item['trace_nodes'] != len(ss) or len(plan.constant_trace.joints) != len(ss)
                    or not np.array_equal(ref['parameter_m'], ss) or angles != audit['angles_deg']
                    or not np.array_equal(ref['angles_deg'], [angles+d for d,h in refs])
                    or not np.array_equal(ref['standoff_mm'], [h for d,h in refs])
                    or not all(p['duration_s'] == plan.duration for p in (audit, result, item))):
                raise ValueError('Cycle reference changed: '+region)
        plans.append(plan)
    validate_cycle(plans, Robot(model, state), inner=side=='inner')
    if summary['duration_s'] != sum(p.duration for p in plans):
        raise ValueError('Inconsistent cycle duration')
    return plans, summary
