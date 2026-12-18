"""Rebuild simulation-only lower-jaw plans and validate stopped handoffs."""
from pathlib import Path
import json
import numpy as np

from planning.cycle_config import SIDES
from planning.config import Config
from planning.infrastructure.collision import MandibularDiagnosticChecker
from planning.infrastructure.io import fingerprint, verify_fingerprints
from planning.infrastructure.robot import Robot
from planning.infrastructure.trajectory import Trajectory
from planning.session import rebuild_session_simulation
from .mandibular_cycle import model_sources
from .outer_sweep import transition_metrics


def check_chain(plans, robot):
    if not plans or not np.array_equal(plans[0].joints[0], robot.home) or not np.array_equal(
            plans[-1].joints[-1], robot.home):
        raise ValueError('Missing capture endpoints')
    handoffs = []
    for i, plan in enumerate(plans):
        trace = plan.constant_trace
        if (trace is None or plan.joint_names != robot.joint_names or trace.start < 1
                or trace.end >= len(plan.phases) or not np.all(plan.phases[:trace.start] == 'transfer')
                or not np.all(plan.phases[trace.end:] == 'retreat')):
            raise ValueError('Incomplete diagnostic sweep')
        for t in (0., plan.duration):
            sample = plan.sample(t)
            if not np.allclose([sample['dq'], sample['ddq']], 0., atol=1e-8):
                raise ValueError('Moving endpoint')
        if i:
            prev = plans[i-1]
            if not np.array_equal(prev.joints[-1], plan.joints[0]):
                raise ValueError('Discontinuous handoff')
            handoffs.append(transition_metrics(np.vstack([prev.joints[prev.constant_trace.end:],
                                                           plan.joints[1:trace.start+1]])))
    return handoffs


def load_diagnostic(root, name):
    inputs = json.loads((root/'inputs.json').read_text())
    verify_fingerprints(inputs)
    cfg = inputs['config']
    table = json.loads(Path(cfg['region_params']).read_text())
    regions = list(SIDES[name]) if name in SIDES else [name]
    plans = []
    for region in regions:
        folder = root/'regions'/region
        report = json.loads((folder/'report.json').read_text())
        session = report['session']
        key = 'cycle' if name in SIDES else 'independent'
        segment = report['segments'][key]
        path = folder/(key+'.diagnostic.npz')
        if (report['status'] != 'planned' or report['hardware_execution_ready'] is not False
                or report['simulation_only'] is not True or report['sources'] != model_sources()
                or session['region'] != region or session['tcp_flange_mm'] != cfg['tcp_flange_mm']
                or Path(session['session_root']) != Path(cfg['session']).resolve()
                or report['parameters'] != table[region] or segment['plan'] != fingerprint(path)
                or segment['audit']['passed'] is not True or not segment['audit']['minimum_clearance_mm'] > 0):
            raise ValueError('Invalid diagnostic source: '+region)
        data, model, state, _, jaws, rebuilt = rebuild_session_simulation(session)
        if (rebuilt['tcp_fit'] != session['tcp_fit'] or rebuilt['tcp_quat_wxyz'] != session['tcp_quat_wxyz']
                or session['opposing_jaw_measured'] is not False or session['robot_execution_allowed'] is not False):
            raise ValueError('Changed diagnostic calibration')
        if plans and not np.array_equal(world, jaws['mandibular']):
            raise ValueError('Changed jaw transform')
        world = jaws['mandibular']
        plan = Trajectory.load(path)
        if (plan.duration != segment['duration_s'] or len(plan.constant_trace.joints) !=
                len(data.prepared.reference.samples(Config().pose_spacing_mm*.001))):
            raise ValueError('Incomplete trace: '+region)
        plans.append(plan)
    robot = Robot(model, state)
    return model, state, MandibularDiagnosticChecker(robot, jaws), plans, check_chain(plans, robot)
