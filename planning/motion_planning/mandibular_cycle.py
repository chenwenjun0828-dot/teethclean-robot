"""Generate a noncontact mandibular cycle for one calibration session."""
from dataclasses import asdict
import json
import shutil
import numpy as np

from perception.sessions import DEFAULT_SESSION, load_session_region
from pipeline.simulation import DENTAL_MODEL_PATH
from planning.cycle_config import SIDES, cycle_parameters, region_config
from planning.infrastructure.collision import CollisionChecker, NoCollisionChecker, SelfCollisionChecker
from planning.infrastructure.io import dump, fingerprint, ROOT, verify_fingerprints
from planning.infrastructure.robot import Robot
from planning.infrastructure.trajectory import Trajectory
from planning.motion_planning.outer_sweep import (exterior, inner_route, timed_sweep, audit_sweep,
                                                   validate_cycle, audit_inner_transfers)
from planning.pose_search.outer_profile import INNER_ANGLES, profile, solve, target
from planning.session import build_session_simulation, rebuild_session_simulation


def model_sources():
    return dict(scene=fingerprint(DENTAL_MODEL_PATH),
                robot_model=fingerprint(ROOT/'assets/simulation/robot/ur7e_with_tool.xml'),
                oral_settings=fingerprint(ROOT/'config/oral_settings.py'),
                tool=fingerprint(ROOT/'assets/simulation/robot/assets/end_scaler.stl'))


def generate(region, root, params=None):
    inner = region in INNER_ANGLES
    params = params or cycle_parameters('inner' if inner else 'outer')
    cfg = region_config(params, region)
    requests = params['regions']
    angles = requests[region]['pose_angles_deg']
    folder = root/region/'0'
    folder.mkdir(parents=True, exist_ok=False)
    data, model, state, _, jaws, session = build_session_simulation(DEFAULT_SESSION, region=region)
    if cfg.check_mode == 'full' and not session.get('opposing_jaw_measured'):
        raise ValueError('Full cycle requires measured mandibular and maxillary poses')
    world = jaws['mandibular']
    path = data.prepared.reference
    robot = Robot(model, state)
    checker = (NoCollisionChecker(robot) if cfg.geometry_only else
               SelfCollisionChecker(robot) if cfg.self_collision_only else CollisionChecker(robot, jaws))
    sources = model_sources()
    dump(folder/'request.json', dict(cycle=params, region=region, config=asdict(cfg), perception_session=session,
                                     planner='planning', **sources))
    ss, qs = solve(path, world, cfg, angles, robot, checker)
    print(region, len(ss), 'IK nodes', flush=True)
    i = list(requests).index(region)
    distances = (20, 30, 20, 20)
    if inner:
        entry = inner_route(robot, qs[0], region, 0)[::-1]
        exit_points = inner_route(robot, qs[-1], region, 1)
    else:
        entry = [exterior(robot, qs[0], world[:3, :3]@path.normal(0.), distances[i])]
        exit_points = [exterior(robot, qs[-1], world[:3, :3]@path.normal(path.end), distances[i+1])]
    if not i:
        entry.insert(0, robot.home)
    if i == 2:
        exit_points.append(robot.home)
    else:
        nxt = list(requests)[i+1]
        ref = load_session_region(DEFAULT_SESSION, region=nxt).prepared.reference
        tcp = target(ref, world, region_config(params, nxt), requests[nxt]['pose_angles_deg'], 0.)
        solutions = robot.solutions(tcp, robot.home)
        if not solutions:
            raise RuntimeError(f'No entry IK for {nxt}')
        next_q = solutions[0]
        exit_points.append(inner_route(robot, next_q, nxt, 0)[-1] if inner else
                           exterior(robot, next_q, world[:3, :3]@ref.normal(0.), distances[i+1]))
    plan = timed_sweep(robot, cfg, path, ss, qs, entry, exit_points)
    file = folder/'trajectory.npz'
    plan.save(file)
    plan = Trajectory.load(file)
    audit = audit_sweep(plan, robot, checker, cfg, path, ss, world, angles)
    refs = [profile(region,s,cfg.standoff_mm) for s in ss]
    np.savez(folder/'reference.npz', parameter_m=ss, angles_deg=[angles+d for d,h in refs],
             standoff_mm=[h for d,h in refs])
    report = dict(region=region, session=session, simulation_only=True,
         config=asdict(cfg), check_mode=cfg.check_mode, request=fingerprint(folder/'request.json'),
         status='cycle_segment_audited', robot_execution_allowed=False,
         execution_ready=False, non_contact=True, planning_mode='local_surface', angles_deg=angles,
         audit=audit, duration_s=plan.duration, trajectory=fingerprint(file),
         reference=fingerprint(folder/'reference.npz'), path_end_mm=path.end*1000,
         tool=sources['tool'])
    dump(folder/'planning_report.json', report)
    if cfg.check_mode == 'full':
        shutil.copyfile(file, folder/'preview.npz')
        dump(folder/'audit.json', dict(report, trajectory=fingerprint(folder/'preview.npz')))
    print(region, audit['minimum_clearance_mm'], audit['normal_offset_mm'], flush=True)


def assemble(root, inner=False, params=None):
    from control.position import execute
    plans, items = [], []
    side = 'inner' if inner else 'outer'
    params = params or cycle_parameters(side)
    if params['check_mode'] != 'full' or params['side'] != side:
        raise ValueError('Only full same-side plans can be assembled')
    requests = SIDES[side]
    for region in requests:
        folder = root/region/'0'
        file = folder/'audit.json'
        report = json.loads(file.read_text())
        validate_segment(folder, params, region, report)
        verify_fingerprints([report['tool'], report['reference']])
        if (report['region'] != region or report['session']['region'] != region
                or report['trajectory'] != fingerprint(folder/'preview.npz')
                or report['execution_ready'] or not report['simulation_only'] or not report['non_contact']
                or not report['audit']['passed'] or not report['audit']['collision_checked']
                or not report['audit']['minimum_clearance_mm'] > 0):
            raise ValueError(f'Invalid audit: {region}')
        data, model, state, _, jaws, _ = rebuild_session_simulation(report['session'])
        if plans and any(not np.array_equal(jaws[k], v) for k,v in previous.items()):
            raise ValueError('Changed jaw transforms')
        previous = jaws
        plan = Trajectory.load(folder/'preview.npz')
        with np.load(folder/'reference.npz') as ref:
            ss = ref['parameter_m']
            if (not np.array_equal(ss, data.prepared.reference.samples(.00005))
                    or len(ss) != len(plan.constant_trace.joints)):
                raise ValueError('Missing reference nodes')
            high = ref['standoff_mm'] > 3.
            runs = np.flatnonzero(np.diff(np.r_[False, high, False])).reshape(-1, 2)
        plans.append(plan)
        items.append(dict(region=region, start=0, audit_sha256=fingerprint(file)['sha256'],
                          duration_s=plan.duration, trace_nodes=len(ss), path_end_mm=ss[-1]*1000))
        if inner:
            items[-1]['above_3mm_parameter_mm'] = [[ss[a]*1000, ss[b-1]*1000] for a,b in runs]
    robot = Robot(model, state)
    checker = CollisionChecker(robot, jaws)
    handoffs = validate_cycle(plans, robot, inner=inner)
    if inner:
        for plan, item in zip(plans, items):
            item['free_audit'] = audit_inner_transfers(plan, checker)
            print(item['region'], 'dense transfer checks passed', flush=True)
    summary = dict(kind='inner_single_pass' if inner else 'outer_single_pass', segments=items,
                   cycle=params, robot_execution_allowed=False,
                   simulation_only=True, execution_ready=False,
                   duration_s=sum(p.duration for p in plans), transitions=handoffs)
    print('Validated handoffs', handoffs, flush=True)
    dump(root/'summary.json', summary)
    # Preserve the actual simulated state across both stopped handoffs.
    reports = []
    for region, plan in zip(requests, plans):
        result = execute(model, state, plan, checker, root/region/'0', headless=True)
        print(region, result, flush=True)
        if result['status'] != 'completed':
            raise RuntimeError(f'Simulation interrupted at {region}')
        reports.append(dict(result, region=region))
    dump(root/'simulation_summary.json', dict(summary, reports=reports, status='completed'))


def validate_segment(folder, params, region, report):
    request = json.loads((folder/'request.json').read_text())
    saved = json.loads((folder/'planning_report.json').read_text())
    expected = json.loads(json.dumps(asdict(region_config(params, region))))
    sources = model_sources()
    if (request['cycle'] != params or request['region'] != region or request['config'] != report['config']
            or any(request.get(k) != v for k,v in sources.items()) or report['tool'] != sources['tool']
            or expected != request['config'] or report['angles_deg'] != params['regions'][region]['pose_angles_deg']
            or report['session']['session_id'] != DEFAULT_SESSION.name
            or report['session']['robot_execution_allowed'] is not False
            or request['perception_session'] != report['session'] or report['check_mode'] != 'full'
            or report['request'] != fingerprint(folder/'request.json')
            or saved != dict(report, trajectory=fingerprint(folder/'trajectory.npz'))
            or saved['trajectory']['sha256'] != report['trajectory']['sha256']
            or report['reference'] != fingerprint(folder/'reference.npz')):
        raise ValueError(f'Changed cycle source: {region}')
