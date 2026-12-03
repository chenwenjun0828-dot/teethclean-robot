"""Source-bound planned home poses, separate from immutable capture joints."""
from dataclasses import asdict
import json
from pathlib import Path
import numpy as np

from planning.infrastructure.io import dump, fingerprint
from planning.infrastructure.transfer import initial_approach, final_retreat
from planning.pose_search.constraints import target_at
from planning.pose_search.continuous import candidate_nodes, whole_path_search, SweepFailure
from planning.config import Config
from planning.infrastructure.posture import ArmPosture

VERSION = 'front_center_outward_v1'


def front_center(path, world, cfg, roll):
    """World TCP pose in metres; use the retained path, independent of standoff."""
    s = path.end*.5
    pose = target_at(path, s, roll, world, cfg)
    center = world[:3, :3]@path.evaluate(s)+world[:3, 3]
    normal = world[:3, :3]@path.normal(s)
    normal /= np.linalg.norm(normal)
    pose[:3, 3] = center+cfg.start_offset_mm*.001*normal
    return pose, {'arc_parameter_m': float(s), 'center_world_m': center,
                  'outward_normal_world': normal, 'offset_mm': cfg.start_offset_mm,
                  'pose_world_m': pose}


def select_front_start(path, parameters, robot, checker, world, cfg, roll):
    """Reuse the global IK graph, including feasible entry/return boundaries.

    Candidate banks are shared across anchor trials. Boundary failures only
    block that anchor's graph; no branch identifiers or alternate route strategy
    are hardcoded. Each accepted connection is the existing timed free motion.
    """
    pose, reference = front_center(path, world, cfg, roll)
    posture = ArmPosture(robot, cfg)
    capture = robot.home.copy()
    anchors = [q for q in robot.solutions(pose, seed=capture)
               if posture.check(q)[0] and (cfg.geometry_only or checker.check(q).valid)]
    anchors.sort(key=lambda q: float(np.sum((q-capture)**2)))
    if not anchors:
        raise SweepFailure('no_elbow_up_front_center_start_ik' if posture.enabled else 'no_front_center_start_ik')
    nodes = candidate_nodes(path, parameters, robot, checker, world, cfg, roll,
                            initial_seeds=anchors)
    first_ids = {id(node) for node in nodes[0]}
    last_ids = {id(node) for node in nodes[-1]}
    valid_nodes, valid_edges, failures = {}, {}, []

    def check_edge(a, b):
        valid, reason = posture.edge(a['q'], b['q'])
        if not valid:
            return valid, reason
        if cfg.geometry_only:
            return True, ''
        key = (a['q'].tobytes(), b['q'].tobytes())
        if key not in valid_edges:
            check = checker.edge(a['q'], b['q'], cfg.clearance_mm*.001, cfg.sweep_step_rad)
            valid_edges[key] = check.valid, check.pair
        return valid_edges[key]

    try:
        for index, anchor in enumerate(anchors):
            print(f'Front-center anchor {index+1}/{len(anchors)}: checking complete branch and connections', flush=True)
            robot.home = anchor.copy()
            entries, returns = {}, {}

            def check_node(node):
                valid, reason = posture.check(node['q'])
                if not valid:
                    return valid, reason
                key = id(node)
                if key not in valid_nodes:
                    check = None if cfg.geometry_only else checker.check(node['q'], cfg.clearance_mm*.001)
                    valid_nodes[key] = (True, '') if check is None else (check.valid, check.pair)
                if not valid_nodes[key][0]:
                    return valid_nodes[key]
                try:
                    if key in first_ids and key not in entries:
                        entries[key] = initial_approach(robot, checker, cfg, node['q'])
                    if key in last_ids and key not in returns:
                        returns[key] = final_retreat(robot, checker, cfg, node['q'])
                except (SweepFailure, ValueError, RuntimeError) as error:
                    return False, getattr(error, 'details', {'reason': str(error)})
                return True, ''

            try:
                selected = whole_path_search(nodes, cfg, check_edge, anchor, check_node)
                reference.update(version=VERSION, frame='planning_world', position_units='m',
                                 joints_units='rad', joints_rad=anchor, capture_joints_rad=capture,
                                 start_mode=cfg.start_mode, region=cfg.region,
                                 prior_anchor_failures=failures)
                return selected, entries[id(selected[0])], returns[id(selected[-1])], reference
            except SweepFailure as error:
                failures.append({'anchor': index, **error.details})
        raise SweepFailure('no_connected_front_center_start', anchors=failures)
    except BaseException:
        robot.home = capture
        raise


def save_start(directory, reference, report):
    directory = Path(directory)
    request = json.loads((directory/'request.json').read_text(encoding='utf-8'))
    reference['sources'] = {key: request[key]['sha256'] for key in
                            ('perception_reference_file', 'robot_model', 'scene', 'oral_settings')}
    dump(directory/'start_reference.json', reference)
    digest = fingerprint(directory/'start_reference.json')
    request['start_reference_file'] = report['start_reference_file'] = digest
    report['planned_start_joints_rad'] = reference['joints_rad']
    dump(directory/'request.json', request)


def restore_start(directory, robot, report, request):
    """Reject stale/tampered start geometry or source data before restoring home."""
    directory = Path(directory)
    cfg = Config.from_saved(report['config'])
    if asdict(cfg) != asdict(Config.from_saved(request['config'])):
        raise ValueError('Request/report start or motion configuration changed')
    if cfg.start_mode == 'capture':
        if report.get('start_reference_file') or request.get('start_reference_file'):
            raise ValueError('Unexpected planned start reference for capture mode')
        return None
    actual = fingerprint(directory/'start_reference.json')['sha256']
    if any(saved.get('start_reference_file', {}).get('sha256') != actual for saved in (request, report)):
        raise ValueError('Planned start reference changed')
    reference = json.loads((directory/'start_reference.json').read_text(encoding='utf-8'))
    if (reference.get('version') != VERSION or reference.get('start_mode') != cfg.start_mode
            or reference.get('region') != cfg.region or reference.get('frame') != 'planning_world'
            or reference.get('position_units') != 'm' or reference.get('joints_units') != 'rad'):
        raise ValueError('Unsupported planned start reference')
    for key in ('perception_reference_file', 'robot_model', 'scene', 'oral_settings'):
        source = directory/'perception_reference.json' if key == 'perception_reference_file' else request[key]['path']
        digest = fingerprint(source)['sha256']
        if (digest != request[key]['sha256'] or digest != reference['sources'].get(key)
                or (key == 'perception_reference_file' and report.get(key, {}).get('sha256') != digest)):
            raise ValueError('Planned start source changed: '+key)
    from copy import deepcopy
    from perception.regions.continuous import SweepPath
    record = json.loads((directory/'perception_reference.json').read_text(encoding='utf-8'))
    path = SweepPath(deepcopy(record))
    world = np.asarray(report['world_from_scan_m'], float)
    if not np.allclose(world, request['world_from_scan_m'], atol=1e-12, rtol=0):
        raise ValueError('Planned start world transform changed')
    roll = report['sweep_options']['fixed_roll_deg']
    if roll != request['sweep_options']['fixed_roll_deg']:
        raise ValueError('Planned start orientation changed')
    pose, expected = front_center(path, world, cfg, roll)
    for key in expected:
        if not np.allclose(reference[key], expected[key], atol=1e-10, rtol=0):
            raise ValueError('Planned start geometry changed: '+key)
    q = np.asarray(reference['joints_rad'], float)
    if (q.shape != robot.home.shape or not np.isfinite(q).all()
            or np.any(q < robot.lower) or np.any(q > robot.upper)
            or not np.allclose(reference['capture_joints_rad'], robot.home, atol=1e-10, rtol=0)
            or not np.allclose(robot.fk(q), pose, atol=1e-8, rtol=0)
            or not np.allclose(report['planned_start_joints_rad'], q, atol=1e-10, rtol=0)):
        raise ValueError('Planned start joints, capture pose or FK changed')
    if not ArmPosture(robot, cfg).check(q)[0]:
        raise ValueError('Planned start violates arm_posture')
    robot.home = q.copy()
    return reference
