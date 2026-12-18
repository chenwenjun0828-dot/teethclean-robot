"""Offline cycle validation. Preview and deployment artifacts are distinct."""
import json
from pathlib import Path
import tempfile
import numpy as np

from .moveit_runtime import MoveItPoints
from .cycle_rates import refine_rates
from .ros_export import export_plan, export_points, source_gates
from .trajectory_contract import (UR_JOINTS, JointTrajectory, execution_blockers, joint_order,
                                  load_bundle, read_json, sha256, write_json)


def join_points(parts):
    """Join stopped segments on an integer nanosecond clock, without retiming."""
    points = []
    start_ns = 0
    for part in parts:
        curve = MoveItPoints(part)
        ns = np.rint(curve.times*1e9).astype(np.int64)
        if curve.names != UR_JOINTS or np.max(np.diff(ns)) > 10_000_000:
            raise ValueError('Unexpected joint order or interval above 10 ms')
        if points and not np.allclose(points[-1]['positions'], curve.q[0], atol=1e-8, rtol=0):
            raise ValueError('Discontinuous cycle endpoints')
        first = int(bool(points))
        points.extend(dict(p, time_from_start=(start_ns+int(t))/1e9)
                      for p,t in zip(part['points'][first:], ns[first:]))
        start_ns += int(ns[-1])
    return MoveItPoints(dict(joint_names=UR_JOINTS, points=points))


def export_preview(root):
    from planning.motion_planning.cycle_validation import load_completed
    plans, summary = load_completed(root)
    parts = [export_points(plan) for plan in plans]
    joined = join_points(parts)
    segments = []
    start = 0
    for item, part in zip(summary['segments'], parts):
        segments.append(dict(item, start_s=float(joined.times[start]), samples=part['points']))
        start += len(part['points'])-1
    preview = dict(summary, segments=segments, joint_names=joined.names,
                   units=dict(time='s', position='rad', velocity='rad/s', acceleration='rad/s^2'),
                   simulation_sha256=sha256(root/'simulation_summary.json'))
    file = root/'simulation_only.json'
    with file.open('x', encoding='utf-8') as stream:
        json.dump(preview, stream, allow_nan=False, separators=(',', ':'))
    if read_json(file) != preview:
        raise ValueError('Preview JSON round-trip mismatch')
    write_json(root/'preview_report.json', dict(sha256=sha256(file), points=len(joined.times),
               duration_s=joined.duration, maximum_interval_s=float(np.max(np.diff(joined.times))),
               simulation_only=True, hardware_execution_ready=False))
    print(file, len(joined.times), 'unique samples; simulation only', flush=True)


def export_cycle(root, output, **options):
    summary = read_json(root/'summary.json') if (root/'summary.json').is_file() else {}
    if (summary.get('simulation_only') is not False or summary.get('execution_ready') is not True
            or summary.get('robot_execution_allowed') is not True):
        raise ValueError('Cycle not authorized: full verified source required; simulation or diagnostic only')
    from planning.cycle_config import SIDES
    params = read_json(root/'cycle_parameters.json')
    regions = list(SIDES[params['side']])
    if (params['check_mode'] != 'full' or summary['cycle'] != params
            or [s['region'] for s in summary['segments']] != regions):
        raise ValueError('Invalid cycle or region order')
    folders = [root/r/'0' for r in regions]
    for item, folder in zip(summary['segments'], folders):
        report, request = read_json(folder/'planning_report.json'), read_json(folder/'request.json')
        gates = source_gates(report, request)
        if (gates['check_mode'] != 'full' or not gates['execution_ready'] or gates['simulation_only'] is not False
                or not gates['robot_execution_allowed'] or not gates['camera_verified']):
            raise ValueError('Unauthorized segment: '+folder.parent.name)
        if (item['start'] != 0 or item['report_sha256'] != sha256(folder/'planning_report.json')
                or item['request_sha256'] != sha256(folder/'request.json')
                or request['region'] != folder.parent.name or report['region'] != folder.parent.name
                or report['config']['motion_mode'] != 'non-contact' or not report['fast_dynamics_verified']):
            raise ValueError('Unverified cycle segment: '+folder.parent.name)
    return export_verified_segments(root, folders, output, options)


def combine_records(records):
    """Preserve each audited quintic exactly on the ROS integer clock."""
    if len(records) != 3:
        raise ValueError('Expected three ROS records')
    first = records[0]
    points, phases = [], []
    start_ns = 0
    for record in records:
        if any(record[k] != first[k] for k in ('source','schema','units','mapping','joint_names',
                                                'tcp_frame','tcp_reference_frame','slowdown')):
            raise ValueError('Inconsistent ROS segment contracts')
        rows = record['points']
        if any(any(p[k]) for p in (rows[0], rows[-1]) for k in ('velocities','accelerations')):
            raise ValueError('Expected stopped segment boundaries')
        if points and any(points[-1][k] != rows[0][k] for k in ('positions','velocities','accelerations','tcp_pose')):
            raise ValueError('ROS handoff would change a verified polynomial')
        def shifted(seconds):
            return (start_ns+round(seconds*1e9))/1e9
        phases.extend(dict(p, start_s=shifted(p['start_s']), end_s=shifted(p['end_s'])) for p in record['phases'])
        points.extend(dict(p, time_from_start=shifted(p['time_from_start'])) for p in rows[int(bool(points)):])
        start_ns += round(rows[-1]['time_from_start']*1e9)
    curve = JointTrajectory(dict(first, points=points, phases=phases))
    if np.max(np.diff(np.rint(curve.times*1e9))) > 10_000_000:
        raise ValueError('Controller interval exceeds 10 ms')
    return curve


def export_verified_segments(root, folders, output, options, *, independent=None):
    """Only independently authorized standard plans can reach the protected bundle."""
    from planning.config import Config
    from planning.infrastructure.audit import audit_motion
    from planning.infrastructure.trajectory import Trajectory
    from planning.motion_planning.execution import load_verified
    from planning.motion_planning.outer_sweep import validate_cycle
    from planning.session import rebuild_session_simulation
    from control.position import execute

    params = read_json(root/'cycle_parameters.json')
    if independent is not None and (len(folders) != 1 or folders[0].name != independent
                                     or independent not in params['regions']):
        raise ValueError('Expected one complete independent region')
    records, reports, plans = [], [], []
    evidence = {name: read_json(root/name) for name in ('summary.json','cycle_parameters.json')}
    with tempfile.TemporaryDirectory(prefix='cycle_audit_') as tmp:
        for folder in folders:
            region = independent or folder.parent.name
            request = read_json(folder/'request.json')
            session = request['perception_session']
            rebuilt = rebuild_session_simulation(session)[-1]
            if (rebuilt.get('opposing_jaw_measured') is not True or rebuilt['robot_execution_allowed'] is not True
                    or rebuilt['camera_frame_status'] != 'live_tf_verified'
                    or rebuilt['region'] != region or rebuilt['jaw'] != 'mandibular'):
                raise ValueError('Rebuilt source does not authorize robot execution')
            scene, state, plan, collision = load_verified(folder)
            if set(collision.dental_transforms) != {'mandibular','maxillary'} or collision.contact_policy is not None:
                raise ValueError('Full non-contact dental environment required')
            cfg = Config.from_saved(request['config'])
            row = params['regions'][region]
            if (cfg.region != region or cfg.planning_mode != 'local_surface' or cfg.standoff_mm != row['standoff_mm']
                    or [cfg.tilt_deg, cfg.tilt_azimuth_deg, request['sweep_options']['fixed_roll_deg']] != row['pose_angles_deg']
                    or cfg.speed_mm_s != params['speed_mm_s'] or cfg.transfer_speed_mm_s != params['transfer_speed_mm_s']):
                raise ValueError('Cycle parameters differ from verified source')
            identity = [request[k] for k in ('scene','robot_model','oral_settings','selected_robot_mount_position_m')]
            identity += [session[k] for k in ('session_id','jaw_transforms_world_m','T_world_controller_base_m')]
            limits = {k:v for k,v in request['config'].items() if k not in ('region','standoff_mm','tilt_deg','tilt_azimuth_deg')}
            if not plans:
                model, data, checker, baseline = scene, state, collision, (identity, limits)
            elif baseline != (identity, limits):
                raise ValueError('Model, session or limits changed across cycle')
            plans.append(plan)
            stage = Path(tmp)/region
            export_plan(folder, stage, **options)
            segment, report, manifest = load_bundle(stage/'trajectory.json')
            item = evidence['summary.json']['segments'][len(records)] if independent is None else None
            if (manifest['snapshots']['request.json'] != sha256(folder/'request.json')
                    or manifest['snapshots']['planning_report.json'] != sha256(folder/'planning_report.json')
                    or (item is not None and (manifest['snapshots']['request.json'] != item['request_sha256']
                        or manifest['snapshots']['planning_report.json'] != item['report_sha256']))):
                raise ValueError('Segment changed during export')
            if (execution_blockers(segment, report) or not report['trace_audit']['passed']
                    or (report['transfer_audit'] and not report['transfer_audit']['passed'])):
                raise ValueError('ROS audit failed: '+region)
            for name in manifest['snapshots']:
                evidence[region+'_'+name] = read_json(stage/name)
            evidence[region+'_export_report.json'] = report
            evidence[region+'_source_manifest.json'] = manifest
            records.append(segment.record)
            reports.append(report)
        if independent is None:
            validate_cycle(plans, checker.robot, inner=params['side']=='inner')
            curve = combine_records(records)
        else:
            from planning.motion_planning.diagnostic_replay import check_chain
            check_chain(plans, checker.robot)
            curve = JointTrajectory(records[0])
            if np.max(np.diff(np.rint(curve.times*1e9))) > 10_000_000:
                raise ValueError('Controller interval exceeds 10 ms')
        order = joint_order(checker.robot.joint_names, curve.record['mapping'], curve.names)
        inverse = np.argsort(order)
        limits = dict(velocity=[cfg.joint_speed_rad_s]*6, acceleration=[cfg.joint_accel_rad_s2]*6)
        curve, rate_audit = refine_rates(curve, limits, checker.robot, inverse)
        phases = [curve.sample((a+b)/2)[4] for a,b in zip(curve.times, curve.times[1:])]
        controller = Trajectory(curve.times, curve.q[:,inverse], phases, np.zeros(len(phases),int),
                                checker.robot.joint_names, np.asarray(curve.coefficients)[:,:,inverse])
        motion = audit_motion(controller, checker.robot, checker, cfg)
        if (motion['passed'] is not True or motion['collision_checked'] is not True
                or not motion['minimum_clearance_mm'] > 0 or motion['max_trace_tcp_speed_mm_s'] > cfg.speed_mm_s+1e-5
                or motion['max_free_tcp_speed_mm_s'] > cfg.transfer_speed_mm_s+1e-5):
            raise ValueError('Final controller trajectory violates clearance or TCP limits')
        dynamics = execute(model, data, controller, checker, Path(tmp), headless=True)
        if dynamics['status'] != 'completed' or not dynamics['minimum_actual_clearance_mm'] > 0:
            raise ValueError('Final cycle simulation failed')
    if any(read_json(root/name) != evidence[name] for name in ('summary.json','cycle_parameters.json')):
        raise ValueError('Cycle manifest changed during export')
    output.mkdir(parents=True)
    for name, value in evidence.items():
        write_json(output/name, value)
    source = curve.record['source']
    write_json(output/'source_manifest.json', dict(schema=1, gates=source,
               snapshots={name:sha256(output/name) for name in evidence}))
    write_json(output/'trajectory.json', curve.record)
    result = dict(schema=1, source=source, load_verified_passed=True, hardware_execution_ready=False,
                  trajectory_sha256=sha256(output/'trajectory.json'), manifest_sha256=sha256(output/'source_manifest.json'),
                  points=len(curve.times), duration_s=curve.duration, ros_motion_audit=motion, dynamics=dynamics,
                  rate_audit=rate_audit,
                  interpolation_audit=dict(passed=all(r['interpolation_audit']['passed'] for r in reports),
                                           segments=[r['interpolation_audit'] for r in reports]))
    result['execution_blockers'] = execution_blockers(curve, result)
    write_json(output/'export_report.json', result)
    return result
