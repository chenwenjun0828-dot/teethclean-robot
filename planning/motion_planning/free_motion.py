"""Stopped C2 free motion with independent Cartesian or joint references."""
import json
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import brentq
from scipy.spatial.transform import Rotation, Slerp

from planning.infrastructure.io import fingerprint, validate_transform
from planning.infrastructure.robot import rotation_error
from planning.infrastructure.trajectory import Trajectory
from planning.infrastructure.transfer import straight_tcp_motion
from planning.pose_search.continuous import SweepFailure
from planning.infrastructure.posture import ArmPosture


TRANSFER_POLICY = 'straight_tcp_home_return_v1'
JOINT_RETURN_POLICY = 'straight_tcp_entry_joint_home_return_v1'
MAX_REFINEMENTS = 4


def transfer_policy(cfg):
    return JOINT_RETURN_POLICY if cfg.return_mode == 'joint_home' else TRANSFER_POLICY


def _clock(t):
    return 10*t**3-15*t**4+6*t**5


def _reference(robot, start, end):
    return {'start_pose_world_m': robot.fk(start).tolist(),
            'end_pose_world_m': robot.fk(end).tolist(),
            'start_joints_rad': np.asarray(start).tolist(), 'end_joints_rad': np.asarray(end).tolist(),
            'orientation': 'shortest_slerp', 'clock': 'quintic_progress'}


def _fit(joints):
    u = np.linspace(0., 1., len(joints))
    path = CubicSpline(u, joints, axis=0)
    t = np.array([0., *[brentq(lambda x: _clock(x)-s, 0., 1.) for s in u[1:-1]], 1.])
    du = 30*t*t*(1-t)**2
    ddu = 60*t*(1-t)*(1-2*t)
    velocity = path(u, 1)*du[:, None]
    acceleration = path(u, 2)*du[:, None]**2+path(u, 1)*ddu[:, None]
    c = np.array([Trajectory._quintic_coefficients(a, b, va, vb, aa, ab, dt)
                  for a, b, va, vb, aa, ab, dt in zip(joints[:-1], joints[1:], velocity[:-1],
                      velocity[1:], acceleration[:-1], acceleration[1:], np.diff(t))])
    return np.diff(t), c


def retime_free(dt, coefficients, joints, robot, cfg):
    """Uniformly stretch a fixed polynomial curve; its normalized coefficients never change."""
    dt = np.array(dt, float, copy=True)
    plan = Trajectory(np.r_[0., np.cumsum(dt)], joints, ['transfer']*len(dt),
                      [0]*len(dt), robot.joint_names, coefficients)
    limits = plan.limits()
    scale = max(1., limits['max_joint_speed_rad_s']/cfg.joint_speed_rad_s,
                np.sqrt(limits['max_joint_accel_rad_s2']/cfg.joint_accel_rad_s2),
                limits['tcp_angular_speed_bound_deg_s']/cfg.orientation_speed_deg_s)
    speed = 0.
    for i in range(len(dt)):
        for t in plan.interval_times(i, cfg.sweep_step_rad):
            state = plan.sample(t)
            speed = max(speed, np.linalg.norm(robot.jacobian(state['q'])[:3]@state['dq'])*1000)
    return dt*max(scale, speed/cfg.transfer_speed_mm_s)*(1+1e-6)


def prepare_transfer(robot, checker, cfg, start, end):
    """Select fixed-endpoint IK, then refine only the free curve when interpolation fails."""
    start, end = np.array(start, float), np.array(end, float)
    reference = _reference(robot, start, end)
    last = None
    for refinement in range(MAX_REFINEMENTS):
        try:
            joints = np.asarray(straight_tcp_motion(robot, checker, start,
                np.array(reference['end_pose_world_m']), cfg, target_q=end, refinement=2**refinement))
        except SweepFailure as error:
            last = {'reason': str(error), **error.details}
            continue
        dt, coefficients = _fit(joints)
        dt = retime_free(dt, coefficients, joints, robot, cfg)
        plan = Trajectory(np.r_[0., np.cumsum(dt)], joints, ['transfer']*len(dt),
                          [0]*len(dt), robot.joint_names, coefficients)
        segment = dict(reference, phase='transfer', start_waypoint=0, end_waypoint=len(joints)-1)
        audit = audit_transfers(plan, robot, cfg, {'version': TRANSFER_POLICY, 'segments': [segment]},
                                require_return=False, raise_on_failure=False)
        if audit['passed']:
            try:
                ArmPosture(robot, cfg).audit(plan)
            except RuntimeError as error:
                last = {'reason': 'straight_transfer_posture_failed', 'detail': str(error)}
                continue
            if cfg.self_collision_only:
                failure = next((check for i in range(len(plan.phases))
                    for t in plan.interval_times(i, cfg.sweep_step_rad)
                    if not (check := checker.check(plan.sample(t)['q'], cfg.clearance_mm*.001)).valid), None)
                if failure is not None:
                    last = {'reason': 'straight_transfer_interpolant_collision', 'pair': failure.pair}
                    continue
            return {'joints': joints, 'dt': dt, 'coefficients': coefficients,
                    'reference': dict(reference, refinement_level=refinement), 'audit': audit}
        last = audit
    raise SweepFailure('straight_transfer_failed', start_joints_rad=start.tolist(),
                       end_joints_rad=end.tolist(), diagnostic=last)


def prepare_joint_return(robot, checker, cfg, start, end):
    """Return by q=q0+quintic_progress(u)*(qh-q0), in radians, without IK wrapping."""
    joints = np.asarray([start, end], float)
    if (joints.shape != (2, len(robot.joint_names)) or not np.isfinite(joints).all()
            or np.any(joints < robot.lower) or np.any(joints > robot.upper)):
        raise SweepFailure('joint_return_limits')
    dt, coefficients = _fit(joints)
    dt = retime_free(dt, coefficients, joints, robot, cfg)
    plan = Trajectory(np.r_[0., np.cumsum(dt)], joints, ['retreat'], [0],
                      robot.joint_names, coefficients)
    reference = dict(_reference(robot, *joints), reference_kind='joint_quintic',
                     orientation='joint_fk')
    segment = dict(reference, phase='retreat', start_waypoint=0, end_waypoint=1)
    audit = audit_transfers(plan, robot, cfg,
        {'version': JOINT_RETURN_POLICY, 'segments': [segment]}, require_return=False)
    try:
        ArmPosture(robot, cfg).audit(plan)
    except RuntimeError as error:
        raise SweepFailure('joint_return_posture_failed', detail=str(error)) from error
    if not cfg.geometry_only:
        previous = None
        for t in plan.interval_times(0, cfg.sweep_step_rad):
            q = plan.sample(t)['q']
            result = checker.check(q, cfg.clearance_mm*.001)
            if not result.valid:
                raise SweepFailure('joint_return_collision', pair=result.pair, local_time_s=float(t))
            if previous is not None:
                result = checker.edge(previous, q, cfg.clearance_mm*.001, cfg.sweep_step_rad)
                if not result.valid:
                    raise SweepFailure('joint_return_collision', pair=result.pair, local_time_s=float(t))
            previous = q
    return {'joints': joints, 'dt': dt, 'coefficients': coefficients,
            'reference': reference, 'audit': audit}


def validate_transfer_record(record):
    if record.get('version') not in (TRANSFER_POLICY, JOINT_RETURN_POLICY) or not isinstance(record.get('segments'), list):
        raise ValueError('Unsupported transfer reference')
    for segment in record['segments']:
        for name in ('start_pose_world_m', 'end_pose_world_m'):
            validate_transform(np.asarray(segment[name], float))
        kind = segment.get('reference_kind', 'tcp_line')
        joint_return = kind == 'joint_quintic'
        if (kind not in ('tcp_line', 'joint_quintic')
                or (joint_return and (record['version'] != JOINT_RETURN_POLICY or segment.get('phase') != 'retreat'))
                or segment.get('orientation') != ('joint_fk' if joint_return else 'shortest_slerp')
                or segment.get('clock') != 'quintic_progress'):
            raise ValueError('Unsupported transfer interpolation')
        joints = np.asarray([segment['start_joints_rad'], segment['end_joints_rad']], float)
        if joints.ndim != 2 or not np.isfinite(joints).all():
            raise ValueError('Invalid transfer joint reference')


def _audit_joint_return(plan, robot, cfg, segment):
    """Compare timed samples to an independent joint reference, including export replay."""
    start, end = segment['start_waypoint'], segment['end_waypoint']
    q0, qh = (np.asarray(segment[key], float) for key in ('start_joints_rad', 'end_joints_rad'))
    error, samples, in_limits, monotonic = 0., 0, True, True
    previous = q0
    direction = np.sign(qh-q0)
    for interval in range(start, end):
        low, high = plan.position_bounds(interval)
        in_limits &= bool(np.all(low >= robot.lower-1e-10) and np.all(high <= robot.upper+1e-10))
        for t in plan.interval_times(interval, cfg.sweep_step_rad):
            u = float(np.clip((t-plan.times[start])/(plan.times[end]-plan.times[start]), 0., 1.))
            q = plan.sample(t)['q']
            error = max(error, float(np.max(abs(q-(q0+_clock(u)*(qh-q0))))))
            monotonic &= bool(np.all((q-previous)*direction >= -1e-8)
                              and np.all(q >= np.minimum(q0, qh)-1e-8)
                              and np.all(q <= np.maximum(q0, qh)+1e-8))
            in_limits &= bool(np.all(q >= robot.lower-1e-10) and np.all(q <= robot.upper+1e-10))
            previous, samples = q, samples+1
    stopped = all(np.allclose(plan.sample(plan.times[i])[key], 0., atol=1e-8, rtol=0)
                  for i in (start, end) for key in ('dq', 'ddq'))
    limits = plan.limits()
    rates = (limits['max_joint_speed_rad_s'] <= cfg.joint_speed_rad_s+1e-8
             and limits['max_joint_accel_rad_s2'] <= cfg.joint_accel_rad_s2+1e-8
             and limits['tcp_angular_speed_bound_deg_s'] <= cfg.orientation_speed_deg_s+1e-8)
    return {'phase': segment['phase'], 'reference_kind': 'joint_quintic',
            'max_joint_reference_error_rad': error, 'joint_limits_verified': in_limits,
            'monotonic_joint_segment': monotonic, 'stopped_endpoints': stopped,
            'rate_limits_verified': bool(rates), 'samples': samples,
            'passed': bool(error <= 1e-8 and in_limits and monotonic and stopped and rates)}


def audit_transfers(plan, robot, cfg, record, *, require_return=True, raise_on_failure=True):
    """Audit timed entry/return against their declared Cartesian or joint references."""
    validate_transfer_record(record)
    if require_return:
        if len(record['segments']) != 2:
            raise ValueError('Straight transfer requires entry and return')
        first, last = record['segments']
        if (first.get('reference_kind', 'tcp_line') != 'tcp_line'
                or last.get('reference_kind', 'tcp_line') !=
                ('joint_quintic' if record['version'] == JOINT_RETURN_POLICY else 'tcp_line')):
            raise ValueError('Transfer reference kind differs from policy')
        trace = plan.constant_trace
        if (trace is None or first['phase'] != 'transfer' or last['phase'] != 'retreat'
                or (first['start_waypoint'], first['end_waypoint']) != (0, trace.start)
                or (last['start_waypoint'], last['end_waypoint']) != (trace.end, len(plan.joints)-1)
                or not np.allclose(plan.joints[0], plan.joints[-1], atol=1e-8, rtol=0)
                or not np.allclose(plan.joints[0], robot.home, atol=1e-8, rtol=0)):
            raise ValueError('Straight transfer endpoint/return contract changed')
    rows, passed = [], True
    for segment in record['segments']:
        start, end = segment['start_waypoint'], segment['end_waypoint']
        if not (0 <= start < end < len(plan.times)) or np.any(plan.phases[start:end] != segment['phase']):
            raise ValueError('Straight transfer phase bounds changed')
        if any(not np.allclose(plan.joints[i], segment[key], atol=1e-8, rtol=0)
               for i, key in ((start, 'start_joints_rad'), (end, 'end_joints_rad'))):
            raise ValueError('Straight transfer joint endpoint changed')
        poses = [np.asarray(segment[name], float) for name in ('start_pose_world_m', 'end_pose_world_m')]
        for i, pose in zip((start, end), poses):
            actual = robot.fk(plan.joints[i])
            if not np.allclose(actual, pose, atol=1e-8, rtol=0):
                raise ValueError('Straight transfer pose endpoint changed')
        if segment.get('reference_kind') == 'joint_quintic':
            row = _audit_joint_return(plan, robot, cfg, segment)
            passed &= row['passed']
            rows.append(row)
            continue
        rotation = Slerp([0., 1.], Rotation.from_matrix([p[:3, :3] for p in poses]))
        direction = poses[1][:3, 3]-poses[0][:3, 3]
        length2 = float(direction@direction)
        previous, progress_ok = -np.inf, True
        error, angle, samples = 0., 0., 0
        for interval in range(start, end):
            for t in plan.interval_times(interval, cfg.sweep_step_rad):
                fraction = _clock(float(np.clip((t-plan.times[start])/(plan.times[end]-plan.times[start]), 0., 1.)))
                actual = robot.fk(plan.sample(t)['q'], full=True)
                target = poses[0][:3, 3]+fraction*direction
                error = max(error, float(np.linalg.norm(actual[:3, 3]-target)*1000))
                angle = max(angle, float(np.degrees(np.linalg.norm(rotation_error(
                    rotation(fraction).as_matrix(), actual[:3, :3])))))
                if length2 > 1e-20:
                    progress = float((actual[:3, 3]-poses[0][:3, 3])@direction/length2)
                    tolerance = 1e-8
                    progress_ok &= -tolerance <= progress <= 1+tolerance and progress >= previous-tolerance
                    previous = progress
                samples += 1
        ok = (error <= cfg.interpolation_position_mm and angle <= cfg.interpolation_angle_deg and progress_ok)
        passed &= ok
        rows.append({'phase': segment['phase'], 'reference_kind': 'tcp_line', 'max_position_error_mm': error,
                     'max_orientation_error_deg': angle, 'monotonic_finite_segment': bool(progress_ok),
                     'samples': samples, 'passed': bool(ok)})
    result = {'version': record['version'], 'passed': bool(passed), 'actual_time_interpolant': True,
              'verification_scope': 'sampled timed Cartesian/joint references; not a collision certificate', 'segments': rows}
    if not passed and raise_on_failure:
        raise RuntimeError('Straight transfer geometry audit failed: '+str(rows))
    return result


def load_transfer_record(directory, report, request):
    """Legacy plans keep their saved free curves; new plans require matching provenance."""
    if max(report.get('schema_version', 0), request.get('schema_version', 0)) < 8:
        if not any('transfer_policy' in row for row in (report, request)):
            return None
    policy = report.get('transfer_policy')
    if policy not in (TRANSFER_POLICY, JOINT_RETURN_POLICY) or request.get('transfer_policy') != policy:
        raise ValueError('Straight transfer policy changed; replan')
    path = Path(directory)/'transfer_reference.json'
    digest = fingerprint(path)['sha256']
    if any(row.get('transfer_reference_file', {}).get('sha256') != digest for row in (report, request)):
        raise ValueError('Straight transfer reference changed; replan')
    record = json.loads(path.read_text(encoding='utf-8'))
    validate_transfer_record(record)
    if record['version'] != policy:
        raise ValueError('Transfer reference policy changed; replan')
    for row in (report, request):
        saved_mode = row.get('config', {}).get('return_mode', 'straight_tcp')
        if saved_mode != ('joint_home' if policy == JOINT_RETURN_POLICY else 'straight_tcp'):
            raise ValueError('Transfer return mode differs from policy; replan')
    return record
