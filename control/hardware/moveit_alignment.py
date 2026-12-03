"""Read-only MoveIt Cartesian alignment and sampled checks of its timed curve."""
import copy
import math
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np

from .trajectory_contract import quintic, evaluate, bernstein_bounds


ALIGNMENT_OPTIONS = dict(fk_service='/compute_fk', cartesian_service='/compute_cartesian_path',
    planning_timeout_s=30., alignment_step_m=.001, alignment_step_deg=1.,
    alignment_speed_m_s=.01, alignment_angular_speed_deg_s=5.,
    alignment_velocity_scale=.1, alignment_acceleration_scale=.075)


def alignment_pose(value):
    value = np.asarray(value, float)
    if value.shape != (7,) or not np.isfinite(value).all() or not np.isclose(np.linalg.norm(value[3:]), 1., atol=1e-6):
        raise ValueError('Invalid FK pose (m, quaternion xyzw)')
    return np.r_[value[:3], value[3:]/np.linalg.norm(value[3:])]


def alignment_slerp(a, b, u):
    a, b = np.asarray(a), np.asarray(b)
    dot = float(a@b)
    if dot < 0:
        b, dot = -b, -dot
    angle = math.acos(np.clip(dot, -1., 1.))
    if angle < 1e-8:
        result = (1-u)*a+u*b
    else:
        result = (math.sin((1-u)*angle)*a+math.sin(u*angle)*b)/math.sin(angle)
    return result/np.linalg.norm(result)


def alignment_angle(a, b):
    # Chord form avoids acos precision loss near zero rotation.
    distance = min(np.linalg.norm(a-b), np.linalg.norm(a+b))
    return float(4*np.arcsin(np.clip(distance/2, 0., 1.)))


def alignment_waypoints(start, end, options):
    start, end = alignment_pose(start), alignment_pose(end)
    distance = np.linalg.norm(end[:3]-start[:3])
    angle = np.degrees(alignment_angle(start[3:], end[3:]))
    count = max(1, math.ceil(distance/options['alignment_step_m']),
                math.ceil(angle/options['alignment_step_deg']))
    if count > 10000:
        raise ValueError('Alignment exceeds 10000 Cartesian waypoints')
    return [np.r_[(1-u)*start[:3]+u*end[:3], alignment_slerp(start[3:], end[3:], u)]
            for u in np.linspace(0., 1., count+1)[1:]]


def alignment_position_limits(urdf, names):
    joints = {j.get('name'): j for j in ET.fromstring(urdf).findall('joint')}
    result = []
    for name in names:
        joint = joints.get(name)
        if joint is None or joint.get('type') not in ('revolute', 'continuous'):
            raise ValueError('Missing rotational URDF joint: '+name)
        if joint.get('type') == 'continuous':
            result.append((-np.inf, np.inf))
        else:
            limit = joint.find('limit')
            if limit is None:
                raise ValueError('Missing URDF position limits: '+name)
            low, high = float(limit.get('lower')), float(limit.get('upper'))
            if not np.isfinite([low, high]).all() or low >= high:
                raise ValueError('Invalid URDF position limits: '+name)
            result.append((low, high))
    return np.asarray(result).T


def alignment_validate_joints(q, start, target, lower, upper, tolerance):
    q = np.asarray(q, float)
    if q.ndim != 2 or q.shape[1:] != (6,) or len(q) < 2 or not np.isfinite(q).all():
        raise ValueError('Invalid Cartesian joint solution')
    if np.max(abs(q[0]-start)) > 1e-6:
        raise ValueError('Alignment planning start differs from observed joints')
    if np.max(abs(q[-1]-target)) > tolerance:
        raise ValueError('Alignment reached another IK branch, not JSON start joints')
    if np.max(abs(np.diff(q, axis=0))) > .2:
        raise ValueError('Alignment joint jump exceeds 0.2 rad')
    if np.any(q < lower) or np.any(q > upper):
        raise ValueError('Alignment joint position outside model limits')


def alignment_geometry(curve, fk, start_pose, end_pose, lower, upper, check):
    """Sample the actual quintic interpolant; this is not a continuous certificate."""
    times, positions = [], []
    for i, dt in enumerate(np.diff(curve.times)):
        check()
        c = quintic(curve.q[i], curve.q[i+1], curve.v[i], curve.v[i+1], curve.a[i], curve.a[i+1], dt)
        lo, hi = bernstein_bounds(c, 0, dt)
        if np.any(lo < lower-1e-9) or np.any(hi > upper+1e-9):
            raise ValueError('Alignment interpolant exceeds joint position limits')
        count = max(4, math.ceil(dt/.01))
        if len(times)+count > 100000:
            raise ValueError('Alignment audit exceeds 100000 samples')
        for u in np.arange(count)/count:
            q, _, _ = evaluate(c, u, dt)
            times.append(float(curve.times[i]+u*dt))
            positions.append(q)
    times.append(curve.duration)
    positions.append(curve.q[-1])
    poses = []
    for q in positions:
        check()
        poses.append(alignment_pose(fk(q)))
    poses, times = np.asarray(poses), np.asarray(times)
    start, end = alignment_pose(start_pose), alignment_pose(end_pose)
    if (np.linalg.norm(poses[0, :3]-start[:3]) > .0001
            or np.linalg.norm(poses[-1, :3]-end[:3]) > .0001
            or alignment_angle(poses[0, 3:], start[3:]) > np.radians(.1)
            or alignment_angle(poses[-1, 3:], end[3:]) > np.radians(.1)):
        raise ValueError('Alignment timed FK endpoints differ from requested poses')
    delta = end[:3]-start[:3]
    length2 = float(delta@delta)
    angle = alignment_angle(start[3:], end[3:])
    errors, orientation_errors, progress = [], [], []
    for pose in poses:
        if length2 > 1e-16:
            u = float((pose[:3]-start[:3])@delta/length2)
        elif angle > 1e-8:
            u = alignment_angle(start[3:], pose[3:])/angle
        else:
            u = 0.
        progress.append(u)
        u = np.clip(u, 0., 1.)
        errors.append(np.linalg.norm(pose[:3]-(start[:3]+u*delta)))
        orientation_errors.append(alignment_angle(pose[3:], alignment_slerp(start[3:], end[3:], u)))
    if max(errors) > .0001 or max(orientation_errors) > np.radians(.1):
        raise ValueError('Alignment timed FK deviates from Cartesian line/orientation')
    if np.any(np.diff(progress) < -1e-5):
        raise ValueError('Alignment timed path reverses progress')
    gaps = np.diff(times)
    speed = float(np.max(np.linalg.norm(np.diff(poses[:, :3], axis=0), axis=1)/gaps))
    angular = max(alignment_angle(a[3:], b[3:])/dt for a, b, dt in zip(poses[:-1], poses[1:], gaps))
    return dict(samples=len(times), max_line_error_m=float(max(errors)),
        max_orientation_error_deg=float(np.degrees(max(orientation_errors))),
        sampled_max_speed_m_s=speed, sampled_max_angular_speed_deg_s=float(np.degrees(angular)),
        max_sample_gap_s=float(max(gaps)), scope='sampled timed FK, not continuous collision/dynamics validation')


class MoveItAlignmentPlanner:
    """Service calls and retiming only. This object cannot send motion goals."""
    def __init__(self, backend, curve_factory):
        from geometry_msgs.msg import Pose
        from moveit_msgs.srv import GetPositionFK, GetPositionFKRequest, GetCartesianPath, GetCartesianPathRequest
        self.backend, self.group, self.rospy = backend, backend.group, backend.rospy
        self.options, self.names = backend.options, backend.curve.names
        self.curve_factory = curve_factory
        self.Pose, self.FKRequest, self.CartesianRequest = Pose, GetPositionFKRequest, GetCartesianPathRequest
        self.services = ((self.options['fk_service'], GetPositionFK),
                         (self.options['cartesian_service'], GetCartesianPath))

    def plan(self, start, target, cancel):
        deadline = time.monotonic()+self.options['planning_timeout_s']

        def check():
            if cancel.is_set():
                raise RuntimeError('alignment_planning_cancelled')
            if time.monotonic() > deadline:
                raise RuntimeError('alignment_planning_timeout')

        for name, _ in self.services:
            check()
            self.rospy.wait_for_service(name, timeout=min(self.options['connect_timeout_s'],
                max(.001, deadline-time.monotonic())))
        fk_service = self.rospy.ServiceProxy(*self.services[0], persistent=True)
        cartesian_service = self.rospy.ServiceProxy(*self.services[1])
        try:
            check()
            state = self.group.get_current_state()
            if len(set(state.joint_state.name)) != len(state.joint_state.name):
                raise ValueError('Duplicate planning state joint names')
            order = [state.joint_state.name.index(n) for n in self.names]

            def joint_state(q):
                result = copy.deepcopy(state)
                result.joint_state.position = list(result.joint_state.position)
                for index, value in zip(order, q):
                    result.joint_state.position[index] = float(value)
                result.joint_state.velocity = []
                result.joint_state.effort = []
                return result

            def fk(q):
                check()
                request = self.FKRequest()
                request.header.frame_id = self.options['base_frame']
                request.fk_link_names = [self.options['tip_frame']]
                request.robot_state = joint_state(q)
                response = fk_service(request)
                check()
                if (response.error_code.val != 1 or response.fk_link_names != request.fk_link_names
                        or len(response.pose_stamped) != 1
                        or response.pose_stamped[0].header.frame_id != self.options['base_frame']):
                    raise ValueError('Invalid alignment FK response/frame')
                p = response.pose_stamped[0].pose
                return alignment_pose([p.position.x, p.position.y, p.position.z,
                    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w])

            start_pose, end_pose = fk(start), fk(target)
            request = self.CartesianRequest()
            request.header.frame_id = self.options['base_frame']
            request.start_state = joint_state(start)
            request.group_name, request.link_name = self.options['group'], self.options['tip_frame']
            request.max_step, request.avoid_collisions = self.options['alignment_step_m'], True
            if hasattr(request, 'jump_threshold'):
                request.jump_threshold = 2.
            if hasattr(request, 'revolute_jump_threshold'):
                request.revolute_jump_threshold = .2
            for value in alignment_waypoints(start_pose, end_pose, self.options):
                pose = self.Pose()
                pose.position.x, pose.position.y, pose.position.z = value[:3]
                pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = value[3:]
                request.waypoints.append(pose)
            check()
            response = cartesian_service(request)
            check()
            if (response.error_code.val != 1 or not np.isfinite(response.fraction)
                    or abs(response.fraction-1.) > 1e-9):
                raise ValueError('Incomplete Cartesian alignment: fraction='+str(response.fraction))
            lower, upper = alignment_position_limits(self.rospy.get_param(self.options['robot_description']), self.names)

            def ordered_points(trajectory):
                message = trajectory.joint_trajectory
                if len(message.joint_names) != 6 or set(message.joint_names) != set(self.names):
                    raise ValueError('Alignment trajectory joint names do not match JSON')
                indices = [message.joint_names.index(n) for n in self.names]
                if any(len(p.positions) != 6 for p in message.points):
                    raise ValueError('Invalid Cartesian joint position vector')
                q = np.asarray([[p.positions[j] for j in indices] for p in message.points])
                alignment_validate_joints(q, start, target, lower, upper, self.options['start_tolerance_rad'])
                return message, indices

            ordered_points(response.solution)
            timed = self.group.retime_trajectory(request.start_state, response.solution,
                velocity_scaling_factor=self.options['alignment_velocity_scale'],
                acceleration_scaling_factor=self.options['alignment_acceleration_scale'],
                algorithm='iterative_time_parameterization')
            check()
            message, indices = ordered_points(timed)
            payload = dict(joint_names=list(self.names), points=[])
            for p in message.points:
                if (len(p.velocities) != 6 or len(p.accelerations) != 6
                        or not np.isfinite(list(p.velocities)+list(p.accelerations)).all()):
                    raise ValueError('Retimed alignment lacks joint derivatives')
                payload['points'].append(dict(positions=[p.positions[j] for j in indices],
                    velocities=[p.velocities[j] for j in indices],
                    accelerations=[p.accelerations[j] for j in indices], time_from_start=p.time_from_start.to_sec()))
            # Rest-to-rest boundary conditions are re-audited on the actual quintic.
            for p in (payload['points'][0], payload['points'][-1]):
                p.update(velocities=[0.]*6, accelerations=[0.]*6)
            curve = self.curve_factory(payload)
            for _ in range(3):
                check()
                geometry = alignment_geometry(curve, fk, start_pose, end_pose, lower, upper, check)
                scale = max(1.,
                    geometry['sampled_max_speed_m_s']/self.options['alignment_speed_m_s'],
                    geometry['sampled_max_angular_speed_deg_s']/self.options['alignment_angular_speed_deg_s'])
                if scale <= 1.+1e-8:
                    check()
                    return curve, dict(status='planned', fraction=float(response.fraction),
                        duration_s=curve.duration, start_joints_rad=list(start), target_joints_rad=list(target),
                        start_pose=start_pose.tolist(), target_pose=end_pose.tolist(),
                        base_frame=self.options['base_frame'], tip_frame=self.options['tip_frame'],
                        collision_check_requested=True,
                        rate_audit=dict(status='delegated_to_moveit',
                            algorithm='iterative_time_parameterization',
                            velocity_scaling_factor=self.options['alignment_velocity_scale'],
                            acceleration_scaling_factor=self.options['alignment_acceleration_scale'],
                            independent_joint_rate_audit=False),
                        geometry_audit=geometry)
                curve = curve.retimed(1./(scale*1.01))
            raise ValueError('Alignment retiming did not converge')
        finally:
            for service in (fk_service, cartesian_service):
                service.close()


def alignment_worker(plan):
    """Cancellation discards a read-only result; only the main loop can send goals."""
    cancel, done, result = threading.Event(), threading.Event(), {}

    def run():
        try:
            result['value'] = plan(cancel)
        except BaseException as error:
            result['error'] = error
        finally:
            done.set()

    thread = threading.Thread(target=run, daemon=True, name='moveit_alignment_planner')
    thread.start()
    return cancel, done, result
