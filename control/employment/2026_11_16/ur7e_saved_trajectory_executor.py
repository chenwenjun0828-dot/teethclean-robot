#!/usr/bin/env python3
# Generated from control.hardware; rebuild runtime changes in the project.
# Requires Python 3, NumPy, ROS 1 and MoveIt. No trajectory data is embedded.
# Defaults: manipulator / base_link / tool0; override through --help options.
ALLOW_RETIMING = True
# Select any compatible joint trajectory JSON with --trajectory.


# --- trajectory_contract.py ---
import json
import math
from pathlib import Path

import numpy as np





def unique_json_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError('Duplicate JSON key: '+key)
        result[key] = value
    return result


def write_json(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False)+'\n',
                          encoding='utf-8')






def quintic(q0, q1, v0, v1, a0, a1, dt):
    """ROS trajectory_interface quintic Hermite coefficients in normalized time."""
    c0, c1, c2 = np.asarray(q0), dt*np.asarray(v0), .5*dt*dt*np.asarray(a0)
    p = np.asarray(q1)-c0-c1-c2
    v = dt*np.asarray(v1)-c1-2*c2
    a = dt*dt*np.asarray(a1)-2*c2
    return np.stack((c0, c1, c2, 10*p-4*v+.5*a, -15*p+7*v-a, 6*p-3*v+.5*a))


def evaluate(c, u, dt):
    return (np.polynomial.polynomial.polyval(u, c),
            np.polynomial.polynomial.polyval(u, np.arange(1, 6)[:, None]*c[1:])/dt,
            np.polynomial.polynomial.polyval(u, (np.arange(2, 6)*np.arange(1, 5))[:, None]*c[2:])/dt**2)


def bernstein_bounds(c, derivative, dt):
    """Conservative component bounds over a whole normalized quintic segment."""
    p = np.polynomial.polynomial.polyder(c, derivative, axis=0)/dt**derivative
    n = len(p)-1
    matrix = np.array([[math.comb(k, j)/math.comb(n, j) if j <= k else 0
                        for j in range(n+1)] for k in range(n+1)])
    b = matrix@p
    return b.min(axis=0), b.max(axis=0)












# --- ros1_trajectory.py ---
import threading
import time

import numpy as np










def fill_joint_trajectory(curve, message, point_factory, duration_factory):
    message.joint_names = list(curve.names)
    for p in curve.record['points']:
        point = point_factory()
        point.positions = list(p['positions'])
        point.velocities = list(p['velocities'])
        point.accelerations = list(p['accelerations'])
        nanoseconds = round(p['time_from_start']*1e9)
        point.time_from_start = duration_factory(nanoseconds//10**9, nanoseconds % 10**9)
        message.points.append(point)
    return message




# --- standalone_keyboard.py ---
import os
import sys
import threading


class KeyboardControl:
    def __init__(self, stream=None):
        self.stream = sys.stdin if stream is None else stream
        self.lock = threading.RLock()
        self.started = threading.Event()
        self.closed = threading.Event()
        self.armed = False
        self.reason = None
        self.fd = self.attributes = self.thread = None

    def handle_key(self, key):
        with self.lock:
            if key == ' ':
                self.fail('operator_space')
            elif key == '\x04':
                self.fail('keyboard_input_eof')
            elif key in ('s', 'S') and self.armed and self.reason is None:
                self.started.set()

    def fail(self, reason):
        with self.lock:
            if self.reason is None:
                self.reason = reason

    def stop_reason(self):
        with self.lock:
            return self.reason

    def start_requested(self):
        return self.started.is_set()

    def arm(self):
        with self.lock:
            self.armed = False
            if self.fd is not None:
                while self.select.select([self.fd], [], [], 0)[0]:
                    self.read_keys()
                    if self.reason is not None:
                        break
            self.started.clear()
            self.armed = True
        print('Ready. Press S to start; Space to stop this run (no resume).',
              file=sys.stderr, flush=True)

    def __enter__(self):
        if os.name != 'posix' or not self.stream.isatty():
            raise ValueError('--keyboard requires a Linux foreground interactive TTY')
        import select
        import termios
        import tty
        self.select, self.termios = select, termios
        self.fd = self.stream.fileno()
        if os.tcgetpgrp(self.fd) != os.getpgrp():
            self.fd = None
            raise ValueError('--keyboard requires the foreground terminal process group')
        try:
            self.attributes = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd, when=termios.TCSANOW)
            self.thread = threading.Thread(target=self.listen, daemon=True)
            self.thread.start()
            print('Keyboard enabled; checking readiness. Space cancels or stops.',
                  file=sys.stderr, flush=True)
            return self
        except BaseException:
            self.close()
            raise

    def listen(self):
        try:
            while not self.closed.is_set():
                if not self.select.select([self.fd], [], [], .05)[0]:
                    continue
                with self.lock:
                    # arm() may have consumed pending input after select returned.
                    if not self.select.select([self.fd], [], [], 0)[0]:
                        continue
                    self.read_keys()
                    if self.reason is not None:
                        return
        except Exception as error:
            self.fail('keyboard_input_error: '+str(error))

    def read_keys(self):
        data = os.read(self.fd, 64)
        if not data:
            self.fail('keyboard_input_eof')
        for key in data.decode('ascii', errors='ignore'):
            self.handle_key(key)

    def close(self):
        self.closed.set()
        try:
            if self.thread is not None and self.thread.ident is not None:
                self.thread.join(timeout=.2)
        finally:
            try:
                if self.fd is not None and self.attributes is not None:
                    self.termios.tcsetattr(self.fd, self.termios.TCSANOW, self.attributes)
            finally:
                self.fd = self.attributes = None

    def __exit__(self, *_):
        self.close()


# --- moveit_alignment.py ---
import copy
import math
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np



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


# --- moveit_runtime.py ---
import argparse
import copy
from contextlib import nullcontext
import json
from pathlib import Path
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np



MOVEIT_OPTIONS = dict(group='manipulator', base_frame='base_link', tip_frame='tool0',
    joint_states='/joint_states', execute_action='/execute_trajectory',
    robot_description='robot_description', joint_limits_param='robot_description_planning/joint_limits',
    start_tolerance_rad=.01, stopped_rad_s=.01, state_timeout_s=1., stop_timeout_s=5.,
    settle_s=.2, poll_s=.02, connect_timeout_s=10., auto_start=True,
    joint_velocity_limits=None, joint_acceleration_limits=None, **ALIGNMENT_OPTIONS)
MOVEIT_POINT_FIELDS = {'positions', 'velocities', 'accelerations', 'time_from_start'}
MOVEIT_TERMINAL_STATES = (2, 3, 4, 5, 8, 9)


class MoveItPoints:
    def __init__(self, payload):
        if not isinstance(payload, dict) or set(payload) != {'joint_names', 'points'}:
            raise ValueError('Expected plain joint_names/points JSON')
        self.record = payload
        self.names = payload['joint_names']
        if (not isinstance(self.names, list) or len(self.names) != 6
                or any(not isinstance(n, str) or not n.strip() for n in self.names)
                or len(set(self.names)) != 6):
            raise ValueError('Expected six unique joint names')
        points = payload['points']
        if (not isinstance(points, list) or len(points) < 2
                or any(not isinstance(p, dict) or set(p) != MOVEIT_POINT_FIELDS for p in points)):
            raise ValueError('Expected at least two points with exactly four joint/time fields')
        self.times = np.asarray([p['time_from_start'] for p in points], float)
        self.q, self.v, self.a = [np.asarray([p[k] for p in points], float)
                                 for k in ('positions', 'velocities', 'accelerations')]
        if (self.times.shape != (len(points),) or not np.isfinite(self.times).all()
                or self.times[0] != 0 or np.any(self.times < 0) or np.any(self.times >= 2147483648)
                or np.any(np.diff(np.rint(self.times*1e9).astype(np.int64)) < 1)
                or any(x.shape != (len(points), 6) or not np.isfinite(x).all()
                       for x in (self.q, self.v, self.a))
                or not np.allclose(self.v[[0, -1]], 0, atol=1e-8)
                or not np.allclose(self.a[[0, -1]], 0, atol=1e-8)):
            raise ValueError('Invalid points, nanosecond clock or stopped endpoints')
        self.duration = float(self.times[-1])

    def sample(self, time_s):
        if not np.isfinite(time_s) or not 0 <= time_s <= self.duration:
            raise ValueError('Sample time must be within the trajectory duration')
        i = int(np.clip(np.searchsorted(self.times, time_s, side='right')-1, 0, len(self.times)-2))
        dt = self.times[i+1]-self.times[i]
        c = quintic(self.q[i], self.q[i+1], self.v[i], self.v[i+1], self.a[i], self.a[i+1], dt)
        return evaluate(c, (time_s-self.times[i])/dt, dt)

    def resampled(self, count):
        if count is None:
            return self
        if isinstance(count, bool) or not isinstance(count, int) or count < 2:
            raise ValueError('sample_points must be an integer of at least 2')
        if count-1 > round(self.duration*1e9):
            raise ValueError('sample_points exceeds the nanosecond clock resolution')
        times = np.rint(np.linspace(0., self.duration, count)*1e9)/1e9
        points = []
        for t in times[1:-1]:
            q, v, a = self.sample(float(t))
            points.append(dict(positions=q.tolist(), velocities=v.tolist(),
                               accelerations=a.tolist(), time_from_start=float(t)))
        return MoveItPoints(dict(joint_names=list(self.names), points=[
            copy.deepcopy(self.record['points'][0]), *points,
            copy.deepcopy(self.record['points'][-1])]))

    def retimed(self, factor):
        if isinstance(factor, bool) or not np.isfinite(factor) or factor <= 0:
            raise ValueError('speed_factor must be finite and positive')
        if factor == 1.:
            return self
        payload = copy.deepcopy(self.record)
        with np.errstate(over='raise', invalid='raise'):
            try:
                for p, t, v, a in zip(payload['points'], self.times, self.v, self.a):
                    scaled = t/factor
                    if not np.isfinite(scaled) or scaled >= 2147483648:
                        raise ValueError('Scaled clock exceeds ROS Duration range')
                    p.update(time_from_start=round(scaled*1e9)/1e9,
                             velocities=(v*factor).tolist(), accelerations=(a*factor*factor).tolist())
            except FloatingPointError as error:
                raise ValueError('Scaled derivatives are not finite') from error
        return MoveItPoints(payload)

    def speed_audit(self, limits):
        audit, blockers = {}, []
        for key, derivative in (('velocity', 1), ('acceleration', 2)):
            value = limits.get(key)
            if (not isinstance(value, list) or len(value) != 6 or any(
                    isinstance(x, bool) or not isinstance(x, (int, float)) or not np.isfinite(x) or x <= 0
                    for x in value)):
                blockers.append('missing_joint_'+key+'_limits')
        if blockers:
            return {'passed': False, 'blockers': blockers}
        bounds = {key: np.zeros(6) for key in ('velocity', 'acceleration')}
        with np.errstate(over='raise', invalid='raise', divide='raise'):
            for i, dt in enumerate(np.diff(self.times)):
                c = quintic(self.q[i], self.q[i+1], self.v[i], self.v[i+1], self.a[i], self.a[i+1], dt)
                for key, derivative in (('velocity', 1), ('acceleration', 2)):
                    low, high = bernstein_bounds(c, derivative, dt)
                    bounds[key] = np.maximum(bounds[key], np.maximum(abs(low), abs(high)))
        for key, bound in bounds.items():
            if not np.isfinite(bound).all():
                raise ValueError('Nonfinite continuous speed bounds')
            audit[key+'_bound'] = bound.tolist()
            blockers += ['joint_'+key+'_exceeded.'+self.names[i]
                         for i in range(6) if bound[i] > limits[key][i]]
        return dict(audit, passed=not blockers, blockers=blockers, limits=limits,
                    method='quintic_bernstein_conservative_bounds')


def moveit_limits(names, settings, urdf):
    """Acceleration is not inferred from URDF velocity or planning scale factors."""
    result = {'velocity': [None]*6, 'acceleration': [None]*6}
    joints = {j.get('name'): j for j in ET.fromstring(urdf).findall('joint')}
    for i, name in enumerate(names):
        entry = settings.get(name, {})
        for key in result:
            candidates = []
            if entry.get('has_'+key+'_limits') is True:
                value = entry.get('max_'+key)
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not np.isfinite(value) or value <= 0:
                    raise ValueError('Invalid MoveIt '+key+' limit for '+name)
                candidates.append(float(value))
            joint = joints.get(name)
            limit = joint.find('limit') if joint is not None else None
            if key == 'velocity' and limit is not None and limit.get('velocity') is not None:
                value = float(limit.get('velocity'))
                if not np.isfinite(value) or value <= 0:
                    raise ValueError('Invalid URDF velocity limit for '+name)
                candidates.append(value)
            result[key][i] = min(candidates) if candidates else None
    return result


def effective_moveit_limits(options, model=None):
    result = {}
    for key in ('velocity', 'acceleration'):
        supplied = options['joint_'+key+'_limits']
        actual = (model or {}).get(key, [None]*6)
        if supplied is not None:
            if len(supplied) != 6 or any(isinstance(x, bool) or not np.isfinite(x) or x <= 0 for x in supplied):
                raise ValueError('Expected six finite positive joint '+key+' limits')
            actual = [min(a, b) if a is not None else b for a, b in zip(actual, supplied)]
        result[key] = actual
    return result


class MoveItBackend:
    def __init__(self, options, curve):
        import actionlib
        import moveit_commander
        import rospy
        from moveit_msgs.msg import ExecuteTrajectoryAction, ExecuteTrajectoryGoal
        from sensor_msgs.msg import JointState
        from trajectory_msgs.msg import JointTrajectoryPoint
        self.subscriber = None
        self.rospy, self.lock = rospy, threading.RLock()
        self.state, self.received, self.sequence = None, None, 0
        self.error, self.sent = None, False
        self.curve, self.options = curve, options
        self.main_sent, self.alignment_sent, self.alignment_curve = False, False, None
        moveit_commander.roscpp_initialize([])
        if not rospy.core.is_initialized():
            rospy.init_node('saved_trajectory_moveit', anonymous=True, disable_signals=True)
        if rospy.get_param('/use_sim_time', False):
            raise ValueError('Real execution requires /use_sim_time=false')
        self.group = moveit_commander.MoveGroupCommander(options['group'],
            robot_description=options['robot_description'], wait_for_servers=options['connect_timeout_s'])
        self.group.set_end_effector_link(options['tip_frame'])
        self.group.set_pose_reference_frame(options['base_frame'])
        self.names = list(self.group.get_active_joints())
        if len(self.names) != 6 or set(self.names) != set(curve.names):
            raise ValueError('MoveIt group does not match trajectory joints')
        self.client = actionlib.SimpleActionClient(options['execute_action'], ExecuteTrajectoryAction)
        if not self.client.wait_for_server(rospy.Duration(options['connect_timeout_s'])) or not callable(self.group.stop):
            raise ValueError('MoveIt execution/cancellation interface unavailable')
        self.goal = ExecuteTrajectoryGoal()
        fill_joint_trajectory(curve, self.goal.trajectory.joint_trajectory, JointTrajectoryPoint, rospy.Duration)
        self.subscriber = rospy.Subscriber(options['joint_states'], JointState, self._joints, queue_size=1)

    def limits(self):
        return moveit_limits(self.curve.names, self.rospy.get_param(self.options['joint_limits_param'], {}),
                             self.rospy.get_param(self.options['robot_description']))

    def _joints(self, msg):
        with self.lock:
            try:
                if len(set(msg.name)) != len(msg.name):
                    raise ValueError('Duplicate joint state names')
                order = [msg.name.index(name) for name in self.curve.names]
                q, dq = ([float(msg.position[i]) for i in order], [float(msg.velocity[i]) for i in order])
                if not np.isfinite(q+dq).all():
                    raise ValueError('Nonfinite joint state')
                self.sequence += 1
                self.state = dict(q=q, dq=dq, stamp=float(msg.header.stamp.to_sec()), sequence=self.sequence)
                self.received = time.monotonic()
            except Exception as error:
                self.error = str(error)

    def snapshot(self):
        with self.lock:
            state = dict(self.state or {})
            stamp_age = self.rospy.Time.now().to_sec()-state.get('stamp', 0.)
            state['age'] = (max(time.monotonic()-self.received, stamp_age)
                            if self.received is not None and state['stamp'] > 0 and stamp_age >= -.01 else float('inf'))
            state['error'] = self.error
        state['action_state'] = self.client.get_state() if self.sent else None
        result = self.client.get_result() if state['action_state'] in MOVEIT_TERMINAL_STATES else None
        state['result_code'] = result.error_code.val if result is not None else None
        return state

    def send(self, curve):
        if curve is not self.curve or self.main_sent:
            raise ValueError('Only the checked trajectory may be sent once')
        self.sent, self.main_sent = True, True
        # MoveGroupCommander.execute uses this same ExecuteTrajectory action.
        self.client.send_goal(self.goal)

    def plan_alignment(self, start, target, cancel):
        planner = MoveItAlignmentPlanner(self, MoveItPoints)
        curve, audit = planner.plan(start, target, cancel)
        if not cancel.is_set():
            self.alignment_curve = curve
        return curve, audit

    def send_alignment(self, curve):
        if curve is not self.alignment_curve or self.alignment_sent or self.main_sent:
            raise ValueError('Only one checked alignment may be sent before the main trajectory')
        from moveit_msgs.msg import ExecuteTrajectoryGoal
        from trajectory_msgs.msg import JointTrajectoryPoint
        goal = ExecuteTrajectoryGoal()
        fill_joint_trajectory(curve, goal.trajectory.joint_trajectory, JointTrajectoryPoint, self.rospy.Duration)
        self.sent, self.alignment_sent = True, True
        self.client.send_goal(goal)

    def stop(self):
        errors = []
        for method in (self.client.cancel_goal, self.group.stop):
            try:
                method()
            except Exception as error:
                errors.append(str(error))
        return errors

    def close(self):
        if self.subscriber is not None:
            self.subscriber.unregister()


def moveit_state_fault(state, options, target=None):
    if state.get('error'):
        return 'invalid_joint_state: '+state['error']
    age = state.get('age', float('inf'))
    if not np.isfinite(age) or not 0 <= age <= options['state_timeout_s']:
        return 'stale_joint_state'
    q, dq = np.asarray(state.get('q', [])), np.asarray(state.get('dq', []))
    if q.shape != (6,) or dq.shape != (6,) or not np.isfinite(np.r_[q, dq]).all():
        return 'invalid_joint_state'
    if target is not None:
        if np.max(abs(q-target)) > options['start_tolerance_rad']:
            return 'joint_position_mismatch'
        if np.max(abs(dq)) > options['stopped_rad_s']:
            return 'robot_not_stopped'
    return None


def moveit_confirm_stop(backend, options, now, sleep, log):
    errors = []
    try:
        baseline = backend.snapshot().get('stamp', 0.)
    except (Exception, KeyboardInterrupt) as error:
        baseline = 0.
        errors.append(str(error) or type(error).__name__)
    try:
        errors.extend(backend.stop() or [])
    except Exception as error:
        errors.append(str(error))
    start, stable, first_stamp = now(), None, None
    while now()-start < options['stop_timeout_s']:
        try:
            state = backend.snapshot()
            log.write(json.dumps(dict(stage='stopping', **state), allow_nan=False)+'\n')
            stopped = (moveit_state_fault(state, options) is None
                and state.get('action_state') in (2, 3, 4, 5, 8)
                and state.get('stamp', 0.) > baseline
                and max(abs(x) for x in state['dq']) <= options['stopped_rad_s'])
            if stopped:
                if stable is None:
                    stable, first_stamp = now(), state['stamp']
                if now()-stable >= options['settle_s'] and state['stamp'] > first_stamp:
                    return dict(confirmed=True, elapsed_s=now()-start, errors=errors)
            else:
                stable = None
        except Exception as error:
            stable = None
            errors.append(str(error))
        sleep(options['poll_s'])
    return dict(confirmed=False, elapsed_s=now()-start, errors=errors)


class MoveItOperatorStop(RuntimeError):
    pass


def moveit_operation(command, trajectory, output=None, *, speed_factor=1., sample_points=None, operator=None,
                     options=None, allow_retiming=None, backend_factory=None,
                     now=time.monotonic, sleep=time.sleep):
    if command not in ('inspect', 'check', 'execute') or (operator is not None and command != 'execute'):
        raise ValueError('Invalid operation or keyboard mode')
    opts = dict(MOVEIT_OPTIONS, **(options or {}))
    for key, value in opts.items():
        if isinstance(MOVEIT_OPTIONS[key], float):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not np.isfinite(value) or value <= 0:
                raise ValueError('Expected finite positive '+key)
        if isinstance(MOVEIT_OPTIONS[key], bool) and not isinstance(value, bool):
            raise ValueError('Expected boolean '+key)
    if opts['alignment_velocity_scale'] > 1 or opts['alignment_acceleration_scale'] > 1:
        raise ValueError('Alignment planning scales must not exceed 1')
    path = Path(trajectory).resolve()
    original_bytes = path.read_bytes()
    original = MoveItPoints(json.loads(original_bytes.decode('utf-8'), object_pairs_hook=unique_json_object))
    curve = original.resampled(sample_points).retimed(speed_factor)
    retiming = allow_retiming if allow_retiming is not None else globals().get('ALLOW_RETIMING', False)
    if speed_factor != 1. and not retiming:
        raise ValueError('Full-policy retiming requires a new audit/export')
    if sample_points is not None and not retiming:
        raise ValueError('Full-policy resampling requires a new audit/export')
    def unchanged():
        if path.read_bytes() != original_bytes:
            raise ValueError('trajectory_changed_before_send')

    unchanged()
    report = dict(status='blocked', backend='moveit', points=len(curve.times), joint_names=curve.names,
        trajectory_file=str(path), original_points=len(original.times),
        sampling=dict(mode='uniform_time' if sample_points is not None else 'original',
                      requested_points=sample_points, endpoint_inclusive=True,
                      original_interpolation_audit_applies=sample_points is None),
        original_duration_s=original.duration, commanded_duration_s=curve.duration,
        speed_factor=speed_factor, motion_sent=False, motion_send_attempted=False, blockers=[],
        collision_dynamics_verified=False, hardware_validated=False, keyboard_control=operator is not None,
        source_validation='not_checked_by_generic_executor',
        runtime_validation='plain_json_schema_and_joint_state',
        monitoring='joint_state_and_moveit_action_only', auto_start=opts['auto_start'],
        alignment=dict(status='not_needed', motion_send_attempted=False, motion_sent=False),
        main_motion_send_attempted=False, main_motion_sent=False)
    audit = curve.speed_audit(effective_moveit_limits(opts)) if speed_factor > 1 else None
    if command == 'inspect':
        if audit and not audit['passed']:
            report['blockers'] = audit['blockers']
        report.update(status='blocked' if report['blockers'] else 'offline_checks_passed', speed_limit_audit=audit)
        return report
    if output is None:
        raise ValueError('check/execute requires --out')
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    backend, attempted, planning_cancel = None, False, None

    def check_operator():
        reason = operator.stop_reason() if operator is not None else None
        if reason is not None:
            raise MoveItOperatorStop(reason)

    with (output/'states.jsonl').open('w', encoding='utf-8', buffering=1) as log:
        def snapshot(stage):
            state = backend.snapshot()
            # Stale/missing observations may contain infinity; log it as null.
            clean = {k: None if isinstance(v, float) and not np.isfinite(v) else v for k, v in state.items()}
            log.write(json.dumps(dict(stage=stage, **clean), allow_nan=False)+'\n')
            return state

        def stationary(state, target=None):
            fault = moveit_state_fault(state, opts, target)
            if fault is None and np.max(np.abs(state['dq'])) > opts['stopped_rad_s']:
                fault = 'robot_not_stopped'
            return fault

        def run_goal(motion, stage, send, target):
            nonlocal attempted
            unchanged()
            state = snapshot('before_'+stage)
            fault = stationary(state, motion.q[0])
            if fault:
                raise RuntimeError(fault)
            check_operator()
            unchanged()
            check_operator()
            attempted = True
            report.update(motion_sent=True if report['motion_sent'] is True else None,
                          motion_send_attempted=True, stage=stage)
            record = report['alignment'] if stage == 'alignment' else report
            prefix = '' if stage == 'alignment' else 'main_'
            record[prefix+'motion_send_attempted'] = True
            record[prefix+'motion_sent'] = None
            send(motion)
            record[prefix+'motion_sent'] = True
            report['motion_sent'] = True
            stable, first_stamp = None, None
            while True:
                check_operator()
                state = snapshot(stage)
                check_operator()
                fault = moveit_state_fault(state, opts)
                if fault:
                    raise RuntimeError(fault)
                status = state.get('action_state')
                if status in MOVEIT_TERMINAL_STATES:
                    if status != 3 or state.get('result_code') != 1:
                        raise RuntimeError(stage+'_moveit_execution_failed: '+str(status))
                    fault = stationary(state, target)
                    if fault:
                        raise RuntimeError(stage+'_final_'+fault)
                    if stable is None:
                        stable, first_stamp = now(), state.get('stamp', 0.)
                    if now()-stable >= opts['settle_s'] and state.get('stamp', 0.) > first_stamp:
                        return
                elif status not in (0, 1, 6, 7):
                    raise RuntimeError('invalid_moveit_action_state')
                sleep(opts['poll_s'])
        try:
            check_operator()
            if audit and any(not b.startswith('missing_joint_') for b in audit['blockers']):
                report['blockers'] = audit['blockers']
                return report
            backend = (MoveItBackend if backend_factory is None else backend_factory)(opts, curve)
            if len(backend.names) != 6 or set(backend.names) != set(curve.names):
                raise ValueError('MoveIt group does not match trajectory joints')
            if not callable(getattr(backend, 'stop', None)):
                raise ValueError('MoveIt cancellation interface unavailable')
            if speed_factor > 1:
                audit = curve.speed_audit(effective_moveit_limits(opts, backend.limits()))
                report['speed_limit_audit'] = audit
                if not audit['passed']:
                    report['blockers'] = audit['blockers']
                    return report
            start, stable = now(), None
            while True:
                check_operator()
                state = snapshot('preflight')
                accept_alignment = command == 'execute' and opts['auto_start']
                fault = stationary(state, None if accept_alignment else curve.q[0])
                if fault is None:
                    stable = now() if stable is None else stable
                    if now()-stable >= opts['settle_s']:
                        break
                elif fault == 'joint_position_mismatch' and command == 'check' and opts['auto_start']:
                    fault = stationary(state)
                    if fault is None:
                        report.update(status='alignment_required', blockers=['joint_position_mismatch'],
                            start_joint_error_rad=(np.asarray(state['q'])-curve.q[0]).tolist())
                        report['alignment']['status'] = 'required_not_planned'
                        return report
                    raise RuntimeError(fault)
                elif fault != 'stale_joint_state':
                    raise RuntimeError(fault)
                else:
                    stable = None
                if now()-start > opts['state_timeout_s']+opts['settle_s']:
                    raise RuntimeError(fault or 'preflight_timeout')
                sleep(opts['poll_s'])
            if command == 'check':
                report['status'] = 'read_only_checked'
                return report
            observed_start = np.asarray(state['q']).copy()
            error = float(np.max(abs(observed_start-curve.q[0])))
            report['start_joint_error_rad'] = (observed_start-curve.q[0]).tolist()
            print('Start alignment: '+('required' if error > opts['start_tolerance_rad'] else 'not needed')+
                  '; max joint error = '+format(error, '.6g')+' rad', flush=True)
            if operator is not None:
                operator.arm()
                wait_start = now()
                while True:
                    check_operator()
                    fault = stationary(snapshot('waiting_start'), observed_start)
                    if fault:
                        raise RuntimeError(fault)
                    if operator.start_requested():
                        break
                    sleep(opts['poll_s'])
                report['operator_wait_s'] = now()-wait_start
            unchanged()
            state = snapshot('after_start')
            fault = stationary(state, observed_start)
            if fault:
                raise RuntimeError(fault)
            check_operator()
            observed_start = np.asarray(state['q']).copy()
            if np.max(abs(observed_start-curve.q[0])) > opts['start_tolerance_rad']:
                if not opts['auto_start']:
                    raise RuntimeError('joint_position_mismatch')
                report['alignment']['status'] = 'planning'
                report['stage'] = 'alignment_planning'
                planning_cancel, done, result = alignment_worker(
                    lambda cancel: backend.plan_alignment(observed_start, curve.q[0].copy(), cancel))
                began = now()
                while not done.is_set():
                    check_operator()
                    fault = stationary(snapshot('alignment_planning'), observed_start)
                    if fault:
                        raise RuntimeError(fault)
                    if now()-began > opts['planning_timeout_s']:
                        raise RuntimeError('alignment_planning_timeout')
                    sleep(opts['poll_s'])
                check_operator()
                if 'error' in result:
                    raise RuntimeError('alignment_planning_failed: '+str(result['error']))
                alignment, detail = result['value']
                if (alignment.names != curve.names or np.max(abs(alignment.q[0]-observed_start)) > 1e-6
                        or np.max(abs(alignment.q[-1]-curve.q[0])) > opts['start_tolerance_rad']):
                    raise ValueError('Alignment endpoints/names do not match the checked request')
                report['alignment'].update(detail)
                report['alignment']['status'] = 'planned'
                run_goal(alignment, 'alignment', backend.send_alignment, curve.q[0])
                report['alignment']['status'] = 'completed'
            run_goal(curve, 'main', backend.send, curve.q[-1])
            report.update(status='completed', stage='completed')
            return report
        except MoveItOperatorStop as error:
            report['operator_stop_reason'] = str(error)
            report['status'] = ('operator_stopped' if attempted else 'cancelled_before_start') if str(error) == 'operator_space' else 'fault_latched'
            if str(error) != 'operator_space':
                report['fault'] = str(error)
        except (Exception, KeyboardInterrupt) as error:
            report.update(status='fault_latched', fault=str(error) or type(error).__name__)
        finally:
            if planning_cancel is not None:
                planning_cancel.set()
            if attempted and report['status'] != 'completed':
                try:
                    report['stop'] = moveit_confirm_stop(backend, opts, now, sleep, log)
                except (Exception, KeyboardInterrupt) as error:
                    report['stop'] = dict(confirmed=False, errors=[str(error) or type(error).__name__])
                if not report['stop']['confirmed']:
                    report.update(status='fault_latched', stop_fault='stop_not_confirmed')
            if report['alignment']['status'] in ('planning', 'planned'):
                report['alignment']['status'] = report['status']
                if report.get('fault'):
                    report['alignment']['fault'] = report['fault']
            if backend is not None:
                try:
                    backend.close()
                except Exception as error:
                    report['close_error'] = str(error)
            write_json(output/'run_report.json', report)
    return report


def moveit_main(argv=None):
    parser = argparse.ArgumentParser(description='Standalone ROS 1 MoveIt joint trajectory replay')
    commands = parser.add_subparsers(dest='command', required=True)
    for name in ('inspect', 'check', 'execute'):
        command = commands.add_parser(name, formatter_class=argparse.ArgumentDefaultsHelpFormatter)
        command.add_argument('--trajectory', required=True)
        command.add_argument('--speed-factor', type=float, default=1.)
        command.add_argument('--sample-points', type=int,
            help='Uniform time samples including endpoints; omitted: use every original point')
        for key, default in MOVEIT_OPTIONS.items():
            if isinstance(default, bool):
                command.add_argument('--'+key.replace('_', '-'), dest=key,
                    action='store_true', default=default,
                    help='Plan Cartesian alignment before the main curve if start joints differ')
                command.add_argument('--no-'+key.replace('_', '-'), dest=key, action='store_false',
                    help='Refuse execution unless already at the JSON start')
                continue
            descriptions = dict(connect_timeout_s='Connection wait, independent of state freshness (s)',
                state_timeout_s='Maximum accepted joint-state age (s)',
                planning_timeout_s='Maximum read-only Cartesian planning/audit wait (s)',
                alignment_speed_m_s='Sampled tip translation speed limit for alignment (m/s)',
                alignment_angular_speed_deg_s='Sampled tip angular speed limit for alignment (deg/s)')
            command.add_argument('--'+key.replace('_', '-'), default=default, help=descriptions.get(key),
                **({'nargs': 6, 'type': float} if key.endswith('_limits')
                   else {'type': float} if isinstance(default, float) else {}))
        if name != 'inspect':
            command.add_argument('--out', required=True)
        if name == 'execute':
            command.add_argument('--keyboard', action='store_true')
    args = parser.parse_args(argv)
    try:
        context = KeyboardControl() if getattr(args, 'keyboard', False) else nullcontext(None)
        with context as operator:
            result = moveit_operation(args.command, args.trajectory, getattr(args, 'out', None),
                speed_factor=args.speed_factor, sample_points=args.sample_points, operator=operator,
                options={k: getattr(args, k) for k in MOVEIT_OPTIONS})
        print(json.dumps(result, indent=2, allow_nan=False))
        return 0 if result['status'] in ('offline_checks_passed', 'read_only_checked', 'completed',
                                         'cancelled_before_start', 'operator_stopped') else 2
    except (ValueError, RuntimeError, OSError, KeyError, TypeError, ImportError, ET.ParseError) as error:
        print('MoveIt executor refused: '+str(error))
        return 2


if __name__ == '__main__':
    raise SystemExit(moveit_main())
