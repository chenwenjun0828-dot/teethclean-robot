"""Explicit, injectable UR RTDE transport. No connection at import/construction.

Software E_STOP cannot replace a robot safety stop. SDK calls can block; this
adapter does not claim hard realtime or atomic snapshots across receive getters.
"""
from dataclasses import dataclass, field
import logging
import threading
import time

import numpy as np

from control.hardware.protocol import HardwareState

logger = logging.getLogger(__name__)


def finite_vector(value, count, name):
    result = np.asarray(value, dtype=float)
    if result.shape != (count,) or not np.isfinite(result).all():
        raise ValueError(f'{name} requires {count} finite values')
    return result.copy()


def rotvec_to_matrix(rotvec):
    """UR axis-angle (rad) to R_base_tcp; stable at zero rotation."""
    vector = finite_vector(rotvec, 3, 'rotation vector')
    theta = float(np.linalg.norm(vector))
    if not np.isfinite(theta):
        raise ValueError('Rotation magnitude overflow')
    if theta < 1e-8:
        x, y, z = vector
        skew = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
        return np.eye(3) + skew + .5*skew@skew
    x, y, z = vector/theta
    skew = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    return np.eye(3)+np.sin(theta)*skew+(1.-np.cos(theta))*skew@skew


@dataclass(frozen=True)
class RTDEState(HardwareState):
    tcp_pose: np.ndarray = field(default_factory=lambda: np.zeros(6))
    R_base_tcp: np.ndarray = field(default_factory=lambda: np.eye(3))
    received_monotonic_s: float = 0.
    force_valid: bool = False

    @property
    def q(self):
        return self.joint_position_rad

    @property
    def dq(self):
        return self.joint_velocity_rad_s


class URRTDETransport:
    def __init__(self, host=None, *, control_factory=None, receive_factory=None,
                 wrench_provider=None, stop_timeout_s=5., settle_s=.2,
                 clock=time.monotonic, sleep=time.sleep):
        if not np.isfinite([stop_timeout_s, settle_s]).all() or not 0 < settle_s < stop_timeout_s:
            raise ValueError('Require 0 < settle_s < stop_timeout_s')
        self.host = host
        self._control_factory = control_factory
        self._receive_factory = receive_factory
        self._wrench_provider = wrench_provider
        self._control = self._receive = None
        self._latched = threading.Event()
        self._dispatch_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._stop_generation = 0
        self._stops_inflight = 0
        self._mode = None
        self.stop_reason = ''
        self.stop_errors = []
        self.stop_info = []
        self.stop_unconfirmed = False
        self._servo_stop_ok = False
        self.stop_timeout_s, self.settle_s = stop_timeout_s, settle_s
        self._clock, self._sleep = clock, sleep

    @property
    def emergency_stopped(self):
        return self._latched.is_set()

    def _require_connected(self):
        if (self._control is None or self._receive is None
                or not self._control.isConnected() or not self._receive.isConnected()):
            raise RuntimeError('RTDE transport is not connected')

    def connect(self, host=None):
        if self._control is not None or self._receive is not None:
            raise RuntimeError('RTDE transport already connected; disconnect first')
        target = host if host is not None else self.host
        if not isinstance(target, str) or not target.strip():
            raise ValueError('A robot host is required')
        self.host = target
        control_factory, receive_factory = self._control_factory, self._receive_factory
        if control_factory is None:
            from rtde_control import RTDEControlInterface
            control_factory = RTDEControlInterface
        if receive_factory is None:
            from rtde_receive import RTDEReceiveInterface
            receive_factory = RTDEReceiveInterface
        try:
            self._receive = receive_factory(target)
            self._control = control_factory(target)
            self._require_connected()
        except Exception:
            # A control factory may upload a script during connection. Stop any
            # successfully constructed control before cleaning partial resources.
            self.emergency_stop('RTDE connection failed')
            self._close_interfaces()
            raise
        # A reconnect intentionally does not clear a previous stop latch.

    def read_tcp_offset(self):
        self._require_connected()
        return finite_vector(self._control.getTCPOffset(), 6, 'active TCP offset')

    def inverse_kinematics(self, pose_6d, qnear):
        self._require_connected()
        pose = finite_vector(pose_6d, 6, 'IK pose')
        near = finite_vector(qnear, 6, 'IK seed')
        if not self._control.getInverseKinematicsHasSolution(pose.tolist(), near.tolist()):
            raise ValueError('No IK solution for requested TCP')
        return finite_vector(self._control.getInverseKinematics(pose.tolist(), near.tolist()), 6, 'IK solution')

    def forward_kinematics(self, q, active_tcp):
        self._require_connected()
        joints = finite_vector(q, 6, 'FK joints')
        offset = finite_vector(active_tcp, 6, 'FK active TCP')
        return finite_vector(self._control.getForwardKinematics(joints.tolist(), offset.tolist()), 6, 'FK TCP pose')

    def read_force(self):
        self._require_connected()
        if self._wrench_provider is None:
            raise RuntimeError('No calibrated SI wrench provider configured')
        return finite_vector(self._wrench_provider(), 6, 'SI wrench')

    def read_state(self):
        self._require_connected()
        q = finite_vector(self._receive.getActualQ(), 6, 'q')
        dq = finite_vector(self._receive.getActualQd(), 6, 'dq')
        pose = finite_vector(self._receive.getActualTCPPose(), 6, 'TCP pose')
        timestamp = float(self._receive.getTimestamp())
        if not np.isfinite(timestamp) or timestamp < 0:
            raise ValueError('Invalid robot timestamp')
        rotation = rotvec_to_matrix(pose[3:])
        matrix = np.eye(4)
        matrix[:3, :3], matrix[:3, 3] = rotation, pose[:3]
        force_valid = self._wrench_provider is not None
        wrench = self.read_force() if force_valid else np.full(6, np.nan)
        return RTDEState(time_s=timestamp, joint_position_rad=q, joint_velocity_rad_s=dq,
                         tcp_pose_m=matrix, wrench_N_m=wrench, connected=True,
                         tcp_pose=pose, R_base_tcp=rotation,
                         received_monotonic_s=self._clock(), force_valid=force_valid)

    def _motion(self, mode, method, *args):
        with self._dispatch_lock:
            self._require_connected()
            if self.emergency_stopped:
                raise RuntimeError('E_STOP latched: '+self.stop_reason)
            self._mode = mode
            try:
                result = getattr(self._control, method)(*args)
                if result is not True:
                    raise RuntimeError(method+' was not accepted')
            except Exception:
                self.emergency_stop(method+' failed')
                raise
            # A concurrently requested stop is never delayed by this dispatch
            # lock. Reassert it if an SDK call was still in flight at that time.
            if self.emergency_stopped:
                self._stop_motion()
                raise RuntimeError('E_STOP requested during '+method)
            return result

    def move_j(self, q_target, speed=.1, accel=.2):
        q = finite_vector(q_target, 6, 'move_j target')
        if not np.isfinite([speed, accel]).all() or min(speed, accel) <= 0:
            raise ValueError('Positive finite move_j speed/acceleration required')
        return self._motion('moveJ', 'moveJ', q.tolist(), speed, accel, True)

    def _servo(self, method, target, dt, lookahead_time, gain):
        values = finite_vector(target, 6, method+' target')
        if (not np.isfinite([dt, lookahead_time, gain]).all() or dt <= 0
                or not .03 <= lookahead_time <= .2 or not 100 <= gain <= 2000):
            raise ValueError('Invalid servo period, lookahead (0.03..0.2 s), or gain (100..2000)')
        # speed/acceleration are unused by these SDK servo methods.
        return self._motion(method, method, values.tolist(), 0., 0., dt, lookahead_time, gain)

    def servo_l(self, pose_6d, dt=.008, lookahead_time=.1, gain=300):
        return self._servo('servoL', pose_6d, dt, lookahead_time, gain)

    def servo_j(self, q_target, dt=.008, lookahead_time=.1, gain=300):
        return self._servo('servoJ', q_target, dt, lookahead_time, gain)

    def command_joint_position(self, position_rad):
        return self.servo_j(position_rad)

    def command_joint_velocity(self, velocity_rad_s):
        raise NotImplementedError('Joint velocity commands are outside this transport scope')

    def _robot_is_stationary(self):
        try:
            if self._receive is None or not self._receive.isConnected():
                return False
            dq = finite_vector(self._receive.getActualQd(), 6, 'stop dq')
            return bool(np.max(np.abs(dq)) < .01)
        except Exception:
            return False

    def _record_stop_rejection(self, name, exc, errors):
        message = name+': '+str(exc)
        if name in ('stopL', 'stopScript') and self._servo_stop_ok and self._robot_is_stationary():
            self.stop_info.append(message)
            logger.info('redundant %s rejected while stationary after servoStop: %s', name, exc)
            return
        errors.append(message)

    def _stop_motion(self):
        errors = []
        if self._control is not None:
            try:
                if self._control.servoStop() is not True:
                    raise RuntimeError('stop was not accepted')
                self._servo_stop_ok = True
            except Exception as exc:
                self._servo_stop_ok = False
                errors.append('servoStop: '+str(exc))
            for name in ('stopL',) + (('stopJ',) if self._mode == 'moveJ' else ()):
                try:
                    if getattr(self._control, name)() is not True:
                        raise RuntimeError('stop was not accepted')
                except Exception as exc:
                    self._record_stop_rejection(name, exc, errors)
        self.stop_errors.extend(errors)
        return errors

    def emergency_stop(self, reason):
        with self._state_lock:  # short state update only; no SDK call under this lock
            self._stop_generation += 1
            self._stops_inflight += 1
            self._latched.set()
            self.stop_reason = str(reason)
            self.stop_unconfirmed = True
        try:
            errors = self._stop_motion()
            return self._control is not None and not errors
        finally:
            with self._state_lock:
                self._stops_inflight -= 1

    def _confirm_stopped(self):
        self._require_connected()
        deadline = self._clock()+self.stop_timeout_s
        last_timestamp = float(self._receive.getTimestamp())
        if not np.isfinite(last_timestamp):
            return False
        stable_since = None
        last_fresh = self._clock()
        while self._clock() < deadline:
            self._sleep(.008)
            self._require_connected()
            timestamp = float(self._receive.getTimestamp())
            now = self._clock()
            if not np.isfinite(timestamp) or timestamp < last_timestamp:
                return False
            if timestamp == last_timestamp:
                if now-last_fresh > .03:
                    return False
                continue
            if now-last_fresh > .03:
                return False
            last_timestamp, last_fresh = timestamp, now
            dq = finite_vector(self._receive.getActualQd(), 6, 'stop dq')
            tcp_speed = finite_vector(self._receive.getActualTCPSpeed(), 6, 'stop TCP speed')
            if np.max(np.abs(dq)) < .01 and np.linalg.norm(tcp_speed[:3]) < .001:
                if stable_since is None:
                    stable_since = now
                if now-stable_since >= self.settle_s:
                    return True
            else:
                stable_since = None
        return False

    def reset_emergency_stop(self):
        self._require_connected()
        if not self._dispatch_lock.acquire(blocking=False):
            raise RuntimeError('Cannot reset while a motion call is in flight')
        try:
            with self._state_lock:
                generation = self._stop_generation
                if self._stops_inflight:
                    raise RuntimeError('Cannot reset while a stop call is in flight')
            if self.stop_errors or not self._confirm_stopped():
                raise RuntimeError('Cannot reset: stop_unconfirmed or unresolved stop error')
            with self._state_lock:
                if generation != self._stop_generation or self.stop_errors or self._stops_inflight:
                    raise RuntimeError('Cannot reset: a new stop was requested during confirmation')
                self.stop_unconfirmed = False
                self.stop_reason = ''
                self._latched.clear()
        finally:
            self._dispatch_lock.release()

    def _close_interfaces(self):
        errors = []
        if self._control is not None:
            try:
                if self._control.stopScript() is not True:
                    raise RuntimeError('stopScript was not accepted')
            except Exception as exc:
                self._record_stop_rejection('stopScript', exc, errors)
        for name in ('_control', '_receive'):
            interface = getattr(self, name)
            if interface is not None:
                try:
                    interface.disconnect()
                except Exception as exc:
                    errors.append(name+' disconnect: '+str(exc))
                setattr(self, name, None)
        self.stop_errors.extend(errors)
        return errors

    def disconnect(self):
        if self._control is None and self._receive is None:
            return
        self.emergency_stop('disconnect')
        try:
            confirmed = self._confirm_stopped()
            if self._dispatch_lock.locked():
                confirmed = False
        except Exception as exc:
            confirmed = False
            self.stop_errors.append('stop feedback: '+str(exc))
        self._close_interfaces()
        self.stop_unconfirmed = not confirmed or bool(self.stop_errors)
        if self.stop_unconfirmed:
            raise RuntimeError('stop_unconfirmed: '+('; '.join(self.stop_errors) or 'no fresh stopped feedback'))
