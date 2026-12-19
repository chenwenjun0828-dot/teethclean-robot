"""Protected, injectable single-run force loop. CLI construction never moves a robot."""
import argparse
from dataclasses import asdict, dataclass
import gc
import hashlib
import json
from pathlib import Path
import sys
import threading
import time

import numpy as np
from scipy.spatial.transform import Rotation

from control.hardware import KunweiForceSensor
from control.hardware.standalone_keyboard import KeyboardControl
from .admittance_core import AdmittanceConfig, RealAdmittanceCore
from .gravity_comp import GravityCompensator, rotation_matrix
from .loop_logging import LoopLogger
from .safety_guard import SafetyGuard
from .trajectory_loader import TrajectoryLoader
from .ur_rtde_transport import URRTDETransport, finite_vector, rotvec_to_matrix


class RunStopped(RuntimeError):
    def __init__(self, reason, status='E_STOP'):
        super().__init__(reason)
        self.status = status


@dataclass(frozen=True)
class RunnerConfig:
    rate_hz: float = 125.
    target_force_N: float = 0.
    emergency_force_N: float = 3.5
    air_lift_m: float = 0.
    t_start: float = 0.
    t_end: float = None
    speed_scale: float = .25
    unloaded_force_N: float = .2
    precheck_s: float = .5
    alignment_timeout_s: float = 30.
    stall_timeout_s: float = 5.
    max_run_s: float = None

    def __post_init__(self):
        for key, value in asdict(self).items():
            if value is None and key in ('t_end', 'max_run_s'):
                continue
            if isinstance(value, bool) or not np.isfinite(value):
                raise ValueError(key+' must be finite')
        if (self.rate_hz < 50 or self.target_force_N < 0 or self.emergency_force_N <= 0
                or self.air_lift_m < 0 or self.t_start < 0 or not 0 < self.speed_scale <= 1
                or min(self.unloaded_force_N, self.precheck_s, self.alignment_timeout_s, self.stall_timeout_s) <= 0
                or (self.max_run_s is not None and self.max_run_s <= 0)
                or (self.t_end is not None and self.t_end <= self.t_start)
                or (self.target_force_N > 0 and self.air_lift_m != 0)):
            raise ValueError('Invalid runner limits, time slice or contact/air combination')
        AdmittanceConfig(target_force_N=self.target_force_N)
        if self.target_force_N >= self.emergency_force_N:
            raise ValueError('Force target must be below emergency force')


def _max_displacement_m(execution):
    if 'max_displacement_m' not in execution:
        return .003
    value = execution['max_displacement_m']
    if isinstance(value, bool) or not np.isfinite(value) or value <= 0:
        raise ValueError('max_displacement_m must be positive and finite')
    return float(value)


def _unit(value, name):
    vector = finite_vector(value, 3, name)
    if not np.isclose(np.linalg.norm(vector), 1., rtol=0, atol=1e-8):
        raise ValueError(name+' must be a unit vector')
    return vector


def _pose6(position, rotation, previous=None):
    vector = Rotation.from_matrix(rotation).as_rotvec()
    angle = np.linalg.norm(vector)
    if previous is not None and angle > 1e-10:
        axis = vector/angle
        # Equivalent rotations, nearest the last sent representation at pi/2pi.
        candidates = [vector+axis*(2*np.pi*k) for k in range(-2, 3)]
        vector = min(candidates, key=lambda v: np.linalg.norm(v-previous[3:]))
    return np.r_[position, vector]


def _rotation_error(a, b):
    return float(np.linalg.norm(Rotation.from_matrix(a.T@b).as_rotvec()))


def _window_pose_motion(samples, window_s=.2):
    """Return windowed TCP speed, or None until the pose history covers window_s."""
    if len(samples) < 2:
        return None
    t_end, pose_end = samples[-1]
    start = 0
    while start+1 < len(samples) and t_end-samples[start+1][0] >= window_s-1e-12:
        start += 1
    t_start, pose_start = samples[start]
    span = t_end-t_start
    if span < window_s-1e-12:
        return None
    window = samples[start:]
    lin_speed = float(np.linalg.norm(pose_end[:3]-pose_start[:3])/span)
    rot_start = rotvec_to_matrix(pose_start[3:])
    ang_speed = _rotation_error(rot_start, rotvec_to_matrix(pose_end[3:]))/span
    pos_span = max(float(np.linalg.norm(pose[:3]-pose_start[:3])) for _, pose in window)
    ang_span = max(_rotation_error(rot_start, rotvec_to_matrix(pose[3:])) for _, pose in window)
    return lin_speed, ang_speed, pos_span, ang_span


STATUS_PERIOD_S = .15
SERVO_BANNER = '>>> SERVO RUNNING: 可轻推手柄，按空格停止 <<<'
PHASE_LABELS = {
    'precheck': 'PRECHECK',
    'waiting_start': 'PRECHECK',
    'alignment_check': 'ALIGN',
    'alignment': 'ALIGN',
    'servo': 'SERVO',
}


class RealForceRunner:
    def __init__(self, *, transport, sensor, trajectory, compensator, gravity_calib,
                 execution_config, out, config=None, core=None, guard=None, keyboard=None,
                 clock=time.monotonic, wait=time.sleep, logger_factory=LoopLogger, mock_mode=False,
                 deadband_override_N=None, auto_start=False, status_stream=None):
        self.transport, self.sensor = transport, sensor
        self.trajectory, self.comp = trajectory, compensator
        self.gravity_calib = Path(gravity_calib)
        self.execution = execution_config
        self.out, self.config = Path(out), config or RunnerConfig()
        self.core = core or RealAdmittanceCore(AdmittanceConfig(
            target_force_N=self.config.target_force_N,
            max_displacement_m=_max_displacement_m(self.execution)))
        self.guard = guard or SafetyGuard(emergency_force_N=self.config.emergency_force_N)
        if self.core.config.target_force_N != self.config.target_force_N:
            raise ValueError('Injected core force target differs from runner')
        if (self.guard.emergency_force_N != self.config.emergency_force_N
                or self.guard.max_force_age_s > .03 or self.guard.max_step_m > .0003):
            raise ValueError('Injected guard must retain runner force/age/step limits')
        self.keyboard, self.clock, self.wait = keyboard, clock, wait
        self.logger_factory, self.mock_mode = logger_factory, mock_mode
        if deadband_override_N is not None and (isinstance(deadband_override_N, bool)
                                                or not np.isfinite(deadband_override_N)
                                                or deadband_override_N < 0):
            raise ValueError('deadband_override_N must be finite and nonnegative')
        self.deadband_override_N = None if deadband_override_N is None else float(deadband_override_N)
        if auto_start and keyboard is None:
            raise ValueError('--auto-start requires --keyboard')
        self.auto_start = bool(auto_start)
        self.status_stream = sys.stderr if status_stream is None else status_stream
        self._status_lock = threading.Lock()
        self._status = None
        self._status_stop = threading.Event()
        self._status_thread = None
        self._used = False
        self._row = {}
        self._last_robot_time = self._last_robot_fresh = None
        self._last_force_stamp = None
        self._filtered = None
        self._previous_force_stamp = None
        self._last_read_clock = None
        self._interval_warn_streak = 0
        self._read_warn_streak = 0
        self._compute_warn_streak = 0
        self._cycle_warn_streak = 0
        self._deadline_warn_streak = 0
        self._stats = {'peak_raw_force_N': None, 'peak_external_force_N': None, 'max_sample_age_s': None,
                       'servo_commands': 0, 'servo_attempts': 0, 'limited_steps': 0, 'period_count': 0,
                       'max_period_s': 0., 'overruns': 0, 'interval_warn_count': 0,
                       'read_warn_count': 0, 'compute_warn_count': 0, 'cycle_warn_count': 0,
                       'deadline_warn_count': 0}

    def _prepare(self):
        e, c = self.execution, self.config
        source_path = self.trajectory.source_path
        source_bytes = source_path.read_bytes()
        source = json.loads(source_bytes)
        calib_bytes = self.gravity_calib.read_bytes()
        self.hashes = {'trajectory_sha256': hashlib.sha256(source_bytes).hexdigest(),
                       'gravity_calib_sha256': hashlib.sha256(calib_bytes).hexdigest()}
        if any(e.get(key) != value for key, value in self.hashes.items()):
            raise ValueError('Input hash does not match reviewed execution configuration')
        if e.get('mode') != ('air' if c.target_force_N == 0 else 'contact'):
            raise ValueError('Execution mode does not match force target')
        for key in ('reviewed_by', 'coordinate_evidence', 'tcp_evidence', 'entry_path_evidence'):
            if not isinstance(e.get(key), str) or not e[key].strip():
                raise ValueError('Missing execution review: '+key)
        if e.get('synthetic_test_data', False) and not self.mock_mode:
            raise ValueError('Synthetic data cannot authorize CLI hardware execution')
        gates = source.get('source', {})
        for record in (source, gates):
            if (record.get('simulation_only') is True or record.get('robot_execution_allowed') is False
                    or record.get('execution_ready') is False or record.get('check_mode') == 'geometry_only'):
                raise ValueError('Trajectory source explicitly prohibits hardware execution')
        if (gates.get('robot_execution_allowed') is not True or gates.get('execution_ready') is not True
                or gates.get('simulation_only') is not False):
            raise ValueError('Missing source execution readiness; external config cannot override it')
        # Reload a consistent file snapshot rather than trust previously loaded
        # arrays whose source may have changed since construction.
        self.trajectory = TrajectoryLoader(source_path)
        if source_path.read_bytes() != source_bytes:
            raise ValueError('Trajectory changed while loading')
        original = GravityCompensator.load(self.gravity_calib)
        expected_deadband = original.deadband_N if self.deadband_override_N is None else self.deadband_override_N
        if (self.gravity_calib.read_bytes() != calib_bytes or
                any(not np.array_equal(getattr(original, key), getattr(self.comp, key))
                    for key in ('force_bias_sensor', 'g_world', 'R_flange_sensor', 'filter_order', 'cutoff_hz'))
                or self.comp.deadband_N != expected_deadband):
            raise ValueError('Injected compensation does not match calibrated input')
        # Reuse the authoritative compensator with filtering/deadband disabled
        # for hard guards; do not maintain a second copy of the gravity equation.
        self.unfiltered_comp = GravityCompensator(self.comp.force_bias_sensor, g_world=self.comp.g_world,
                                                  R_flange_sensor=self.comp.R_flange_sensor)
        end = self.trajectory.duration if c.t_end is None else c.t_end
        self.trajectory = self.trajectory.slice(c.t_start, end)
        if self.trajectory.sample(0.)['tcp_pose'] is None:
            raise ValueError('servoL requires tcp_pose; joint-only trajectories are unsupported')
        if self.trajectory.tcp_reference_frame != 'planning_world':
            raise ValueError('Runner requires explicit planning_world TCP references')
        transform = np.asarray(e.get('T_base_planning_world'), dtype=float)
        if transform.shape != (4, 4) or not np.isfinite(transform).all() or not np.allclose(transform[3], [0, 0, 0, 1]):
            raise ValueError('Invalid world-to-base transform')
        self.R_base_world = rotation_matrix(transform[:3, :3])
        self.translation = transform[:3, 3].copy()
        self.R_flange_tcp = rotation_matrix(e.get('R_flange_tcp'))
        self.expected_tcp = finite_vector(e.get('active_tcp_offset'), 6, 'active TCP offset')
        if _rotation_error(rotvec_to_matrix(self.expected_tcp[3:]), self.R_flange_tcp) > 1e-8:
            raise ValueError('TCP offset and R_flange_tcp disagree')
        self.force_scale = float(e.get('force_scale_to_n', np.nan))
        self.torque_scale = float(e.get('torque_scale_to_nm', np.nan))
        self.max_entry_distance = float(e.get('max_entry_distance_m', np.nan))
        if not np.isfinite([self.force_scale, self.torque_scale, self.max_entry_distance]).all() or min(self.force_scale, self.torque_scale, self.max_entry_distance) <= 0:
            raise ValueError('Explicit positive device scales/entry distance required')
        self.lift = np.zeros(3)
        if c.air_lift_m:
            self.lift = c.air_lift_m*_unit(e.get('lift_direction_base'), 'lift direction')
        if c.target_force_N == 0:
            self.normal_base = _unit(e.get('normal_base'), 'air normal')
            self.normals = None
        else:
            reference = e.get('normal_reference', {})
            if not reference.get('source_evidence') or reference.get('frame') != 'planning_world':
                raise ValueError('Contact normals require perception provenance and planning_world frame')
            self.normal_times = np.asarray(reference.get('times_s'), dtype=float)
            self.normals = np.asarray(reference.get('vectors'), dtype=float)
            if (self.normal_times.ndim != 1 or len(self.normal_times) < 2
                    or self.normals.shape != (len(self.normal_times), 3)
                    or not np.isfinite(self.normal_times).all() or np.any(np.diff(self.normal_times) <= 0)
                    or self.normal_times[0] > self.trajectory.source_start_s
                    or self.normal_times[-1] < self.trajectory.source_start_s+self.trajectory.duration):
                raise ValueError('Invalid contact normal time coverage')
            for normal in self.normals:
                _unit(normal, 'contact normal')
            if np.any(np.sum(self.normals[:-1]*self.normals[1:], axis=1) < np.cos(np.deg2rad(15))):
                raise ValueError('Discontinuous/flipped contact normal reference')
        self.runtime_budget = c.max_run_s or (self.trajectory.duration/c.speed_scale*5+30.)

    def _normal(self, t):
        if self.normals is None:
            return self.normal_base.copy()
        source_t = self.trajectory.source_start_s+t
        normal = np.array([np.interp(source_t, self.normal_times, self.normals[:, axis]) for axis in range(3)])
        normal /= np.linalg.norm(normal)
        return self.R_base_world@normal

    def _nominal(self, t, previous=None):
        sample = self.trajectory.sample(t, interpolation='quintic')
        pose = sample['tcp_pose']
        position = self.R_base_world@pose[:3]+self.translation+self.lift
        rotation = self.R_base_world@Rotation.from_quat(pose[3:]).as_matrix()
        return _pose6(position, rotation, previous)

    def _check_keyboard(self):
        if self.keyboard is not None:
            reason = self.keyboard.stop_reason()
            if reason:
                raise RunStopped(reason)

    def _log(self, **updates):
        self._row.update(updates)
        self.logger.write(self._row.copy())
        self._publish_status()

    def _publish_status(self):
        row = self._row
        phase = PHASE_LABELS.get(row.get('phase'), str(row.get('phase') or ''))
        force = row.get('force_base_N')
        raw = row.get('raw_si')
        snapshot = {
            'phase': phase,
            't': row.get('virtual_time_s'),
            'force': None if force is None else np.asarray(force, dtype=float).copy(),
            'raw_norm': None if raw is None else float(np.linalg.norm(np.asarray(raw, dtype=float)[:3])),
            'fn': row.get('normal_force_N'),
            'torque': None if raw is None else np.asarray(raw, dtype=float)[3:].copy(),
        }
        with self._status_lock:
            self._status = snapshot

    def _format_status_line(self, snapshot):
        def vec(values):
            if values is None:
                return '[n/a, n/a, n/a]'
            return '['+', '.join(f'{float(v):+.3f}' for v in values)+']'

        t = snapshot.get('t')
        t_text = 'n/a' if t in (None, '') else f'{float(t):.3f}'
        fn = snapshot.get('fn')
        fn_text = 'n/a' if fn in (None, '') else f'{float(fn):+.3f}'
        raw = snapshot.get('raw_norm')
        raw_text = 'n/a' if raw is None else f'{float(raw):.3f}'
        return (f"{snapshot.get('phase', '')} t={t_text} "
                f"F={vec(snapshot.get('force'))} N "
                f"M={vec(snapshot.get('torque'))} Nm "
                f"Fn={fn_text} ||F_raw||={raw_text}")

    def _write_status_line(self):
        with self._status_lock:
            snapshot = None if self._status is None else dict(self._status)
        if snapshot is None:
            return
        line = self._format_status_line(snapshot)
        self.status_stream.write('\r'+line+' '*8)
        self.status_stream.flush()

    def _status_loop(self):
        try:
            while not self._status_stop.wait(STATUS_PERIOD_S):
                self._write_status_line()
        except Exception:
            pass
        finally:
            try:
                self.status_stream.write('\n')
                self.status_stream.flush()
            except Exception:
                pass

    def _start_status_display(self):
        self._status_stop.clear()
        self._status_thread = threading.Thread(target=self._status_loop, name='force-status', daemon=True)
        self._status_thread.start()

    def _stop_status_display(self):
        self._status_stop.set()
        thread = self._status_thread
        if thread is not None:
            thread.join(timeout=1.)
            self._status_thread = None

    def _check_dual_timing(self, elapsed, warn_key, streak_name, over_30_reason, consecutive_reason):
        if elapsed < 0 or elapsed > .03+1e-9:
            raise RunStopped(over_30_reason)
        if elapsed > .02+1e-9:
            self._stats[warn_key] += 1
            streak = getattr(self, streak_name)+1
            setattr(self, streak_name, streak)
            if streak >= 2:
                raise RunStopped(consecutive_reason)
        else:
            setattr(self, streak_name, 0)

    def _observe(self, phase):
        try:
            return self._observe_checked(phase)
        except (ValueError, TypeError, KeyError, ConnectionError) as exc:
            raise RunStopped('Invalid observation: '+str(exc)) from exc

    def _observe_checked(self, phase):
        self._row = {'phase': phase, 'monotonic_s': self.clock(), 'sent': False}
        self.logger.check()
        self._check_keyboard()
        began = self.clock()
        state = self.transport.read_state()
        sample = self.sensor.get_latest_sample()
        now = self.clock()
        self._check_dual_timing(now-began, 'read_warn_count', '_read_warn_streak',
                                'state/force read exceeded 30 ms',
                                'consecutive state/force reads exceeded 20 ms')
        if self._last_read_clock is not None:
            period = now-self._last_read_clock
            self._stats['period_count'] += 1
            self._stats['max_period_s'] = max(period, self._stats['max_period_s'])
            if period < 0 or period > .03+1e-9:
                raise RunStopped('observation interval exceeded 30 ms')
            if period > .02+1e-9:
                self._stats['interval_warn_count'] += 1
                self._interval_warn_streak += 1
                if self._interval_warn_streak >= 2:
                    raise RunStopped('consecutive observation intervals exceeded 20 ms')
            else:
                self._interval_warn_streak = 0
        self._last_read_clock = now
        if not state.connected:
            raise RunStopped('Robot disconnected')
        q = finite_vector(state.q, 6, 'state q')
        dq = finite_vector(state.dq, 6, 'state dq')
        pose = finite_vector(state.tcp_pose, 6, 'state TCP')
        rotation = rotation_matrix(state.R_base_tcp)
        if _rotation_error(rotation, rotvec_to_matrix(pose[3:])) > 1e-8:
            raise RunStopped('Robot pose/rotation inconsistent')
        stamp = float(state.time_s)
        if not np.isfinite(stamp) or stamp < 0 or (self._last_robot_time is not None and stamp < self._last_robot_time):
            raise RunStopped('Invalid/backward robot timestamp')
        if stamp != self._last_robot_time:
            self._last_robot_time, self._last_robot_fresh = stamp, now
        elif now-self._last_robot_fresh > .03:
            raise RunStopped('Robot state stream stale')
        self._row.update(robot_time_s=stamp, actual_tcp=pose, q=q, dq=dq)
        if sample is None:
            raise RunStopped('No force sample')
        self._row['raw_device'] = sample.get('wrench')
        raw_device = finite_vector(sample['wrench'], 6, 'raw device wrench')
        sample_stamp = float(sample['timestamp_monotonic_s'])
        age = now-sample_stamp
        self._row.update(raw_device=raw_device, sample_time_s=sample_stamp, sample_age_s=age)
        if (not np.isfinite(sample_stamp) or (self._previous_force_stamp is not None
                                            and sample_stamp < self._previous_force_stamp)):
            raise RunStopped('Invalid/backward force timestamp')
        self._previous_force_stamp = sample_stamp
        raw_si = raw_device*np.r_[[self.force_scale]*3, [self.torque_scale]*3]
        sensor_rotation = rotation@self.R_flange_tcp.T@self.comp.R_flange_sensor
        # Unfiltered gravity compensation for emergency checks. No filter state
        # is advanced until the frame has passed the independent guard.
        external = self.unfiltered_comp.compensate(raw_si[:3], sensor_rotation)
        compensated = np.r_[external, raw_si[3:]]  # torque remains uncompensated
        self._row.update(raw_si=raw_si, force_unfiltered_base_N=external)
        for key, value in (('peak_raw_force_N', np.linalg.norm(raw_si[:3])),
                           ('peak_external_force_N', np.linalg.norm(external)), ('max_sample_age_s', age)):
            if np.isfinite(value):
                previous = self._stats[key]
                self._stats[key] = float(value) if previous is None else max(previous, float(value))
        decision = self.guard.check_and_limit(raw_wrench=raw_si, compensated_wrench=compensated,
            sample_age_s=age, previous_offset_m=0., requested_offset_m=0.,
            previous_position_m=pose[:3], requested_position_m=pose[:3])
        if not decision['send_allowed']:
            raise RunStopped(decision['reason'])
        if sample_stamp != self._last_force_stamp:
            filter_dt = 1/self.config.rate_hz if self._last_force_stamp is None else sample_stamp-self._last_force_stamp
            self._filtered = self.comp.compensate(raw_si[:3], sensor_rotation, dt=filter_dt)
            self._last_force_stamp = sample_stamp
        self._row['force_base_N'] = self._filtered
        return state, raw_si, compensated, self._filtered.copy(), age

    def _wait_tick(self, deadline):
        now = self.clock()
        overrun = max(0., now-deadline)
        if overrun:
            self._stats['overruns'] += 1
        self._row['overrun_s'] = overrun
        self._check_dual_timing(max(0., now-deadline), 'deadline_warn_count', '_deadline_warn_streak',
                                'Control deadline exceeded 30 ms',
                                'consecutive control deadlines exceeded 20 ms')
        if now < deadline:
            self.wait(deadline-now)
            self._check_keyboard()
            return deadline
        self._check_keyboard()
        # Rebase after a late tick so the next deadline is now+dt, without catching up.
        return now if now > deadline else deadline

    def _precheck(self):
        stable = None
        deadline = self.clock()+3.+self.config.precheck_s
        tick = self.clock()
        while self.clock() < deadline:
            if self.sensor.get_latest_sample() is None and stable is None and self.clock() < deadline-self.config.precheck_s:
                self._check_keyboard()
                tick += 1/self.config.rate_hz
                tick = self._wait_tick(tick)
                continue
            state, _, compensated, _, _ = self._observe('precheck')
            if np.linalg.norm(compensated[:3]) > self.config.unloaded_force_N:
                raise RunStopped('Unloaded residual force exceeds threshold', 'rejected')
            if np.max(np.abs(state.dq)) >= .01:
                raise RunStopped('Robot is not stationary before entry', 'rejected')
            if stable is None:
                stable = self.clock()
            self._log()
            if self.clock()-stable >= self.config.precheck_s:
                return
            tick += 1/self.config.rate_hz
            tick = self._wait_tick(tick)
        raise RunStopped('Sensor readiness timeout', 'rejected')

    def _wait_start(self):
        if self.keyboard is None:
            return
        if self.auto_start:
            self.keyboard.armed = True
            print('Auto-start enabled; Space stops this run (no resume).',
                  file=self.status_stream, flush=True)
            self._check_keyboard()
            return
        self.keyboard.arm()
        began = self.clock()
        tick = began
        while not self.keyboard.start_requested():
            if self.clock()-began > self.runtime_budget:
                raise RunStopped('Start wait timed out', 'rejected')
            state, _, compensated, _, _ = self._observe('waiting_start')
            if np.linalg.norm(compensated[:3]) > self.config.unloaded_force_N or np.max(np.abs(state.dq)) >= .01:
                raise RunStopped('Readiness lost while waiting for S', 'rejected')
            self._log()
            tick += 1/self.config.rate_hz
            tick = self._wait_tick(tick)
        self._check_keyboard()
        # Full readiness must still hold after the operator starts.
        self._precheck()

    def _align(self):
        first = self._nominal(0.)
        # Phase switch from the last precheck/wait observe is not an 8 ms loop tick.
        # Keep force-age, single-read and force e-stop checks on this first sample.
        self._last_read_clock = None
        self._interval_warn_streak = 0
        state, _, _, _, _ = self._observe('alignment_check')
        current = state.tcp_pose.copy()
        active = finite_vector(self.transport.read_tcp_offset(), 6, 'active TCP')
        if (np.linalg.norm(active[:3]-self.expected_tcp[:3]) > 1e-6
                or _rotation_error(rotvec_to_matrix(active[3:]), self.R_flange_tcp) > 1e-6):
            raise RunStopped('Active TCP differs from reviewed calibration', 'rejected')
        near = self.trajectory.sample(0., 'quintic')['positions']
        q = finite_vector(self.transport.inverse_kinematics(first, near), 6, 'entry IK')
        if np.max(np.abs(q-near)) > .2:
            raise RunStopped('Entry IK changed joint branch', 'rejected')
        fk = finite_vector(self.transport.forward_kinematics(q, active), 6, 'entry FK')
        if (np.linalg.norm(fk[:3]-first[:3]) > .0005 or
                _rotation_error(rotvec_to_matrix(fk[3:]), rotvec_to_matrix(first[3:])) > np.deg2rad(.5)):
            raise RunStopped('Entry FK does not match transformed/lifted TCP', 'rejected')
        if np.linalg.norm(first[:3]-current[:3]) > self.max_entry_distance:
            raise RunStopped('Entry distance exceeds reviewed allowance', 'rejected')
        # TCP/IK/FK queries are not 8 ms loop ticks. Refresh guards before moveJ.
        self._last_read_clock = None
        self._interval_warn_streak = 0
        self._observe('alignment_check')
        self._check_keyboard()
        self.summary['move_j_attempted'] = True
        if self.transport.move_j(q, speed=.1, accel=.2) is not True:
            raise RunStopped('moveJ not accepted')
        self.summary['move_j_sent'] = True
        # moveJ is a blocking phase switch; the next observe starts the alignment loop.
        self._last_read_clock = None
        self._interval_warn_streak = 0
        stable = None
        began = tick = self.clock()
        travelled = 0.
        last = current[:3]
        while self.clock()-began <= self.config.alignment_timeout_s:
            state, _, _, _, _ = self._observe('alignment')
            travelled += float(np.linalg.norm(state.tcp_pose[:3]-last))
            last = state.tcp_pose[:3].copy()
            if travelled > self.max_entry_distance:
                raise RunStopped('Actual entry travel exceeds reviewed allowance')
            reached = (np.max(np.abs(state.q-q)) < .01 and np.max(np.abs(state.dq)) < .01
                       and np.linalg.norm(state.tcp_pose[:3]-first[:3]) < .0005
                       and _rotation_error(state.R_base_tcp, rotvec_to_matrix(first[3:])) < np.deg2rad(.5))
            stable = (self.clock() if stable is None else stable) if reached else None
            self._log()
            if stable is not None and self.clock()-stable >= .2:
                return state, first
            tick += 1/self.config.rate_hz
            tick = self._wait_tick(tick)
        raise RunStopped('Entry alignment timed out')

    def _servo(self, state, first):
        gc.disable()
        try:
            self._servo_loop(state, first)
        finally:
            gc.enable()

    def _servo_loop(self, state, first):
        print(SERVO_BANNER, file=self.status_stream, flush=True)
        c = self.config
        normal = self._normal(0.)
        delta = state.tcp_pose[:3]-first[:3]
        offset = float(delta@normal)
        if abs(offset) > .0005 or np.linalg.norm(delta-offset*normal) > .0005:
            raise RunStopped('Position is not ready for bumpless takeover')
        self.core.engage_bumpless(float(self._filtered@normal), offset_m=offset)
        committed = state.tcp_pose.copy()
        dt = 1/c.rate_hz
        virtual = 0.
        tick = began = last_progress = self.clock()
        finished_stable = None
        pose_history = [(self.clock(), state.tcp_pose.copy())]
        first_send_time = last_send_time = None
        self.summary['virtual_time_s'] = 0.
        while self.clock()-began <= self.runtime_budget:
            state, raw, compensated, force, _ = self._observe('servo')
            observation_time = self.clock()
            pose_history.append((observation_time, state.tcp_pose.copy()))
            while len(pose_history) > 2 and observation_time-pose_history[1][0] >= .2:
                pose_history.pop(0)
            window_motion = _window_pose_motion(pose_history)
            normal = self._normal(virtual)
            fn = float(force@normal)
            ft = float(np.linalg.norm(force-fn*normal))
            result = self.core.step(fn, ft, dt)
            nominal = self._nominal(virtual, committed)
            requested = nominal.copy()
            requested[:3] += normal*result['offset_m']
            old_offset = offset
            decision = self.guard.check_and_limit(raw_wrench=raw, compensated_wrench=compensated,
                sample_age_s=self.clock()-self._row['sample_time_s'],
                previous_offset_m=offset, requested_offset_m=result['offset_m'],
                previous_position_m=committed[:3], requested_position_m=requested[:3])
            self._row.update(normal_force_N=fn, tangent_force_N=ft, target_force_N=result['target_force_N'],
                             core_offset_m=result['offset_m'], feed_scale=result['feed_scale'],
                             virtual_time_s=virtual, source_time_s=self.trajectory.source_start_s+virtual,
                             requested_tcp=requested, limited=decision['limited'])
            if not decision['send_allowed']:
                raise RunStopped(decision['reason'])
            angle = _rotation_error(rotvec_to_matrix(committed[3:]), rotvec_to_matrix(requested[3:]))
            if angle > np.deg2rad(.5):
                raise RunStopped('Per-step orientation change exceeds 0.5 degrees')
            sent = requested.copy()
            sent[:3] = decision['position_m']
            # Derive actual normal correction relative to this nominal reference;
            # after limiting, scalar offset cannot be accumulated independently.
            offset = float((sent[:3]-nominal[:3])@normal)
            travel_limit = self.core.config.max_displacement_m
            if abs(offset) > travel_limit+1e-12:
                raise RunStopped('Limited command correction exceeds admittance travel')
            offset = float(np.clip(offset, -travel_limit, travel_limit))
            velocity = float(np.clip((offset-old_offset)/dt,
                                     -self.core.config.max_normal_speed_m_s, self.core.config.max_normal_speed_m_s))
            self._check_keyboard()
            age = self.clock()-self._row['sample_time_s']
            if not 0 <= age <= self.guard.max_force_age_s:
                raise RunStopped('Force sample expired before servoL')
            self._check_dual_timing(self.clock()-self._row['monotonic_s'], 'compute_warn_count',
                                    '_compute_warn_streak', 'Servo computation exceeded 30 ms',
                                    'consecutive servo computations exceeded 20 ms')
            self._stats['servo_attempts'] += 1
            self._row['send_attempted'] = True
            if self.transport.servo_l(sent, dt=dt) is not True:
                raise RunStopped('servoL not accepted')
            committed = sent
            self._stats['servo_commands'] += 1
            last_send_time = self.clock()
            if first_send_time is None:
                first_send_time = last_send_time
            self.summary['actual_servo_hz'] = ((self._stats['servo_commands']-1)/(last_send_time-first_send_time)
                                                if last_send_time > first_send_time else None)
            self._stats['limited_steps'] += int(decision['limited'])
            self.core.sync_committed_offset(offset, velocity if decision['limited'] else self.core.velocity_m_s)
            self._log(sent_tcp=sent, committed_offset_m=offset, sent=True,
                      overrun_s=max(0., self.clock()-(tick+dt)))
            self._check_dual_timing(self.clock()-self._row['monotonic_s'], 'cycle_warn_count',
                                    '_cycle_warn_streak', 'servoL call exceeded 30 ms cycle budget',
                                    'consecutive servoL cycle budgets exceeded 20 ms')
            if virtual >= self.trajectory.duration:
                reached = (window_motion is not None
                           and np.linalg.norm(state.tcp_pose[:3]-sent[:3]) < .0005
                           and _rotation_error(state.R_base_tcp, rotvec_to_matrix(sent[3:])) < np.deg2rad(.5)
                           and np.max(np.abs(state.dq)) < .01
                           and window_motion[0] < .001 and window_motion[1] < .01
                           and window_motion[2] < .0005 and window_motion[3] < np.deg2rad(.5))
                finished_stable = (self.clock() if finished_stable is None else finished_stable) if reached else None
                if finished_stable is not None and self.clock()-finished_stable >= .2:
                    return
            if not decision['limited'] and result['feed_scale'] > 0:
                advanced = min(self.trajectory.duration, virtual+dt*c.speed_scale*result['feed_scale'])
                if advanced > virtual:
                    last_progress = self.clock()
                virtual = advanced
            if self.clock()-last_progress > c.stall_timeout_s:
                raise RunStopped('Virtual clock stalled/limiting did not converge')
            self.summary['virtual_time_s'] = virtual
            tick += dt
            tick = self._wait_tick(tick)
        raise RunStopped('Total servo runtime budget exhausted')

    def run(self):
        if self._used:
            raise RuntimeError('Runner is single-use; stopped runs cannot resume')
        self._used = True
        self.summary = {'status': 'rejected', 'reason': '', 'cleanup_errors': [], 'stop_confirmed': False,
                        'move_j_sent': False, 'move_j_attempted': False, 'validation_scope': 'mock' if self.mock_mode else 'hardware_run',
                        'mode': 'air' if self.config.target_force_N == 0 else 'contact',
                        'config': asdict(self.config), 'admittance_config': asdict(self.core.config),
                        'guard_limits': {'emergency_force_N': self.guard.emergency_force_N,
                                         'max_step_m': self.guard.max_step_m,
                                         'max_force_age_s': self.guard.max_force_age_s}, 'virtual_time_s': 0.}
        self.logger = self.logger_factory(self.out)
        keyboard_entered = False
        started = self.clock()
        try:
            self._prepare()
            self.summary.update(self.hashes, execution_config=self.execution)
            if self.keyboard is not None:
                self.keyboard.__enter__()
                keyboard_entered = True
            self.transport.connect()
            self.sensor.start()
            self._start_status_display()
            self._precheck()
            self._wait_start()
            self.comp.reset_filter()
            self._last_force_stamp = None
            state, first = self._align()
            self._servo(state, first)
            self.summary['status'] = 'completed'
        except RunStopped as exc:
            self.summary.update(status=exc.status, reason=str(exc))
        except KeyboardInterrupt:
            self.summary.update(status='interrupted', reason='KeyboardInterrupt')
        except Exception as exc:
            self.summary.update(status='fault' if self.summary['move_j_attempted'] else 'rejected',
                                reason=type(exc).__name__+': '+str(exc))
        finally:
            try:
                if self.summary['reason']:
                    self._log(reason=self.summary['reason'], sent=False)
            except Exception as exc:
                self.summary['cleanup_errors'].append('trace: '+str(exc))
            for name, cleanup in (('emergency_stop', lambda: self.transport.emergency_stop(self.summary['reason'] or 'completed')),
                                  ('disconnect', self.transport.disconnect), ('sensor.stop', self.sensor.stop)):
                try:
                    cleanup()
                except Exception as exc:
                    self.summary['cleanup_errors'].append(name+': '+str(exc))
            self.summary['stop_confirmed'] = not bool(getattr(self.transport, 'stop_unconfirmed', True)) and not self.summary['cleanup_errors']
            try:
                self._stop_status_display()
            except Exception:
                pass
            if keyboard_entered:
                try:
                    self.keyboard.__exit__(None, None, None)
                except Exception as exc:
                    self.summary['cleanup_errors'].append('keyboard.close: '+str(exc))
            self.summary.update(self._stats, elapsed_s=self.clock()-started)
            self.summary.update(getattr(self, 'hashes', {}))
            try:
                self.logger.close()
            except Exception as exc:
                self.summary['cleanup_errors'].append('logger.close: '+str(exc))
            if self.summary['cleanup_errors'] or (self.summary['move_j_attempted'] and not self.summary['stop_confirmed']):
                self.summary['primary_status'] = self.summary['status']
                self.summary['status'] = 'fault'
            self.logger.save_summary(self.summary)
        return self.summary


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot-ip', required=True)
    parser.add_argument('--sensor-ip', default='192.168.50.25')
    parser.add_argument('--sensor-port', type=int, default=5152)
    for name in ('trajectory', 'gravity-calib', 'execution-config', 'out'):
        parser.add_argument('--'+name, required=True, type=Path)
    for name, default in (('rate-hz', 125.), ('target-force-n', 0.), ('emergency-force-n', 3.5),
                          ('air-lift-m', 0.), ('t-start', 0.), ('t-end', None), ('speed-scale', .25)):
        parser.add_argument('--'+name, type=float, default=default)
    parser.add_argument('--keyboard', action='store_true')
    parser.add_argument('--auto-start', action='store_true',
                        help='With --keyboard, skip waiting for S after precheck; Space still stops')
    parser.add_argument('--sensor-mode', choices=('stream', 'query'), default='stream',
                        help='Kunwei acquisition mode; stream is the continuous 0x48 feed')
    parser.add_argument('--deadband-n', type=float, default=None,
                        help='Runtime force deadband in N; default keeps the calibration file value')
    return parser


def main(argv=None):
    args = build_parser().parse_args(argv)
    config = RunnerConfig(rate_hz=args.rate_hz, target_force_N=args.target_force_n,
                          emergency_force_N=args.emergency_force_n, air_lift_m=args.air_lift_m,
                          t_start=args.t_start, t_end=args.t_end, speed_scale=args.speed_scale)
    if not args.sensor_ip or not 1 <= args.sensor_port <= 65535:
        raise ValueError('Invalid sensor IP/port')
    if args.auto_start and not args.keyboard:
        raise ValueError('--auto-start requires --keyboard')
    execution = json.loads(args.execution_config.read_text(encoding='utf-8'))
    compensator = GravityCompensator.load(args.gravity_calib)
    if args.deadband_n is not None:
        if not np.isfinite(args.deadband_n) or args.deadband_n < 0:
            raise ValueError('--deadband-n must be finite and nonnegative')
        compensator = GravityCompensator(
            compensator.force_bias_sensor, g_world=compensator.g_world,
            R_flange_sensor=compensator.R_flange_sensor, filter_order=compensator.filter_order,
            cutoff_hz=compensator.cutoff_hz, deadband_N=args.deadband_n)
    runner = RealForceRunner(transport=URRTDETransport(args.robot_ip),
        sensor=KunweiForceSensor(args.sensor_ip, args.sensor_port, mode=args.sensor_mode),
        trajectory=TrajectoryLoader(args.trajectory),
        compensator=compensator, gravity_calib=args.gravity_calib,
        execution_config=execution, out=args.out, config=config,
        keyboard=KeyboardControl() if args.keyboard else None,
        deadband_override_N=args.deadband_n, auto_start=args.auto_start)
    summary = runner.run()
    print(json.dumps(summary, ensure_ascii=False, allow_nan=False))
    return 0 if summary['status'] == 'completed' else 2


if __name__ == '__main__':
    raise SystemExit(main())
