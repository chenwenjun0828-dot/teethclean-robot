"""End-to-end force-loop tests: response-based robot mock, no network/sleep."""
import copy
import csv
from dataclasses import replace
import hashlib
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from control.hardware.standalone_keyboard import KeyboardControl
from control.real_force import AdmittanceConfig, RealAdmittanceCore, GravityCompensator, TrajectoryLoader
from control.real_force.loop_logging import LoopLogger
from control.real_force.run_real_force import RealForceRunner, RunnerConfig
from control.real_force.ur_rtde_transport import RTDEState, URRTDETransport, rotvec_to_matrix


class Clock:
    def __init__(self):
        self.value = 1.
        self.hooks = []

    def __call__(self):
        return self.value

    def wait(self, delay):
        self.value += delay
        for hook in self.hooks:
            hook()


class Robot:
    """Commands update measured state. IK/FK share the same mock kinematics."""
    def __init__(self, clock):
        self.clock = clock
        self.connected = self.latched = self.stop_unconfirmed = False
        self.events, self.sent = [], []
        self.q = np.zeros(6)
        self.pose = np.zeros(6)
        self.active_tcp = np.zeros(6)
        self.servo_count = 0
        self.ik_shift = 0.
        self.fk_error = 0.
        self.freeze = False
        self.move_never_arrives = False
        self.disconnect_error = self.stop_error = False
        self.servo_error = False
        self.read_delay = self.servo_delay = 0.
        self.last_ik_pose = None

    def connect(self):
        self.events.append('connect')
        self.connected = True

    def read_state(self):
        if not self.connected:
            raise RuntimeError('disconnected')
        if self.read_delay:
            self.clock.wait(self.read_delay)
        rotation = rotvec_to_matrix(self.pose[3:])
        transform = np.eye(4)
        transform[:3, :3], transform[:3, 3] = rotation, self.pose[:3]
        return RTDEState(time_s=1. if self.freeze else self.clock(), joint_position_rad=self.q.copy(),
                         joint_velocity_rad_s=np.zeros(6), tcp_pose_m=transform,
                         tcp_pose=self.pose.copy(), R_base_tcp=rotation)

    def read_tcp_offset(self):
        return self.active_tcp.copy()

    def inverse_kinematics(self, pose, qnear):
        self.last_ik_pose = pose.copy()
        self.ik_q = qnear.copy()+self.ik_shift
        return self.ik_q.copy()

    def forward_kinematics(self, q, active_tcp):
        np.testing.assert_array_equal(active_tcp, self.active_tcp)
        return self.last_ik_pose+np.r_[self.fk_error, 0, 0, 0, 0, 0]

    def move_j(self, q, speed, accel):
        if self.latched:
            raise AssertionError('move after stop')
        self.events.append('moveJ')
        if not self.move_never_arrives:
            self.q = q.copy()
            self.pose = self.last_ik_pose.copy()
        return True

    def servo_l(self, pose, dt):
        if self.latched:
            raise AssertionError('servo after stop')
        self.events.append('servoL')
        if self.servo_error:
            raise RuntimeError('injected servo failure')
        self.sent.append(pose.copy())
        self.pose = pose.copy()
        self.servo_count += 1
        if self.servo_delay:
            self.clock.wait(self.servo_delay)
        return True

    def emergency_stop(self, reason):
        self.latched = True
        self.stop_unconfirmed = True
        self.events.append('emergency_stop')
        if self.stop_error:
            raise RuntimeError('stop failed')
        return True

    def disconnect(self):
        self.events.append('disconnect')
        self.connected = False
        self.stop_unconfirmed = self.disconnect_error
        if self.disconnect_error:
            raise RuntimeError('stop_unconfirmed')


class Sensor:
    def __init__(self, robot, clock, model):
        self.robot, self.clock, self.model = robot, clock, model
        self.force = lambda: np.zeros(3)
        self.started = self.stopped = False
        self.frozen_stamp = None
        self.freeze_after = None
        self.none_after = None
        self.nonfinite_after = None
        self.force_scale = 1.
        self.R_flange_tcp = np.eye(3)

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True
        self.robot.events.append('sensor.stop')

    def get_latest_sample(self):
        if self.none_after is not None and self.robot.servo_count >= self.none_after:
            return None
        if self.freeze_after is not None and self.robot.servo_count >= self.freeze_after:
            if self.frozen_stamp is None:
                self.frozen_stamp = self.clock()
            stamp = self.frozen_stamp
        else:
            stamp = self.clock()
        rotation = rotvec_to_matrix(self.robot.pose[3:])@self.R_flange_tcp.T@self.model.R_flange_sensor
        force = self.model.force_bias_sensor+rotation.T@(self.model.g_world+self.force())
        if self.nonfinite_after is not None and self.robot.servo_count >= self.nonfinite_after:
            force[0] = np.nan
        return {'wrench': np.r_[force/self.force_scale, np.zeros(3)], 'timestamp_monotonic_s': stamp}


class Keyboard(KeyboardControl):
    def __init__(self, clock, robot):
        super().__init__()
        self.clock, self.robot = clock, robot
        self.entered = self.exited = False
        self.start_delay = .032
        self.space_after = None
        self.armed_at = None
        self.clock.hooks.append(self.tick)

    def __enter__(self):
        self.entered = True
        return self

    def arm(self):
        self.armed = True
        self.armed_at = self.clock()

    def tick(self):
        if self.armed_at is not None and self.clock()-self.armed_at >= self.start_delay:
            self.handle_key('S')
        if self.space_after is not None and self.robot.servo_count >= self.space_after:
            self.handle_key(' ')

    def __exit__(self, *args):
        self.exited = True


class LoopTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='real-force-loop-')
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.path = self.root/'trajectory.json'
        self.calib = self.root/'gravity.json'
        self.clock = Clock()
        self.model = GravityCompensator()
        self.model.save(self.calib)
        self.robot = Robot(self.clock)
        self.sensor = Sensor(self.robot, self.clock, self.model)
        self.config = RunnerConfig()
        self.write_trajectory()
        self.execution = {
            'trajectory_sha256': self.digest(self.path), 'gravity_calib_sha256': self.digest(self.calib),
            'mode': 'air', 'synthetic_test_data': True, 'reviewed_by': 'offline-test',
            'coordinate_evidence': 'synthetic', 'tcp_evidence': 'synthetic', 'entry_path_evidence': 'synthetic',
            'T_base_planning_world': np.eye(4).tolist(), 'R_flange_tcp': np.eye(3).tolist(),
            'active_tcp_offset': [0.]*6, 'force_scale_to_n': 1., 'torque_scale_to_nm': 1.,
            'max_entry_distance_m': .1, 'normal_base': [0, 0, 1], 'lift_direction_base': [0, 0, 1]}

    @staticmethod
    def digest(path):
        return hashlib.sha256(path.read_bytes()).hexdigest()

    def write_trajectory(self, duration=.08, distance=.0004, quaternion=None):
        record = {'joint_names': list('abcdef'), 'tcp_reference_frame': 'planning_world',
                  'source': {'execution_ready': True, 'robot_execution_allowed': True, 'simulation_only': False},
                  'points': [{'time_from_start': 0., 'positions': [0.]*6,
                              'tcp_pose': [0., 0., 0., 0., 0., 0., 1.]},
                             {'time_from_start': duration, 'positions': [distance, 0, 0, 0, 0, 0],
                              'tcp_pose': [distance, 0., 0., *(quaternion or [0., 0., 0., 1.])]}]}
        self.path.write_text(json.dumps(record))
        if hasattr(self, 'execution'):
            self.execution['trajectory_sha256'] = self.digest(self.path)

    def create(self, **kwargs):
        options = dict(transport=self.robot, sensor=self.sensor, trajectory=TrajectoryLoader(self.path),
                       compensator=self.model, gravity_calib=self.calib, execution_config=self.execution,
                       out=self.root/'run', config=self.config, clock=self.clock, wait=self.clock.wait, mock_mode=True,
                       status_stream=io.StringIO())
        options.update(kwargs)
        self.runner = RealForceRunner(**options)
        return self.runner

    def run_loop(self, **kwargs):
        return self.create(**kwargs).run()

    def rows(self):
        with (self.root/'run'/'force_loop_trace.csv').open() as stream:
            return list(csv.DictReader(stream))

    def test_alignment_entry_gap_over_20ms_does_not_false_trip(self):
        runner = self.create()
        original_align = runner._align
        def delayed_align():
            self.clock.wait(.03)
            return original_align()
        runner._align = delayed_align
        summary = runner.run()
        self.assertEqual(summary['status'], 'completed', summary)
        self.assertTrue(summary['move_j_sent'])
        self.assertTrue(any(row['phase']=='alignment' for row in self.rows()))

    def test_alignment_query_gap_over_20ms_does_not_false_trip(self):
        original_tcp = self.robot.read_tcp_offset
        original_ik = self.robot.inverse_kinematics
        original_fk = self.robot.forward_kinematics
        def delayed_tcp():
            self.clock.wait(.01)
            return original_tcp()
        def delayed_ik(pose, qnear):
            self.clock.wait(.01)
            return original_ik(pose, qnear)
        def delayed_fk(q, active_tcp):
            self.clock.wait(.01)
            return original_fk(q, active_tcp)
        self.robot.read_tcp_offset = delayed_tcp
        self.robot.inverse_kinematics = delayed_ik
        self.robot.forward_kinematics = delayed_fk
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'completed', summary)
        self.assertTrue(summary['move_j_sent'])
        self.assertGreater(self.robot.servo_count, 0)
        self.assertTrue(any(row['phase']=='servo' for row in self.rows()))

    def test_movej_gap_over_20ms_does_not_false_trip(self):
        original_move = self.robot.move_j
        def delayed_move(q, speed, accel):
            self.clock.wait(.025)
            return original_move(q, speed, accel)
        self.robot.move_j = delayed_move
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'completed', summary)
        self.assertTrue(summary['move_j_sent'])
        self.assertGreater(self.robot.servo_count, 0)
        self.assertTrue(any(row['phase']=='servo' for row in self.rows()))

    def _delay_servo_observe_periods(self, runner, period, count):
        original = runner._observe
        injected = {'count': 0}
        def delayed_observe(phase):
            if (phase == 'servo' and self.robot.servo_count >= 1 and injected['count'] < count
                    and runner._last_read_clock is not None):
                injected['count'] += 1
                target = runner._last_read_clock + period
                if self.clock() < target:
                    self.clock.value = target
            return original(phase)
        runner._observe = delayed_observe
        return injected

    def test_servo_loop_single_25ms_gap_warns_and_continues(self):
        runner = self.create()
        injected = self._delay_servo_observe_periods(runner, .025, 1)
        summary = runner.run()
        self.assertEqual(summary['status'], 'completed', summary)
        self.assertGreaterEqual(summary['interval_warn_count'], 1)
        self.assertEqual(injected['count'], 1)

    def test_servo_loop_two_consecutive_25ms_gaps_stop(self):
        runner = self.create()
        injected = self._delay_servo_observe_periods(runner, .025, 2)
        summary = runner.run()
        self.assertEqual(summary['status'], 'E_STOP', summary)
        self.assertIn('consecutive observation intervals exceeded 20 ms', summary['reason'])
        self.assertEqual(injected['count'], 2)

    def test_servo_loop_single_32ms_gap_stops(self):
        runner = self.create()
        injected = self._delay_servo_observe_periods(runner, .032, 1)
        summary = runner.run()
        self.assertEqual(summary['status'], 'E_STOP', summary)
        self.assertIn('observation interval exceeded 30 ms', summary['reason'])
        self.assertEqual(injected['count'], 1)

    def test_continuous_loop_single_25ms_gap_warns_and_continues(self):
        original_wait = self.clock.wait
        waits = {'count': 0}
        def delayed_wait(delay):
            waits['count'] += 1
            if waits['count'] == 10:
                original_wait(.025)
            else:
                original_wait(delay)
        self.clock.wait = delayed_wait
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'completed', summary)
        self.assertGreaterEqual(summary['interval_warn_count'], 1)

    def test_zero_force_completes_sends_endpoint_and_saves_logs(self):
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'completed', summary)
        self.assertTrue(summary['stop_confirmed'])
        self.assertTrue(self.sensor.stopped)
        self.assertTrue(self.robot.latched)
        np.testing.assert_allclose(self.robot.sent[-1], [.0004, 0, 0, 0, 0, 0], atol=1e-12)
        self.assertAlmostEqual(summary['virtual_time_s'], .08)
        persisted = json.loads((self.root/'run'/'run_summary.json').read_text())
        self.assertEqual(persisted['status'], 'completed')
        self.assertGreater(len(self.rows()), 0)
        self.assertEqual(self.robot.events[-3:], ['emergency_stop', 'disconnect', 'sensor.stop'])
        with self.assertRaisesRegex(RuntimeError, 'single-use'):
            self.runner.run()

    def test_stationary_redundant_stop_reject_keeps_completed(self):
        from control.real_force.ur_rtde_transport import URRTDETransport

        class Receive:
            def __init__(inner):
                inner.connected = True
            def isConnected(inner):
                return inner.connected
            def getTimestamp(inner):
                return self.clock()
            def getActualQ(inner):
                return self.robot.q.copy()
            def getActualQd(inner):
                return np.zeros(6)
            def getActualTCPPose(inner):
                return self.robot.pose.copy()
            def getActualTCPSpeed(inner):
                return np.zeros(6)
            def disconnect(inner):
                inner.connected = False

        class Control:
            def __init__(inner):
                inner.connected = True
            def isConnected(inner):
                return inner.connected
            def getTCPOffset(inner):
                return self.robot.active_tcp.tolist()
            def getInverseKinematicsHasSolution(inner, pose, near):
                return True
            def getInverseKinematics(inner, pose, near):
                self.robot.last_ik_pose = np.asarray(pose, dtype=float)
                return list(near)
            def getForwardKinematics(inner, q, tcp):
                return self.robot.last_ik_pose.tolist()
            def moveJ(inner, *args):
                self.robot.q = np.asarray(args[0], dtype=float)
                self.robot.pose = self.robot.last_ik_pose.copy()
                return True
            def servoL(inner, pose, *args):
                self.robot.pose = np.asarray(pose, dtype=float)
                self.robot.servo_count += 1
                self.robot.sent.append(self.robot.pose.copy())
                return True
            def servoStop(inner):
                return True
            def stopL(inner):
                return False
            def stopJ(inner):
                return True
            def stopScript(inner):
                return False
            def disconnect(inner):
                inner.connected = False

        receive, control = Receive(), Control()
        transport = URRTDETransport('mock', control_factory=lambda host: control,
                                    receive_factory=lambda host: receive,
                                    clock=self.clock, sleep=self.clock.wait)
        summary = self.run_loop(transport=transport)
        self.assertEqual(summary['status'], 'completed', summary)
        self.assertTrue(summary['stop_confirmed'])
        self.assertFalse(transport.stop_unconfirmed)

    def test_air_push_recedes_and_returns_without_rewriting_contact_mode(self):
        self.write_trajectory(duration=2.3, distance=.0001)
        self.sensor.force = lambda: np.array([0, 0, .6 if 10 <= self.robot.servo_count < 40 else 0.])
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'completed', summary)
        servo_rows = [row for row in self.rows() if row['phase']=='servo']
        offsets = [float(row['committed_offset_m']) for row in servo_rows]
        loaded = [i for i, row in enumerate(servo_rows) if json.loads(row['force_unfiltered_base_N'])[2] > 0]
        release_s = float(servo_rows[loaded[-1]+1]['monotonic_s'])
        at_eight_s = next(row for row in servo_rows if float(row['monotonic_s']) >= release_s+8.)
        self.assertLess(abs(float(at_eight_s['committed_offset_m'])), .00002)
        self.assertGreater(max(offsets), .0001)
        self.assertLess(abs(offsets[-1]), .00002)
        self.assertGreaterEqual(min(offsets), -.00002)
        self.assertTrue(all(abs(x) <= .003 for x in offsets))

    def test_overforce_latches_and_closes_sensor_before_any_more_servo(self):
        self.sensor.force = lambda: np.array([0, 0, 4. if self.robot.servo_count >= 5 else 0.])
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'E_STOP', summary)
        self.assertEqual(self.robot.servo_count, 5)
        self.assertTrue(self.sensor.stopped)
        self.assertTrue(self.robot.latched)
        self.assertIn('emergency_force_N', summary['reason'])
        self.assertGreater(summary['peak_external_force_N'], 3.5)
        self.assertTrue(any(row['reason'] for row in self.rows()))

    def test_force_stream_timeout(self):
        self.sensor.freeze_after = 5
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'E_STOP', summary)
        self.assertIn('watchdog', summary['reason'])
        self.assertLessEqual(self.robot.servo_count, 10)
        self.assertTrue(self.sensor.stopped)

    def test_space_stops_immediately_and_logs(self):
        keyboard = Keyboard(self.clock, self.robot)
        keyboard.space_after = 5
        summary = self.run_loop(keyboard=keyboard)
        self.assertEqual(summary['status'], 'E_STOP', summary)
        self.assertEqual(summary['reason'], 'operator_space')
        self.assertEqual(self.robot.servo_count, 5)
        self.assertTrue(keyboard.exited)
        self.assertTrue((self.root/'run'/'run_summary.json').exists())

    def test_waiting_for_s_no_motion_and_continuous_readiness(self):
        keyboard = Keyboard(self.clock, self.robot)
        keyboard.start_delay = .08
        observations = []
        self.clock.hooks.append(lambda: observations.append((keyboard.start_requested(), list(self.robot.events))))
        summary = self.run_loop(keyboard=keyboard)
        self.assertEqual(summary['status'], 'completed', summary)
        self.assertTrue(all('moveJ' not in events and 'servoL' not in events
                            for started, events in observations if not started))

    def test_space_while_waiting_never_sends_motion(self):
        keyboard = Keyboard(self.clock, self.robot)
        keyboard.start_delay = 100.
        self.clock.hooks.append(lambda: keyboard.handle_key(' ') if keyboard.armed else None)
        summary = self.run_loop(keyboard=keyboard)
        self.assertEqual(summary['status'], 'E_STOP', summary)
        self.assertNotIn('moveJ', self.robot.events)

    def test_auto_start_requires_keyboard(self):
        from control.real_force.run_real_force import RealForceRunner, main
        with self.assertRaisesRegex(ValueError, '--auto-start requires --keyboard'):
            RealForceRunner(transport=self.robot, sensor=self.sensor, trajectory=TrajectoryLoader(self.path),
                            compensator=self.model, gravity_calib=self.calib, execution_config=self.execution,
                            out=self.root/'run-auto', auto_start=True)
        self.execution['synthetic_test_data'] = False
        execution_path = self.root/'execution.json'
        execution_path.write_text(json.dumps(self.execution))
        with self.assertRaisesRegex(ValueError, '--auto-start requires --keyboard'):
            main(['--robot-ip', 'mock', '--trajectory', str(self.path),
                  '--gravity-calib', str(self.calib), '--execution-config', str(execution_path),
                  '--out', str(self.root/'run-auto-cli'), '--auto-start'])

    def test_auto_start_skips_s_and_space_still_stops(self):
        keyboard = Keyboard(self.clock, self.robot)
        keyboard.start_delay = 100.
        stream = io.StringIO()
        summary = self.run_loop(keyboard=keyboard, auto_start=True, status_stream=stream)
        self.assertEqual(summary['status'], 'completed', summary)
        self.assertIn('moveJ', self.robot.events)
        self.assertIn('SERVO RUNNING', stream.getvalue())
        self.assertTrue(stream.getvalue().endswith('\n'))

        self.robot = Robot(self.clock)
        self.sensor = Sensor(self.robot, self.clock, self.model)
        keyboard = Keyboard(self.clock, self.robot)
        keyboard.start_delay = 100.
        keyboard.space_after = 5
        summary = self.run_loop(keyboard=keyboard, auto_start=True, status_stream=io.StringIO(),
                                out=self.root/'run-auto-space')
        self.assertEqual(summary['status'], 'E_STOP', summary)
        self.assertEqual(summary['reason'], 'operator_space')
        self.assertEqual(self.robot.servo_count, 5)

    def test_status_display_refreshes_off_the_servo_path(self):
        stream = io.StringIO()
        runner = self.create(status_stream=stream)
        runner._row = {'phase': 'servo', 'virtual_time_s': 1.25,
                       'force_base_N': np.array([.1, -.2, .3]),
                       'raw_si': np.array([1., 2., 2., .01, .02, .03]),
                       'normal_force_N': .12}
        runner._publish_status()
        runner._start_status_display()
        deadline = time.monotonic()+1.
        while 'SERVO' not in stream.getvalue() and time.monotonic() < deadline:
            time.sleep(.02)
        runner._stop_status_display()
        text = stream.getvalue()
        self.assertIn('SERVO t=1.250', text)
        self.assertIn('Fn=+0.120', text)
        self.assertIn('||F_raw||=3.000', text)
        self.assertTrue(text.endswith('\n'))
        source = Path(__file__).resolve().parents[1]/'control'/'real_force'/'run_real_force.py'
        servo = source.read_text(encoding='utf-8').split('def _servo_loop', 1)[1].split('def run', 1)[0]
        loop = servo.split('while self.clock()-began', 1)[1]
        self.assertNotIn('print(', loop)
        self.assertNotIn('status_stream', loop)
        self.assertNotIn('flush=', loop)

    def test_residual_precheck_rejects_start(self):
        self.sensor.force = lambda: np.array([0, 0, .3])
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'rejected', summary)
        self.assertNotIn('moveJ', self.robot.events)

    def test_filter_cannot_hide_unfiltered_force_spike(self):
        self.model = GravityCompensator(filter_order=2, cutoff_hz=.1, deadband_N=1.)
        self.sensor.model = self.model
        self.sensor.force = lambda: np.array([0, 0, 4. if self.robot.servo_count >= 3 else 0.])
        # Filter configuration is saved as part of the exact calibration input.
        self.calib.unlink()
        self.model.save(self.calib)
        self.execution['gravity_calib_sha256'] = self.digest(self.calib)
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'E_STOP', summary)
        self.assertEqual(self.robot.servo_count, 3)

    def test_gravity_raw_force_limit_not_bypassed_by_compensation(self):
        self.model = GravityCompensator(mass_kg=.5)
        self.sensor.model = self.model
        self.calib.unlink()
        self.model.save(self.calib)
        self.execution['gravity_calib_sha256'] = self.digest(self.calib)
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'E_STOP', summary)
        self.assertNotIn('moveJ', self.robot.events)

    def test_lift_and_slice_are_resolved_before_move_and_servo(self):
        self.write_trajectory(duration=1., distance=.001)
        self.config = replace(self.config, air_lift_m=.02, t_start=.25, t_end=.5)
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'completed', summary)
        self.assertAlmostEqual(self.robot.last_ik_pose[2], .02)
        self.assertGreater(self.robot.last_ik_pose[0], 0.)
        self.assertAlmostEqual(self.robot.sent[-1][2], .02)
        self.assertAlmostEqual(summary['virtual_time_s'], .25)

    def test_ik_branch_and_fk_mismatch_rejected_without_move(self):
        self.robot.ik_shift = 1.
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'rejected', summary)
        self.assertNotIn('moveJ', self.robot.events)
        self.assertIn('branch', summary['reason'])

    def test_fk_mismatch_rejected_without_move(self):
        self.robot.fk_error = .002
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'rejected', summary)
        self.assertNotIn('moveJ', self.robot.events)
        self.assertIn('FK', summary['reason'])

    def test_active_tcp_mismatch_refused(self):
        self.robot.active_tcp[2] = .1
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'rejected', summary)
        self.assertNotIn('moveJ', self.robot.events)

    def test_alignment_timeout_still_closes_sensor(self):
        self.robot.move_never_arrives = True
        self.write_trajectory(distance=.01)
        self.config = replace(self.config, t_start=.02, alignment_timeout_s=.05)
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'E_STOP', summary)
        self.assertIn('alignment timed out', summary['reason'])
        self.assertEqual(self.robot.servo_count, 0)
        self.assertTrue(self.sensor.stopped)

    def test_nontrivial_world_sensor_transforms_and_device_scale(self):
        rotation = rotvec_to_matrix([0, 0, np.pi/2])
        transform = np.eye(4)
        transform[:3, :3] = rotation
        transform[:3, 3] = [.01, .01, .01]
        self.execution['T_base_planning_world'] = transform.tolist()
        self.execution['force_scale_to_n'] = self.sensor.force_scale = 2.
        self.model = GravityCompensator(force_bias_sensor=[.1, .2, .1], g_world=[0, 0, -.5],
                                        R_flange_sensor=rotvec_to_matrix([.2, .3, 0]))
        self.sensor.model = self.model
        self.calib.unlink()
        self.model.save(self.calib)
        self.execution['gravity_calib_sha256'] = self.digest(self.calib)
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'completed', summary)
        np.testing.assert_allclose(self.robot.sent[-1][:3], [.01, .0104, .01], atol=1e-12)

    def test_missing_tcp_refused_offline(self):
        record = json.loads(self.path.read_text())
        for point in record['points']:
            del point['tcp_pose']
        self.path.write_text(json.dumps(record))
        self.execution['trajectory_sha256'] = self.digest(self.path)
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'rejected', summary)
        self.assertNotIn('connect', self.robot.events)

    def test_missing_configuration_and_hash_refused(self):
        self.execution.pop('normal_base')
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'rejected', summary)
        self.assertNotIn('connect', self.robot.events)

    def test_source_restrictions_survive_external_configuration(self):
        record = json.loads(self.path.read_text())
        record['source']['simulation_only'] = True
        self.path.write_text(json.dumps(record))
        self.execution['trajectory_sha256'] = self.digest(self.path)
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'rejected', summary)
        self.assertNotIn('connect', self.robot.events)

    def test_synthetic_data_cannot_enable_real_cli_runner(self):
        summary = self.run_loop(mock_mode=False)
        self.assertEqual(summary['status'], 'rejected', summary)
        self.assertNotIn('connect', self.robot.events)

    def test_nan_and_missing_sensor_faults_cleanup(self):
        self.sensor.nonfinite_after = 5
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'E_STOP', summary)
        self.assertEqual(self.robot.servo_count, 5)
        self.assertTrue(self.sensor.stopped)

    def _delay_servo_compute(self, runner, delay, count):
        original = runner.core.step
        injected = {'count': 0}
        def delayed_step(*args, **kwargs):
            if self.robot.servo_count >= 1 and injected['count'] < count:
                injected['count'] += 1
                self.clock.value += delay
                runner._row['sample_time_s'] = self.clock()
            return original(*args, **kwargs)
        runner.core.step = delayed_step
        return injected

    def test_servo_compute_single_25ms_warns_and_continues(self):
        runner = self.create()
        injected = self._delay_servo_compute(runner, .025, 1)
        summary = runner.run()
        self.assertEqual(summary['status'], 'completed', summary)
        self.assertGreaterEqual(summary['compute_warn_count'], 1)
        self.assertEqual(injected['count'], 1)

    def test_servo_compute_two_consecutive_25ms_stops_before_send(self):
        runner = self.create()
        injected = self._delay_servo_compute(runner, .025, 2)
        summary = runner.run()
        self.assertEqual(summary['status'], 'E_STOP', summary)
        self.assertIn('consecutive servo computations exceeded 20 ms', summary['reason'])
        self.assertEqual(injected['count'], 2)
        self.assertEqual(self.robot.servo_count, 2)

    def test_servo_compute_single_32ms_stops_before_send(self):
        runner = self.create()
        injected = self._delay_servo_compute(runner, .032, 1)
        before = {'n': None}
        original = self.robot.servo_l
        def wrapped(pose, dt):
            if injected['count'] and before['n'] is None:
                before['n'] = self.robot.servo_count
            return original(pose, dt)
        self.robot.servo_l = wrapped
        summary = runner.run()
        self.assertEqual(summary['status'], 'E_STOP', summary)
        self.assertIn('Servo computation exceeded 30 ms', summary['reason'])
        self.assertEqual(injected['count'], 1)
        self.assertEqual(self.robot.servo_count, 1)
        self.assertIsNone(before['n'])

    def test_overrun_stops_before_next_command(self):
        self.robot.servo_delay = .032
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'E_STOP', summary)
        self.assertLessEqual(self.robot.servo_count, 1)

    def _delay_wait_tick_after_servo(self, runner, delay, count):
        original = runner._wait_tick
        injected = {'count': 0}
        def delayed(deadline):
            if self.robot.servo_count >= 1 and injected['count'] < count:
                injected['count'] += 1
                if self.clock() < deadline:
                    self.clock.value = deadline
                self.clock.value += delay
            return original(deadline)
        runner._wait_tick = delayed
        return injected

    def test_repeated_small_deadline_overruns_rebase_and_complete(self):
        self.write_trajectory(duration=.16, distance=.0004)
        self.robot.servo_delay = .010
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'completed', summary)
        self.assertGreater(summary['overruns'], 3)
        self.assertEqual(summary['deadline_warn_count'], 0)
        self.assertEqual(summary['interval_warn_count'], 0)

    def test_single_deadline_over_30ms_stops(self):
        runner = self.create()
        injected = self._delay_wait_tick_after_servo(runner, .032, 1)
        summary = runner.run()
        self.assertEqual(summary['status'], 'E_STOP', summary)
        self.assertIn('Control deadline exceeded 30 ms', summary['reason'])
        self.assertEqual(injected['count'], 1)

    def test_two_consecutive_deadline_over_20ms_overruns_stop(self):
        runner = self.create()
        # 21 ms keeps the next observation interval under 30 ms so the deadline guard is isolated.
        injected = self._delay_wait_tick_after_servo(runner, .021, 2)
        summary = runner.run()
        self.assertEqual(summary['status'], 'E_STOP', summary)
        self.assertIn('consecutive control deadlines exceeded 20 ms', summary['reason'])
        self.assertEqual(injected['count'], 2)
        self.assertGreaterEqual(summary['deadline_warn_count'], 2)

    def test_stop_failure_never_reports_completed_and_all_cleanups_attempted(self):
        self.robot.stop_error = self.robot.disconnect_error = True
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'fault', summary)
        self.assertFalse(summary['stop_confirmed'])
        self.assertTrue(self.sensor.stopped)
        self.assertEqual(len(summary['cleanup_errors']), 2)

    def test_movej_exception_is_uncertain_motion_and_fault_not_rejection(self):
        def failed_move(*args, **kwargs):
            self.robot.events.append('moveJ')
            raise OSError('move reply lost')
        self.robot.move_j = failed_move
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'fault', summary)
        self.assertTrue(summary['move_j_attempted'])
        self.assertFalse(summary['move_j_sent'])
        self.assertTrue(self.sensor.stopped)
        self.assertTrue(self.robot.latched)

    def test_servo_exception_stops_and_logs(self):
        self.robot.servo_error = True
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'fault', summary)
        self.assertTrue(self.sensor.stopped)
        self.assertTrue(self.robot.latched)

    def test_interrupt_stops_and_restores_keyboard(self):
        keyboard = Keyboard(self.clock, self.robot)
        original = self.robot.servo_l
        def interrupt(pose, dt):
            if self.robot.servo_count >= 2:
                raise KeyboardInterrupt()
            return original(pose, dt)
        self.robot.servo_l = interrupt
        summary = self.run_loop(keyboard=keyboard)
        self.assertEqual(summary['status'], 'interrupted', summary)
        self.assertTrue(self.sensor.stopped)
        self.assertTrue(keyboard.exited)

    def test_logger_failure_stops_before_further_servo(self):
        class FailingLogger(LoopLogger):
            def write(inner, row):
                if row.get('phase') == 'servo':
                    raise OSError('disk failed')
                super().write(row)
        summary = self.run_loop(logger_factory=FailingLogger)
        self.assertEqual(summary['status'], 'fault', summary)
        self.assertEqual(self.robot.servo_count, 1)
        self.assertTrue(self.sensor.stopped)

    def test_limiting_freezes_virtual_clock_and_caps_cartesian_step(self):
        self.write_trajectory(duration=.001, distance=.001)
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'completed', summary)
        self.assertGreater(summary['limited_steps'], 0)
        positions = np.vstack([np.zeros(3), np.array(self.robot.sent)[:, :3]])
        self.assertTrue(np.all(np.linalg.norm(np.diff(positions, axis=0), axis=1) <= .0003+1e-12))
        rows = [row for row in self.rows() if row['phase']=='servo']
        for row, following in zip(rows, rows[1:]):
            if row['limited'] == 'True':
                self.assertEqual(row['virtual_time_s'], following['virtual_time_s'])

    def test_rotational_jump_is_stopped_before_large_command(self):
        self.write_trajectory(duration=.001, distance=0., quaternion=[0, 0, 1, 0])
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'E_STOP', summary)
        self.assertIn('orientation change', summary['reason'])
        self.assertEqual(self.robot.servo_count, 1)

    def test_robot_timestamp_freeze_stops_and_cleans_up(self):
        self.clock.hooks.append(lambda: setattr(self.robot, 'freeze', True) if self.robot.servo_count >= 3 else None)
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'E_STOP', summary)
        self.assertTrue(self.sensor.stopped)
        self.assertIn('timestamp', summary['reason'])

    def test_missing_frame_stops_before_next_command(self):
        self.sensor.none_after = 4
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'E_STOP', summary)
        self.assertEqual(self.robot.servo_count, 4)
        self.assertTrue(self.sensor.stopped)

    def test_space_during_alignment_sends_no_servo(self):
        keyboard = Keyboard(self.clock, self.robot)
        self.clock.hooks.append(lambda: keyboard.handle_key(' ') if 'moveJ' in self.robot.events else None)
        summary = self.run_loop(keyboard=keyboard)
        self.assertEqual(summary['status'], 'E_STOP', summary)
        self.assertIn('moveJ', self.robot.events)
        self.assertEqual(self.robot.servo_count, 0)

    def test_contact_uses_explicit_normal_reference_and_existing_core(self):
        self.config = replace(self.config, target_force_N=.8)
        self.execution['mode'] = 'contact'
        self.execution['normal_reference'] = {'source_evidence': 'synthetic perception reference',
            'frame': 'planning_world', 'times_s': [0., .08], 'vectors': [[0, 0, 1], [0, 0, 1]]}
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'completed', summary)
        self.assertEqual(summary['mode'], 'contact')
        self.assertAlmostEqual(self.runner.core.config.target_force_N, .8)
        self.assertAlmostEqual(self.runner.core.config.max_displacement_m, .003)
        self.assertAlmostEqual(self.runner.core.config.max_normal_speed_m_s, .002)

    def test_execution_config_can_raise_contact_travel_limit(self):
        self.config = replace(self.config, target_force_N=.5)
        self.execution['mode'] = 'contact'
        self.execution['max_displacement_m'] = .007
        self.execution['normal_reference'] = {'source_evidence': 'synthetic perception reference',
            'frame': 'planning_world', 'times_s': [0., .08], 'vectors': [[0, 0, 1], [0, 0, 1]]}
        runner = self.create()
        self.assertAlmostEqual(runner.core.config.max_displacement_m, .007)
        self.assertAlmostEqual(runner.core.config.max_normal_speed_m_s, .002)
        summary = runner.run()
        self.assertEqual(summary['status'], 'completed', summary)
        self.assertAlmostEqual(summary['admittance_config']['max_displacement_m'], .007)
        self.assertAlmostEqual(summary['guard_limits']['emergency_force_N'], 3.5)
        self.assertAlmostEqual(summary['guard_limits']['max_force_age_s'], .03)

    def test_invalid_max_displacement_is_rejected_before_connect(self):
        self.execution['max_displacement_m'] = 0.
        with self.assertRaisesRegex(ValueError, 'max_displacement_m must be positive and finite'):
            self.create()
        self.assertNotIn('connect', self.robot.events)

    def test_missing_contact_normals_refused_offline(self):
        self.config = replace(self.config, target_force_N=.8)
        self.execution['mode'] = 'contact'
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'rejected', summary)
        self.assertNotIn('connect', self.robot.events)

    def test_hash_mismatch_cannot_connect(self):
        self.execution['trajectory_sha256'] = '0'*64
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'rejected', summary)
        self.assertIsNone(summary['peak_raw_force_N'])
        self.assertNotIn('connect', self.robot.events)

    def _rewrite_measured_pose(self, mutate):
        original = self.robot.read_state
        def wrapped():
            state = original()
            pose = mutate(state.tcp_pose.copy())
            rotation = rotvec_to_matrix(pose[3:])
            transform = np.eye(4)
            transform[:3, :3], transform[:3, 3] = rotation, pose[:3]
            return RTDEState(time_s=state.time_s, joint_position_rad=state.joint_position_rad,
                             joint_velocity_rad_s=state.joint_velocity_rad_s, tcp_pose_m=transform,
                             tcp_pose=pose, R_base_tcp=rotation)
        self.robot.read_state = wrapped

    def test_endpoint_settles_despite_stationary_pose_jitter(self):
        ticks = {'n': 0}
        def jitter(pose):
            ticks['n'] += 1
            sign = 1. if ticks['n'] % 2 else -1.
            pose[0] += sign*.000025
            pose[3] += sign*.0001
            return pose
        self._rewrite_measured_pose(jitter)
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'completed', summary)
        self.assertGreater(self.robot.servo_count, 0)

    def test_endpoint_slow_linear_drift_does_not_settle(self):
        origin = {'t': None, 'p': None}
        def drift(pose):
            if self.robot.servo_count < 1:
                return pose
            if origin['t'] is None:
                origin['t'] = self.clock()
                origin['p'] = pose.copy()
            pose[:] = origin['p']
            pose[0] += .0016*(self.clock()-origin['t'])
            return pose
        self._rewrite_measured_pose(drift)
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'E_STOP', summary)
        self.assertIn('stalled', summary['reason'])
        self.assertGreater(self.robot.servo_count, 0)

    def test_endpoint_slow_angular_drift_does_not_settle(self):
        origin = {'t': None, 'p': None}
        def drift(pose):
            if self.robot.servo_count < 1:
                return pose
            if origin['t'] is None:
                origin['t'] = self.clock()
                origin['p'] = pose.copy()
            pose[:] = origin['p']
            pose[3] += .016*(self.clock()-origin['t'])
            return pose
        self._rewrite_measured_pose(drift)
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'E_STOP', summary)
        self.assertIn('stalled', summary['reason'])
        self.assertGreater(self.robot.servo_count, 0)

    def test_endpoint_requires_actual_feedback_not_only_accepted_command(self):
        original = self.robot.servo_l
        def not_following(pose, dt):
            previous = self.robot.pose.copy()
            result = original(pose, dt)
            self.robot.pose = previous
            return result
        self.robot.servo_l = not_following
        self.write_trajectory(distance=.002)
        self.config = replace(self.config, stall_timeout_s=.3)
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'E_STOP', summary)
        self.assertIn('stalled', summary['reason'])

    def test_input_snapshot_retains_no_tcp_lift_from_loader(self):
        # Runner owns lifting and reloads source data; loader-side offsets cannot
        # be accidentally applied a second time.
        self.config = replace(self.config, air_lift_m=.02)
        summary = self.run_loop(trajectory=TrajectoryLoader(self.path, z_offset_m=.02))
        self.assertEqual(summary['status'], 'completed', summary)
        self.assertAlmostEqual(self.robot.sent[-1][2], .02)

    def test_queue_overflow_stops_and_closes_every_resource(self):
        class FullLogger(LoopLogger):
            def write(inner, row):
                if row.get('phase') == 'servo':
                    raise RuntimeError('Loop trace queue overflow')
                super().write(row)
        summary = self.run_loop(logger_factory=FullLogger)
        self.assertEqual(summary['status'], 'fault', summary)
        self.assertTrue(self.sensor.stopped)
        self.assertFalse(self.robot.connected)

    def test_summary_disk_failure_is_reported_after_hardware_cleanup(self):
        class NoSummary(LoopLogger):
            def save_summary(inner, summary):
                raise OSError('summary disk failed')
        with self.assertRaisesRegex(OSError, 'summary disk failed'):
            self.run_loop(logger_factory=NoSummary)
        self.assertTrue(self.sensor.stopped)
        self.assertFalse(self.robot.connected)

    def test_new_output_directory_required(self):
        (self.root/'run').mkdir()
        with self.assertRaises(FileExistsError):
            self.run_loop()
        self.assertNotIn('connect', self.robot.events)

    def test_air_configuration_and_committed_sync(self):
        core = RealAdmittanceCore(AdmittanceConfig(target_force_N=0.))
        core.engage_bumpless(.1)
        self.assertEqual(core.target_force_N, 0.)
        core.sync_committed_offset(.001, 0.)
        value = core.step(0., 0., .008)
        self.assertEqual(value['target_force_N'], 0.)
        self.assertLess(value['offset_m'], .001)
        with self.assertRaises(ValueError):
            core.sync_committed_offset(.01, 0.)
        with self.assertRaises(ValueError):
            RunnerConfig(speed_scale=2.)

    def test_cli_complete_run_with_injected_devices_and_clock(self):
        from control.real_force.run_real_force import main
        self.execution['synthetic_test_data'] = False
        execution_path = self.root/'execution.json'
        execution_path.write_text(json.dumps(self.execution))
        def runner_factory(**kwargs):
            return RealForceRunner(**kwargs, clock=self.clock, wait=self.clock.wait)
        with patch('control.real_force.run_real_force.URRTDETransport', return_value=self.robot), \
             patch('control.real_force.run_real_force.KunweiForceSensor', return_value=self.sensor), \
             patch('control.real_force.run_real_force.RealForceRunner', side_effect=runner_factory), \
             patch('builtins.print'):
            code = main(['--robot-ip','mock','--trajectory',str(self.path),
                         '--gravity-calib',str(self.calib),'--execution-config',str(execution_path),
                         '--out',str(self.root/'run')])
        self.assertEqual(code, 0)
        self.assertTrue(self.sensor.stopped)
        self.assertTrue(self.robot.latched)

    def test_cli_defaults_to_stream_and_query_mode_is_forwarded(self):
        from control.real_force.run_real_force import main
        self.execution['synthetic_test_data'] = False
        execution_path = self.root/'execution.json'
        execution_path.write_text(json.dumps(self.execution))
        with patch('control.real_force.run_real_force.URRTDETransport', return_value=self.robot), \
             patch('control.real_force.run_real_force.KunweiForceSensor', return_value=self.sensor) as sensor_factory, \
             patch('control.real_force.run_real_force.RealForceRunner') as runner_cls, \
             patch('builtins.print'):
            runner_cls.return_value.run.return_value = {'status': 'completed'}
            code = main(['--robot-ip','mock','--trajectory',str(self.path),
                         '--gravity-calib',str(self.calib),'--execution-config',str(execution_path),
                         '--out',str(self.root/'run-stream')])
            self.assertEqual(code, 0)
            sensor_factory.assert_called_with('192.168.50.25', 5152, mode='stream')
            self.assertEqual(runner_cls.call_args.kwargs['compensator'].deadband_N, 0.)
            self.assertIsNone(runner_cls.call_args.kwargs['deadband_override_N'])
            code = main(['--robot-ip','mock','--trajectory',str(self.path),
                         '--gravity-calib',str(self.calib),'--execution-config',str(execution_path),
                         '--out',str(self.root/'run-query'), '--sensor-mode','query',
                         '--deadband-n','0.10'])
        self.assertEqual(code, 0)
        sensor_factory.assert_called_with('192.168.50.25', 5152, mode='query')
        self.assertEqual(runner_cls.call_args.kwargs['compensator'].deadband_N, .10)
        self.assertEqual(runner_cls.call_args.kwargs['deadband_override_N'], .10)
        self.assertEqual(self.digest(self.calib), self.execution['gravity_calib_sha256'])
        self.assertEqual(json.loads(self.calib.read_text())['deadband_N'], 0.)

    def test_runtime_deadband_does_not_hide_unfiltered_emergency_force(self):
        self.model = GravityCompensator(deadband_N=.10)
        self.sensor.force = lambda: np.array([0, 0, 4. if self.robot.servo_count >= 3 else 0.])
        summary = self.run_loop(compensator=self.model, deadband_override_N=.10)
        self.assertEqual(summary['status'], 'E_STOP', summary)
        self.assertIn('emergency_force_N', summary['reason'])
        self.assertEqual(self.robot.servo_count, 3)
        self.assertEqual(json.loads(self.calib.read_text())['deadband_N'], 0.)
        self.assertEqual(self.digest(self.calib), self.execution['gravity_calib_sha256'])

    def test_axis_angle_is_continuous_across_pi(self):
        self.write_trajectory(duration=.3, distance=0.)
        record = json.loads(self.path.read_text())
        for point, angle in zip(record['points'], (179., -179.)):
            point['tcp_pose'][3:] = Rotation.from_euler('z', angle, degrees=True).as_quat().tolist()
        self.path.write_text(json.dumps(record))
        self.execution['trajectory_sha256'] = self.digest(self.path)
        summary = self.run_loop()
        self.assertEqual(summary['status'], 'completed', summary)
        differences = np.diff(np.array(self.robot.sent)[:, 3:], axis=0)
        self.assertLess(np.max(np.linalg.norm(differences, axis=1)), np.deg2rad(.5))
        self.assertGreater(self.robot.sent[-1][5], np.pi)

    def test_sdk_query_adapters_pass_active_tcp_explicitly(self):
        from unittest.mock import Mock
        control, receive = Mock(), Mock()
        control.isConnected.return_value = receive.isConnected.return_value = True
        control.getTCPOffset.return_value = [.01, 0, 0, 0, 0, 0]
        control.getInverseKinematicsHasSolution.return_value = True
        control.getInverseKinematics.return_value = [0.]*6
        control.getForwardKinematics.return_value = [0.]*6
        transport = URRTDETransport('mock', control_factory=lambda _: control, receive_factory=lambda _: receive)
        transport.connect()
        active = transport.read_tcp_offset()
        q = transport.inverse_kinematics(np.zeros(6), np.zeros(6))
        transport.forward_kinematics(q, active)
        control.getForwardKinematics.assert_called_once_with([0.]*6, [.01, 0, 0, 0, 0, 0])
        control.getInverseKinematicsHasSolution.return_value = False
        with self.assertRaises(ValueError):
            transport.inverse_kinematics(np.zeros(6), np.zeros(6))


class DependencyTests(unittest.TestCase):
    def test_help_and_full_mock_loop_with_optional_dependencies_blocked(self):
        script = '''
import builtins, runpy, sys, unittest
original = builtins.__import__
def blocked(name, *args, **kwargs):
    if name.split('.')[0] in {'mujoco','open3d','rospy','rtde_control','rtde_receive'}:
        raise AssertionError('Forbidden import: '+name)
    return original(name, *args, **kwargs)
builtins.__import__=blocked
from tests.test_real_force_loop import LoopTests
suite=unittest.TestSuite([LoopTests('test_zero_force_completes_sends_endpoint_and_saves_logs')])
assert unittest.TextTestRunner().run(suite).wasSuccessful()
sys.argv=['run_real_force','--help']
runpy.run_module('control.real_force.run_real_force',run_name='__main__')
'''
        result = subprocess.run([sys.executable, '-c', script], capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
        self.assertIn('--execution-config', result.stdout)
        self.assertIn('--auto-start', result.stdout)


if __name__ == '__main__':
    unittest.main()
