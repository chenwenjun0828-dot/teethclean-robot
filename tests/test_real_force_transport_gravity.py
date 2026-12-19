"""Deterministic offline tests: injected SDK/sensor, no device connections."""
import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch

import numpy as np

from control.hardware.protocol import HardwareState
from control.hardware.ur_robot import URRobotBackend
from control.real_force import GravityCompensator, URRTDETransport
from control.real_force.ur_rtde_transport import rotvec_to_matrix
from control.real_force.calibrate_gravity import (StaticSampleError, collect_static_sample,
                                                 run_calibration, main)


class Clock:
    def __init__(self):
        self.time = 0.

    def __call__(self):
        return self.time

    def sleep(self, dt):
        self.time += dt


class Receive:
    def __init__(self, clock):
        self.clock = clock
        self.connected = True
        self.q = np.arange(6)*.1
        self.dq = np.zeros(6)
        self.pose = np.array([.1, .2, .3, 0., 0., np.pi/2])
        self.speed = np.zeros(6)
        self.freeze = False
        self.events = []

    def isConnected(self):
        return self.connected

    def getTimestamp(self):
        return 0. if self.freeze else self.clock()

    def getActualQ(self):
        return self.q.copy()

    def getActualQd(self):
        return self.dq.copy()

    def getActualTCPPose(self):
        return self.pose.copy()

    def getActualTCPSpeed(self):
        return self.speed.copy()

    def disconnect(self):
        self.events.append('receive.disconnect')
        self.connected = False


class Control:
    def __init__(self):
        self.connected = True
        self.events = []
        self.fail = {}

    def isConnected(self):
        return self.connected

    def _call(self, name, *args):
        self.events.append((name, args))
        result = self.fail.get(name, True)
        if isinstance(result, Exception):
            raise result
        return result

    def moveJ(self, *args):
        return self._call('moveJ', *args)

    def servoJ(self, *args):
        return self._call('servoJ', *args)

    def servoL(self, *args):
        return self._call('servoL', *args)

    def servoStop(self):
        return self._call('servoStop')

    def stopL(self):
        return self._call('stopL')

    def stopJ(self):
        return self._call('stopJ')

    def stopScript(self):
        return self._call('stopScript')

    def disconnect(self):
        self._call('disconnect')
        self.connected = False


class TransportTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.receive = Receive(self.clock)
        self.control = Control()
        self.hosts = []
        self.transport = URRTDETransport(
            control_factory=lambda h: self.create(self.control, h),
            receive_factory=lambda h: self.create(self.receive, h),
            clock=self.clock, sleep=self.clock.sleep, stop_timeout_s=.5, settle_s=.04)

    def create(self, obj, host):
        self.hosts.append(host)
        obj.connected = True
        return obj

    def test_backend_delegation_and_state_conventions(self):
        backend = URRobotBackend('mock-robot', transport=self.transport)
        backend.connect()
        state = backend.read_state()
        self.assertEqual(self.hosts, ['mock-robot']*2)
        self.assertIsInstance(state, HardwareState)
        np.testing.assert_array_equal(state.q, self.receive.q)
        np.testing.assert_array_equal(state.dq, self.receive.dq)
        np.testing.assert_array_equal(state.tcp_pose, self.receive.pose)
        self.assertEqual(state.tcp_pose_m.shape, (4, 4))
        np.testing.assert_allclose(state.R_base_tcp@[1, 0, 0], [0, 1, 0], atol=1e-14)
        np.testing.assert_array_equal(state.tcp_pose_m[:3, :3], state.R_base_tcp)
        np.testing.assert_array_equal(state.tcp_pose_m[:3, 3], state.tcp_pose[:3])
        self.assertFalse(state.force_valid)
        self.assertTrue(np.isnan(state.wrench_N_m).all())
        backend.command_joint_position(np.ones(6))
        self.assertEqual(self.control.events[-1], ('servoJ', ([1.]*6, 0., 0., .008, .1, 300)))
        with self.assertRaises(NotImplementedError):
            backend.command_joint_velocity(np.zeros(6))
        with self.assertRaisesRegex(RuntimeError, 'provider'):
            backend.read_force()
        backend.disconnect()
        self.assertFalse(self.transport.stop_unconfirmed)

    def test_move_servo_parameter_mapping(self):
        self.transport.connect('mock')
        self.transport.move_j(np.ones(6))
        self.assertEqual(self.control.events[-1], ('moveJ', ([1.]*6, .1, .2, True)))
        self.transport.servo_l(np.zeros(6), dt=.004, lookahead_time=.05, gain=600)
        self.assertEqual(self.control.events[-1], ('servoL', ([0.]*6, 0., 0., .004, .05, 600)))

    def test_motion_argument_validation_never_dispatches(self):
        self.transport.connect('mock')
        for call in (lambda: self.transport.move_j([0]*5),
                     lambda: self.transport.move_j([0]*6, speed=-1),
                     lambda: self.transport.servo_j([np.nan]*6),
                     lambda: self.transport.servo_l([0]*6, dt=0),
                     lambda: self.transport.servo_l([0]*6, lookahead_time=.01),
                     lambda: self.transport.servo_j([0]*6, gain=99)):
            with self.assertRaises(ValueError):
                call()
        self.assertEqual(self.control.events, [])

    def test_emergency_latches_all_motion_and_explicit_reset(self):
        self.transport.connect('mock')
        self.transport.move_j(np.zeros(6))
        self.transport.emergency_stop('force')
        self.assertEqual([e[0] for e in self.control.events][-3:], ['servoStop', 'stopL', 'stopJ'])
        count = len(self.control.events)
        for call in (lambda: self.transport.move_j(np.zeros(6)),
                     lambda: self.transport.servo_j(np.zeros(6)),
                     lambda: self.transport.servo_l(np.zeros(6))):
            with self.assertRaisesRegex(RuntimeError, 'E_STOP'):
                call()
        self.assertEqual(count, len(self.control.events))
        self.transport.reset_emergency_stop()
        self.assertFalse(self.transport.emergency_stopped)
        self.transport.servo_j(np.zeros(6))

    def test_disconnect_stops_before_script_close_and_keeps_latch_on_reconnect(self):
        self.transport.connect('mock')
        self.transport.disconnect()
        self.assertEqual([e[0] for e in self.control.events], ['servoStop', 'stopL', 'stopScript', 'disconnect'])
        self.assertFalse(self.receive.connected)
        self.transport.disconnect()
        self.transport.connect()
        with self.assertRaisesRegex(RuntimeError, 'E_STOP'):
            self.transport.move_j(np.zeros(6))

    def test_failed_stop_attempts_remaining_calls_and_cleans_both_interfaces(self):
        self.transport.connect('mock')
        self.control.fail['servoStop'] = OSError('stop failed')
        with self.assertRaisesRegex(RuntimeError, 'stop_unconfirmed'):
            self.transport.disconnect()
        self.assertEqual([e[0] for e in self.control.events], ['servoStop', 'stopL', 'stopScript', 'disconnect'])
        self.assertFalse(self.receive.connected)
        self.assertTrue(self.transport.stop_unconfirmed)

    def test_false_return_is_failure_and_movement_failure_latches(self):
        self.transport.connect('mock')
        self.control.fail['servoL'] = False
        with self.assertRaisesRegex(RuntimeError, 'not accepted'):
            self.transport.servo_l(np.zeros(6))
        self.assertTrue(self.transport.emergency_stopped)
        self.receive.dq = np.ones(6)
        self.control.fail['stopL'] = False
        self.transport.emergency_stop('retry')
        with self.assertRaisesRegex(RuntimeError, 'unresolved'):
            self.transport.reset_emergency_stop()

    def test_stationary_redundant_stop_reject_does_not_raise(self):
        self.transport.connect('mock')
        self.control.fail['stopL'] = False
        self.control.fail['stopScript'] = False
        self.transport.disconnect()
        self.assertFalse(self.transport.stop_unconfirmed)
        self.assertEqual(self.transport.stop_errors, [])
        self.assertTrue(any(item.startswith('stopL:') for item in self.transport.stop_info))
        self.assertTrue(any(item.startswith('stopScript:') for item in self.transport.stop_info))
        self.assertFalse(self.receive.connected)

    def test_moving_redundant_stop_reject_still_unconfirmed(self):
        self.transport.connect('mock')
        self.receive.dq = np.ones(6)
        self.control.fail['stopL'] = False
        self.control.fail['stopScript'] = False
        with self.assertRaisesRegex(RuntimeError, 'stop_unconfirmed'):
            self.transport.disconnect()
        self.assertTrue(self.transport.stop_unconfirmed)
        self.assertTrue(any(item.startswith('stopL:') for item in self.transport.stop_errors))
        self.assertFalse(self.receive.connected)

    def test_stale_or_moving_feedback_never_confirms_stop(self):
        for mode in ('freeze', 'dq', 'speed'):
            with self.subTest(mode=mode):
                self.setUp()
                self.transport.connect('mock')
                if mode == 'freeze':
                    self.receive.freeze = True
                else:
                    setattr(self.receive, mode, np.ones(6))
                with self.assertRaisesRegex(RuntimeError, 'stop_unconfirmed'):
                    self.transport.disconnect()
                self.assertFalse(self.receive.connected)

    def test_partial_connection_failure_cleans_receive(self):
        self.transport._control_factory = lambda host: (_ for _ in ()).throw(OSError('cannot connect'))
        with self.assertRaises(OSError):
            self.transport.connect('mock')
        self.assertFalse(self.receive.connected)
        self.assertTrue(self.transport.emergency_stopped)

    def test_wrench_injection_and_invalid_state(self):
        self.transport._wrench_provider = lambda: np.arange(6.)
        self.transport.connect('mock')
        self.assertTrue(self.transport.read_state().force_valid)
        np.testing.assert_array_equal(self.transport.read_force(), np.arange(6.))
        self.receive.q[0] = np.nan
        with self.assertRaises(ValueError):
            self.transport.read_state()
        self.transport._wrench_provider = lambda: np.zeros(3)
        with self.assertRaises(ValueError):
            self.transport.read_force()

    def test_stop_not_blocked_by_inflight_sdk_motion(self):
        self.transport.connect('mock')
        entered, release = threading.Event(), threading.Event()
        failures = []

        def blocking(*args):
            entered.set()
            if not release.wait(2.):
                raise RuntimeError('test timeout')
            return True

        def send():
            try:
                self.transport.servo_j(np.zeros(6))
            except RuntimeError as exc:
                failures.append(str(exc))

        self.control.servoJ = blocking
        thread = threading.Thread(target=send)
        thread.start()
        try:
            self.assertTrue(entered.wait(1.))
            self.transport.emergency_stop('concurrent')
            self.assertIn('servoStop', [e[0] for e in self.control.events])
            with self.assertRaisesRegex(RuntimeError, 'in flight'):
                self.transport.reset_emergency_stop()
        finally:
            release.set()
            thread.join(2.)
        self.assertFalse(thread.is_alive())
        self.assertTrue(failures)

    def test_new_stop_during_reset_is_never_cleared(self):
        self.transport.connect('mock')
        self.transport.emergency_stop('first')
        original_sleep = self.clock.sleep
        called = []

        def new_stop(dt):
            original_sleep(dt)
            if not called:
                called.append(True)
                self.transport.emergency_stop('second')

        self.transport._sleep = new_stop
        with self.assertRaisesRegex(RuntimeError, 'new stop'):
            self.transport.reset_emergency_stop()
        self.assertTrue(self.transport.emergency_stopped)
        self.assertEqual(self.transport.stop_reason, 'second')

    def test_inflight_stop_cannot_be_reset(self):
        self.transport.connect('mock')
        entered, release = threading.Event(), threading.Event()

        def blocked_stop():
            entered.set()
            return release.wait(2.)

        self.control.servoStop = blocked_stop
        thread = threading.Thread(target=lambda: self.transport.emergency_stop('pending'))
        thread.start()
        try:
            self.assertTrue(entered.wait(1.))
            with self.assertRaisesRegex(RuntimeError, 'stop call is in flight'):
                self.transport.reset_emergency_stop()
        finally:
            release.set()
            thread.join(2.)
        self.assertTrue(self.transport.emergency_stopped)
        self.assertFalse(thread.is_alive())

    def test_rodrigues_zero_small_and_pi(self):
        np.testing.assert_array_equal(rotvec_to_matrix(np.zeros(3)), np.eye(3))
        np.testing.assert_allclose(rotvec_to_matrix([0, 0, np.pi]), np.diag([-1., -1., 1.]), atol=1e-14)
        small = rotvec_to_matrix([1e-10, 0, 0])
        np.testing.assert_allclose(small.T@small, np.eye(3), atol=1e-16)


def synthetic_samples():
    rng = np.random.default_rng(20261216)
    rotations = np.array([rotvec_to_matrix(rng.normal(size=3)) for _ in range(8)])
    bias, gravity = np.array([.2, -.3, .1]), np.array([.4, -.6, -4.8])
    forces = np.array([bias+r.T@gravity for r in rotations])
    return rotations, forces, bias, gravity


class GravityTests(unittest.TestCase):
    def test_eight_random_orientations_fit_and_compensation_below_one_micro_newton(self):
        rotations, forces, bias, gravity = synthetic_samples()
        model = GravityCompensator()
        fit = model.fit_from_samples(rotations, forces)
        self.assertLess(max(fit['residuals_N']), 1e-6)
        np.testing.assert_allclose(model.force_bias_sensor, bias, atol=1e-12)
        np.testing.assert_allclose(model.g_world, gravity, atol=1e-12)
        self.assertAlmostEqual(model.mass_kg, np.linalg.norm(gravity)/9.80665)
        for rotation, force in zip(rotations, forces):
            self.assertLess(np.linalg.norm(model.compensate(force, rotation)), 1e-6)
            external = np.array([.7, -.2, .4])
            np.testing.assert_allclose(model.compensate(force+rotation.T@external, rotation), external, atol=1e-12)

    def test_mass_only_model_and_conflicting_mass(self):
        model = GravityCompensator(mass_kg=.5)
        np.testing.assert_allclose(model.compensate([0, 0, -.5*9.80665], np.eye(3)), np.zeros(3))
        with self.assertRaises(ValueError):
            GravityCompensator(g_world=[0, 0, -9.80665], mass_kg=.5)

    def test_json_round_trip_and_no_overwrite(self):
        rotations, forces, _, _ = synthetic_samples()
        model = GravityCompensator(R_flange_sensor=rotations[0], filter_order=2, cutoff_hz=5., deadband_N=.02)
        model.fit_from_samples(rotations, forces)
        with tempfile.TemporaryDirectory() as root:
            path = Path(root)/'calib.json'
            model.save(path)
            restored = GravityCompensator.load(path)
            np.testing.assert_allclose(restored.R_flange_sensor, model.R_flange_sensor)
            np.testing.assert_allclose(restored.g_world, model.g_world)
            self.assertEqual(restored.filter_order, 2)
            self.assertEqual(restored.deadband_N, .02)
            before = path.read_bytes()
            with self.assertRaises(FileExistsError):
                model.save(path)
            self.assertEqual(before, path.read_bytes())
            self.assertEqual(len(list(Path(root).iterdir())), 1)
            record = json.loads(before)
            for key, value in (('force_unit', 'kg'), ('frame', 'planning_world'), ('mass_kg', 90.)):
                wrong = copy.deepcopy(record)
                wrong[key] = value
                path.write_text(json.dumps(wrong))
                with self.assertRaises(ValueError):
                    GravityCompensator.load(path)

    def test_radial_deadband_continuity_and_direction(self):
        model = GravityCompensator(deadband_N=.5)
        np.testing.assert_array_equal(model.compensate([.3, .4, 0], np.eye(3)), np.zeros(3))
        np.testing.assert_allclose(model.compensate([.6, .8, 0], np.eye(3)), [.3, .4, 0])
        self.assertLess(np.linalg.norm(model.compensate([.500001, 0, 0], np.eye(3))), 1.1e-6)

    def test_first_second_order_filter_step_and_reset(self):
        first = GravityCompensator(filter_order=1, cutoff_hz=5.)
        second = GravityCompensator(filter_order=2, cutoff_hz=5.)
        for model in (first, second):
            model.compensate([0, 0, 0], np.eye(3), dt=.01)
        alpha = 1-np.exp(-2*np.pi*5*.01)
        self.assertAlmostEqual(first.compensate([1, 0, 0], np.eye(3), dt=.01)[0], alpha)
        self.assertAlmostEqual(second.compensate([1, 0, 0], np.eye(3), dt=.01)[0], alpha**2)
        for model in (first, second):
            previous = 0.
            for _ in range(100):
                value = model.compensate([1, 0, 0], np.eye(3), dt=.01)[0]
                self.assertGreaterEqual(value, previous)
                self.assertLessEqual(value, 1.)
                previous = value
            self.assertAlmostEqual(value, 1., places=9)
            model.reset_filter()
            np.testing.assert_allclose(model.compensate([2, 0, 0], np.eye(3), dt=.01), [2, 0, 0])
            with self.assertRaises(ValueError):
                model.compensate([1, 0, 0], np.eye(3))

    def test_filter_runs_after_rotation_in_base_coordinates(self):
        model = GravityCompensator(filter_order=1)
        for rotation in synthetic_samples()[0]:
            external = np.array([1., 2., 3.])
            np.testing.assert_allclose(model.compensate(rotation.T@external, rotation, dt=.01), external, atol=1e-12)

    def test_rank_deficient_duplicate_and_ill_conditioned_samples_rejected(self):
        rotations, forces, _, _ = synthetic_samples()
        bad = [np.repeat(np.eye(3)[None], 8, axis=0),
               np.array([rotvec_to_matrix([0, 0, t]) for t in np.linspace(0, 1, 8)]),
               np.array([rotvec_to_matrix([t, t*t, 0]) for t in np.linspace(0, 1e-6, 8)])]
        model = GravityCompensator()
        for sample in bad:
            with self.assertRaises(ValueError):
                model.fit_from_samples(sample, forces)
        with self.assertRaises(ValueError):
            model.fit_from_samples(rotations[:5], forces[:5])
        np.testing.assert_array_equal(model.g_world, np.zeros(3))

    def test_invalid_force_rotation_and_filter_config(self):
        model = GravityCompensator()
        for raw, matrix in (([np.nan, 0, 0], np.eye(3)), ([0, 0, 0], np.zeros((3, 3))),
                            ([0, 0, 0], np.diag([1, 1, -1]))):
            with self.assertRaises(ValueError):
                model.compensate(raw, matrix)
        for kwargs in (dict(filter_order=3), dict(deadband_N=-1), dict(cutoff_hz=0), dict(mass_kg=np.nan)):
            with self.assertRaises(ValueError):
                GravityCompensator(**kwargs)


class Sensor:
    def __init__(self, clock, receive):
        self.clock, self.receive = clock, receive
        self.mount = self.tcp = np.eye(3)
        self.bias, self.gravity = np.array([.1, .2, -.1]), np.array([.4, -.2, -3.])
        self.scale = 2.
        self.freeze = self.noise = self.absent = False
        self.stopped = self.started = False

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True

    def get_latest_sample(self):
        if self.absent:
            return None
        rotation = rotvec_to_matrix(self.receive.pose[3:])@self.tcp.T@self.mount
        force = self.bias+rotation.T@self.gravity
        if self.noise:
            force += np.sin(self.clock()*1000)*np.ones(3)
        return {'wrench': np.r_[force/self.scale, np.zeros(3)],
                'timestamp_monotonic_s': 0. if self.freeze else self.clock()}


class CalibrationTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.receive = Receive(self.clock)
        self.sensor = Sensor(self.clock, self.receive)
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.out = Path(self.temp.name)/'calib.json'

    def collect(self, **overrides):
        kwargs = dict(force_scale_to_n=2., R_flange_sensor=self.sensor.mount,
                      R_flange_tcp=self.sensor.tcp, clock=self.clock, sleep=self.clock.sleep)
        kwargs.update(overrides)
        return collect_static_sample(self.sensor, self.receive, **kwargs)

    def calibrate(self, input_fn=lambda text: '', **kwargs):
        return run_calibration(self.sensor, self.receive, out=self.out, force_scale_to_n=2.,
                               R_flange_sensor=self.sensor.mount, R_flange_tcp=self.sensor.tcp,
                               input_fn=input_fn, print_fn=lambda text: None,
                               clock=self.clock, sleep=self.clock.sleep, **kwargs)

    def test_static_window_and_installation_coordinate_chain(self):
        self.sensor.mount = rotvec_to_matrix([.2, .3, .1])
        self.sensor.tcp = rotvec_to_matrix([-.3, .1, .2])
        record = self.collect()
        expected = rotvec_to_matrix(self.receive.pose[3:])@self.sensor.tcp.T@self.sensor.mount
        np.testing.assert_allclose(record['R_base_sensor'], expected)
        np.testing.assert_allclose(record['force_sensor_N'], self.sensor.bias+expected.T@self.sensor.gravity)
        self.assertLess(record['std_3d_N'], .05)
        self.assertGreaterEqual(len(record['frames']), 20)
        times = [frame['sensor_timestamp_s'] for frame in record['frames']]
        self.assertEqual(len(times), len(set(times)))
        self.assertGreater(times[-1]-times[0], .97)

    def test_frozen_stream_is_not_recounted(self):
        self.sensor.freeze = True
        with self.assertRaisesRegex(StaticSampleError, 'stale'):
            self.collect()

    def test_force_noise_movement_and_stale_robot_rejected(self):
        self.sensor.noise = True
        with self.assertRaisesRegex(StaticSampleError, 'Std_3D'):
            self.collect()
        self.sensor.noise = False
        self.receive.dq[:] = .02
        with self.assertRaisesRegex(StaticSampleError, 'moving'):
            self.collect()
        self.receive.dq[:] = 0.
        self.receive.freeze = True
        with self.assertRaisesRegex(StaticSampleError, 'Stale robot'):
            self.collect()

    def test_orientation_drift_rejected(self):
        original = self.receive.getActualTCPPose

        def drifting():
            pose = original()
            pose[3] += self.clock()
            return pose

        self.receive.getActualTCPPose = drifting
        with self.assertRaisesRegex(StaticSampleError, 'drift'):
            self.collect()

    def test_missing_nonfinite_and_insufficient_force_data_rejected(self):
        self.sensor.absent = True
        with self.assertRaisesRegex(StaticSampleError, 'No force'):
            self.collect()
        self.sensor.absent = False
        with self.assertRaisesRegex(StaticSampleError, '20 distinct'):
            self.collect(duration_s=.01)
        self.sensor.bias[0] = np.nan
        with self.assertRaises(ValueError):
            self.collect()

    def test_full_eight_pose_fit_save_and_cleanup(self):
        rng = np.random.default_rng(98)
        orientations = iter(rng.normal(size=(8, 3)))

        def prompt(text):
            self.receive.pose[3:] = next(orientations)
            return ''

        fit = self.calibrate(input_fn=prompt)
        self.assertLess(max(fit['residuals_N']), 1e-6)
        restored = GravityCompensator.load(self.out)
        np.testing.assert_allclose(restored.g_world, self.sensor.gravity, atol=1e-12)
        np.testing.assert_allclose(restored.force_bias_sensor, self.sensor.bias, atol=1e-12)
        diagnostics = json.loads(self.out.with_name('calib.samples.json').read_text())
        self.assertEqual(len(diagnostics['poses']), 8)
        self.assertTrue(self.sensor.stopped)
        self.assertFalse(self.receive.connected)

    def test_retry_rejected_pose_without_adding_it_to_fit(self):
        rng = np.random.default_rng(12)
        calls = []

        def prompt(text):
            calls.append(text)
            self.receive.pose[3:] = rng.normal(size=3)
            self.sensor.noise = len(calls) == 1
            return ''

        fit = self.calibrate(input_fn=prompt, poses=6)
        self.assertEqual(len(calls), 7)
        self.assertEqual(len(fit['residuals_N']), 6)

    def test_interrupt_cleans_both_resources(self):
        def interrupt(text):
            raise KeyboardInterrupt()

        with self.assertRaises(KeyboardInterrupt):
            self.calibrate(input_fn=interrupt)
        self.assertTrue(self.sensor.stopped)
        self.assertFalse(self.receive.connected)
        self.assertFalse(self.out.exists())

    def test_nonfinite_pose_can_be_retried(self):
        rng = np.random.default_rng(99)
        attempts = []

        def prompt(text):
            attempts.append(text)
            self.receive.pose[3:] = rng.normal(size=3)
            self.sensor.bias[0] = np.nan if len(attempts) == 1 else .1
            return ''

        fit = self.calibrate(input_fn=prompt, poses=6)
        self.assertEqual(len(attempts), 7)
        self.assertLess(fit['rms_N'], 1e-6)

    def test_noisy_stream_timeout_then_interrupt_has_cleanup(self):
        self.sensor.absent = True
        prompts = []

        def prompt(text):
            prompts.append(text)
            if len(prompts) == 2:
                raise KeyboardInterrupt()
            return ''

        with self.assertRaises(KeyboardInterrupt):
            self.calibrate(input_fn=prompt)
        self.assertGreaterEqual(self.clock(), 3.)
        self.assertTrue(self.sensor.stopped)
        self.assertFalse(self.receive.connected)

    def test_cleanup_failure_does_not_hide_interrupt_or_skip_second_cleanup(self):
        def interrupt(text):
            raise KeyboardInterrupt()

        with patch.object(self.sensor, 'stop', side_effect=OSError('close failed')):
            with self.assertRaises(KeyboardInterrupt) as context:
                self.calibrate(input_fn=interrupt)
        self.assertFalse(self.receive.connected)
        self.assertIn('Cleanup failed', context.exception.__notes__[0])

    def test_existing_file_refused_and_closed(self):
        self.out.write_text('original')
        with self.assertRaises(FileExistsError):
            self.calibrate()
        self.assertEqual(self.out.read_text(), 'original')
        self.assertFalse(self.sensor.started)
        self.assertFalse(self.receive.connected)

    def test_main_uses_only_receive_factory_and_explicit_scale_rotations(self):
        from types import SimpleNamespace
        mount_path, tcp_path = Path(self.temp.name)/'mount.json', Path(self.temp.name)/'tcp.json'
        for path in (mount_path, tcp_path):
            path.write_text(json.dumps(np.eye(3).tolist()))
        with patch.dict(sys.modules, {'rtde_receive': SimpleNamespace(RTDEReceiveInterface=lambda h: self.receive)}), \
             patch('control.real_force.calibrate_gravity.KunweiForceSensor', return_value=self.sensor) as factory, \
             patch('control.real_force.calibrate_gravity.run_calibration') as run, \
             patch('builtins.print'):
            main(['--robot-ip', 'mock', '--sensor-ip', 'sensor:5153', '--out', str(self.out),
                  '--force-scale-to-n', '2', '--mount-rotation-json', str(mount_path),
                  '--tcp-in-flange-json', str(tcp_path)])
            factory.assert_called_once_with(ip='sensor', port=5153, mode='stream')
            self.assertEqual(run.call_args.kwargs['force_scale_to_n'], 2.)
            main(['--robot-ip', 'mock', '--sensor-ip', 'sensor:5153', '--out', str(self.out),
                  '--force-scale-to-n', '1', '--sensor-mode', 'query',
                  '--mount-rotation-json', str(mount_path),
                  '--tcp-in-flange-json', str(tcp_path)])
            self.assertEqual(factory.call_args.kwargs['mode'], 'query')


class DependencyTests(unittest.TestCase):
    def test_no_optional_sdk_or_forbidden_dependencies_needed_for_import_fit_or_help(self):
        script = '''
import builtins, runpy, sys
original = builtins.__import__
def blocked(name, *args, **kwargs):
    if name.split('.')[0] in {'mujoco', 'open3d', 'rospy', 'rtde_control', 'rtde_receive'}:
        raise AssertionError('Forbidden offline import: '+name)
    return original(name, *args, **kwargs)
builtins.__import__ = blocked
from control.real_force import URRTDETransport, GravityCompensator
from tests.test_real_force_transport_gravity import synthetic_samples
r, f, _, _ = synthetic_samples()
assert GravityCompensator().fit_from_samples(r, f)['rms_N'] < 1e-6
transport = URRTDETransport('not-connected')
sys.argv = ['calibrate_gravity', '--help']
runpy.run_module('control.real_force.calibrate_gravity', run_name='__main__')
'''
        result = subprocess.run([sys.executable, '-c', script], capture_output=True, text=True, timeout=15)
        self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
        self.assertIn('--force-scale-to-n', result.stdout)


if __name__ == '__main__':
    unittest.main()
