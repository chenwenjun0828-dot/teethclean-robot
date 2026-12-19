"""Offline force migration contracts. Never opens a device or robot socket."""
import copy
import json
from pathlib import Path
import queue
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

import numpy as np

from control.hardware import KunweiForceSensor
from control.hardware.trajectory_contract import SCHEMA, UNITS
from control.real_force import AdmittanceConfig, RealAdmittanceCore, SafetyGuard, TrajectoryLoader


class AdmittanceTests(unittest.TestCase):
    def test_retreat_direction_and_approach_direction(self):
        for force, sign in ((2., 1), (0., -1), (-.2, -1)):
            core = RealAdmittanceCore()
            for _ in range(100):
                result = core.step(force, 0., .002)
            self.assertGreater(sign*result['offset_m'], 0.)

    def test_bumpless_engagement_and_target_ramp(self):
        core = RealAdmittanceCore()
        core.engage_bumpless(2., offset_m=.0007)
        self.assertEqual(core.offset_m, .0007)
        self.assertEqual(core.target_force_N, 2.)
        first = core.step(2., 0., .002)
        self.assertLess(abs(first['offset_m']-.0007), 1e-9)
        targets = [first['target_force_N']]
        for _ in range(199):
            targets.append(core.step(2., 0., .002)['target_force_N'])
        self.assertTrue(np.all(np.diff(targets) <= 0))
        self.assertAlmostEqual(targets[-1], 1.)

    def test_bumpless_preserves_velocity(self):
        core = RealAdmittanceCore()
        core.engage_bumpless(1., .0002, .0005)
        self.assertEqual(core.velocity_m_s, .0005)
        next_offset = core.step(1., 0., .002)['offset_m']
        self.assertGreater(next_offset, .0002)
        self.assertLess(next_offset-.0002, .0005*.002)

    def test_tangent_slowdown_confirmation_and_progressive_unload(self):
        core = RealAdmittanceCore()
        core.engage_bumpless(1.)
        normal = core.step(1., 0., .002)
        slow = core.step(1., 1., .002)
        self.assertEqual(normal['feed_scale'], 1.)
        self.assertAlmostEqual(slow['feed_scale'], .5)
        for _ in range(99):
            result = core.step(1., 1.5, .002)
            self.assertEqual(result['state'], 'NORMAL')
        result = core.step(1., 1.5, .002)
        self.assertEqual(result['state'], 'SOFT_UNLOAD')
        self.assertEqual(result['feed_scale'], 0.)
        self.assertGreater(result['target_force_N'], .99)
        targets = [result['target_force_N']]
        for _ in range(200):
            result = core.step(1., 1.5, .002)
            targets.append(result['target_force_N'])
        self.assertTrue(np.all(np.diff(targets) <= 1e-14))
        self.assertLess(max(abs(np.diff(targets))), .006)
        self.assertAlmostEqual(result['target_force_N'], .4)
        self.assertGreater(result['offset_m'], 0.)

    def test_resultant_immediate_unload_then_smooth_recovery(self):
        core = RealAdmittanceCore()
        core.engage_bumpless(1.)
        result = core.step(2.5, 0., .002)
        self.assertEqual(result['state'], 'SOFT_UNLOAD')
        for _ in range(210):
            core.step(2.5, 0., .002)
        for _ in range(99):
            self.assertEqual(core.step(1., 0., .002)['feed_scale'], 0.)
        scales, targets = [], []
        for _ in range(210):
            result = core.step(1., 0., .002)
            scales.append(result['feed_scale'])
            targets.append(result['target_force_N'])
        self.assertEqual(result['state'], 'NORMAL')
        self.assertAlmostEqual(scales[-1], 1.)
        self.assertTrue(np.all(np.diff(scales) >= 0.))
        self.assertLess(max(np.diff(scales)), .01)
        self.assertTrue(np.all(np.diff(targets) >= 0.))

    def test_recovery_interrupt_has_no_target_jump(self):
        core = RealAdmittanceCore()
        core.engage_bumpless(1.)
        for _ in range(201):
            core.step(2.5, 0., .002)
        for _ in range(150):
            previous = core.step(1., 0., .002)
        result = core.step(1., .8, .002)
        self.assertEqual(result['state'], 'SOFT_UNLOAD')
        self.assertEqual(result['feed_scale'], 0.)
        self.assertLess(abs(result['target_force_N']-previous['target_force_N']), 1e-5)

    def test_velocity_acceleration_travel_limits_and_reset(self):
        core = RealAdmittanceCore()
        for force in (3., -2.):
            for _ in range(2000):
                velocity = core.velocity_m_s
                core.step(force, 0., .002)
                self.assertLessEqual(abs(core.offset_m), .003)
                self.assertLessEqual(abs(core.velocity_m_s), .002)
                # Saturation may zero an outward velocity; no actual increment
                # can cross the travel boundary.
                if abs(core.offset_m) < .003:
                    self.assertLessEqual(abs(core.velocity_m_s-velocity), .0001+1e-14)
        core.reset()
        self.assertEqual(core.offset_m, 0.)
        self.assertEqual(core.state, 'NORMAL')

    def test_invalid_samples_do_not_update(self):
        core = RealAdmittanceCore()
        for args in ((np.nan, 0., .002), (1., np.inf, .002), (1., -1., .002),
                     (1., 0., 0.), (1., 0., .021)):
            with self.subTest(args=args), self.assertRaises(ValueError):
                core.step(*args)
        self.assertEqual(core.offset_m, 0.)
        with self.assertRaises(ValueError):
            core.engage_bumpless(1., .004)
        with self.assertRaises(ValueError):
            AdmittanceConfig(unload_target_N=2.)


class GuardTests(unittest.TestCase):
    def command(self, guard=None, **overrides):
        values = dict(raw_wrench=np.zeros(6), compensated_wrench=np.zeros(6),
                      sample_age_s=.002, previous_offset_m=0., requested_offset_m=.001,
                      previous_position_m=np.zeros(3), requested_position_m=[.001, .001, .001])
        values.update(overrides)
        return (guard or SafetyGuard()).check_and_limit(**values)

    def test_raw_and_compensated_resultant_emergency(self):
        for key in ('raw_wrench', 'compensated_wrench'):
            result = self.command(**{key: [2.5, 2.5, 0., 0., 0., 0.]})
            self.assertEqual(result['state'], 'E_STOP')
            self.assertFalse(result['send_allowed'])
            np.testing.assert_array_equal(result['position_m'], np.zeros(3))

    def test_exact_force_age_boundaries_and_torque_units(self):
        result = self.command(raw_wrench=[3.5, 0, 0, 100, 100, 100], sample_age_s=.03)
        self.assertTrue(result['send_allowed'])
        self.assertFalse(self.command(raw_wrench=[3.50001, 0, 0, 0, 0, 0])['send_allowed'])

    def test_watchdog_and_nonfinite_inputs(self):
        cases = [dict(sample_age_s=.030001), dict(sample_age_s=-.001), dict(sample_age_s=None),
                 dict(sample_age_s=np.nan), dict(raw_wrench=None),
                 dict(raw_wrench=[0., 0., 0., 0., np.nan, 0.]),
                 dict(compensated_wrench=[0., 0., np.inf, 0., 0., 0.]),
                 dict(requested_position_m=[0., np.nan, 0.]), dict(requested_offset_m=np.inf)]
        for case in cases:
            with self.subTest(case=case):
                result = self.command(**case)
                self.assertEqual(result['state'], 'E_STOP')
                self.assertFalse(result['send_allowed'])

    def test_fault_latched_until_explicit_reset(self):
        guard = SafetyGuard()
        fault = self.command(guard, sample_age_s=.04)
        result = self.command(guard)
        self.assertEqual(result['reason'], fault['reason'])
        self.assertFalse(result['send_allowed'])
        guard.reset()
        self.assertTrue(self.command(guard)['send_allowed'])

    def test_joint_normal_and_cartesian_increment_scaling(self):
        result = self.command()
        self.assertTrue(result['limited'])
        self.assertAlmostEqual(np.linalg.norm(result['position_m']), .0003)
        self.assertAlmostEqual(result['offset_m'], result['position_m'][0])
        normal = self.command(requested_position_m=[.0001, 0., 0.], requested_offset_m=-.002)
        self.assertAlmostEqual(normal['offset_m'], -.0003)
        self.assertAlmostEqual(normal['position_m'][0], .000015)

    def test_previous_sent_command_is_reference(self):
        guard = SafetyGuard()
        a = self.command(guard, previous_position_m=[.1, .2, .3], previous_offset_m=.005)
        b = self.command(guard, previous_position_m=[.1, .2, .3], previous_offset_m=.005)
        np.testing.assert_array_equal(a['position_m'], b['position_m'])
        self.assertLessEqual(np.linalg.norm(a['position_m']-[.1, .2, .3]), .0003+1e-15)
        small = self.command(requested_position_m=[.0001, 0, 0], requested_offset_m=.0001)
        self.assertFalse(small['limited'])

    def test_invalid_previous_command_cannot_be_sent(self):
        result = self.command(previous_position_m=[np.nan, 0., 0.])
        self.assertFalse(result['send_allowed'])
        self.assertIsNone(result['position_m'])
        for kwargs in (dict(emergency_force_N=0.), dict(max_step_m=np.inf), dict(max_force_age_s=-1.)):
            with self.assertRaises(ValueError):
                SafetyGuard(**kwargs)


def trajectory_record(tcp=True, derivatives=True):
    record = {'joint_names': ['q'+str(i) for i in range(6)], 'points': []}
    for t in (0., 1., 2.):
        point = {'time_from_start': t, 'positions': [t**3]*6}
        if derivatives:
            point.update(velocities=[3*t*t]*6, accelerations=[6*t]*6)
        if tcp:
            # Equivalent quaternion signs must not cause an interpolated spin.
            point['tcp_pose'] = [t, 2*t, 3*t, 0., 0., 0., (-1.)**int(t)]
        record['points'].append(point)
    return record


class TrajectoryTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='real-force-tests-')
        self.addCleanup(self.temp.cleanup)
        self.directory = Path(self.temp.name)/'standoff_2mm'
        self.directory.mkdir()
        self.path = self.directory/'trajectory.json'

    def load(self, record=None, **kwargs):
        self.path.write_text(json.dumps(trajectory_record() if record is None else record), encoding='utf-8')
        return TrajectoryLoader(self.directory, **kwargs)

    def test_linear_and_quintic_with_derivatives(self):
        loader = self.load()
        np.testing.assert_allclose(loader.sample(.25)['positions'], [.25]*6)
        np.testing.assert_allclose(loader.sample(.25, 'quintic')['positions'], [.25**3]*6)
        for t in (0., 1., 2.):
            np.testing.assert_allclose(loader.sample(t, 'quintic')['positions'], [t**3]*6)

    def test_quintic_without_derivatives_and_pose_progress(self):
        loader = self.load(trajectory_record(derivatives=False))
        expected = .103515625  # quintic smoothstep(1/4)
        sample = loader.sample(.25, 'quintic')
        np.testing.assert_allclose(sample['positions'], [expected]*6)
        np.testing.assert_allclose(sample['tcp_pose'][:3], [expected, 2*expected, 3*expected])

    def test_lift_changes_only_tcp_z_and_not_input(self):
        record = trajectory_record()
        loader = self.load(record, z_offset_m=.02)
        before = self.path.read_bytes()
        result = loader.sample(.5)
        np.testing.assert_allclose(result['tcp_pose'], [.5, 1., 1.52, 0., 0., 0., 1.])
        np.testing.assert_allclose(result['positions'], [.5]*6)
        self.assertEqual(before, self.path.read_bytes())

    def test_shortest_arc_and_normalization(self):
        record = trajectory_record()
        record['points'][1]['tcp_pose'][3:] = [0., 0., -np.sqrt(.5), -np.sqrt(.5)]
        sample = self.load(record).sample(.5)['tcp_pose']
        np.testing.assert_allclose(sample[3:], [0., 0., np.sin(np.pi/8), np.cos(np.pi/8)])
        self.assertAlmostEqual(np.linalg.norm(sample[3:]), 1.)

    def test_slice_and_nested_slice_keep_source_curve(self):
        loader = self.load(z_offset_m=.02)
        cut = loader.slice(.3, 1.7)
        np.testing.assert_allclose(cut.times, [0., .7, 1.4])
        self.assertAlmostEqual(cut.duration, 1.4)
        for mode in ('linear', 'quintic'):
            for t in np.linspace(0., cut.duration, 15):
                expected, actual = loader.sample(t+.3, mode), cut.sample(t, mode)
                np.testing.assert_allclose(actual['positions'], expected['positions'], atol=1e-14)
                np.testing.assert_allclose(actual['tcp_pose'], expected['tcp_pose'], atol=1e-14)
            nested = cut.slice(.1, .4)
            np.testing.assert_allclose(nested.sample(.2, mode)['positions'],
                                       loader.sample(.6, mode)['positions'])

    def test_joint_only_trajectory_cannot_be_lifted(self):
        loader = self.load(trajectory_record(tcp=False))
        self.assertIsNone(loader.sample(.5)['tcp_pose'])
        with self.assertRaisesRegex(ValueError, 'no tcp_pose'):
            TrajectoryLoader(self.path, z_offset_m=.02)

    def test_full_export_units_and_reference_validation(self):
        record = trajectory_record()
        record.update(schema=SCHEMA, units=UNITS, tcp_reference_frame='planning_world')
        self.assertEqual(self.load(record).tcp_reference_frame, 'planning_world')
        for key, value in (('schema', 'unknown'), ('units', {}), ('tcp_reference_frame', 'base')):
            invalid = copy.deepcopy(record)
            invalid[key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                self.load(invalid)

    def test_invalid_point_data_rejected(self):
        for key, value in (('time_from_start', 0.), ('positions', [0.]*5),
                           ('positions', [np.nan]*6), ('tcp_pose', [0.]*7)):
            record = trajectory_record()
            record['points'][1][key] = value
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                self.load(record)
        for key in ('tcp_pose', 'accelerations'):
            record = trajectory_record()
            del record['points'][1][key]
            with self.assertRaises(ValueError):
                self.load(record)
        self.path.write_text('{"points": [], "points": []}', encoding='utf-8')
        with self.assertRaisesRegex(ValueError, 'Duplicate'):
            TrajectoryLoader(self.path)

    def test_invalid_sample_and_slice_intervals(self):
        loader = self.load()
        for t in (-.001, 2.001, np.inf):
            with self.assertRaises(ValueError):
                loader.sample(t)
        for bounds in ((0., 0.), (-1., 1.), (0., 3.), (1., np.nan)):
            with self.assertRaises(ValueError):
                loader.slice(*bounds)
        with self.assertRaises(ValueError):
            loader.sample(.5, 'cubic')


class FakeSocket:
    def __init__(self):
        self.chunks = queue.Queue()
        self.sent, self.options, self.timeouts = [], [], []
        self.closed = False
        self.address = None

    def setsockopt(self, *args):
        self.options.append(args)

    def settimeout(self, timeout):
        self.timeouts.append(timeout)

    def connect(self, address):
        self.address = address

    def sendall(self, data):
        self.sent.append(data)

    def recv(self, size):
        try:
            item = self.chunks.get(timeout=.01)
        except queue.Empty:
            raise socket.timeout()
        if isinstance(item, Exception):
            raise item
        return item

    def shutdown(self, how):
        self.chunks.put(b'')

    def close(self):
        self.closed = True


class SensorTests(unittest.TestCase):
    def setUp(self):
        self.socket = FakeSocket()
        self.factory = patch('control.hardware.kunwei.socket.socket', return_value=self.socket)
        self.mock_factory = self.factory.start()
        self.addCleanup(self.factory.stop)
        self.sensor = KunweiForceSensor()
        self.addCleanup(self.sensor.stop)

    def wait_for(self, predicate):
        deadline = time.monotonic()+2.
        while time.monotonic() < deadline:
            if predicate():
                return
            threading.Event().wait(.001)
        self.fail('Receiver did not reach expected state within 2 seconds')

    @staticmethod
    def frame(values):
        return b'\x48\xaa'+struct.pack('<ffffff', *values)+b'\x0d\x0a'

    def test_explicit_start_options_and_stop_restart(self):
        self.mock_factory.assert_not_called()
        self.assertIsNone(self.sensor.get_latest_sample())
        self.sensor.start()
        self.assertEqual(self.socket.address, ('192.168.50.25', 5152))
        self.assertIn((socket.IPPROTO_TCP, socket.TCP_NODELAY, 1), self.socket.options)
        self.assertIn(.1, self.socket.timeouts)
        self.assertNotIn(.01, self.socket.timeouts)
        if hasattr(socket, 'TCP_QUICKACK'):
            self.assertIn((socket.IPPROTO_TCP, socket.TCP_QUICKACK, 1), self.socket.options)
        self.assertEqual(self.socket.sent, [KunweiForceSensor.START])
        self.assertTrue(self.sensor._thread.daemon)
        with self.assertRaises(RuntimeError):
            self.sensor.start()
        self.socket.chunks.put(self.frame(range(6)))
        self.wait_for(lambda: self.sensor.get_latest_sample() is not None)
        self.sensor.stop()
        self.sensor.stop()
        self.assertEqual(self.socket.sent[-1], KunweiForceSensor.STOP)
        self.assertTrue(self.socket.closed)
        self.assertIsNone(self.sensor.get_latest_sample())
        fresh = FakeSocket()
        self.mock_factory.return_value = fresh
        self.sensor.start()
        self.assertIsNone(self.sensor.get_latest_sample())

    def test_fragmented_header_payload_junk_bad_tail_and_coalesced_frames(self):
        self.sensor.start()
        first = self.frame(range(6))
        second = self.frame(range(6, 12))
        bad = first[:-2]+b'xx'
        self.socket.chunks.put(b'garbage\x48')
        self.socket.chunks.put(first[1:10])
        self.socket.chunks.put(first[10:]+bad+second)
        self.wait_for(lambda: self.sensor.get_latest_force() is not None and
                      self.sensor.get_latest_force()[0] == 6.)
        sample = self.sensor.get_latest_sample()
        np.testing.assert_array_equal(sample['wrench'], range(6, 12))
        self.assertLessEqual(sample['timestamp_monotonic_s'], time.monotonic())
        sample['wrench'][:] = -100
        np.testing.assert_array_equal(self.sensor.get_latest_force(), range(6, 12))

    def test_disconnect_preserves_timestamp_and_reports_error(self):
        self.sensor.start()
        self.socket.chunks.put(self.frame(range(6)))
        self.wait_for(lambda: self.sensor.get_latest_sample() is not None)
        timestamp = self.sensor.get_latest_sample()['timestamp_monotonic_s']
        self.socket.chunks.put(b'')
        self.wait_for(lambda: self.sensor.last_error is not None)
        self.assertEqual(timestamp, self.sensor.get_latest_sample()['timestamp_monotonic_s'])
        self.wait_for(lambda: not self.sensor.running)

    def test_nonfinite_frame_reaches_guard(self):
        self.sensor.start()
        self.socket.chunks.put(self.frame([np.nan, 0, 0, 0, 0, 0]))
        self.wait_for(lambda: self.sensor.get_latest_sample() is not None)
        result = SafetyGuard().check_and_limit(
            raw_wrench=self.sensor.get_latest_force(), compensated_wrench=np.zeros(6),
            sample_age_s=0., previous_offset_m=0., requested_offset_m=0.,
            previous_position_m=np.zeros(3), requested_position_m=np.zeros(3))
        self.assertFalse(result['send_allowed'])

    def test_connection_failure_cleans_socket(self):
        with patch.object(self.socket, 'connect', side_effect=OSError('offline')):
            with self.assertRaises(OSError):
                self.sensor.start()
        self.assertTrue(self.socket.closed)
        self.assertEqual(self.sensor.last_error, 'offline')
        self.assertIsNone(self.sensor.get_latest_sample())

    def test_mode_must_be_stream_or_query(self):
        with self.assertRaisesRegex(ValueError, 'stream or query'):
            KunweiForceSensor(mode='udp')


class QuerySocket(FakeSocket):
    def __init__(self, *, reply=True, split_warmup=False, bad_at=None):
        super().__init__()
        self.reply, self.split_warmup, self.bad_at = reply, split_warmup, bad_at
        self.queries = 0

    def sendall(self, data):
        super().sendall(data)
        if data != KunweiForceSensor.QUERY or not self.reply:
            return
        self.queries += 1
        if self.queries == 1:
            return
        if self.bad_at is not None and self.queries == self.bad_at:
            self.chunks.put(b'\x48\xaa'+b'\x00'*24+b'\x0d\x0a')
            return
        frame = b'\x49\xaa'+struct.pack('<ffffff', float(self.queries), 1, 2, 3, 4, 5)+b'\x0d\x0a'
        if self.split_warmup and self.queries == 2:
            self.chunks.put(frame[:10])
            self.chunks.put(frame[10:])
        else:
            self.chunks.put(frame)


class QuerySensorTests(unittest.TestCase):
    def setUp(self):
        self.socket = QuerySocket(split_warmup=True)
        self.factory = patch('control.hardware.kunwei.socket.socket', return_value=self.socket)
        self.factory.start()
        self.addCleanup(self.factory.stop)
        self.sensor = KunweiForceSensor(mode='query', read_timeout_s=.05)
        self.addCleanup(self.sensor.stop)

    def wait_for(self, predicate):
        deadline = time.monotonic()+2.
        while time.monotonic() < deadline:
            if predicate():
                return
            threading.Event().wait(.001)
        self.fail('Receiver did not reach expected state within 2 seconds')

    def test_query_warms_up_and_keeps_requesting_without_stream_start(self):
        self.assertEqual(self.sensor.mode, 'query')
        self.sensor.start()
        self.assertEqual(self.socket.sent[:3], [
            KunweiForceSensor.STOP, KunweiForceSensor.QUERY, KunweiForceSensor.QUERY])
        self.assertNotIn(KunweiForceSensor.START, self.socket.sent)
        self.wait_for(lambda: self.socket.queries >= 4)
        sample = self.sensor.get_latest_sample()
        self.assertEqual(sample['wrench'].shape, (6,))
        self.assertGreaterEqual(sample['wrench'][0], 2.)
        self.assertIn(.01, self.socket.timeouts)
        if hasattr(socket, 'TCP_QUICKACK'):
            self.assertIn((socket.IPPROTO_TCP, socket.TCP_QUICKACK, 1), self.socket.options)
        self.sensor.stop()
        self.assertEqual(self.socket.sent[-1], KunweiForceSensor.STOP)
        self.assertIsNone(self.sensor.get_latest_sample())

    def test_bad_query_frame_is_not_published(self):
        self.socket.bad_at = 3
        self.sensor.start()
        self.wait_for(lambda: self.sensor.get_latest_force() is not None and
                      self.sensor.get_latest_force()[0] >= 4.)
        self.assertIsNone(self.sensor.last_error)
        self.assertTrue(self.sensor.running)
        self.assertGreaterEqual(self.sensor.resync_count, 1)
        self.assertNotEqual(self.sensor.get_latest_force()[0], 3.)

    def test_query_timeout_requeries_without_stopping(self):
        self.sensor.start()
        self.wait_for(lambda: self.sensor.get_latest_sample() is not None)
        self.socket.reply = False
        self.wait_for(lambda: self.sensor.timeout_requery_count >= 1)
        self.socket.reply = True
        before = self.sensor.get_latest_sample()['timestamp_monotonic_s']
        self.wait_for(lambda: self.sensor.get_latest_sample()['timestamp_monotonic_s'] > before)
        self.assertIsNone(self.sensor.last_error)
        self.assertTrue(self.sensor.running)

    def test_query_partial_frame_timeout_then_recovers(self):
        self.sensor.start()
        self.wait_for(lambda: self.sensor.get_latest_sample() is not None)
        self.socket.reply = False
        time.sleep(.02)
        before = self.sensor.get_latest_sample()['timestamp_monotonic_s']
        self.socket.chunks.put(b'\x49\xaa'+b'\x00'*8)
        self.wait_for(lambda: self.sensor.resync_count >= 1 and
                      self.sensor.timeout_requery_count >= 1)
        self.socket.chunks.put(b'\x49\xaa'+struct.pack('<ffffff', 9, 1, 2, 3, 4, 5)+b'\x0d\x0a')
        self.wait_for(lambda: self.sensor.get_latest_sample()['timestamp_monotonic_s'] > before and
                      self.sensor.get_latest_force()[0] == 9.)
        self.assertIsNone(self.sensor.last_error)
        self.assertTrue(self.sensor.running)

    def test_second_warmup_timeout_closes_socket(self):
        silent = QuerySocket(reply=False)
        with patch('control.hardware.kunwei.socket.socket', return_value=silent):
            failed = KunweiForceSensor(mode='query', read_timeout_s=.05)
            with self.assertRaises(TimeoutError):
                failed.start()
        self.assertTrue(silent.closed)
        self.assertIn('warmup', failed.last_error)
        self.assertIsNone(failed._thread)


class DependencyTests(unittest.TestCase):
    def test_import_and_sample_with_forbidden_dependencies_blocked(self):
        script = '''
import builtins, json, tempfile
from pathlib import Path
original = builtins.__import__
def blocked(name, *args, **kwargs):
    if name.split('.')[0] in {'mujoco', 'open3d', 'rospy'}:
        raise AssertionError('Forbidden import: '+name)
    return original(name, *args, **kwargs)
builtins.__import__ = blocked
from control.real_force import RealAdmittanceCore, SafetyGuard, TrajectoryLoader
from control.hardware import KunweiForceSensor
assert RealAdmittanceCore().step(1., 0., .002)['state'] == 'NORMAL'
with tempfile.TemporaryDirectory() as root:
    path = Path(root)/'trajectory.json'
    path.write_text(json.dumps({'joint_names': list('abcdef'), 'points': [
        {'time_from_start': 0, 'positions': [0]*6},
        {'time_from_start': 1, 'positions': [1]*6}]}))
    assert TrajectoryLoader(path).sample(.5)['positions'][0] == .5
'''
        result = subprocess.run([sys.executable, '-c', script], capture_output=True, text=True, timeout=15)
        self.assertEqual(result.returncode, 0, result.stdout+result.stderr)


if __name__ == '__main__':
    unittest.main()
