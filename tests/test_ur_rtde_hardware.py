"""Standalone ROS-free ur_rtde executor, packaging and Windows keyboard tests."""
import ast
import io
import json
from pathlib import Path
import runpy
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from control.hardware import standalone_keyboard
from control.hardware.standalone_keyboard import KeyboardControl
from control.hardware.standalone_pack import pack_standalone
from control.hardware.trajectory_contract import UR_JOINTS, read_json, sha256, write_json
from control.hardware.ur_rtde_runtime import (UR_ROBOT_MODE_RUNNING, UR_RTDE_OPTIONS,
                                              UR_SAFETY_MODE_NORMAL, ur_rtde_operation)
from tests.test_keyboard_hardware import ScriptedKeyboard
from tests.test_ros1_hardware import Clock, make_bundle


class MockUrRtdeBackend:
    def __init__(self, options, curve, clock, *, read_only=False, start_q=None,
                 stop_ok=True, robot_mode=UR_ROBOT_MODE_RUNNING,
                 safety_mode=UR_SAFETY_MODE_NORMAL, connected=True,
                 control_connected=True, fault=None):
        self.options = options
        self.curve = curve
        self.clock = clock
        self.read_only = read_only
        self.names = list(UR_JOINTS)
        self.q = np.asarray(curve.q[0] if start_q is None else start_q, float).copy()
        self.dq = np.zeros(6)
        self.stop_ok = stop_ok
        self.robot_mode = robot_mode
        self.safety_mode = safety_mode
        self.connected = connected
        self.control_connected = control_connected
        self.fault = fault
        self.commands = []
        self.servo_stops = 0
        self.stops = 0
        self.closed = False
        self.sequence = 0

    def snapshot(self):
        self.sequence += 1
        dq = np.ones(6) if (self.stops and not self.stop_ok) else self.dq
        state = dict(
            q=self.q.tolist(),
            dq=dq.tolist(),
            stamp=10.+self.clock.now()+self.sequence*1e-4,
            age=0.,
            sequence=self.sequence,
            connected=self.connected,
            control_connected=True if self.read_only else self.control_connected,
            robot_mode=self.robot_mode,
            safety_mode=self.safety_mode,
            error=None,
        )
        if self.fault:
            self.fault(self, state)
        return state

    def init_period(self):
        if self.read_only:
            raise AssertionError('Control called in read-only mode')
        return self.clock.now()

    def servo_j(self, q):
        if self.read_only:
            raise AssertionError('servo_j called in read-only mode')
        q = np.asarray(q, float).copy()
        self.commands.append(q)
        self.q = q
        self.dq = np.zeros(6)

    def wait_period(self, _handle):
        self.clock.sleep(self.options['control_dt_s'])

    def servo_stop(self):
        if self.read_only:
            raise AssertionError('servo_stop called in read-only mode')
        self.servo_stops += 1
        self.dq = np.zeros(6)

    def stop(self):
        self.stops += 1
        if self.stop_ok:
            self.dq = np.zeros(6)
        return []

    def close(self):
        self.closed = True


class UrRtdeHardwareTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix='ur_rtde_replay_test_')
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.source = self.root/'source'
        self.source.mkdir()
        make_bundle(self.source, ready=False)
        self.built = pack_standalone(self.source/'trajectory.json', None, self.root/'delivery',
                                     format='plain', backend='ur_rtde', allow_geometry_only=True)
        self.path = self.root/'delivery'/'trajectory.json'
        self.script = self.root/'delivery'/'ur7e_ur_rtde_trajectory_executor.py'
        self.payload = read_json(self.path)
        self.payload['points'][-1]['positions'] = [.05]*6
        write_json(self.path, self.payload)
        self.stderr = patch('sys.stderr', new_callable=io.StringIO)
        self.stderr.start()
        self.addCleanup(self.stderr.stop)
        self.backends = []

    def invoke(self, *, command='execute', factor=1., sample_points=None, operator=None,
               options=None, allow_retiming=True, operation=ur_rtde_operation,
               directory='run', **backend_kwargs):
        clock = Clock()
        opts = dict(robot_ip='192.168.1.102', **(options or {}))

        def factory(cfg, curve, *, read_only=False):
            backend = MockUrRtdeBackend(cfg, curve, clock, read_only=read_only, **backend_kwargs)
            self.backends.append(backend)
            return backend

        return operation(command, self.path, self.root/directory, speed_factor=factor,
                         sample_points=sample_points, operator=operator, options=opts,
                         allow_retiming=allow_retiming, backend_factory=factory,
                         now=clock.now, sleep=clock.sleep)

    def test_generated_script_has_zero_ros_imports_and_runs_offline_inspect(self):
        source = self.script.read_text(encoding='utf-8')
        tree = ast.parse(source)
        imports = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                imports.update(a.name.split('.')[0] for a in node.names)
            elif isinstance(node, ast.ImportFrom) and node.module:
                imports.add(node.module.split('.')[0])
        forbidden = {'rospy', 'actionlib', 'moveit_commander', 'moveit_msgs', 'sensor_msgs',
                     'trajectory_msgs', 'control', 'planning', 'perception', 'pipeline', 'mujoco'}
        self.assertEqual(imports & forbidden, set())
        completed = subprocess.run(
            [sys.executable, '-I', '-X', 'utf8', str(self.script), 'inspect',
             '--trajectory', str(self.path)],
            capture_output=True, encoding='utf-8', timeout=60)
        self.assertEqual(completed.returncode, 0, completed.stdout+completed.stderr)
        info = json.loads(completed.stdout)
        self.assertEqual(info['status'], 'offline_checks_passed')
        self.assertEqual(info['backend'], 'ur_rtde')
        self.assertFalse(info['motion_sent'])
        self.assertEqual(info['points'], 2)

    def test_check_is_strictly_read_only_and_matches_moveit_alignment_semantics(self):
        ok = self.invoke(command='check', directory='check_ok')
        self.assertEqual(ok['status'], 'read_only_checked')
        self.assertTrue(self.backends[0].read_only)
        self.assertEqual(len(self.backends[0].commands), 0)

        need_align = self.invoke(command='check', directory='check_align', start_q=[.2]*6)
        self.assertEqual(need_align['status'], 'alignment_required')
        self.assertEqual(need_align['alignment']['status'], 'required_not_planned')
        self.assertEqual(need_align['blockers'], ['joint_position_mismatch'])

        refused = self.invoke(command='check', directory='check_no_auto',
                              start_q=[.2]*6, options={'auto_start': False})
        self.assertEqual(refused['status'], 'fault_latched')
        self.assertEqual(refused['fault'], 'joint_position_mismatch')

    def test_execute_tracks_quintic_servoj_and_reorders_joints_to_ur_order(self):
        reversed_payload = read_json(self.path)
        reversed_payload['joint_names'] = list(reversed(UR_JOINTS))
        for p in reversed_payload['points']:
            p['positions'] = [0.01*i for i in range(6)] if p['time_from_start'] > 0 else [0.]*6
        write_json(self.path, reversed_payload)

        result = self.invoke(options={'control_dt_s': .02})
        self.assertEqual(result['status'], 'completed', result)
        self.assertTrue(result['motion_sent'])
        self.assertEqual(result['joint_names'], UR_JOINTS)
        backend = self.backends[0]
        self.assertFalse(backend.read_only)
        self.assertGreater(len(backend.commands), 10)
        self.assertEqual(backend.servo_stops, 1)
        self.assertEqual(backend.stops, 0)
        self.assertTrue(backend.closed)
        # Reversed [0.00, 0.01, 0.02, 0.03, 0.04, 0.05] -> UR_JOINTS order [0.05..0.00]
        np.testing.assert_allclose(backend.commands[-1], [0.05, 0.04, 0.03, 0.02, 0.01, 0.0], atol=1e-6)

    def test_auto_start_aligns_then_runs_main_and_no_auto_start_refuses(self):
        result = self.invoke(directory='run_align', start_q=[.1]*6,
                             options={'control_dt_s': .05, 'alignment_joint_speed_rad_s': .5,
                                      'alignment_joint_accel_rad_s2': .5})
        self.assertEqual(result['status'], 'completed', result)
        self.assertEqual(result['alignment']['status'], 'completed')
        self.assertFalse(result['alignment']['collision_check_requested'])
        self.assertEqual(self.backends[0].servo_stops, 2)

        refused = self.invoke(directory='run_no_auto', start_q=[.1]*6,
                              options={'auto_start': False})
        self.assertEqual(refused['status'], 'fault_latched')
        self.assertEqual(refused['fault'], 'joint_position_mismatch')
        self.assertFalse(refused['motion_send_attempted'])

    def test_faults_and_keyboard_space_trigger_stop_confirmation(self):
        # Safety mode fault during motion
        def safety_drop(backend, state):
            if len(backend.commands) >= 3:
                state['safety_mode'] = 3
        res_safety = self.invoke(directory='fault_safety', options={'control_dt_s': .05}, fault=safety_drop)
        self.assertEqual(res_safety['status'], 'fault_latched')
        self.assertIn('safety_mode_not_normal', res_safety['fault'])
        self.assertTrue(res_safety['stop']['confirmed'])
        self.assertEqual(self.backends[-1].stops, 1)

        # Tracking error exceeded during motion
        def lag(backend, state):
            if len(backend.commands) >= 2:
                state['q'] = [x+.2 for x in state['q']]
        res_track = self.invoke(directory='fault_track', options={'control_dt_s': .05}, fault=lag)
        self.assertEqual(res_track['status'], 'fault_latched')
        self.assertEqual(res_track['fault'], 'main_tracking_error_exceeded')
        self.assertTrue(res_track['stop']['confirmed'])

        # Keyboard S start then Space stop
        control = ScriptedKeyboard(lambda c: c.handle_key('S'))
        def press_space(backend, _state):
            if len(backend.commands) >= 2:
                control.handle_key(' ')
        res_space = self.invoke(directory='fault_space', operator=control,
                                options={'control_dt_s': .05}, fault=press_space)
        self.assertEqual(res_space['status'], 'operator_stopped')
        self.assertEqual(res_space['operator_stop_reason'], 'operator_space')
        self.assertTrue(res_space['stop']['confirmed'])

    def test_full_policy_rejects_retiming_and_resampling_and_generated_module_runs(self):
        with self.assertRaises(ValueError):
            self.invoke(command='inspect', factor=2., allow_retiming=False)
        with self.assertRaises(ValueError):
            self.invoke(command='inspect', sample_points=5, allow_retiming=False)

        module = runpy.run_path(str(self.script))
        result = self.invoke(directory='run_generated', operation=module['ur_rtde_operation'],
                             options={'control_dt_s': .05})
        self.assertEqual(result['status'], 'completed', result)

    def test_windows_keyboard_adapter_handles_keys_arm_drain_and_extended_codes(self):
        # Drain pending early 'S', extended arrow key '\xe0' + 'H', and preserve pending Space
        keys = iter(['S', '\xe0', 'H', ' '])
        fake_msvcrt = SimpleNamespace(
            kbhit=Mock(side_effect=[True, True, True, False]),
            getwch=Mock(side_effect=lambda: next(keys)),
        )
        control = KeyboardControl(SimpleNamespace(isatty=lambda: True))
        control.msvcrt = fake_msvcrt
        control.arm()
        self.assertFalse(control.start_requested())
        self.assertEqual(control.stop_reason(), 'operator_space')

        # Windows __enter__ with non-tty is rejected
        fake_os = SimpleNamespace(name='nt')
        with patch.object(standalone_keyboard, 'os', fake_os):
            with self.assertRaises(ValueError):
                with KeyboardControl(io.StringIO('S')):
                    self.fail('Non-TTY must refuse on Windows')

    def test_output_dir_auto_allocates_when_omitted_or_already_exists(self):
        # 1. Existing directory: auto-suffixes _1, _2 without overwriting existing files
        existing = self.root/'run_001'
        existing.mkdir()
        marker = existing/'keep.txt'
        marker.write_text('preserve', encoding='utf-8')
        first = self.invoke(command='check', directory='run_001')
        second = self.invoke(command='check', directory='run_001')
        self.assertEqual(Path(first['output_dir']), (self.root/'run_001_1').resolve())
        self.assertEqual(Path(second['output_dir']), (self.root/'run_001_2').resolve())
        self.assertEqual(marker.read_text(encoding='utf-8'), 'preserve')
        self.assertTrue((self.root/'run_001_1'/'run_report.json').is_file())
        self.assertTrue((self.root/'run_001_2'/'run_report.json').is_file())

        # 2. Omitted output (None): auto-creates unique directory in cwd for both ur_rtde and moveit
        clock = Clock()
        auto_cwd = self.root/'auto_cwd'
        auto_cwd.mkdir()
        with patch('control.hardware.standalone_plain.Path.cwd', return_value=auto_cwd):
            res_a = ur_rtde_operation(
                'check', self.path, None, options={'robot_ip': '192.168.1.102'},
                backend_factory=lambda cfg, curve, *, read_only=False: MockUrRtdeBackend(
                    cfg, curve, clock, read_only=read_only),
                now=clock.now, sleep=clock.sleep)
            res_b = ur_rtde_operation(
                'check', self.path, None, options={'robot_ip': '192.168.1.102'},
                backend_factory=lambda cfg, curve, *, read_only=False: MockUrRtdeBackend(
                    cfg, curve, clock, read_only=read_only),
                now=clock.now, sleep=clock.sleep)
        self.assertEqual(res_a['status'], 'read_only_checked')
        self.assertEqual(res_b['status'], 'read_only_checked')
        self.assertNotEqual(res_a['output_dir'], res_b['output_dir'])
        self.assertTrue(Path(res_a['output_dir']).parent == auto_cwd.resolve())
        self.assertTrue((Path(res_a['output_dir'])/'run_report.json').is_file())
        self.assertTrue((Path(res_b['output_dir'])/'run_report.json').is_file())

        # 3. MoveIt standalone script also supports omitted/existing --out
        from control.hardware.moveit_runtime import moveit_operation
        from tests.test_moveit_hardware import MockMoveItBackend
        with patch('control.hardware.standalone_plain.Path.cwd', return_value=auto_cwd):
            mv_auto = moveit_operation(
                'check', self.path, None,
                backend_factory=lambda opts, curve: MockMoveItBackend(opts, curve, clock),
                now=clock.now, sleep=clock.sleep)
        mv_existing = moveit_operation(
            'check', self.path, existing,
            backend_factory=lambda opts, curve: MockMoveItBackend(opts, curve, clock),
            now=clock.now, sleep=clock.sleep)
        self.assertEqual(mv_auto['status'], 'read_only_checked')
        self.assertEqual(mv_existing['status'], 'read_only_checked')
        self.assertEqual(Path(mv_existing['output_dir']), (self.root/'run_001_3').resolve())
        self.assertTrue((Path(mv_auto['output_dir'])/'run_report.json').is_file())


if __name__ == '__main__':
    unittest.main()
