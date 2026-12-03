"""Cartesian alignment geometry, ROS service adapter and two-goal lifecycle."""
import copy
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np

from control.hardware.moveit_alignment import (MoveItAlignmentPlanner, alignment_angle,
    alignment_geometry, alignment_position_limits, alignment_validate_joints, alignment_waypoints)
from control.hardware.moveit_runtime import MOVEIT_OPTIONS, MoveItBackend, MoveItPoints, moveit_operation
from control.hardware.standalone_pack import build_standalone_script
from control.hardware.trajectory_contract import sha256, write_json
from tests.test_keyboard_hardware import ScriptedKeyboard
from tests.test_ros1_hardware import Clock


def points(start, end, duration=1., names=None):
    return MoveItPoints(dict(joint_names=names or ['j'+str(i) for i in range(6)], points=[
        dict(positions=list(q), velocities=[0.]*6, accelerations=[0.]*6, time_from_start=t)
        for q, t in ((start, 0.), (end, duration))]))


def simple_fk(q):
    return np.r_[.1*np.asarray(q[:3]), 0., 0., np.sin(q[3]/2), np.cos(q[3]/2)]


class AlignmentGeometryTests(unittest.TestCase):
    def test_waypoints_bound_translation_and_pure_rotation_with_shortest_quaternion_arc(self):
        start = np.array([0., 0., 0., 0., 0., 0., 1.])
        end = start.copy()
        end[0] = .003
        result = alignment_waypoints(start, end, MOVEIT_OPTIONS)
        self.assertEqual(len(result), 3)
        np.testing.assert_allclose(result[-1], end)
        end[:3] = 0
        end[3:] = [0., 0., np.sin(np.radians(5)/2), np.cos(np.radians(5)/2)]
        result = alignment_waypoints(start, end, MOVEIT_OPTIONS)
        self.assertGreaterEqual(len(result), 5)
        for a, b in zip([start]+result[:-1], result):
            self.assertLessEqual(np.degrees(alignment_angle(a[3:], b[3:])), 1.+1e-8)
        np.testing.assert_allclose(alignment_waypoints(start, -np.r_[0., 0., 0., 0., 0., 0., 1.],
            MOVEIT_OPTIONS)[-1][3:], start[3:])

    def test_actual_quintic_checked_for_line_endpoint_and_position_limits(self):
        start, end = np.zeros(6), np.array([.1, 0., 0., 0., 0., 0.])
        curve = points(start, end)
        def audit(fk=simple_fk, lower=np.full(6, -7.), upper=np.full(6, 7.)):
            return alignment_geometry(curve, fk, simple_fk(start), simple_fk(end), lower, upper, lambda: None)
        result = audit()
        self.assertGreaterEqual(result['samples'], 101)
        self.assertLessEqual(result['max_sample_gap_s'], .01+1e-12)
        self.assertAlmostEqual(result['max_line_error_m'], 0.)
        def bent(q):
            pose = simple_fk(q)
            pose[1] += .002*np.sin(np.pi*q[0]/end[0])
            return pose
        with self.assertRaisesRegex(ValueError, 'deviates'):
            audit(bent)
        with self.assertRaisesRegex(ValueError, 'endpoints'):
            audit(lambda q: simple_fk(q)+np.r_[.001, 0., 0., 0., 0., 0., 0.])
        with self.assertRaisesRegex(ValueError, 'position limits'):
            audit(upper=np.full(6, .05))

    def test_wrong_ik_branch_jump_and_joint_position_limits_refuse(self):
        start, end = np.zeros(6), np.full(6, .1)
        lower, upper = np.full(6, -7.), np.full(6, 7.)
        alignment_validate_joints([start, end], start, end, lower, upper, .01)
        with self.assertRaisesRegex(ValueError, 'IK branch'):
            alignment_validate_joints([start, end+2*np.pi], start, end, lower, upper, .01)
        with self.assertRaisesRegex(ValueError, 'jump'):
            alignment_validate_joints([start, end+.2, end], start, end, lower, upper, .01)
        with self.assertRaisesRegex(ValueError, 'position outside'):
            alignment_validate_joints([start, end], start, end, lower, np.full(6, .05), .01)

    def test_urdf_limits_are_required_not_guessed(self):
        with self.assertRaisesRegex(ValueError, 'Missing rotational'):
            alignment_position_limits('<robot/>', ['j0'])
        lower, upper = alignment_position_limits(
            '<robot><joint name="j0" type="revolute"><limit lower="-1" upper="2"/></joint></robot>', ['j0'])
        self.assertEqual(lower.tolist(), [-1.])
        self.assertEqual(upper.tolist(), [2.])


class AlignmentServiceTests(unittest.TestCase):
    def setUp(self):
        self.start, self.target = np.array([.2, 0., 0., 0., 0., 0.]), np.zeros(6)
        self.curve = points(self.target, self.target)
        self.options = dict(MOVEIT_OPTIONS)
        self.requests, self.fk_requests = [], []
        self.fraction, self.code, self.frame = 1., 1, 'base_link'
        self.mode = None
        self.names = self.curve.names
        self.state = NS(joint_state=NS(name=self.names[::-1], position=tuple(self.start[::-1]), velocity=[], effort=[]))
        self.group = NS(get_current_state=Mock(return_value=self.state), retime_trajectory=Mock(side_effect=self.retime))
        self.urdf = '<robot>'+''.join('<joint name="'+n+'" type="revolute"><limit lower="-7" upper="7"/></joint>' for n in self.names)+'</robot>'
        self.fk_proxy = Mock(side_effect=self.fk)
        self.cartesian_proxy = Mock(side_effect=self.cartesian)
        self.rospy = NS(wait_for_service=Mock(), ServiceProxy=Mock(side_effect=[self.fk_proxy, self.cartesian_proxy]),
            get_param=Mock(return_value=self.urdf))
        self.backend = NS(group=self.group, rospy=self.rospy, options=self.options, curve=self.curve)
        self.limits = dict(velocity=[1.]*6, acceleration=[2.]*6)

    @staticmethod
    def pose():
        return NS(position=NS(x=0., y=0., z=0.), orientation=NS(x=0., y=0., z=0., w=1.))

    @staticmethod
    def fk_request():
        return NS(header=NS(frame_id=''), fk_link_names=[], robot_state=None)

    @staticmethod
    def cartesian_request():
        return NS(header=NS(frame_id=''), start_state=None, group_name='', link_name='', max_step=0.,
            avoid_collisions=False, waypoints=[], jump_threshold=0., revolute_jump_threshold=0.)

    def fk(self, request):
        self.fk_requests.append(request)
        q = np.array([request.robot_state.joint_state.position[request.robot_state.joint_state.name.index(n)]
                      for n in self.names])
        value = simple_fk(q)
        if self.mode == 'bend':
            value[1] += .002*np.sin(np.pi*q[0]/.2)
        p = self.pose()
        p.position.x, p.position.y, p.position.z = value[:3]
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = value[3:]
        return NS(error_code=NS(val=1), fk_link_names=['tool0'],
                  pose_stamped=[NS(header=NS(frame_id=self.frame), pose=p)])

    def trajectory(self):
        nodes = [self.start, (self.start+self.target)/2, self.target.copy()]
        if self.mode == 'branch':
            nodes[-1][-1] += 2*np.pi
        if self.mode == 'jump':
            nodes[1][-1] += .3
        return NS(joint_trajectory=NS(joint_names=self.names[::-1], points=[
            NS(positions=q[::-1].tolist(), velocities=[0.]*6, accelerations=[0.]*6,
               time_from_start=NS(to_sec=lambda t=t: t)) for q, t in zip(nodes, (0., .5, 1.))]))

    def cartesian(self, request):
        self.requests.append(request)
        return NS(error_code=NS(val=self.code), fraction=self.fraction, solution=self.trajectory())

    def retime(self, state, path, **kwargs):
        result = copy.deepcopy(path)
        if self.mode == 'clock':
            result.joint_trajectory.points[1].time_from_start.to_sec = lambda: 0.
        if self.mode == 'derivative':
            result.joint_trajectory.points[1].accelerations = []
        return result

    def plan(self, cancel=None):
        modules = {'geometry_msgs.msg': NS(Pose=self.pose), 'moveit_msgs.srv': NS(
            GetPositionFK=object, GetPositionFKRequest=self.fk_request,
            GetCartesianPath=object, GetCartesianPathRequest=self.cartesian_request)}
        with patch.dict(sys.modules, modules):
            return MoveItAlignmentPlanner(self.backend, MoveItPoints).plan(
                self.start, self.target, cancel or threading.Event())

    def test_services_use_fresh_named_state_frames_collision_and_slow_retiming(self):
        curve, audit = self.plan()
        request = self.requests[0]
        self.assertEqual((request.group_name, request.link_name, request.header.frame_id),
                         ('manipulator', 'tool0', 'base_link'))
        self.assertTrue(request.avoid_collisions)
        self.assertEqual(request.revolute_jump_threshold, .2)
        positions = [self.start[0]*.1]+[p.position.x for p in request.waypoints]
        self.assertLessEqual(max(abs(np.diff(positions))), .001+1e-12)
        self.assertAlmostEqual(positions[-1], 0.)
        self.assertEqual(request.start_state.joint_state.position, self.start[::-1].tolist())
        self.assertEqual(self.state.joint_state.position, tuple(self.start[::-1]))
        kwargs = self.group.retime_trajectory.call_args.kwargs
        self.assertEqual(kwargs['velocity_scaling_factor'], .1)
        self.assertEqual(kwargs['acceleration_scaling_factor'], .075)
        self.assertGreater(curve.duration, 1.)
        self.assertLessEqual(audit['geometry_audit']['sampled_max_speed_m_s'], .01)
        self.assertEqual(audit['rate_audit']['status'], 'delegated_to_moveit')
        self.assertFalse(audit['rate_audit']['independent_joint_rate_audit'])
        self.assertGreater(len(self.fk_requests), 100)
        self.fk_proxy.close.assert_called_once()
        self.cartesian_proxy.close.assert_called_once()

    def test_partial_path_error_bad_frame_branch_jump_derivative_clock_or_bend_refuse(self):
        cases = [('fraction', .9, 'Incomplete'), ('fraction', float('nan'), 'Incomplete'),
                 ('code', -12, 'Incomplete'), ('frame', 'wrong', 'FK response/frame'),
                 ('mode', 'branch', 'IK branch'), ('mode', 'jump', 'jump'),
                 ('mode', 'clock', 'clock'), ('mode', 'derivative', 'derivatives'),
                 ('mode', 'bend', 'deviates')]
        for field, value, message in cases:
            with self.subTest(field=field, value=value):
                self.setUp()
                setattr(self, field, value)
                with self.assertRaisesRegex(ValueError, message):
                    self.plan()

    def test_missing_acceleration_limits_use_moveit_retiming(self):
        settings = {name: dict(has_velocity_limits=True, max_velocity=np.pi,
                              has_acceleration_limits=False, max_acceleration=0)
                    for name in self.names}
        backend = object.__new__(MoveItBackend)
        backend.__dict__.update(self.backend.__dict__)
        backend.rospy.get_param = Mock(side_effect=lambda name, *default:
            settings if name == self.options['joint_limits_param'] else self.urdf)
        backend.limits = Mock(side_effect=AssertionError('Alignment must delegate rate limits to MoveIt'))
        modules = {'geometry_msgs.msg': NS(Pose=self.pose), 'moveit_msgs.srv': NS(
            GetPositionFK=object, GetPositionFKRequest=self.fk_request,
            GetCartesianPath=object, GetCartesianPathRequest=self.cartesian_request)}
        with patch.dict(sys.modules, modules):
            curve, audit = backend.plan_alignment(self.start, self.target, threading.Event())
        self.assertGreater(curve.duration, 0)
        self.group.retime_trajectory.assert_called_once()
        backend.limits.assert_not_called()
        self.assertNotIn(self.options['joint_limits_param'],
                         [call.args[0] for call in backend.rospy.get_param.call_args_list])
        self.assertEqual(audit['rate_audit']['status'], 'delegated_to_moveit')

    def test_cancellation_never_calls_services(self):
        cancel = threading.Event()
        cancel.set()
        with self.assertRaisesRegex(RuntimeError, 'cancelled'):
            self.plan(cancel)
        self.rospy.wait_for_service.assert_not_called()

    def test_service_without_absolute_jump_fields_still_checks_output_jumps(self):
        original = AlignmentServiceTests.cartesian_request
        def legacy_request():
            request = original()
            del request.revolute_jump_threshold
            return request
        self.cartesian_request = legacy_request
        self.mode = 'jump'
        with self.assertRaisesRegex(ValueError, 'jump'):
            self.plan()

    def test_pure_rotation_alignment_is_retimed_to_angular_speed(self):
        self.start = np.array([0., 0., 0., .1, 0., 0.])
        self.state.joint_state.position = tuple(self.start[::-1])
        curve, audit = self.plan()
        self.assertGreater(curve.duration, 1.)
        self.assertLessEqual(audit['geometry_audit']['sampled_max_angular_speed_deg_s'], 5.)
        self.assertLess(audit['geometry_audit']['sampled_max_speed_m_s'], 1e-10)

    def test_backend_sends_checked_alignment_and_main_on_same_action_once_each(self):
        backend = object.__new__(MoveItBackend)
        backend.__dict__.update(self.backend.__dict__)
        backend.limits = lambda: self.limits
        backend.alignment_curve = None
        backend.sent = backend.main_sent = backend.alignment_sent = False
        backend.client = Mock()
        backend.rospy.Duration = lambda sec, nsec: (sec, nsec)
        def goal():
            return NS(trajectory=NS(joint_trajectory=NS(joint_names=[], points=[])))
        backend.goal = goal()
        modules = {'geometry_msgs.msg': NS(Pose=self.pose), 'moveit_msgs.srv': NS(
            GetPositionFK=object, GetPositionFKRequest=self.fk_request,
            GetCartesianPath=object, GetCartesianPathRequest=self.cartesian_request),
            'moveit_msgs.msg': NS(ExecuteTrajectoryGoal=goal),
            'trajectory_msgs.msg': NS(JointTrajectoryPoint=NS)}
        with patch.dict(sys.modules, modules):
            curve, _ = backend.plan_alignment(self.start, self.target, threading.Event())
            backend.send_alignment(curve)
            sent = backend.client.send_goal.call_args.args[0].trajectory.joint_trajectory
            self.assertEqual(sent.joint_names, self.names)
            np.testing.assert_allclose(sent.points[0].positions, self.start)
            np.testing.assert_allclose(sent.points[-1].positions, self.target)
            self.assertEqual(len(sent.points), 3)
            with self.assertRaises(ValueError):
                backend.send_alignment(curve)
            backend.send(backend.curve)
            self.assertEqual(backend.client.send_goal.call_count, 2)
            with self.assertRaises(ValueError):
                backend.send(backend.curve)


class TwoStageBackend:
    def __init__(self, options, curve, clock, hook=None, planning=None):
        self.options, self.curve, self.clock = options, curve, clock
        self.names, self.q = curve.names, curve.q[0].copy()+.1
        self.hook, self.planning = hook, planning
        self.goals, self.stops, self.stage, self.ticks = [], 0, None, 0
        self.closed = False

    def limits(self):
        return dict(velocity=[100.]*6, acceleration=[100.]*6)

    def snapshot(self):
        if self.stage:
            self.ticks += 1
            if self.ticks >= 3 and not self.stops:
                self.q = self.goals[-1][1].q[-1].copy()
        status = 2 if self.stops else (3 if self.ticks >= 3 else 1)
        state = dict(q=self.q.tolist(), dq=[0.]*6, age=0., stamp=100.+self.clock.now(),
                     action_state=status if self.stage else None, result_code=1)
        if self.hook:
            self.hook(self, state)
        return state

    def plan_alignment(self, start, target, cancel):
        if self.planning:
            self.planning(self, cancel)
        self.alignment = points(start, target, names=self.names)
        return self.alignment, dict(fraction=1., duration_s=1.)

    def send_alignment(self, curve):
        self.goals.append(('alignment', curve))
        self.stage, self.ticks = 'alignment', 0

    def send(self, curve):
        self.goals.append(('main', curve))
        self.stage, self.ticks = 'main', 0

    def stop(self):
        self.stops += 1
        return []

    def close(self):
        self.closed = True


class AlignmentLifecycleTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix='alignment_lifecycle_')
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.path = self.root/'trajectory.json'
        write_json(self.path, points(np.zeros(6), np.full(6, .02)).record)
        self.digest = sha256(self.path)
        self.backends = []

    def invoke(self, *, hook=None, planning=None, command='execute', operator=None, options=None,
               operation=moveit_operation, speed_factor=1.):
        clock = Clock()
        def factory(opts, curve):
            backend = TwoStageBackend(opts, curve, clock, hook, planning)
            self.backends.append(backend)
            return backend
        def sleep(dt):
            clock.sleep(dt)
            time.sleep(.0001)
        return operation(command, self.path, self.root/'run',
            backend_factory=factory, now=clock.now, sleep=sleep, operator=operator, options=options,
            speed_factor=speed_factor, allow_retiming=True)

    def test_s_sends_alignment_then_main_and_waits_for_confirmed_stopped_state(self):
        operator = ScriptedKeyboard(lambda c: c.handle_key('S'))
        result = self.invoke(operator=operator)
        self.assertEqual(result['status'], 'completed')
        self.assertEqual([s for s, _ in self.backends[0].goals], ['alignment', 'main'])
        self.assertTrue(result['alignment']['motion_sent'])
        self.assertEqual(result['alignment']['status'], 'completed')
        self.assertTrue(result['main_motion_sent'])
        self.assertEqual(sha256(self.path), self.digest)

    def test_check_mismatch_is_read_only_and_reports_alignment_required(self):
        result = self.invoke(command='check')
        self.assertEqual(result['status'], 'alignment_required')
        self.assertFalse(result['motion_sent'])
        self.assertEqual(self.backends[0].goals, [])
        self.assertEqual(self.backends[0].stops, 0)

    def test_space_before_s_sends_nothing(self):
        result = self.invoke(operator=ScriptedKeyboard(lambda c: c.handle_key(' ')))
        self.assertEqual(result['status'], 'cancelled_before_start')
        self.assertEqual(self.backends[0].goals, [])

    def test_cancel_during_planning_discards_late_result_and_never_sends(self):
        operator = ScriptedKeyboard(lambda c: c.handle_key('S'))
        returned = threading.Event()
        def planning(backend, cancel):
            operator.handle_key(' ')
            cancel.wait(1.)
            returned.set()
        result = self.invoke(operator=operator, planning=planning)
        self.assertEqual(result['status'], 'cancelled_before_start')
        self.assertTrue(returned.wait(1.))
        self.assertEqual(self.backends[0].goals, [])
        self.assertEqual(self.backends[0].stops, 0)

    def test_planning_failure_does_not_send_any_goal(self):
        def planning(b, cancel):
            raise RuntimeError('no_collision_free_straight_path')
        result = self.invoke(planning=planning)
        self.assertIn('no_collision_free_straight_path', result['fault'])
        self.assertEqual(result['alignment']['status'], 'fault_latched')
        self.assertEqual(self.backends[0].goals, [])

    def test_robot_moving_while_waiting_for_s_refuses_before_planning(self):
        def arm(c):
            self.backends[0].q += .1
            c.handle_key('S')
        result = self.invoke(operator=ScriptedKeyboard(arm))
        self.assertEqual(result['fault'], 'joint_position_mismatch')
        self.assertEqual(self.backends[0].goals, [])

    def test_planning_timeout_has_no_goal(self):
        def planning(backend, cancel):
            cancel.wait(1.)
        result = self.invoke(planning=planning, options={'planning_timeout_s': .04})
        self.assertEqual(result['fault'], 'alignment_planning_timeout')
        self.assertEqual(self.backends[0].goals, [])

    def test_space_stops_each_stage_without_sending_next_goal(self):
        for stage in ('alignment', 'main'):
            with self.subTest(stage=stage):
                operator = ScriptedKeyboard(lambda c: c.handle_key('S'))
                def hook(b, s):
                    if b.stage == stage:
                        operator.handle_key(' ')
                result = self.invoke(operator=operator, hook=hook)
                self.assertEqual(result['status'], 'operator_stopped')
                self.assertTrue(result['stop']['confirmed'])
                self.assertEqual(len(self.backends[-1].goals), 1 if stage == 'alignment' else 2)
                (self.root/'run').rename(self.root/stage)

    def test_failure_wrong_branch_unsettled_and_stale_alignment_do_not_send_main(self):
        for kind in ('action', 'branch', 'moving', 'stale'):
            with self.subTest(kind=kind):
                def hook(b, s):
                    if b.stage == 'alignment' and not b.stops:
                        if kind == 'action':
                            s.update(action_state=4, result_code=-1)
                        elif kind == 'stale':
                            s['age'] = 2.
                        elif b.ticks >= 3:
                            s.update(q=[1.]*6) if kind == 'branch' else s.update(dq=[.1]*6)
                result = self.invoke(hook=hook)
                self.assertEqual(result['status'], 'fault_latched')
                self.assertTrue(result['stop']['confirmed'])
                self.assertEqual([s for s, _ in self.backends[-1].goals], ['alignment'])
                self.assertFalse(result['main_motion_sent'])
                (self.root/'run').rename(self.root/kind)

    def test_changed_json_between_stages_prevents_main(self):
        def hook(b, s):
            if b.stage == 'alignment' and b.ticks >= 3:
                self.path.write_bytes(self.path.read_bytes()+b' ')
        result = self.invoke(hook=hook)
        self.assertEqual(result['status'], 'fault_latched')
        self.assertEqual(result['fault'], 'trajectory_changed_before_send')
        self.assertEqual(len(self.backends[0].goals), 1)

    def test_unconfirmed_alignment_stop_does_not_send_main_or_claim_stopped(self):
        operator = ScriptedKeyboard(lambda c: c.handle_key('S'))
        def hook(b, s):
            if b.stage == 'alignment':
                operator.handle_key(' ')
                if b.stops:
                    s.update(action_state=1)
        result = self.invoke(operator=operator, hook=hook)
        self.assertEqual(result['status'], 'fault_latched')
        self.assertFalse(result['stop']['confirmed'])
        self.assertEqual(len(self.backends[0].goals), 1)

    def test_ctrl_c_during_alignment_requests_stop_and_no_main(self):
        def hook(b, s):
            if b.stage == 'alignment' and not b.stops:
                raise KeyboardInterrupt()
        result = self.invoke(hook=hook)
        self.assertEqual(result['fault'], 'KeyboardInterrupt')
        self.assertTrue(result['stop']['confirmed'])
        self.assertFalse(result['main_motion_send_attempted'])

    def test_ambiguous_alignment_send_failure_still_stops(self):
        send = TwoStageBackend.send_alignment
        def fail(b, curve):
            send(b, curve)
            raise RuntimeError('ambiguous_alignment_send_failure')
        with patch.object(TwoStageBackend, 'send_alignment', fail):
            result = self.invoke()
        self.assertTrue(result['alignment']['motion_send_attempted'])
        self.assertIsNone(result['alignment']['motion_sent'])
        self.assertTrue(result['stop']['confirmed'])
        self.assertFalse(result['main_motion_send_attempted'])

    def test_disabled_alignment_and_invalid_options_refuse(self):
        result = self.invoke(options={'auto_start': False})
        self.assertEqual(result['fault'], 'joint_position_mismatch')
        self.assertEqual(self.backends[0].goals, [])
        for options in ({'auto_start': 1}, {'connect_timeout_s': 0.}, {'alignment_speed_m_s': float('nan')},
                        {'alignment_velocity_scale': 2.}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                self.invoke(options=options)

    def test_main_speed_factor_does_not_retime_alignment(self):
        result = self.invoke(speed_factor=2.)
        self.assertEqual(result['status'], 'completed')
        goals = self.backends[0].goals
        self.assertEqual(goals[0][1].duration, 1.)
        self.assertEqual(goals[1][1].duration, .5)
        self.assertEqual(self.backends[0].options['alignment_speed_m_s'], .01)

    def test_generated_script_runs_same_two_stage_lifecycle(self):
        script = self.root/'executor.py'
        script.write_text(build_standalone_script(backend='moveit',
            allow_retiming=True), encoding='utf-8')
        spec = importlib.util.spec_from_file_location('alignment_delivery', script)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        self.assertEqual(module.MOVEIT_OPTIONS['connect_timeout_s'], 10.)
        self.assertEqual(module.MOVEIT_OPTIONS['state_timeout_s'], 1.)
        result = self.invoke(operation=module.moveit_operation)
        self.assertEqual(result['status'], 'completed')
        self.assertEqual(len(self.backends[0].goals), 2)


if __name__ == '__main__':
    unittest.main()
