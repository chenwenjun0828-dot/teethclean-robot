"""Self-contact regression, planned-start provenance and partial-mode boundaries."""
from copy import deepcopy
from dataclasses import asdict, replace
import json
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
from unittest.mock import patch
import numpy as np

from planning.__main__ import build_argparser
from planning.config import Config, SweepOptions
from planning.infrastructure.collision import SelfCollisionChecker, NoCollisionChecker, Check
from planning.infrastructure.audit import audit_motion
from planning.infrastructure.io import dump, fingerprint
from planning.infrastructure.robot import Robot
from planning.infrastructure.trajectory import Trajectory
from planning.motion_planning.start import front_center, restore_start, save_start, select_front_start, VERSION
from planning.pose_search.continuous import SweepFailure
from tests.test_sweep import straight_geometry, build_reference
from pipeline.simulation import create_simulation


class SelfCollisionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        model, data = create_simulation()
        cls.robot = Robot(model, data)

    def test_old_forearm_tool_wrist_collision_rejected_without_changing_masks(self):
        robot = self.robot
        masks = robot.model.geom_contype.copy(), robot.model.geom_conaffinity.copy()
        checker = SelfCollisionChecker(robot)
        q = np.array([-1.4166396198967577, -2.661708022320401, -.9618051570735909,
                      2.195987577092344, 3.133176102241746, .41090823285066697])
        result = checker.check(q)
        self.assertFalse(result.valid)
        self.assertIn('ur_forearm_link', result.pair)
        self.assertTrue(checker.check(robot.home).valid)
        self.assertFalse(checker.edge(robot.home, q, 0.).valid)
        np.testing.assert_array_equal(masks[0], robot.model.geom_contype)
        np.testing.assert_array_equal(masks[1], robot.model.geom_conaffinity)

    def test_safe_waypoints_do_not_hide_interpolant_self_contact(self):
        robot = self.robot
        collision = np.array([-1.4166396198967577, -2.661708022320401, -.9618051570735909,
                              2.195987577092344, 3.133176102241746, .41090823285066697])
        delta = collision-robot.home
        zero = np.zeros(6)
        # Two C2 lobes with safe identical waypoints and stopped outer ends.
        # The first lobe reaches the known colliding state at normalized u=.6.
        acceleration = delta/(.5*.6**3*.4**2*100.**2)
        coefficients = np.array([
            Trajectory._quintic_coefficients(robot.home, robot.home, zero, zero, zero, acceleration, 100.),
            Trajectory._quintic_coefficients(robot.home, robot.home, zero, zero, acceleration, zero, 100.)])
        plan = Trajectory([0., 100., 200.], [robot.home]*3, ['trace']*2, [0]*2,
                          robot.joint_names, coefficients)
        checker = SelfCollisionChecker(robot)
        self.assertTrue(all(checker.check(q).valid for q in plan.joints))
        with self.assertRaisesRegex(RuntimeError, 'collision at .*trace'):
            audit_motion(plan, robot, checker, Config(check_mode='self_collision'))

    def test_partial_audit_scope_and_geometry_no_queries(self):
        robot = self.robot
        plan = Trajectory([0., 1.], [robot.home, robot.home], ['trace'], [0], robot.joint_names)
        checker = SelfCollisionChecker(robot)
        audit = audit_motion(plan, robot, checker, Config(check_mode='self_collision'))
        self.assertTrue(audit['self_collision_verified'])
        self.assertEqual(audit['collision_scope'], 'robot_self')
        self.assertIsNone(audit['minimum_clearance_mm'])
        self.assertGreater(audit['samples'], 0)
        disabled = NoCollisionChecker(robot)
        audit_motion(plan, robot, disabled, Config(check_mode='geometry_only'))
        self.assertEqual(disabled.calls, 0)


class FrontStartTests(unittest.TestCase):
    def setUp(self):
        self.cfg = Config(planning_mode='continuous', check_mode='self_collision', start_mode='front_center')
        self.path = build_reference(straight_geometry(), self.cfg, SweepOptions(), 1.)

    def test_defaults_cli_and_modes_remain_explicit(self):
        self.assertEqual(Config().start_mode, 'capture')
        self.assertEqual(Config.from_saved({}).start_mode, 'capture')
        args = build_argparser().parse_args(['--check-mode', 'self_collision', '--start-mode', 'front_center'])
        self.assertEqual(args.start_offset_mm, 100.)
        self.assertFalse(self.cfg.geometry_only)
        self.assertIsNone(self.cfg.tool_contact_policy())
        self.assertFalse(self.cfg.motion_description()['working_contact_enabled'])
        for kwargs in ({'start_mode': 'auto'}, {'start_mode': 'front_center'}, {'start_offset_mm': 0}):
            with self.assertRaises(ValueError):
                Config(**kwargs)

    def test_geometric_start_is_arc_midpoint_normal_and_independent_of_standoff(self):
        world = np.eye(4)
        world[:3, 3] = [.4, -.1, .8]
        for distance in (0., 1., 2., 3.):
            cfg = replace(self.cfg, motion_mode='contact', standoff_mm=distance)
            pose, record = front_center(self.path, world, cfg, 15.)
            center = self.path.evaluate(self.path.end/2)+world[:3, 3]
            np.testing.assert_allclose(pose[:3, 3]-center, .1*self.path.normal(self.path.end/2), atol=1e-12)
            self.assertAlmostEqual(np.linalg.norm(pose[:3, 3]-center), .1)
            if distance == 0.:
                first = pose
            np.testing.assert_allclose(pose, first, atol=1e-12)

    def test_saved_start_restores_home_and_rejects_tampering(self):
        pose, reference = front_center(self.path, np.eye(4), self.cfg, 15.)
        robot = SimpleNamespace(home=np.zeros(6), lower=np.full(6, -6.), upper=np.full(6, 6.),
                                fk=lambda q: pose)
        report = dict(config=asdict(self.cfg), world_from_scan_m=np.eye(4),
                      sweep_options={'fixed_roll_deg': 15.})
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            dump(directory/'perception_reference.json', self.path.record)
            source = directory/'source.json'
            dump(source, {'source': 'immutable'})
            request = deepcopy(report)
            for key in ('robot_model', 'scene', 'oral_settings'):
                request[key] = fingerprint(source)
            request['perception_reference_file'] = report['perception_reference_file'] = fingerprint(directory/'perception_reference.json')
            dump(directory/'request.json', request)
            reference.update(version=VERSION, frame='planning_world', position_units='m', joints_units='rad',
                             joints_rad=np.ones(6)*.1, capture_joints_rad=np.zeros(6),
                             start_mode='front_center', region='outer_front')
            save_start(directory, reference, report)
            request = json.loads((directory/'request.json').read_text(encoding='utf-8'))
            restore_start(directory, robot, report, request)
            np.testing.assert_allclose(robot.home, .1)
            robot.home = np.zeros(6)
            for change in ('reference', 'configuration', 'source'):
                changed = deepcopy(request)
                if change == 'reference':
                    (directory/'start_reference.json').write_text('{}', encoding='utf-8')
                elif change == 'configuration':
                    changed['config']['start_offset_mm'] = 99.
                else:
                    dump(source, {'source': 'changed'})
                with self.assertRaises(ValueError):
                    restore_start(directory, robot, report, changed)
                if change == 'reference':
                    save_start(directory, reference, report)
                    request = json.loads((directory/'request.json').read_text(encoding='utf-8'))

    def test_anchor_search_checks_both_connections_and_restores_home_on_failure(self):
        pose = np.eye(4)
        nodes = [[dict(q=np.array([v]), pose=pose, roll=0.) for v in (.01, .11)],
                 [dict(q=np.array([v]), pose=pose, roll=0.) for v in (.02, .12)]]
        robot = SimpleNamespace(home=np.zeros(1), solutions=lambda *a, **k: [np.zeros(1)])
        checker = SimpleNamespace(check=lambda *a: Check(True, np.inf, ''),
                                  edge=lambda *a: Check(True, np.inf, ''))
        def entry(robot, checker, cfg, q):
            if q[0] == .01:
                raise SweepFailure('entry_blocked')
            return {'entry': q.copy()}
        with patch('planning.motion_planning.start.candidate_nodes', return_value=nodes), \
             patch('planning.motion_planning.start.initial_approach', side_effect=entry), \
             patch('planning.motion_planning.start.final_retreat', return_value={'return': True}):
            selected, entry_record, end, _ = select_front_start(self.path, [0., self.path.end],
                robot, checker, np.eye(4), self.cfg, 0.)
            self.assertEqual(selected[0]['q'][0], .11)
            self.assertTrue(end['return'])
        with patch('planning.motion_planning.start.candidate_nodes', return_value=nodes), \
             patch('planning.motion_planning.start.initial_approach', side_effect=SweepFailure('blocked')):
            with self.assertRaisesRegex(SweepFailure, 'no_connected_front_center_start'):
                select_front_start(self.path, [0., self.path.end], robot, checker, np.eye(4), self.cfg, 0.)
            np.testing.assert_array_equal(robot.home, 0.)

    def test_partial_export_compatibility_does_not_change_protected_runtime_gate(self):
        from control.hardware.standalone_runtime import standalone_source_gate
        curve = SimpleNamespace(record={'source': {'check_mode': 'self_collision'}})
        config = {'execution_policy': {'mode': 'geometry_only', 'acknowledge_unverified_motion': True}}
        report = {'interpolation_audit': {'passed': True}, 'ros_motion_audit': {
            'passed': True, 'actual_time_interpolant': True, 'self_collision_verified': True,
            'collision_scope': 'robot_self', 'samples': 12}}
        self.assertTrue(standalone_source_gate(curve, report, config))
        self.assertEqual(standalone_source_gate(curve, report, config, allow_self_collision=True), [])
        report['ros_motion_audit']['passed'] = False
        self.assertIn('self_collision_export_audit_missing_or_failed',
                      standalone_source_gate(curve, report, config, allow_self_collision=True))


if __name__ == '__main__':
    unittest.main()
