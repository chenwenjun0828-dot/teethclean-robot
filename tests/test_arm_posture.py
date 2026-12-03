"""World geometry configuration, actual curve rejection and saved contracts."""
from copy import deepcopy
from dataclasses import asdict, replace
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import numpy as np

from planning.config import Config
from planning.__main__ import build_argparser
from planning.infrastructure.posture import ArmPosture
from planning.infrastructure.robot import Robot
from planning.infrastructure.trajectory import Trajectory
from planning.infrastructure.collision import NoCollisionChecker
from planning.infrastructure.audit import audit_motion
from planning.motion_planning.execution import validate_motion_config
from planning.motion_planning.free_motion import prepare_joint_return
from planning.pose_search.continuous import candidate_nodes, SweepFailure
from planning.motion_planning.start import select_front_start
from tests.test_sweep import straight_geometry, build_reference
from planning.config import SweepOptions
from pipeline.simulation import create_simulation


class ArmPostureTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        model, data = create_simulation()
        cls.robot = Robot(model, data)
        cls.up = np.deg2rad([108.416, -56.275, 140.137, 106.162, -95.936, -81.023])

    def setUp(self):
        self.cfg = Config(planning_mode='continuous', check_mode='geometry_only', arm_posture='elbow_up')

    def test_same_tcp_has_distinct_up_and_down_geometric_branches(self):
        robot = self.robot
        pose = robot.fk(self.up).copy()
        posture = ArmPosture(robot, self.cfg)
        solutions = robot.solutions(pose, seed=self.up)
        margins = [posture.margin(q) for q in solutions]
        self.assertGreater(max(margins), .1)
        self.assertLess(min(margins), -.1)
        for q in solutions:
            np.testing.assert_allclose(robot.fk(q), pose, atol=1e-8)

    def test_gravity_and_full_turn_representation_do_not_use_joint_sign(self):
        robot = self.robot
        posture = ArmPosture(robot, self.cfg)
        margin = posture.margin(self.up)
        turned = self.up.copy(); turned[0] -= 2*np.pi
        self.assertAlmostEqual(posture.margin(turned), margin)
        self.assertTrue(posture.check(turned)[0])
        self.assertFalse(ArmPosture(robot, replace(self.cfg, gravity_world=(0, 0, 1))).check(self.up)[0])

    def test_actual_interpolant_rejected_even_with_elbow_up_waypoints(self):
        robot = self.robot
        down = next(q for q in robot.solutions(robot.fk(self.up), seed=self.up)
                    if ArmPosture(robot, self.cfg).margin(q) < -.1)
        delta = down-self.up
        zero = np.zeros(6)
        acceleration = delta/(.5*.6**3*.4**2*100.**2)
        c = np.array([
            Trajectory._quintic_coefficients(self.up, self.up, zero, zero, zero, acceleration, 100.),
            Trajectory._quintic_coefficients(self.up, self.up, zero, zero, acceleration, zero, 100.)])
        plan = Trajectory([0., 100., 200.], [self.up]*3, ['trace']*2, [0]*2, robot.joint_names, c)
        self.assertTrue(all(ArmPosture(robot, self.cfg).check(q)[0] for q in plan.joints))
        checker = NoCollisionChecker(robot)
        with self.assertRaisesRegex(RuntimeError, 'arm_posture_elbow_up failed at .*trace'):
            audit_motion(plan, robot, checker, self.cfg)
        self.assertEqual(checker.calls, 0)

    def test_free_joint_turn_and_edge_reject_downward_interior(self):
        turned = self.up.copy(); turned[1] += 2*np.pi
        posture = ArmPosture(self.robot, self.cfg)
        self.assertTrue(posture.check(self.up)[0])
        self.assertTrue(posture.check(turned)[0])
        self.assertFalse(posture.edge(self.up, turned)[0])
        with self.assertRaisesRegex(SweepFailure, 'joint_return_posture_failed'):
            prepare_joint_return(self.robot, NoCollisionChecker(self.robot), self.cfg, self.up, turned)

    def test_any_default_does_not_need_fk_or_query_collisions(self):
        self.assertEqual(Config.from_saved({}).arm_posture, 'any')
        self.assertEqual(build_argparser().parse_args(['--arm-posture', 'elbow_up']).arm_posture, 'elbow_up')
        with self.assertRaisesRegex(ValueError, 'arm_posture'):
            Config(arm_posture='automatic')
        posture = ArmPosture(SimpleNamespace(), Config())
        self.assertTrue(posture.check(np.zeros(6))[0])
        self.assertTrue(posture.edge(np.zeros(6), np.ones(6))[0])
        plan = Trajectory([0., 1.], [self.up]*2, ['trace'], [0], self.robot.joint_names)
        checker = NoCollisionChecker(self.robot)
        result = audit_motion(plan, self.robot, checker, replace(self.cfg, arm_posture='any'))
        self.assertFalse(result['arm_posture_audit']['verified'])
        self.assertEqual(checker.calls, 0)
        self.assertTrue(audit_motion(plan, self.robot, checker, self.cfg)['arm_posture_audit']['verified'])

    def test_no_qualified_candidates_or_start_fails_explicitly(self):
        path = build_reference(straight_geometry(), self.cfg, SweepOptions(), 1.)
        pose = self.robot.fk(self.up).copy()
        down = next(q for q in self.robot.solutions(pose, seed=self.up)
                    if ArmPosture(self.robot, self.cfg).margin(q) < -.1)
        with patch.object(self.robot, 'solutions', return_value=[down]):
            with self.assertRaisesRegex(SweepFailure, 'no_elbow_up_ik_candidates'):
                candidate_nodes(path, [0., path.end], self.robot, None, np.eye(4), self.cfg)
            with self.assertRaisesRegex(SweepFailure, 'no_elbow_up_front_center_start_ik'):
                select_front_start(path, [0., path.end], self.robot, None, np.eye(4),
                                   replace(self.cfg, start_mode='front_center'), 0.)
        with self.assertRaisesRegex(SweepFailure, 'joint_return_posture_failed'):
            prepare_joint_return(self.robot, NoCollisionChecker(self.robot), self.cfg, down, down)

    def test_saved_configuration_tampering_rejected(self):
        cfg = asdict(self.cfg)
        report = dict(config=cfg, planning_mode='continuous', region='outer_front',
                      path_kind='continuous_outer_front_sweep', sweep_options=asdict(SweepOptions()))
        request = deepcopy(report); geometry = deepcopy(report)
        validate_motion_config(request, report, geometry)
        request['config']['arm_posture'] = 'any'
        with self.assertRaisesRegex(ValueError, 'configuration changed'):
            validate_motion_config(request, report, geometry)
        request = deepcopy(report); geometry['config']['arm_posture'] = 'any'
        with self.assertRaisesRegex(ValueError, 'arm_posture'):
            validate_motion_config(request, report, geometry)

    def test_plain_pack_requires_actual_export_posture_audit(self):
        from control.hardware.standalone_runtime import standalone_source_gate
        curve = SimpleNamespace(record={'source': {'check_mode': 'self_collision', 'arm_posture': 'elbow_up'}})
        config = {'execution_policy': {'mode': 'geometry_only', 'acknowledge_unverified_motion': True}}
        report = {'interpolation_audit': {'passed': True}, 'ros_motion_audit': {
            'passed': True, 'actual_time_interpolant': True, 'self_collision_verified': True,
            'collision_scope': 'robot_self', 'samples': 12}}
        blocker = 'elbow_up_export_audit_missing_or_failed'
        self.assertIn(blocker, standalone_source_gate(curve, report, config, allow_self_collision=True))
        report['ros_motion_audit']['arm_posture_audit'] = dict(
            mode='elbow_up', verified=True, samples=12, minimum_elbow_height_margin_mm=10.)
        self.assertEqual(standalone_source_gate(curve, report, config, allow_self_collision=True), [])
        report['ros_motion_audit']['arm_posture_audit']['minimum_elbow_height_margin_mm'] = -1.
        self.assertIn(blocker, standalone_source_gate(curve, report, config, allow_self_collision=True))


if __name__ == '__main__':
    unittest.main()
