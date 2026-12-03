"""Circle geometry, branch closure and executable JSON contract regressions."""
from types import SimpleNamespace
import unittest

import numpy as np

from control.hardware.moveit_runtime import MoveItPoints
from pipeline.simulation import create_simulation
from planning.config import Config
from planning.infrastructure.robot import Robot
from planning.infrastructure.trajectory import Trajectory
from planning.tools.circle_trajectory import circle_audit, circle_reference, export_points, solve_circle


class CircleTrajectoryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        model, data = create_simulation()
        cls.robot = Robot(model, data)

    def test_reference_is_closed_circle_in_rotated_base_frame(self):
        poses, ref = circle_reference(self.robot)
        local = (poses[:, :3, 3]-ref['center_world_m'])@np.asarray(ref['axes_world'])
        np.testing.assert_allclose(np.linalg.norm(local[:, :2], axis=1), .01, atol=1e-14)
        np.testing.assert_allclose(local[:, 2], 0, atol=1e-14)
        np.testing.assert_array_equal(poses[0], poses[-1])
        self.assertTrue(circle_audit(poses, ref)['passed'])
        for radius, spacing in ((0, .25), (-1, .25), (np.nan, .25), (10, 0), (10, np.inf)):
            with self.subTest(radius=radius, spacing=spacing), self.assertRaises(ValueError):
                circle_reference(self.robot, radius, spacing)

    def test_audit_rejects_shift_radius_tilt_reverse_and_incomplete_circle(self):
        poses, ref = circle_reference(self.robot)
        variants = []
        shifted = poses.copy()
        shifted[:, :3, 3] += .001*np.asarray(ref['axes_world'])[:, 0]
        variants.append(shifted)
        larger = poses.copy()
        larger[:, :3, 3] = np.asarray(ref['center_world_m'])+1.1*(poses[:, :3, 3]-ref['center_world_m'])
        variants.append(larger)
        off_plane = poses.copy()
        off_plane[:, :3, 3] += .001*np.asarray(ref['axes_world'])[:, 2]
        variants.extend([off_plane, poses[::-1], poses[:len(poses)//2]])
        rotated = poses.copy()
        rotated[:, :3, :3] = poses[:, :3, :3]@np.diag([-1., -1., 1.])
        variants.append(rotated)
        for i, variant in enumerate(variants):
            with self.subTest(variant=i):
                self.assertFalse(circle_audit(variant, ref)['passed'])

    def test_real_ik_keeps_home_branch_and_rejects_blocked_edge(self):
        poses, ref = circle_reference(self.robot, spacing_mm=1.)
        checker = SimpleNamespace(check=lambda *args: SimpleNamespace(valid=True),
                                  edge=lambda *args: SimpleNamespace(valid=True))
        joints = solve_circle(poses, self.robot, checker, Config())
        np.testing.assert_array_equal(joints[[0, -1]], [self.robot.home]*2)
        actual = np.array([self.robot.fk(q).copy() for q in joints])
        self.assertTrue(circle_audit(actual, ref)['passed'])
        checker.edge = lambda *args: SimpleNamespace(valid=False)
        with self.assertRaisesRegex(RuntimeError, 'continuous IK'):
            solve_circle(poses, self.robot, checker, Config())

    def test_export_preserves_quintic_and_stopped_closed_endpoints(self):
        home = self.robot.home.copy()
        plan = Trajectory([0., .1, .2], [home, home+.001, home], ['trace']*2,
                          [-1]*2, self.robot.joint_names)
        sent = MoveItPoints(export_points(plan))
        self.assertLessEqual(np.diff(sent.times).max(), .01+1e-10)
        np.testing.assert_array_equal(sent.q[0], sent.q[-1])
        for time in np.linspace(0., .2, 101):
            state = plan.sample(time)
            for actual, key in zip(sent.sample(time), ('q', 'dq', 'ddq')):
                np.testing.assert_allclose(actual, state[key], atol=1e-8, rtol=0)


if __name__ == '__main__':
    unittest.main()
