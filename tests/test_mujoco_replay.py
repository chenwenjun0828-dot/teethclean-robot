import unittest

import numpy as np

from multimodal_perception.mujoco_replay import (
    accumulate_distance,
    build_scene,
    interpolate_station,
    placement,
    solve_targets,
    target_pose,
)
from planning.infrastructure.robot import Robot


class MujocoReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model, cls.data, cls.robot, cls.points, cls.normals = build_scene()

    def test_labial_path_is_a_short_anterior_segment(self):
        length_mm = float(np.linalg.norm(np.diff(self.points, axis=0), axis=1).sum() * 1000.0)
        self.assertGreaterEqual(len(self.points), 12)
        self.assertGreater(length_mm, 8.0)
        self.assertLess(length_mm, 40.0)
        self.assertTrue(np.allclose(np.linalg.norm(self.normals, axis=1), 1.0, atol=1e-6))

    def test_nominal_contact_pose_is_reachable(self):
        point, normal, total = interpolate_station(self.points, self.normals, total_distance := 0.0)
        self.assertGreater(total, 0.0)
        pose = target_pose(point, normal, *placement(1, fz=1.0, dg_mm=2.2))
        joints, failed = solve_targets(self.robot, [pose])
        self.assertEqual(failed, 0)
        reached = Robot(self.model, self.data).fk(joints[0], full=True)
        self.assertLess(np.linalg.norm(reached[:3, 3] - pose[:3, 3]), 5e-5)

    def test_negative_speed_retreats_along_the_path(self):
        distance = accumulate_distance([4.0, 4.0, -1.5], dt_s=1.0)
        self.assertAlmostEqual(distance[1], 0.008)
        self.assertAlmostEqual(distance[2], 0.0065)


if __name__ == "__main__":
    unittest.main()
