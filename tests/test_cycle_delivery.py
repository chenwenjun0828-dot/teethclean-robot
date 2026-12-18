from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import numpy as np

from control.hardware.cycle_rates import audit_rates, refine_rates
from control.hardware.trajectory_contract import JointTrajectory, load_bundle, read_json, write_json
from pipeline.real_robot.cycles import publish_cycles
from pipeline.real_robot.delivery import pack_one
from control.hardware.standalone_plain import POINT_FIELDS
from planning.cycle_config import cycle_parameters
from tests.test_ros1_hardware import make_bundle, make_record


class CycleDelivery(unittest.TestCase):
    def test_diagnostic_batch_is_not_a_plain_source(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            write_json(root/'inputs.json', dict(simulation_only=True))
            with self.assertRaisesRegex(ValueError, 'diagnostic'):
                publish_cycles(root, root/'out', include_regions=True)
            report = read_json(root/'out'/'cycle_report.json')
            self.assertEqual(report['status'], 'blocked')
            self.assertEqual(len(report['blocked_paths']), 8)
            self.assertFalse(list((root/'out').rglob('trajectory.json')))

    def test_nested_approved_fixture_roundtrips_both_inspectors(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            make_bundle(root)
            src = root/'trajectory.json'
            curve = load_bundle(src)[0]
            target = root/'package'
            record = pack_one(src, target, 'regions/inner_left', curve, False)
            plain = read_json(target/record['path'])
            self.assertEqual(set(plain), {'joint_names', 'points'})
            self.assertEqual(plain['joint_names'], curve.names)
            self.assertEqual(plain['points'], [{k: p[k] for k in POINT_FIELDS} for p in curve.record['points']])

    def test_subdivide_without_retiming(self):
        record = make_record()
        record['points'][1]['positions'][5] = .1
        original = JointTrajectory(record)
        limits = dict(velocity=[.3]*6, acceleration=[.8]*6)
        self.assertFalse(audit_rates(original, limits)['passed'])
        robot = SimpleNamespace(fk=lambda q, full: np.eye(4))
        curve, audit = refine_rates(original, limits, robot, np.arange(6))
        self.assertTrue(audit['passed'])
        self.assertGreater(audit['added_nodes'], 0)
        self.assertEqual(curve.duration, original.duration)
        for t in np.linspace(0., 1., 101):
            np.testing.assert_allclose(curve.sample(t)[:3], original.sample(t)[:3], atol=1e-12)
        limits['acceleration'] = [.5]*6
        with self.assertRaisesRegex(ValueError, 'retiming'):
            refine_rates(original, limits, robot, np.arange(6))

    def test_missing_opposing_jaw_no_publication(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            folder = root/'inner'/'inner_right'/'0'
            folder.mkdir(parents=True)
            write_json(root/'inner'/'cycle_parameters.json', cycle_parameters('inner'))
            write_json(folder/'request.json', dict(perception_session=dict(opposing_jaw_measured=False)))
            with self.assertRaisesRegex(ValueError, 'opposing jaw'):
                publish_cycles(root, root/'out')
            self.assertEqual(read_json(root/'out'/'cycle_report.json')['status'], 'blocked')
            self.assertFalse((root/'out'/'robot_package').exists())
