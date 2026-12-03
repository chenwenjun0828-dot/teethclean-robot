"""Explicit joint-home return, timed reference integrity and collision gates."""
from copy import deepcopy
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import tempfile
import unittest

import numpy as np

from planning.__main__ import build_argparser
from planning.config import Config
from planning.infrastructure.io import dump, fingerprint
from planning.infrastructure.trajectory import Trajectory
from planning.infrastructure.transfer import final_retreat
from planning.motion_planning.free_motion import (prepare_joint_return, audit_transfers,
    validate_transfer_record, load_transfer_record, transfer_policy, TRANSFER_POLICY,
    JOINT_RETURN_POLICY)
from tests.test_straight_transfers import CartesianTestRobot
from pipeline.parameters import parse_parameters


class JointReturnTests(unittest.TestCase):
    def setUp(self):
        self.robot = CartesianTestRobot()
        self.cfg = Config(check_mode='geometry_only', return_mode='joint_home')
        self.start = np.array([.02, -.03, .01, 3.5])

    def prepared(self, cfg=None, checker=None):
        cfg = cfg or self.cfg
        result = prepare_joint_return(self.robot, checker, cfg, self.start, self.robot.home)
        plan = Trajectory(np.r_[0., np.cumsum(result['dt'])], result['joints'], ['retreat'],
                          [0], self.robot.joint_names, result['coefficients'])
        record = {'version': JOINT_RETURN_POLICY, 'segments': [dict(result['reference'],
                  phase='retreat', start_waypoint=0, end_waypoint=1)]}
        return plan, record

    def test_default_legacy_and_explicit_cli_parameter_file(self):
        self.assertEqual(transfer_policy(Config()), TRANSFER_POLICY)
        self.assertEqual(Config.from_saved({}).return_mode, 'straight_tcp')
        self.assertEqual(build_argparser().parse_args([]).return_mode, 'straight_tcp')
        with self.assertRaisesRegex(ValueError, 'return_mode'):
            Config(return_mode='automatic')
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary)/'params.json'
            dump(path, {'return_mode': 'joint_home'})
            self.assertEqual(parse_parameters(build_argparser(), ['--params', str(path)]).return_mode,
                             'joint_home')

    def test_exact_joint_reference_stopped_limits_and_original_rates(self):
        plan, record = self.prepared(checker=Mock(side_effect=AssertionError('no collisions')))
        audit = audit_transfers(plan, self.robot, self.cfg, record, require_return=False)
        self.assertTrue(audit['passed'])
        self.assertEqual(audit['segments'][0]['reference_kind'], 'joint_quintic')
        self.assertNotIn('monotonic_finite_segment', audit['segments'][0])
        np.testing.assert_array_equal(plan.joints[-1], self.robot.home)
        for u in np.linspace(0., 1., 101):
            np.testing.assert_allclose(plan.sample(plan.duration*u)['q'],
                self.start+(10*u**3-15*u**4+6*u**5)*(self.robot.home-self.start), atol=1e-12)
        for t in (0., plan.duration):
            np.testing.assert_allclose(plan.sample(t)['dq'], 0., atol=1e-12)
            np.testing.assert_allclose(plan.sample(t)['ddq'], 0., atol=1e-12)
        self.assertLessEqual(plan.limits()['max_joint_speed_rad_s'], self.cfg.joint_speed_rad_s)
        self.assertLessEqual(plan.limits()['max_joint_accel_rad_s2'], self.cfg.joint_accel_rad_s2)

    def test_final_retreat_only_uses_explicit_joint_policy(self):
        result = final_retreat(self.robot, None, self.cfg, self.start)
        self.assertEqual(result['reference']['reference_kind'], 'joint_quintic')
        # Straight return cannot replace 3.5 radians by its short-angle representation.
        with self.assertRaisesRegex(RuntimeError, 'straight_transfer'):
            final_retreat(self.robot, None, replace(self.cfg, return_mode='straight_tcp'), self.start)

    def test_joint_return_cannot_be_labeled_as_straight_tcp(self):
        _, record = self.prepared()
        record['version'] = TRANSFER_POLICY
        with self.assertRaisesRegex(ValueError, 'interpolation'):
            validate_transfer_record(record)

    def test_bowed_joint_interpolant_is_rejected_with_same_endpoints(self):
        plan, record = self.prepared()
        # u^3(1-u)^3 has zero position/velocity/acceleration at both ends;
        # two C2 pieces represent this deviation without touching endpoints.
        times = np.array([0., plan.duration/2, plan.duration])
        states = [plan.sample(t) for t in times]
        states[1]['q'][0] += .001
        coefficients = np.array([Trajectory._quintic_coefficients(a['q'], b['q'],
            a['dq'], b['dq'], a['ddq'], b['ddq'], dt)
            for a, b, dt in zip(states[:-1], states[1:], np.diff(times))])
        bowed = Trajectory(times, [s['q'] for s in states], ['retreat']*2, [0]*2,
                           self.robot.joint_names, coefficients)
        record['segments'][0]['end_waypoint'] = 2
        audit = audit_transfers(bowed, self.robot, self.cfg, record, require_return=False,
                                raise_on_failure=False)
        self.assertFalse(audit['passed'])
        self.assertGreater(audit['segments'][0]['max_joint_reference_error_rad'], .0009)

    def test_illegal_endpoint_and_speedup_are_rejected(self):
        with self.assertRaisesRegex(RuntimeError, 'joint_return_limits'):
            prepare_joint_return(self.robot, None, self.cfg, self.start+10, self.robot.home)
        plan, record = self.prepared()
        fast = Trajectory(plan.times/100, plan.joints, plan.phases, plan.teeth,
                          plan.joint_names, plan.coefficients)
        self.assertFalse(audit_transfers(fast, self.robot, self.cfg, record,
            require_return=False, raise_on_failure=False)['passed'])

    def test_full_mode_checks_nodes_and_edges_and_rejects_blocked_interior(self):
        cfg = replace(self.cfg, check_mode='full')
        good = SimpleNamespace(valid=True, pair='')
        checker = SimpleNamespace(check=Mock(return_value=good), edge=Mock(return_value=good))
        self.prepared(cfg, checker)
        self.assertGreater(checker.check.call_count, 2)
        self.assertGreater(checker.edge.call_count, 1)
        checker.edge = Mock(return_value=SimpleNamespace(valid=False, pair='blocked interior'))
        with self.assertRaisesRegex(RuntimeError, 'joint_return_collision'):
            self.prepared(cfg, checker)

    def test_new_policy_provenance_and_mismatch_rejected(self):
        _, record = self.prepared()
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary)/'transfer_reference.json'
            dump(path, record)
            meta = {'schema_version': 8, 'transfer_policy': JOINT_RETURN_POLICY,
                    'config': {'return_mode': 'joint_home'}, 'transfer_reference_file': fingerprint(path)}
            self.assertEqual(load_transfer_record(temporary, meta, meta), record)
            wrong = deepcopy(meta)
            wrong['config']['return_mode'] = 'straight_tcp'
            with self.assertRaisesRegex(ValueError, 'return mode'):
                load_transfer_record(temporary, meta, wrong)
            wrong = deepcopy(meta)
            wrong['transfer_policy'] = TRANSFER_POLICY
            with self.assertRaisesRegex(ValueError, 'policy changed'):
                load_transfer_record(temporary, meta, wrong)


if __name__ == '__main__':
    unittest.main()
