from types import SimpleNamespace
import unittest

import numpy as np

from planning.config import Config
from planning.motion_planning.outer_sweep import (timed_sweep, transition_metrics, offset_limit,
                                                   validate_cycle, audit_inner_transfers)
from planning.pose_search.outer_profile import profile, INNER_ANGLES
from planning.infrastructure.trajectory import Trajectory


class OuterCycleTests(unittest.TestCase):
    def test_dense_check_rejects_second_retreat_edge(self):
        from planning.infrastructure.collision import Check
        def edge(a, b, clearance, step):
            self.assertLessEqual(step, .0004)
            return Check(a != 3, .001 if a != 3 else -1., 'scaler / mandibular')
        plan = SimpleNamespace(phases=['transfer', 'trace', 'retreat', 'retreat', 'retreat'],
                               joints=list(range(6)))
        with self.assertRaisesRegex(RuntimeError, 'retreat collision at interval 3'):
            audit_inner_transfers(plan, SimpleNamespace(edge=edge))

    def test_inner_offsets_stay_local(self):
        self.assertEqual(offset_limit('inner_front', .04899), 3.)
        self.assertEqual(offset_limit('inner_front', .053), 4.3)
        self.assertEqual(offset_limit('inner_left', .009), 6.5)
        self.assertEqual(offset_limit('inner_left', .01301), 3.)
        for region, length in zip(INNER_ANGLES, (.05342, .0574, .04741)):
            for s in np.linspace(0., length, 1500):
                angles, height = profile(region, s)
                self.assertTrue(1 <= height <= offset_limit(region, s))
                self.assertLessEqual(max(abs(angles)), 20.)

    def test_inner_turn_includes_first_lift_and_last_approach(self):
        robot = SimpleNamespace(home=np.zeros(6), joint_names=list('abcdef'))
        def plan(entry, lift):
            q = np.zeros((entry+5, 6))
            q[-3, 0] = np.radians(lift)
            coeff = [Trajectory._smoothstep_coefficients(a, b) for a, b in zip(q, q[1:])]
            phases = ['transfer']*entry+['trace']+['retreat']*3
            result = Trajectory(np.arange(len(q)), q, phases, [0]*len(phases), robot.joint_names, coeff)
            result.constant_trace = SimpleNamespace(start=entry, end=entry+1)
            return result
        plans = [plan(3, 41), plan(2, 40), plan(2, 0)]
        metrics = validate_cycle(plans, robot, inner=True)
        self.assertAlmostEqual(metrics[0]['span_deg'][0], 41.)
        with self.assertRaisesRegex(RuntimeError, 'span'):
            validate_cycle([plan(3, 46), *plans[1:]], robot, inner=True)
        with self.assertRaises(ValueError):
            validate_cycle(plans, robot)

    def test_inner_right_retracts_locally_without_rotating(self):
        for x in np.linspace(0., 53.42, 501):
            angles, height = profile('inner_right', x*.001)
            np.testing.assert_array_equal(angles, np.zeros(3))
            self.assertTrue(1. <= height <= 3.)
            if abs(x-8.5) > 5.:
                self.assertLess(height, 1.01)
        self.assertAlmostEqual(profile('inner_right', .0085)[1], 2.105)

    def test_bounded_local_offsets(self):
        for region, ceiling, peak in [('outer_left', 3, .0273), ('outer_front', 2, .0517),
                                      ('outer_right', 3, .0537)]:
            for s in np.linspace(0., .061, 301):
                angles, height = profile(region, s)
                self.assertTrue(1 <= height <= ceiling)
                self.assertLessEqual(max(abs(angles)), 20.)
            self.assertAlmostEqual(profile(region, peak)[1], ceiling, delta=.005)

    def test_handoff_uses_unwrapped_interior_extrema(self):
        for joint, degrees in [(0, 46), (2, 46), (4, 91), (5, 360)]:
            points = np.zeros((4, 6))
            points[1, joint] = np.radians(degrees)
            with self.assertRaisesRegex(RuntimeError, 'span'):
                transition_metrics(points)
        points[1, 5] = np.radians(86)
        metrics = transition_metrics(points)
        self.assertAlmostEqual(metrics['span_deg'][5], 86.)
        self.assertAlmostEqual(metrics['travel_deg'][5], 172.)

    def test_no_missing_nodes_or_branch_jumps(self):
        ss = np.array([0., .00005, .0001])
        path = SimpleNamespace(samples=lambda spacing: ss)
        for parameters in (ss[::2], ss):
            q = np.zeros((len(parameters), 6))
            if len(q) == 3:
                q[1, 0] = np.pi
            with self.assertRaisesRegex(ValueError, 'discontinuous'):
                timed_sweep(None, Config(), path, parameters, q, [], [])
