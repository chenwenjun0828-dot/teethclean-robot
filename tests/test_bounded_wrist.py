"""Three pose modes, retired policy rejection and retained winding/source gates."""
from contextlib import redirect_stderr, redirect_stdout
from dataclasses import asdict, replace
import io
import json
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
from unittest.mock import patch
import numpy as np

from planning.config import Config, PLANNING_MODES
from planning.infrastructure.trajectory import Trajectory
from planning.infrastructure.joint_motion import audit_joint_motion
from planning.infrastructure.io import dump
from control.hardware.standalone_runtime import standalone_source_gate


class JointMotionTests(unittest.TestCase):
    def test_full_turn_and_return_is_not_hidden_by_equal_endpoints(self):
        q = np.zeros((3, 6));q[1, 3] = 2*np.pi
        plan = Trajectory([0, 30, 60], q, ['transfer', 'retreat'], [0, 0], list('abcdef'))
        self.assertFalse(audit_joint_motion(plan, Config())['enabled'])
        with self.assertRaisesRegex(RuntimeError, 'winding limits'):
            audit_joint_motion(plan, Config(joint_span_limit_deg=180, joint_travel_limit_deg=360))

    def test_polynomial_interior_counts_even_when_every_waypoint_is_zero(self):
        z = np.zeros(6);v = z.copy();v[3] = 4.
        c = [Trajectory._quintic_coefficients(z, z, z, v, z, z, 1.),
             Trajectory._quintic_coefficients(z, z, v, z, z, z, 1.)]
        plan = Trajectory([0, 1, 2], [z]*3, ['transfer']*2, [0]*2, list('abcdef'), c)
        result = audit_joint_motion(plan, Config(joint_span_limit_deg=180, joint_travel_limit_deg=360))
        self.assertGreater(result['span_deg'][3], 50.)
        self.assertAlmostEqual(result['total_travel_deg'][3], 2*result['span_deg'][3])
        with self.assertRaisesRegex(RuntimeError, 'winding limits'):
            audit_joint_motion(plan, Config(joint_span_limit_deg=10))

    def test_monotone_cubic_trace_and_free_quintic_use_same_motion_measure(self):
        from scipy.interpolate import CubicSpline
        q = np.zeros((3, 6));q[1, 5] = .2
        trace = SimpleNamespace(start=0, end=2, knots=np.array([0., .5, 1.]),
                                path=CubicSpline([0, .5, 1], q, bc_type='natural'))
        plan = SimpleNamespace(joint_names=list('abcdef'), phases=['trace']*2, constant_trace=trace)
        cfg = Config(joint_span_limit_deg=180, joint_travel_limit_deg=360)
        result = audit_joint_motion(plan, cfg)
        self.assertAlmostEqual(result['span_deg'][5], np.degrees(.2))
        self.assertAlmostEqual(result['total_travel_deg'][5], np.degrees(.4))
        with self.assertRaisesRegex(RuntimeError, 'winding limits'):
            audit_joint_motion(plan, replace(cfg, joint_travel_limit_deg=np.degrees(.4)))



class ThreePoseModeTests(unittest.TestCase):
    def test_only_three_modes_and_no_extra_constructor_policy(self):
        self.assertEqual(set(PLANNING_MODES), {'simple', 'local_surface', 'continuous'})
        for mode in PLANNING_MODES:
            cfg = Config(planning_mode=mode)
            for name in ('orientation_policy', 'orientation_deviation_deg', 'wrist_reference_deg'):
                self.assertNotIn(name, asdict(cfg))
        for values in ({'orientation_policy': 'bounded_wrist'}, {'orientation_policy': 'fixed'},
                       {'orientation_deviation_deg': 5.}, {'wrist_reference_deg': 100.}):
            with self.subTest(values=values), self.assertRaises(TypeError):
                Config(**values)

    def test_saved_fixed_metadata_normalizes_but_other_policies_never_do(self):
        for mode in PLANNING_MODES:
            cfg = Config(planning_mode=mode)
            legacy = dict(asdict(cfg), orientation_policy='fixed', orientation_deviation_deg=5.,
                          wrist_reference_deg=100.)
            self.assertEqual(Config.from_saved(legacy), cfg)
            for policy in ('bounded_wrist', 'unknown', None):
                with self.subTest(mode=mode, policy=policy), self.assertRaisesRegex(ValueError, 'retired.*replan'):
                    Config.from_saved(dict(legacy, orientation_policy=policy))

    def test_retired_cli_and_json_parameters_are_rejected_before_planning(self):
        from planning.__main__ import main
        for key, value in (('orientation_policy', 'bounded_wrist'),
                           ('orientation_deviation_deg', 5.), ('wrist_reference_deg', 100.)):
            with self.subTest(key=key), tempfile.TemporaryDirectory() as temp, \
                    redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()), \
                    patch('planning.__main__.run') as planner:
                flag = '--'+key.replace('_', '-')
                with self.assertRaises(SystemExit) as stopped:
                    main(['--dry-run', '--planning-mode', 'continuous', flag, str(value)])
                self.assertEqual(stopped.exception.code, 2)
                params = Path(temp)/'parameters.json'
                dump(params, {'planning_mode': 'continuous', key: value})
                with self.assertRaises(SystemExit) as stopped:
                    main(['--dry-run', '--params', str(params)])
                self.assertEqual(stopped.exception.code, 2)
                planner.assert_not_called()

    def test_retired_artifacts_are_rejected_across_consumers_before_scene_creation(self):
        from planning.motion_planning.contract import load_sweep_reference
        from planning.motion_planning.execution import load_verified
        from planning.motion_planning.timing import run as retime
        from planning.visualization.view import load_scene
        from planning.visualization.planning_results import actual_tcp_path
        from control.hardware.ros_export import export_plan
        for kind in ('report_policy', 'request_policy', 'report_reference', 'request_reference', 'orphan_reference'):
            with self.subTest(kind=kind), tempfile.TemporaryDirectory() as temp:
                root = Path(temp)
                report = {'planner': 'planning', 'check_mode': 'full', 'config': asdict(Config())}
                request = {'config': asdict(Config())}
                if kind.endswith('_policy'):
                    record = report if kind.startswith('report') else request
                    record['config']['orientation_policy'] = 'bounded_wrist'
                elif kind.endswith('_reference') and kind != 'orphan_reference':
                    record = report if kind.startswith('report') else request
                    record['orientation_reference_file'] = {}
                else:
                    dump(root/'orientation_reference.json', {})
                dump(root/'planning_report.json', report)
                dump(root/'request.json', request)
                loaders = (
                    ('reference', lambda: load_sweep_reference(root, report)),
                    ('execution', lambda: load_verified(root)),
                    ('preview', lambda: load_scene(root)),
                    ('result_path', lambda: actual_tcp_path(root)),
                    ('retime', lambda: retime(root, root/'retimed')),
                    ('export', lambda: export_plan(root, root/'exported')))
                for name, load in loaders:
                    with self.subTest(consumer=name), \
                            patch('pipeline.simulation.create_simulation') as create, \
                            self.assertRaisesRegex(ValueError, 'retired.*replan'):
                        load()
                    create.assert_not_called()
                self.assertFalse((root/'retimed').exists())
                self.assertFalse((root/'exported').exists())

    def test_request_report_or_geometry_cannot_hide_a_retired_strategy(self):
        from planning.motion_planning.execution import validate_motion_config
        for key in ('request', 'report', 'geometry'):
            records = {name: {'config': asdict(Config())} for name in ('request', 'report', 'geometry')}
            records[key]['config']['orientation_policy'] = 'bounded_wrist'
            with self.subTest(record=key), self.assertRaisesRegex(ValueError, 'retired.*replan'):
                validate_motion_config(records['request'], records['report'], records['geometry'])


class HistoricalSourceGateTests(unittest.TestCase):
    def test_plain_export_gate_requires_measured_orientation_and_motion_proofs(self):
        source = {'check_mode': 'geometry_only', 'orientation_policy': 'bounded_wrist',
                  'orientation_deviation_deg': 5., 'joint_span_limit_deg': 180., 'joint_travel_limit_deg': 360.}
        curve = SimpleNamespace(record={'source': source})
        cfg = {'execution_policy': {'mode': 'geometry_only', 'acknowledge_unverified_motion': True}}
        report = {'interpolation_audit': {'passed': True}, 'trace_audit': {'passed': True,
            'orientation_policy': 'bounded_wrist', 'orientation_enforced': True, 'nominal_envelope_passed': True,
            'nominal_deviation_deg': 2.4, 'nominal_deviation_limit_deg': 5.},
            'ros_motion_audit': {'joint_motion_audit': {'enabled': True, 'passed': True,
                'scope': 'complete_cycle', 'span_limit_deg': 180., 'strict_travel_limit_deg': 360.,
                'span_deg': [100.]*6, 'total_travel_deg': [200.]*6}}}
        self.assertEqual(standalone_source_gate(curve, report, cfg), [])
        report['ros_motion_audit']['joint_motion_audit']['total_travel_deg'][3] = 360.
        self.assertIn('joint_travel_limit_deg_export_audit_missing_or_failed', standalone_source_gate(curve, report, cfg))
        report['trace_audit']['nominal_deviation_deg'] = 6.
        self.assertIn('bounded_orientation_export_audit_missing_or_failed', standalone_source_gate(curve, report, cfg))



if __name__ == '__main__':
    unittest.main()
