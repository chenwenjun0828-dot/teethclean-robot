"""The public planner exposes only fixed-angle continuous motion."""
from contextlib import redirect_stderr, redirect_stdout
from copy import deepcopy
from dataclasses import asdict
import io
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from planning.config import Config, SweepOptions
from planning.infrastructure.io import dump, fingerprint
from planning.motion_planning.continuous import plan_sweep
from planning.motion_planning.contract import validate_sweep_contract
from planning.motion_planning.execution import validate_motion_config
from planning.pose_search.continuous import SweepFailure
from tests.test_sweep import straight_geometry
from tests.test_sweep import build_reference


class FixedOnlyTests(unittest.TestCase):
    def test_saved_retired_parameters_remain_readable_without_runtime_fields(self):
        for mode in ('simple', 'local_surface', 'continuous'):
            current = asdict(Config(planning_mode=mode))
            legacy = {'simple_angle_deg': -75., 'simple_angle2_deg': -33., 'retreat_mm': 15.}
            self.assertTrue(set(legacy).isdisjoint(current))
            if mode == 'continuous':
                legacy.update(simple_angle_deg=-80., simple_angle2_deg=12., retreat_mm=20.)
            self.assertEqual(asdict(Config.from_saved({**current, **legacy})), current)
            for name, bad in (('simple_angle_deg', float('nan')), ('simple_angle2_deg', True),
                              ('retreat_mm', 0.), ('retreat_mm', float('inf'))):
                with self.subTest(mode=mode, field=name, value=bad), self.assertRaises(ValueError):
                    Config.from_saved({**current, **legacy, name: bad})
        for mode in ('simple', 'local_surface'):
            with self.subTest(mode=mode), self.assertRaisesRegex(ValueError, 'retired'):
                Config.from_saved({**asdict(Config(planning_mode=mode)), 'simple_angle_deg': -80.})

    def test_retired_saved_parameter_changes_still_require_replanning(self):
        saved = {'path_kind': 'continuous_outer_front_sweep', 'planning_mode': 'continuous',
                 'sweep_options': asdict(SweepOptions()),
                 'config': {**asdict(Config(planning_mode='continuous')), 'simple_angle_deg': -80.,
                            'simple_angle2_deg': 12., 'retreat_mm': 20.}}
        validate_motion_config(saved, saved, saved)
        for role in range(3):
            fields = ('simple_angle_deg', 'simple_angle2_deg', 'retreat_mm') if role < 2 else (
                'simple_angle_deg', 'simple_angle2_deg')
            for name in fields:
                records = [deepcopy(saved) for _ in range(3)]
                records[role]['config'][name] += 1.
                with self.subTest(role=role, field=name), self.assertRaises(ValueError):
                    validate_motion_config(*records)

    def test_pose_failure_preserves_the_attempt_diagnostic_and_partial_output(self):
        import json
        geometry = straight_geometry()
        geometry.report['strokes'] = []
        robot = SimpleNamespace(
            joint_names=['progress'], initial_qpos=np.zeros(1), data=None,
            model=SimpleNamespace(body=lambda _: SimpleNamespace(id=0),
                                  body_pos=np.zeros((1, 3)), body_quat=np.array([[1., 0., 0., 0.]])))
        checker = SimpleNamespace(calls=7, dental_transforms={})
        cfg = Config(planning_mode='continuous', check_mode='geometry_only')
        options = SweepOptions()
        reference = build_reference(geometry, cfg, options)
        for error in (SweepFailure('no_continuous_ik_path', layer=3), ValueError('invalid pose')):
            with self.subTest(error=type(error).__name__), tempfile.TemporaryDirectory() as temporary, \
                    redirect_stdout(io.StringIO()):
                output = Path(temporary)
                with patch('planning.motion_planning.continuous.body_transform', return_value=np.eye(4)), \
                        patch('planning.motion_planning.continuous.solve_sweep', side_effect=error) as search:
                    plan, report = plan_sweep(geometry, robot, checker, np.eye(4), cfg, output,
                                              options, reference=reference)
                search.assert_called_once()
                self.assertIsNone(plan)
                self.assertEqual(report['status'], 'no_continuous_outer_front_sweep')
                self.assertFalse(report['execution_ready'])
                self.assertEqual(report['collision_queries'], 7)
                self.assertEqual(len(report['attempts']), 1)
                attempt = report['attempts'][0]
                self.assertEqual(attempt['status'], 'failed')
                self.assertEqual(attempt['trim_mm'], reference.record['trim_mm'])
                self.assertEqual(attempt['endpoint_trims_mm'], {})
                self.assertEqual(attempt['reason'], str(error))
                if isinstance(error, SweepFailure):
                    self.assertEqual(attempt['layer'], 3)
                self.assertEqual(json.loads((output/'planning_report.json').read_text(encoding='utf-8'))['attempts'],
                                 report['attempts'])
                self.assertTrue((output/'sweep_candidate_1.json').is_file())
                self.assertFalse((output/'sweep_candidate_2.json').exists())
                self.assertFalse((output/'pose_joints_rad.npy').exists())
                self.assertFalse((output/'trajectory.npz').exists())

    def test_retired_cli_options_are_rejected_before_planning(self):
        from planning.__main__ import main
        options = (['--segmented'], ['--continuous'], ['--roll-step-deg', '30'],
                   ['--sweep-roll-step-deg', '10'], ['--y-axis-deviation-deg', '60'],
                   ['--y-axis-offset-deg', '10'], ['--spin-speed-deg-s', '60'],
                   ['--spin-accel-deg-s2', '120'], ['--speed-profile', 'constant'])
        for flags in options:
            with self.subTest(flags=flags), redirect_stderr(io.StringIO()), \
                    patch('planning.__main__.run') as run:
                with self.assertRaises(SystemExit) as stopped:
                    main(['--dry-run', *flags])
                self.assertEqual(stopped.exception.code, 2)
                run.assert_not_called()

    def test_saved_fixed_angle_metadata_is_readable_and_retired_strategies_fail(self):
        cfg = asdict(Config(planning_mode='continuous'))
        cfg['roll_step_deg'] = 30.
        options = {**asdict(SweepOptions(fixed_roll_deg=-141.)),
                   'roll_step_deg': 10., 'roll_policy': None}
        saved = {'path_kind': 'continuous_outer_front_sweep', 'config': cfg, 'sweep_options': options}
        self.assertEqual(validate_motion_config(saved, saved, saved).tilt_deg, 15.)
        self.assertEqual(SweepOptions.from_saved(options).fixed_roll_deg, -141.)
        for overrides in ({'path_kind': 'segmented_middle'},
                          {'sweep_options': {**options, 'fixed_roll_deg': None}},
                          {'sweep_options': {**options, 'roll_policy': {'max_deviation_deg': 60.}}}):
            retired = {**saved, **overrides}
            with self.subTest(overrides=overrides), self.assertRaisesRegex(ValueError, 'Only fixed-angle'):
                validate_motion_config(retired, retired, retired)

    def test_generated_sweep_preserves_selected_teeth_and_fixed_roll_contract(self):
        geometry = straight_geometry()
        geometry.report['strokes'] = []
        model = SimpleNamespace(body=lambda _: SimpleNamespace(id=0),
                                body_pos=np.zeros((1, 3)), body_quat=np.array([[1., 0., 0., 0.]]))
        class Robot:
            joint_names = ['progress']
            home = np.array([-.001])
            lower = np.array([-1.])
            upper = np.array([1.])
            initial_qpos = home.copy()
            data = None
            def fk(self, q, full=False):
                pose = np.eye(4)
                pose[0, 3] = q[0]
                return pose
            def jacobian(self, q):
                return np.array([[1.], [0.], [0.], [0.], [0.], [0.]])
            def solutions(self, pose, seed=None):
                return [pose[:1, 3].copy()]
        robot = Robot()
        robot.model = model
        checker = SimpleNamespace(check=lambda *args: SimpleNamespace(valid=True, pair=''),
                                  edge=lambda *args: SimpleNamespace(valid=True, pair=''),
                                  calls=0, dental_transforms={})
        def selected(path, parameters, *args):
            return [{'q': np.array([s]), 'roll': -141., 'pose': robot.fk([s])} for s in parameters]
        with tempfile.TemporaryDirectory() as temporary, redirect_stdout(io.StringIO()):
            output = Path(temporary)
            dump(output/'geometry.json', {})
            dump(output/'tooth_planes.json', {})
            with patch('planning.motion_planning.continuous.body_transform', return_value=np.eye(4)), \
                    patch('planning.motion_planning.continuous.solve_sweep', side_effect=selected):
                cfg = Config(planning_mode='continuous')
                options = SweepOptions(fixed_roll_deg=-141.)
                reference = build_reference(geometry, cfg, options, options.trim_mm)
                trajectory, report = plan_sweep(geometry, robot, checker, np.eye(4), cfg, output,
                                                options, reference=reference)
            from planning.motion_planning.contract import load_sweep_reference
            self.assertIsNotNone(trajectory)
            self.assertIsNotNone(trajectory.constant_trace)
            self.assertEqual(report['adaptive_trace_nodes_added'], 0)
            self.assertEqual(trajectory.constant_trace.end-trajectory.constant_trace.start+1,
                             report['input_pose_count'])
            np.testing.assert_array_equal(trajectory.joints[-1], robot.home)
            from planning.motion_planning.free_motion import audit_transfers
            import json
            transfer = json.loads((output/'transfer_reference.json').read_text(encoding='utf-8'))
            self.assertTrue(audit_transfers(trajectory, robot, cfg, transfer)['passed'])
            import json
            pose_report = json.loads((output/'pose_search_report.json').read_text(encoding='utf-8'))
            self.assertEqual(pose_report['pose_count'], report['input_pose_count'])
            self.assertEqual(pose_report['pose_spacing_mm'], .05)
            self.assertEqual(np.load(output/'pose_parameters_m.npy').shape, (report['input_pose_count'],))
            self.assertEqual(report['pose_mode'], 'fixed_angles')
            self.assertEqual(report['motion_segments'][0]['teeth'], [1, 2, 3, 4])
            result = validate_sweep_contract(trajectory, report, load_sweep_reference(output, report))
            self.assertTrue(result['all_selected_teeth'])
            self.assertEqual(len(report['attempts']), 1)
            self.assertEqual(report['attempts'][0]['status'], 'connected')
            self.assertTrue((output/'sweep_candidate_1.json').is_file())
            self.assertFalse((output/'sweep_candidate_2.json').exists())
            self.assertEqual(report['sweep_reference_file']['sha256'],
                             fingerprint(output/'sweep_reference.json')['sha256'])

            failed_output = output/'failed_build'
            failed_output.mkdir()
            dump(failed_output/'geometry.json', {})
            dump(failed_output/'tooth_planes.json', {})
            with patch('planning.motion_planning.continuous.body_transform', return_value=np.eye(4)), \
                    patch('planning.motion_planning.continuous.solve_sweep', side_effect=selected), \
                    patch('planning.motion_planning.continuous.build', side_effect=RuntimeError('timing infeasible')):
                failed_plan, failed_report = plan_sweep(geometry, robot, checker, np.eye(4), cfg,
                    failed_output, options, reference=reference)
            self.assertIsNone(failed_plan)
            self.assertEqual(failed_report['status'], 'fixed_path_build_failed')
            self.assertEqual(failed_report['error'], 'timing infeasible')
            self.assertFalse(failed_report['execution_ready'])
            self.assertEqual(len(failed_report['attempts']), 1)
            self.assertEqual(failed_report['input_pose_count'], report['input_pose_count'])
            self.assertTrue((failed_output/'pose_search_report.json').is_file())
            self.assertTrue((failed_output/'transfer_reference.json').is_file())
            self.assertTrue((failed_output/'sweep_reference.json').is_file())
            self.assertFalse((failed_output/'trajectory.npz').exists())


if __name__ == '__main__':
    unittest.main()
