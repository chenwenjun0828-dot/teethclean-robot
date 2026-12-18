import contextlib
from dataclasses import asdict
import io
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from control.hardware.cycle_export import combine_records, join_points
from control.hardware.ros_export import export_plan
from control.hardware.trajectory_contract import (SCHEMA, UNITS, UR_JOINTS, UR_MAPPING,
                                                 load_bundle, read_json, sha256, write_json)
from control.hardware.standalone_pack import pack_standalone
from control.hardware.moveit_runtime import MoveItPoints
from planning.__main__ import main
from planning.cycle_config import cycle_parameters, region_config
from planning.infrastructure.io import fingerprint
from planning.motion_planning.mandibular_cycle import model_sources, validate_segment
from planning.pose_search.outer_profile import profile, target
from planning.motion_planning.outer_sweep import offset_limit
from planning.pipeline import run_cycles
from tests.test_ros1_hardware import make_record


class CycleParameters(unittest.TestCase):
    def test_main_and_overrides(self):
        with tempfile.TemporaryDirectory() as tmp, patch('planning.pipeline.run_cycles') as run:
            args = ['--params','config/planning_mandibular_cycle.json','--out',tmp]
            self.assertEqual(main(args), 0)
            self.assertEqual(run.call_args.args[0], [cycle_parameters('inner'), cycle_parameters('outer')])
            self.assertEqual(main(args+['--cycle','outer','--speed-mm-s','0.8']), 0)
            self.assertEqual(run.call_args.args[0], [cycle_parameters('outer', speed_mm_s=.8)])
            with contextlib.redirect_stdout(io.StringIO()):
                for flag in (['--region','outer_front'], ['--standoff-mm','1'], ['--execute']):
                    with tempfile.TemporaryDirectory() as other:
                        self.assertEqual(main(args+['--out',other]+flag), 1)
            self.assertEqual(run.call_count, 2)

    def test_bounds_and_unknown_keys(self):
        for change in (dict(pose_angles_deg=[181,0,0]), dict(pose_angles_deg=[True,0,0]),
                       dict(standoff_mm=float('nan')), dict(standoff_mm=.9), dict(standoff_mm=2),
                       dict(extra=0)):
            table = cycle_parameters('outer')['regions']
            table['outer_front'].update(change)
            with self.assertRaises(ValueError):
                cycle_parameters('outer', table)
        with self.assertRaises(ValueError):
            cycle_parameters('inner', cycle_parameters('outer')['regions'])

    def test_adjusted_target_preserves_baseline(self):
        params = cycle_parameters('inner')
        row = params['regions']['inner_right']
        row['standoff_mm'] = 1.5
        cfg = region_config(params, 'inner_right')
        class PathStub:
            def evaluate(self,s): return np.zeros(3)
            def normal(self,s): return np.array([1.,0.,0.])
        def pose(s):
            return target(PathStub(), np.eye(4), cfg, row['pose_angles_deg'], s)
        start = pose(0.)
        self.assertGreater(pose(.0085)[0,3], start[0,3])
        self.assertAlmostEqual(start[0,3], .0015, delta=.000005)
        np.testing.assert_array_equal(start, pose(0.))
        self.assertEqual(cfg.standoff_mm, 1.5)
        row['pose_angles_deg'][2] += 1
        self.assertFalse(np.allclose(start[:3,:3], pose(0.)[:3,:3]))

    def test_adjusted_reference_respects_caps(self):
        from perception.sessions import DEFAULT_SESSION, load_session_region
        for side in ('inner','outer'):
            for region in cycle_parameters(side)['regions']:
                path = load_session_region(DEFAULT_SESSION, region=region).prepared.reference
                for s in path.samples(.00005):
                    height = profile(region, s, 1.5)[1]
                    self.assertTrue(1.5 <= height <= offset_limit(region,s))

    def test_partial_never_assembles_or_exports(self):
        with tempfile.TemporaryDirectory() as tmp, patch('planning.motion_planning.mandibular_cycle.generate') as generate, \
                patch('planning.motion_planning.mandibular_cycle.assemble') as assemble:
            root = Path(tmp)
            run_cycles([cycle_parameters('inner', check_mode='self_collision'),
                        cycle_parameters('outer', check_mode='geometry_only')], root)
            self.assertEqual(generate.call_count, 6)
            assemble.assert_not_called()
            for side in ('inner','outer'):
                self.assertTrue((root/side/'diagnostic.json').exists())
                with self.assertRaisesRegex(ValueError, 'not authorized'):
                    export_plan(root/side, root/'export')
                self.assertFalse((root/'export').exists())

    def test_mixed_configuration_or_replaced_trajectory_rejected(self):
        params = cycle_parameters('inner')
        region = 'inner_front'
        sources = model_sources()
        cfg = asdict(region_config(params,region))
        session = dict(session_id='20261130_162655', robot_execution_allowed=False)
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            write_json(folder/'request.json', dict(cycle=params, region=region, config=cfg,
                       perception_session=session, **sources))
            for name in ('reference.npz','trajectory.npz','preview.npz'):
                np.savez(folder/name, test=np.zeros(6))
            report = dict(region=region, config=cfg, session=session, check_mode='full',
                          tool=sources['tool'], angles_deg=params['regions'][region]['pose_angles_deg'],
                          request=fingerprint(folder/'request.json'), reference=fingerprint(folder/'reference.npz'),
                          trajectory=fingerprint(folder/'trajectory.npz'))
            write_json(folder/'planning_report.json', report)
            audit = dict(read_json(folder/'planning_report.json'),trajectory=fingerprint(folder/'preview.npz'))
            validate_segment(folder,params,region,audit)
            changed = cycle_parameters('inner')
            changed['regions']['inner_left']['standoff_mm'] = 1.1
            with self.assertRaisesRegex(ValueError,'Changed cycle source'):
                validate_segment(folder,changed,region,audit)
            np.savez(folder/'trajectory.npz', test=np.ones(6))
            with self.assertRaisesRegex(ValueError,'Changed cycle source'):
                validate_segment(folder,params,region,audit)


class CycleExport(unittest.TestCase):
    def part(self, offset):
        return dict(joint_names=UR_JOINTS, points=[dict(positions=[float(offset+i)]*6,
                    velocities=[0.]*6, accelerations=[0.]*6, time_from_start=i*.01) for i in range(2)])

    def test_preview_clock_and_corruptions(self):
        curve = join_points([self.part(i) for i in range(3)])
        np.testing.assert_array_equal(curve.times, [0.,.01,.02,.03])
        for bad in (dict(time_from_start=.010000001), dict(positions=[float('nan')]*6),
                    dict(velocities=[1.]*6)):
            part = self.part(0)
            part['points'][-1].update(bad)
            with self.assertRaises(ValueError):
                join_points([part])
        with self.assertRaisesRegex(ValueError, 'Discontinuous'):
            join_points([self.part(0), self.part(2)])

    def test_protected_clock_preserves_quintics(self):
        records = []
        for i in range(3):
            row = self.part(i)
            for p in row['points']:
                p['tcp_pose'] = [0.]*6+[1.]
            records.append(dict(row, source={}, units=UNITS, schema=SCHEMA, mapping=UR_MAPPING,
                tcp_frame='tip', tcp_reference_frame='world', slowdown=1.,
                phases=[dict(name='trace', start_s=0., end_s=.01)]))
        curve = combine_records(records)
        self.assertEqual(len(curve.times), 4)
        np.testing.assert_allclose(curve.sample(.015)[0], [1.5]*6)
        records[1]['points'][0]['positions'][0] += 1e-9
        with self.assertRaisesRegex(ValueError, 'handoff'):
            combine_records(records)

    def test_execution_flag_cannot_override_session(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            params = cycle_parameters('inner')
            write_json(root/'cycle_parameters.json',params)
            write_json(root/'summary.json',dict(cycle=params, execution_ready=True,
                       simulation_only=False, robot_execution_allowed=True,
                       segments=[dict(region=r) for r in params['regions']]))
            folder = root/'inner_right'/'0'
            folder.mkdir(parents=True)
            write_json(folder/'planning_report.json',dict(execution_ready=True, simulation_only=False, check_mode='full'))
            write_json(folder/'request.json',dict(perception_session=dict(robot_execution_allowed=False)))
            with self.assertRaisesRegex(ValueError,'Unauthorized segment'):
                export_plan(root, root/'export')
            self.assertFalse((root/'export').exists())

    def test_mock_standard_bundle_to_plain_json(self):
        # Zero-motion synthetic curves only. No real session or deployment.
        params = cycle_parameters('outer')
        segments = []
        checker = SimpleNamespace(robot=SimpleNamespace(joint_names=list(UR_MAPPING)),
                                  dental_transforms={'mandibular':None, 'maxillary':None}, contact_policy=None)
        def stage(folder, dest, **options):
            dest.mkdir()
            curve = make_record()
            curve.update(mapping=UR_MAPPING, tcp_frame='mock', tcp_reference_frame='world', slowdown=1.)
            curve['phases'][0]['end_s'] = curve['points'][-1]['time_from_start'] = .01
            write_json(dest/'trajectory.json', curve)
            snapshots = {}
            for name in ('request.json','planning_report.json'):
                write_json(dest/name, read_json(folder/name))
                snapshots[name] = sha256(dest/name)
            write_json(dest/'source_manifest.json', dict(gates=curve['source'], snapshots=snapshots))
            write_json(dest/'export_report.json', dict(source=curve['source'],
                       trajectory_sha256=sha256(dest/'trajectory.json'), manifest_sha256=sha256(dest/'source_manifest.json'),
                       load_verified_passed=True, interpolation_audit=dict(passed=True), trace_audit=dict(passed=True),
                       ros_motion_audit=dict(passed=True, collision_checked=True), transfer_audit=None))

        with tempfile.TemporaryDirectory() as tmp, contextlib.ExitStack() as stack:
            root = Path(tmp)
            write_json(root/'cycle_parameters.json', params)
            for region,row in params['regions'].items():
                folder = root/region/'0'
                folder.mkdir(parents=True)
                cfg = asdict(region_config(params,region))
                session = dict(region=region, jaw='mandibular', session_id='mock', robot_execution_allowed=True,
                               opposing_jaw_measured=True,
                               camera_frame_status='live_tf_verified', jaw_transforms_world_m={}, T_world_controller_base_m=[])
                write_json(folder/'request.json', dict(perception_session=session, region=region, config=cfg,
                           sweep_options=dict(fixed_roll_deg=row['pose_angles_deg'][2]), scene='mock', robot_model='mock',
                           oral_settings='mock', selected_robot_mount_position_m=[]))
                write_json(folder/'planning_report.json', dict(region=region, execution_ready=True, simulation_only=False,
                           check_mode='full', fast_dynamics_verified=True, config=cfg))
                segments.append(dict(region=region, start=0, request_sha256=sha256(folder/'request.json'),
                                     report_sha256=sha256(folder/'planning_report.json')))
            write_json(root/'summary.json', dict(cycle=params, execution_ready=True, simulation_only=False,
                                                 robot_execution_allowed=True, segments=segments))
            stack.enter_context(patch('planning.session.rebuild_session_simulation', side_effect=lambda s: (s,)))
            stack.enter_context(patch('planning.motion_planning.execution.load_verified',
                                      return_value=(None,None,None,checker)))
            stack.enter_context(patch('planning.motion_planning.outer_sweep.validate_cycle'))
            stack.enter_context(patch('control.hardware.cycle_export.export_plan', side_effect=stage))
            stack.enter_context(patch('planning.infrastructure.audit.audit_motion', return_value=dict(
                passed=True, collision_checked=True, minimum_clearance_mm=2., max_trace_tcp_speed_mm_s=0.,
                max_free_tcp_speed_mm_s=0.)))
            stack.enter_context(patch('control.position.execute', return_value=dict(
                status='completed', minimum_actual_clearance_mm=2.)))
            report = export_plan(root, root/'bundle')
            self.assertFalse(report['hardware_execution_ready'])
            path = root/'bundle'/'trajectory.json'
            curve, _, _ = load_bundle(path)
            from pipeline.real_robot.delivery import pack_one
            package = root/'paired'
            packed = pack_one(path, package, 'outer', curve, False)
            self.assertEqual(packed['sha256'], sha256(package/'outer'/'trajectory.json'))
            pack_standalone(path, None, root/'plain', format='plain', backend='moveit')
            plain = MoveItPoints(read_json(root/'plain'/'trajectory.json'))
            for key in ('times','q','v','a'):
                np.testing.assert_array_equal(getattr(plain,key), getattr(curve,key))
            write_json(root/'bundle'/'summary.json', {})
            with self.assertRaisesRegex(ValueError, 'fingerprint'):
                load_bundle(path)
