"""Offline four-standoff orchestration and portable package regression tests."""

from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from control.hardware.ros_export import source_gates
from control.hardware.trajectory_contract import (JointTrajectory, execution_blockers,
                                                  read_json, sha256, write_json)
from pipeline.real_robot import delivery, sources, workflow
from tests.test_ros1_hardware import make_record


def mock_plan(argv):
    """Produce isolated saved-plan fixtures in place of IK and physics."""
    def value(key):
        return argv[argv.index('--' + key) + 1]

    session = Path(value('perception-session'))
    out = Path(value('out'))
    out.mkdir(parents=True)
    mm = int(value('standoff-mm'))
    mode = value('check-mode')
    full = mode == 'full'
    source = dict(session_root=str(session), region=value('region'), jaw=value('jaw'),
                  manifest_file={'sha256': sha256(session / 'planning_input_manifest.json')},
                  robot_execution_allowed=full, camera_frame_status='live_tf_verified' if full else 'unverified')
    i = argv.index('--pose-angles-deg')
    tilt, azimuth, flip = map(float, argv[i+1:i+4])
    cfg = dict(tilt_deg=tilt, tilt_azimuth_deg=azimuth, standoff_mm=mm,
               orientation_audit=value('orientation-audit'), planning_mode=value('planning-mode'),
               check_mode=mode, motion_mode='contact' if mm == 0 else 'non-contact')
    request = dict(perception_session=source, config=cfg, sweep_options={'fixed_roll_deg': flip},
                   scene='scene', robot_model='tool', oral_settings='oral', inputs='scan')
    write_json(out / 'request.json', request)
    (out / 'trajectory.npz').write_bytes(bytes([mm]))
    plan = dict(perception_session=source, config=cfg, check_mode=mode, region=value('region'),
                motion_mode=cfg['motion_mode'], standoff_mm=mm, simulation_only=not full,
                trajectory_file={'sha256': sha256(out / 'trajectory.npz')},
                execution_ready=full, fast_dynamics_verified=full, self_collision_verified=not full,
                path_kind='trace', status='trace' if full else 'self_collision_verified')
    write_json(out / 'planning_report.json', plan)
    return 0


def mock_export(plan_dir, out):
    """Keep the real bundle loader, script builder and offline inspector in the test."""
    out.mkdir(parents=True)
    plan = read_json(plan_dir / 'planning_report.json')
    gates = source_gates(plan, read_json(plan_dir / 'request.json'))
    full = gates['check_mode'] == 'full'
    record = make_record()
    record['source'] = gates
    record['points'][1]['positions'][0] = plan['standoff_mm'] * .001
    record['points'][1]['time_from_start'] = record['phases'][0]['end_s'] = .01
    write_json(out / 'trajectory.json', record)
    snapshots = {}
    for name in ('request.json', 'planning_report.json'):
        (out / name).write_bytes((plan_dir / name).read_bytes())
        snapshots[name] = sha256(out / name)
    write_json(out / 'source_manifest.json', dict(snapshots=snapshots, gates=gates))
    motion = dict(passed=True, collision_checked=full, actual_time_interpolant=True,
                  self_collision_verified=not full, collision_scope='robot_self' if not full else 'full',
                  samples=3)
    audit = dict(source=gates, points=2, duration_s=.01, ros_motion_audit=motion,
                 interpolation_audit={'passed': True}, trace_audit={'passed': True},
                 transfer_audit=None, load_verified_passed=full,
                 trajectory_sha256=sha256(out / 'trajectory.json'),
                 manifest_sha256=sha256(out / 'source_manifest.json'))
    audit['execution_blockers'] = execution_blockers(JointTrajectory(record), audit)
    write_json(out / 'export_report.json', audit)
    return audit


class RealRobotTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory(prefix='real robot ')
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.session = self.root / 'test session'
        self.session.mkdir()
        self.manifest = self.session / 'planning_input_manifest.json'
        write_json(self.manifest, {})
        self.enterContext(redirect_stdout(StringIO()))
        self.enterContext(redirect_stderr(StringIO()))
        self.check = self.enterContext(patch.object(workflow, 'check_session',
                                                    return_value=sha256(self.manifest)))
        self.plan = self.enterContext(patch.object(workflow.planning_cli, 'main', side_effect=mock_plan))
        self.export = self.enterContext(patch.object(workflow, 'export_plan', side_effect=mock_export))

    def batch(self, **options):
        return workflow.run_batch(self.session, output_root=self.root / 'runs', **options)

    def test_four_independent_plans_and_one_script(self):
        root, report = self.batch()
        self.assertEqual(report['status'], 'package_created', report)
        folder = root / 'robot_package'
        self.assertEqual(len(list(folder.rglob('*.py'))), 2)
        manifest = read_json(folder / 'delivery_manifest.json')
        self.assertFalse(manifest['hardware_execution_ready'])
        self.assertEqual(manifest['script']['sha256'], sha256(folder / delivery.SCRIPT))
        self.assertEqual(manifest['ur_rtde_script']['sha256'], sha256(folder / delivery.UR_RTDE_SCRIPT))
        self.assertEqual(self.plan.call_count, 4)
        self.assertEqual([row['standoff_mm'] for row in manifest['trajectories']], [0, 1, 2, 3])
        for mm, row in enumerate(manifest['trajectories']):
            path = folder / f'standoff_{mm}mm/trajectory.json'
            self.assertEqual(folder / row['trajectory']['path'], path)
            self.assertEqual(row['trajectory']['sha256'], sha256(path))
            self.assertEqual(read_json(path)['points'][-1]['positions'][0], mm * .001)
            self.assertEqual(row['motion_mode'], 'contact' if mm == 0 else 'non-contact')
            self.assertNotIn('--execute', self.plan.call_args_list[mm].args[0])

    def test_explicit_offline_only_and_repeated_run(self):
        root, report = self.batch(offline=True)
        self.assertEqual(report['status'], 'offline_unverified', report)
        self.assertFalse((root / 'robot_package').exists())
        manifest = read_json(root / 'offline_unverified/delivery_manifest.json')
        self.assertFalse(manifest['dynamics_verified'])
        self.assertTrue(all(t['execution_blockers'] for t in manifest['trajectories']))
        readme = (root / 'offline_unverified/README.md').read_text(encoding='utf-8')
        for snippet in (
            'ur7e_saved_trajectory_executor.py inspect',
            'ur7e_saved_trajectory_executor.py check',
            'ur7e_saved_trajectory_executor.py execute',
            'ur7e_ur_rtde_trajectory_executor.py inspect',
            'ur7e_ur_rtde_trajectory_executor.py check',
            'ur7e_ur_rtde_trajectory_executor.py execute',
            '--speed-factor 2',
        ):
            self.assertIn(snippet, readme)
        self.check.side_effect = FileNotFoundError('missing optical metadata')
        other, failure = self.batch()
        self.assertNotEqual(root, other)
        self.assertEqual(failure['failed_stage'], 'checking_input')
        self.assertEqual(self.plan.call_count, 4)

    def test_real_missing_manifest_rejected_before_planning(self):
        self.manifest.unlink()
        self.check.side_effect = sources.check_session
        root, report = self.batch()
        self.assertIn('planning_input_manifest.json', report['error'])
        self.assertFalse((root / 'robot_package').exists())
        self.plan.assert_not_called()

    def test_config_rejects_duplicate_or_incomplete_offsets_and_bypass(self):
        config = self.root / 'bad.json'
        for changes in ({'standoffs_mm': [0, 1, 1, 3]}, {'standoffs_mm': [0, 1, 2]},
                        {'execute': True}, {'check_mode': 'geometry_only'}, {'orientation_audit': 'diagnostic'}):
            write_json(config, {**read_json(workflow.CONFIG), **changes})
            _, report = self.batch(config=config)
            self.assertEqual(report['status'], 'failed')
        self.plan.assert_not_called()

    def test_failure_in_one_plan_does_not_publish_or_downgrade(self):
        def fail_one(argv):
            if 'standoff_1mm' in argv[argv.index('--out') + 1]:
                return 2
            return mock_plan(argv)
        self.plan.side_effect = fail_one
        root, report = self.batch()
        self.assertEqual(self.plan.call_count, 4)
        self.assertEqual(self.export.call_count, 3)
        self.assertEqual(report['trajectories'][1]['failed_stage'], 'planning')
        self.assertFalse((root / 'robot_package').exists())
        self.assertFalse((root / 'offline_unverified').exists())

    def test_source_restrictions_never_become_release(self):
        def restricted(argv):
            mock_plan(argv)
            path = Path(argv[argv.index('--out')+1]) / 'planning_report.json'
            write_json(path, {**read_json(path), 'simulation_only': True})
            return 0
        self.plan.side_effect = restricted
        root, report = self.batch()
        self.assertTrue(all('source.simulation_only' in row['execution_blockers']
                            for row in report['trajectories']))
        self.assertEqual(report['status'], 'blocked')
        self.assertFalse((root / 'robot_package').exists())

    def test_swapped_standoff_and_wrong_session(self):
        for key, value in [('standoff_mm', 9), ('perception_session', {})]:
            def swapped(argv):
                mock_plan(argv)
                path = Path(argv[argv.index('--out')+1]) / 'planning_report.json'
                write_json(path, {**read_json(path), key: value})
                return 0
            self.plan.side_effect = swapped
            _, report = self.batch()
            self.assertEqual(report['status'], 'blocked')
        self.export.assert_not_called()

    def test_corrupt_export_never_publishes(self):
        def corrupt(plan_dir, out):
            audit = mock_export(plan_dir, out)
            (out / 'trajectory.json').write_bytes(b'{}')
            return audit
        self.export.side_effect = corrupt
        root, report = self.batch()
        self.assertIn('fingerprint mismatch', report['error'])
        self.assertFalse((root / 'robot_package').exists())
        self.assertFalse(list(root.glob('.pack-*')))

    def test_package_checks_motion_dynamics_and_snapshot_identity(self):
        for change in ('dynamics', 'scene', 'trace'):
            def alter(plan_dir, out):
                if change == 'scene':
                    path = plan_dir / 'request.json'
                    write_json(path, {**read_json(path), 'scene': plan_dir.name})
                audit = mock_export(plan_dir, out)
                if change == 'trace':
                    audit['trace_audit']['passed'] = False
                elif change == 'dynamics':
                    audit['load_verified_passed'] = False
                write_json(out / 'export_report.json', audit)
                return audit
            self.export.side_effect = alter
            root, report = self.batch()
            self.assertEqual(report['failed_stage'], 'packaging')
            self.assertFalse((root / 'robot_package').exists())

    def test_failure_of_generated_inspect_is_not_success(self):
        with patch.object(delivery, 'inspect_plain', side_effect=ValueError('offline inspect failed')):
            root, report = self.batch(offline=True)
        self.assertIn('offline inspect failed', report['error'])
        self.assertFalse((root / 'offline_unverified').exists())

    def test_mismatched_scripts_reject_whole_package(self):
        original = delivery.pack_standalone
        def changed(*args, **kwargs):
            result = original(*args, **kwargs)
            script = Path(result['script'])
            if script.parent.name == 'standoff_1mm':
                script.write_bytes(script.read_bytes() + b'\n')
                result['script_sha256'] = sha256(script)
            return result
        with patch.object(delivery, 'pack_standalone', side_effect=changed):
            root, report = self.batch()
        self.assertIn('scripts differ', report['error'])
        self.assertFalse((root / 'robot_package').exists())


class RealRobotFullPerceptionTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory(prefix='real robot perc ')
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.session = self.root / 'built_session'
        self.session.mkdir()
        self.manifest = self.session / 'planning_input_manifest.json'
        write_json(self.manifest, {})
        self.enterContext(redirect_stdout(StringIO()))
        self.enterContext(redirect_stderr(StringIO()))

    def test_perception_config_rejects_retired_fixed_camera_and_non_optical(self):
        from pipeline.real_robot import perception_stage

        base = read_json(perception_stage.DEFAULT_PERCEPTION_CONFIG)
        cfg_file = self.root / 'bad_perc.json'
        write_json(cfg_file, {**base, 'T_base_camera_m': [[1, 0, 0, 0]] * 4})
        with self.assertRaises(ValueError):
            perception_stage.load_perception_settings(cfg_file)
        bad_cal = dict(base['calibration'], handeye_frame='declared')
        write_json(cfg_file, {**base, 'calibration': bad_cal})
        with self.assertRaises(ValueError):
            perception_stage.load_perception_settings(cfg_file)

    def test_rtde_joint_reader_is_read_only_and_checks_stationary(self):
        from types import SimpleNamespace
        from pipeline.real_robot.perception_stage import read_robot_joints_rtde

        disconnected = []

        class FakeReceiver:
            def __init__(self, ip, freq, dq=None):
                self.ip, self.freq = ip, freq
                self._dq = [0.0] * 6 if dq is None else dq

            def isConnected(self):
                return True

            def getActualQ(self):
                return [-1.0, -1.5, -1.2, -0.5, 2.0, -2.5]

            def getActualQd(self):
                return self._dq

            def getRobotMode(self):
                return 7

            def getSafetyMode(self):
                return 1

            def getTimestamp(self):
                return 123.45

            def disconnect(self):
                disconnected.append(self.ip)

        fake_mod = SimpleNamespace(RTDEReceiveInterface=lambda ip, freq: FakeReceiver(ip, freq))
        obs = read_robot_joints_rtde('192.168.1.102', receive_module=fake_mod)
        self.assertEqual(obs['source'], 'ur_rtde_read_only_capture')
        self.assertFalse(obs['robot_execution_allowed'])
        self.assertEqual(disconnected, ['192.168.1.102'])

        moving_mod = SimpleNamespace(
            RTDEReceiveInterface=lambda ip, freq: FakeReceiver(ip, freq, dq=[0.05, 0, 0, 0, 0, 0])
        )
        with self.assertRaises(ValueError):
            read_robot_joints_rtde('192.168.1.102', receive_module=moving_mod)
        self.assertEqual(len(disconnected), 2)

    def test_resolve_joint_observation_mutual_exclusion(self):
        from pipeline.real_robot.perception_stage import resolve_joint_observation

        with self.assertRaises(ValueError):
            resolve_joint_observation(
                self.root / 'obs.json',
                joint_positions_deg=[0, 0, 0, 0, 0, 0],
                robot_ip='192.168.1.102',
            )
        with self.assertRaises(ValueError):
            resolve_joint_observation(self.root / 'obs.json', interactive=False)
        path, obs = resolve_joint_observation(
            self.root / 'obs.json', joint_positions_deg=[-72.78, -111.37, -101.82, -30.36, 134.63, -144.64]
        )
        self.assertTrue(path.is_file())
        self.assertFalse(obs['robot_execution_allowed'])

    def test_run_full_pipeline_perception_only_skips_planning(self):
        fake_summary = dict(status='completed', source='registrations', session_dir=str(self.session))
        with patch.object(workflow, 'run_perception_stage', return_value=(self.session, fake_summary)) as stage, \
                patch.object(workflow.planning_cli, 'main') as plan:
            root, report = workflow.run_full_pipeline(
                source='registrations',
                perception_only=True,
                output_root=self.root / 'runs',
            )
        stage.assert_called_once()
        plan.assert_not_called()
        self.assertEqual(report['status'], 'perception_completed')
        self.assertEqual(report['session'], str(self.session))
        self.assertTrue((root / 'pipeline_report.json').is_file())

    def test_run_full_pipeline_chains_perception_to_packaging(self):
        fake_summary = dict(status='completed', source='registrations', session_dir=str(self.session))
        with patch.object(workflow, 'run_perception_stage', return_value=(self.session, fake_summary)), \
                patch.object(workflow, 'check_session', return_value=sha256(self.manifest)), \
                patch.object(workflow.planning_cli, 'main', side_effect=mock_plan), \
                patch.object(workflow, 'export_plan', side_effect=mock_export):
            root, report = workflow.run_full_pipeline(
                source='registrations',
                output_root=self.root / 'runs',
            )
        self.assertEqual(report['status'], 'package_created', report)
        self.assertEqual(report['perception']['source'], 'registrations')
        self.assertTrue((root / 'robot_package/delivery_manifest.json').is_file())

    def test_camera_source_stage_reuses_single_frozen_frame_for_both_jaws(self):
        from pipeline.real_robot import perception_stage
        from tests.test_real_perception_conversion import _capture_cfg, _synthetic_rgbd_frame

        frame = _synthetic_rgbd_frame()
        calls = []

        def fake_live(settings, *, serial=None, preview=True, select_roi=True, on_freeze=None):
            frozen_obs = on_freeze(frame) if on_freeze else None
            cfg = {**settings, **_capture_cfg([2, 2, 45, 35])}
            return frame, cfg, frozen_obs

        def fake_register(cam_path, scan_path, out_dir, **kwargs):
            out = Path(out_dir)
            out.mkdir(parents=True)
            write_json(out / 'registration_report.json', dict(status='completed', coordinate_outputs={}))
            calls.append((Path(cam_path).parent.parent.name, Path(scan_path).name))
            return out

        def fake_build_session(*args, **kwargs):
            out = Path(args[5])
            out.mkdir(parents=True)
            write_json(out / 'planning_input_manifest.json', {})
            return out

        run_root = self.root / 'cam_run'
        run_root.mkdir()
        with patch.object(perception_stage, 'register_manual_clouds', side_effect=fake_register), \
                patch.object(perception_stage, 'calculate_fk', side_effect=lambda obs, d: (Path(d).mkdir(), Path(d))[1]), \
                patch.object(perception_stage, 'convert', side_effect=lambda *a, **kw: Path(kw['output'])), \
                patch.object(perception_stage, 'build_session', side_effect=fake_build_session), \
                patch.object(perception_stage, 'read_robot_joints_rtde', return_value=dict(
                    source='ur_rtde_read_only_capture',
                    joint_names=['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
                                 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint'],
                    joint_positions_deg=[-72.78, -111.37, -101.82, -30.36, 134.63, -144.64],
                    joint_positions_rad=[-1.27025, -1.94377, -1.77709, -0.52988, 2.34974, -2.52444],
                    robot_execution_allowed=False,
                )) as rtde_mock:
            session_dir, summary = perception_stage.run_perception_stage(
                run_root,
                source='camera',
                robot_ip='192.168.1.102',
                live_capturer=fake_live,
                roi_selector=lambda colors, title: [4, 4, 42, 32],
            )
        rtde_mock.assert_called_once_with('192.168.1.102')
        self.assertEqual(calls, [
            ('mandibular_registration', 'mandibular_scan.ply'),
            ('maxillary_registration', 'maxillary_scan.ply'),
        ])
        mand_meta = read_json(run_root / 'perception/mandibular_registration/capture/capture_metadata.json')
        max_meta = read_json(run_root / 'perception/maxillary_registration/capture/capture_metadata.json')
        self.assertEqual(mand_meta['acquisition_id'], max_meta['acquisition_id'])
        self.assertEqual(summary['joint_source'], 'ur_rtde_read_only_capture')
        self.assertTrue(session_dir.is_dir())

    def test_cli_rejects_ambiguous_or_missing_entrypoint(self):
        from pipeline.real_robot.__main__ import main

        for bad_argv in ([], [str(self.session), '--source', 'camera'], [str(self.session), '--perception-only']):
            with self.assertRaises(SystemExit) as ctx:
                main(bad_argv)
            self.assertEqual(ctx.exception.code, 2)

    def test_single_jaw_session_rejected_in_full_and_allowed_in_offline(self):
        settings = sources.load_settings(workflow.CONFIG)
        with patch.object(sources, 'load_session_robot_observation'), \
                patch.object(sources, 'load_session_published_jaws', return_value=('mandibular',)), \
                patch.object(sources, 'load_session_scan_transform_chain') as chain_mock, \
                patch.object(sources, 'load_session_region'):
            with self.assertRaisesRegex(ValueError, 'Full mode requires both'):
                sources.check_session(self.session, settings, offline=False)
            digest = sources.check_session(self.session, settings, offline=True)
            self.assertEqual(digest, sha256(self.manifest))
            chain_mock.assert_called_once_with(self.session, 'mandibular')
