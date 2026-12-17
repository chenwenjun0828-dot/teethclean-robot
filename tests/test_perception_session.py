import unittest
from contextlib import redirect_stdout
from copy import deepcopy
import io
import json
from pathlib import Path
import tempfile
from unittest.mock import patch

import numpy as np

from perception.sessions import (
    load_session_region,
    load_session_robot_observation,
    load_session_scan_transform,
    load_session_scan_transform_chain,
    DEFAULT_SESSION,
    REGIONS,
    OPTICAL_CAMERA_FRAME_VERSION,
)
from pipeline.simulation import body_transform, create_simulation, DENTAL_MODEL_PATH
from planning.session import (FRAME_ADAPTER_VERSION, build_session_simulation,
                              rebuild_session_simulation)
from perception.regions.io import dump, fingerprint
from planning.__main__ import main
from planning.visualization.view import load_scene


LEGACY_SESSION = Path('assets/perception/sessions/20261113_220209')
SESSION = DEFAULT_SESSION
RECALIBRATED_SESSION = Path('assets/perception/sessions/20261130_162655')


class PerceptionSessionTests(unittest.TestCase):
    def test_new_session_api_defaults_match_explicit_optical_interpretation(self):
        default_region = load_session_region(SESSION)
        optical_region = load_session_region(SESSION, camera_frame='color_optical')
        self.assertEqual(default_region.metadata['camera_frame'], 'color_optical')
        np.testing.assert_array_equal(default_region.controller_base_from_scan,
                                      optical_region.controller_base_from_scan)
        np.testing.assert_array_equal(default_region.base_points_m, optical_region.base_points_m)
        for jaw in ('mandibular', 'maxillary'):
            chain = load_session_scan_transform_chain(SESSION, jaw)
            optical = load_session_scan_transform_chain(SESSION, jaw, camera_frame='color_optical')
            self.assertEqual(chain['camera_frame'], 'color_optical')
            np.testing.assert_array_equal(chain['effective_controller_base_from_scan'],
                                          optical['effective_controller_base_from_scan'])
            np.testing.assert_array_equal(load_session_scan_transform(SESSION, jaw),
                                          optical['effective_controller_base_from_scan'])
        *_, default_info = build_session_simulation(SESSION)
        *_, optical_info = build_session_simulation(SESSION, camera_frame='color_optical')
        self.assertEqual(default_info['camera_frame'], 'color_optical')
        for jaw in ('mandibular', 'maxillary'):
            np.testing.assert_array_equal(default_info['jaw_transforms_world_m'][jaw],
                                          optical_info['jaw_transforms_world_m'][jaw])

    def test_cli_without_frame_exports_and_replays_the_explicit_optical_pose(self):
        *_, expected = build_session_simulation(SESSION, camera_frame='color_optical')
        with tempfile.TemporaryDirectory() as directory, redirect_stdout(io.StringIO()):
            for frame in (None, 'color_optical'):
                output = Path(directory) / (frame or 'default')
                arguments = ['--perception-session', str(SESSION), '--export-geometry-only', '--out', str(output)]
                if frame is not None:
                    arguments += ['--session-camera-frame', frame]
                self.assertEqual(main(arguments), 0)
                scene = load_scene(output)
                info = scene[-1]['perception_session']
                self.assertEqual(info['camera_frame'], frame or 'color_optical')
                np.testing.assert_array_equal(info['robot_joint_positions_rad'],
                                              expected['robot_joint_positions_rad'])
                for jaw in ('mandibular', 'maxillary'):
                    effective = load_session_scan_transform(SESSION, jaw,
                        camera_frame=frame or 'color_optical')
                    np.testing.assert_allclose(info['jaw_scan_transforms_controller_base_m'][jaw],
                                              effective, atol=1e-12, rtol=0)
                    if frame is None:
                        np.testing.assert_allclose(info['jaw_transforms_world_m'][jaw],
                            expected['jaw_transforms_world_m'][jaw], atol=1e-12, rtol=0)




    def test_optical_mode_still_rejects_changed_original_sources(self):
        def changed(path):
            record = fingerprint(path)
            if Path(path).name == 'camera_extrinsics.json':
                record['sha256'] = 'changed'
            return record
        with patch('perception.sessions.loader.fingerprint', side_effect=changed):
            with self.assertRaisesRegex(ValueError, 'source fingerprint changed'):
                load_session_scan_transform_chain(SESSION, 'mandibular', camera_frame='color_optical')

    def test_optical_mode_still_audits_original_published_chain(self):
        original_load = np.load

        def changed(path, *args, **kwargs):
            value = original_load(path, *args, **kwargs)
            if Path(path).name == 'T_color_optical_depth_optical_m.npy':
                value = value.copy()
                value[0, 3] += .01
            return value

        with patch('perception.sessions.loader.np.load', side_effect=changed):
            with self.assertRaisesRegex(ValueError, 'chain differs from published'):
                load_session_scan_transform_chain(SESSION, 'mandibular', camera_frame='color_optical')

    def test_optical_replay_roundtrip_and_tampered_records(self):
        *_, info = build_session_simulation(SESSION, camera_frame='color_optical')
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'session.json'
            dump(path, info)
            saved = json.loads(path.read_text(encoding='utf-8'))
        rebuilt = rebuild_session_simulation(saved)
        np.testing.assert_allclose(rebuilt[0].controller_base_from_scan,
                                   info['jaw_scan_transforms_controller_base_m']['mandibular'])
        for kind in ('interpretation', 'matrix', 'fingerprint', 'version'):
            altered = deepcopy(saved)
            if kind == 'interpretation':
                altered['camera_frame'] = 'declared'
            elif kind == 'matrix':
                altered['jaw_transforms_world_m']['mandibular'][0][3] += .01
            elif kind == 'fingerprint':
                altered['source_files']['camera_extrinsics.json']['sha256'] = 'changed'
            else:
                altered.pop('camera_frame_version')
            with self.subTest(kind=kind), self.assertRaises(ValueError):
                rebuild_session_simulation(altered)


    def test_cli_optical_geometry_export_replays_with_same_region_transform(self):
        with tempfile.TemporaryDirectory() as directory, redirect_stdout(io.StringIO()):
            output = Path(directory) / 'preview'
            self.assertEqual(main(['--params', 'config/planning_session_optical_preview.json',
                                   '--out', str(output)]), 0)
            model, data, _, geometry, _, world, trajectory, report = load_scene(output)
            self.assertIsNone(trajectory)
            self.assertFalse(report['execution_ready'])
            self.assertEqual(report['perception_session']['camera_frame'], 'color_optical')
            np.testing.assert_allclose(world, body_transform(model, data, 'dental_mandibular'),
                                       atol=1e-12, rtol=0)
            self.assertGreater(len(geometry['preview_curves']), 0)

    def test_cli_camera_option_requires_session_and_cli_overrides_json(self):
        with redirect_stdout(io.StringIO()) as stream:
            self.assertEqual(main(['--session-camera-frame', 'color_optical', '--dry-run']), 1)
        self.assertIn('requires --perception-session', stream.getvalue())
        with tempfile.TemporaryDirectory() as directory, redirect_stdout(io.StringIO()) as stream:
            self.assertEqual(main(['--params', 'config/planning_session_optical_preview.json',
                                   '--session-camera-frame', 'color_optical', '--dry-run',
                                   '--out', str(Path(directory) / 'dry_run')]), 0)
        self.assertEqual(json.loads(stream.getvalue())['session_camera_frame'], 'color_optical')

    def test_region_load_keeps_scan_and_controller_base_contract(self):
        region = load_session_region(SESSION, 'mandibular', 'outer_front', camera_frame='color_optical')
        self.assertEqual(region.prepared.inputs.jaw, 'mandibular')
        self.assertEqual(region.base_points_m.shape, region.base_normals.shape)
        self.assertEqual(region.base_points_m.shape, region.base_tangents.shape)
        self.assertTrue(np.allclose(region.prepared.world_from_scan,
                                    region.controller_base_from_scan))
        # The published base points are a validation artifact; they are not
        # fed back through T_controller_base_scan during planning.
        self.assertTrue(np.isfinite(region.base_points_m).all())

    def test_session_scan_chain_reproduces_published_pose(self):
        for jaw in ('mandibular', 'maxillary'):
            chain = load_session_scan_transform_chain(SESSION, jaw, camera_frame='color_optical')
            self.assertTrue(np.allclose(
                chain['computed_controller_base_from_scan'],
                chain['published_controller_base_from_scan'], atol=5e-7, rtol=0))
            np.testing.assert_array_equal(chain['effective_controller_base_from_scan'],
                                          chain['published_controller_base_from_scan'])

    def test_session_robot_observation_has_capture_joint_order_and_radians(self):
        observation = load_session_robot_observation(SESSION)
        self.assertEqual(len(observation.joint_names), 6)
        self.assertEqual(observation.joint_positions_rad.shape, (6,))
        self.assertTrue(np.isfinite(observation.joint_positions_rad).all())

    def test_session_scene_places_both_jaws_from_one_controller_base_anchor(self):
        region, model, data, world_base, transforms, info = build_session_simulation(SESSION)
        self.assertEqual(info['coordinate_frame'], 'controller_base')
        self.assertFalse(info['robot_execution_allowed'])
        ur_base = body_transform(model, data, 'ur_base')
        expected_controller_base = ur_base @ np.diag([-1., -1., 1., 1.])
        self.assertTrue(np.allclose(world_base, expected_controller_base))
        self.assertEqual(info['frame_adapter_version'], FRAME_ADAPTER_VERSION)
        observation = load_session_robot_observation(SESSION)
        qadr = np.array([model.jnt_qposadr[model.joint('ur_' + name).id]
                         for name in observation.joint_names])
        self.assertTrue(np.allclose(data.qpos[qadr], observation.joint_positions_rad,
                                    atol=1e-10, rtol=0))
        for jaw, expected in transforms.items():
            self.assertTrue(np.allclose(body_transform(model, data, f'dental_{jaw}'),
                                        expected, atol=3e-8, rtol=0))
        expected_region_world = world_base @ region.controller_base_from_scan
        self.assertTrue(np.allclose(region.with_world_base(world_base).world_from_scan,
                                    expected_region_world))

    def test_replay_rejects_legacy_unadapted_session_record(self):
        _, _, _, _, _, info = build_session_simulation(SESSION)
        info.pop('frame_adapter_version')
        with self.assertRaisesRegex(ValueError, 'obsolete session base-frame adapter'):
            rebuild_session_simulation(info)


    def test_legacy_packages_and_declared_policy_are_rejected(self):
        for root, frame, message in ((LEGACY_SESSION, 'color_optical', 'legacy packages are retired'),
                                     (SESSION, 'declared', 'Only color_optical')):
            with self.subTest(root=root, frame=frame), self.assertRaisesRegex(ValueError, message):
                load_session_scan_transform_chain(root, 'mandibular', camera_frame=frame)
            with self.assertRaises(ValueError):
                load_session_region(root, camera_frame=frame)
        with patch('sys.stderr', new_callable=io.StringIO):
            with self.assertRaises(SystemExit) as error:
                main(['--session-camera-frame', 'declared', '--dry-run'])
        self.assertEqual(error.exception.code, 2)

    def test_sdk_raw_optical_extrinsics_are_audited(self):
        original = Path.read_text
        def changed(path, *args, **kwargs):
            value = original(path, *args, **kwargs)
            if path.name == 'camera_extrinsics.json':
                record = json.loads(value)
                record['raw_sdk_extrinsics']['translation_m'][0] += .01
                return json.dumps(record)
            return value
        with patch.object(Path, 'read_text', changed):
            with self.assertRaisesRegex(ValueError, 'differs from raw SDK'):
                load_session_scan_transform_chain(SESSION, 'mandibular')

    def test_published_matrix_must_match_sdk(self):
        with patch('perception.sessions.loader._sdk_color_from_depth', return_value=np.eye(4)):
            with self.assertRaisesRegex(ValueError, 'differs from SDK'):
                load_session_scan_transform_chain(SESSION, 'mandibular')


class RecalibratedSessionTests(unittest.TestCase):
    def test_all_manifest_sources_and_twelve_published_regions(self):
        root = RECALIBRATED_SESSION
        manifest = json.loads((root / 'planning_input_manifest.json').read_text(encoding='utf-8'))
        self.assertEqual(DEFAULT_SESSION, root)
        self.assertEqual(manifest['handeye_label'], '30')
        self.assertFalse(manifest['robot_execution_allowed'])
        entries = [*manifest['calibration_sources'].values(), *manifest['shared_transforms'].values()]
        for jaw, total in (('mandibular', 2711), ('maxillary', 1984)):
            entries.extend(manifest['jaws'][jaw]['shared_artifacts'].values())
            count = 0
            for region in REGIONS:
                with self.subTest(jaw=jaw, region=region):
                    entries.extend(manifest['jaws'][jaw]['regions'][region]['files'].values())
                    loaded = load_session_region(root, jaw, region)
                    folder = root / jaw / 'regions' / region
                    with np.load(folder / 'region_controller_base_nominal.npz') as arrays:
                        # Published optical points/directions must never be transformed twice.
                        np.testing.assert_array_equal(loaded.base_points_m, arrays['points_m'])
                        np.testing.assert_array_equal(loaded.base_normals, arrays['normals'])
                        np.testing.assert_array_equal(loaded.base_tangents, arrays['tangents'])
                    self.assertEqual(loaded.metadata['camera_frame_version'], OPTICAL_CAMERA_FRAME_VERSION)
                    count += len(loaded.base_points_m)
            self.assertEqual(count, total)
        for entry in entries:
            self.assertEqual(fingerprint(root / entry['path'])['sha256'], entry['sha256'])

    def test_optical_publication_matches_independent_chain(self):
        root = RECALIBRATED_SESSION
        names = ('T_controller_base_wrist3_nominal_m', 'T_wrist3_color_optical_m',
                 'T_color_optical_depth_optical_m')
        for jaw in ('mandibular', 'maxillary'):
            factors = [np.load(root / 'transforms' / f'{name}.npy') for name in names]
            factors.append(np.load(root / jaw / 'T_depth_optical_scan_m.npy'))
            raw = np.linalg.multi_dot(factors)
            u, _, vt = np.linalg.svd(raw[:3, :3])
            expected = raw.copy()
            expected[:3, :3] = u @ vt
            for policy in ('color_optical',):
                chain = load_session_scan_transform_chain(root, jaw, camera_frame=policy)
                np.testing.assert_allclose(chain['effective_controller_base_from_scan'],
                                           expected, atol=1e-12, rtol=0)
                np.testing.assert_array_equal(chain['effective_controller_base_from_scan'],
                                              chain['published_controller_base_from_scan'])
                self.assertEqual(chain['published_file'].name,
                                 'T_controller_base_scan_nominal_rigid_m.npy')
                self.assertEqual(chain['interpretation_status'],
                                 'published_optical_chain_live_tf_unverified')

    def test_capture_degrees_match_fk_and_conflicting_radians_are_rejected(self):
        root = RECALIBRATED_SESSION
        actual = load_session_robot_observation(root)
        expected = np.deg2rad([-72.78, -111.37, -101.82, -30.36, 134.63, -144.64])
        np.testing.assert_allclose(actual.joint_positions_rad, expected, atol=1e-12, rtol=0)
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            record = json.loads((root / 'robot_joint_observation.json').read_text(encoding='utf-8'))
            (folder / 'fk_report.json').write_bytes((root / 'fk_report.json').read_bytes())
            record['joint_positions_rad'] = (expected + .01).tolist()
            dump(folder / 'robot_joint_observation.json', record)
            with self.assertRaisesRegex(ValueError, 'degree and radian'):
                load_session_robot_observation(folder)
            record.pop('joint_positions_rad')
            record['joint_positions_deg'][0] += 1.
            dump(folder / 'robot_joint_observation.json', record)
            with self.assertRaisesRegex(ValueError, 'fk_report'):
                load_session_robot_observation(folder)

    def test_default_mjcf_and_session_match_both_independent_jaw_poses(self):
        import mujoco
        region, _, _, anchor, poses, info = build_session_simulation(RECALIBRATED_SESSION)
        static_model = mujoco.MjModel.from_xml_path(str(DENTAL_MODEL_PATH))
        static_data = mujoco.MjData(static_model)
        mujoco.mj_forward(static_model, static_data)
        model, data = create_simulation()
        for jaw in ('mandibular', 'maxillary'):
            published = np.load(RECALIBRATED_SESSION / jaw /
                                'T_controller_base_scan_nominal_rigid_m.npy')
            expected = anchor @ published
            np.testing.assert_allclose(poses[jaw], expected, atol=1e-12, rtol=0)
            for current_model, current_data in ((static_model, static_data), (model, data)):
                np.testing.assert_allclose(body_transform(current_model, current_data, 'dental_' + jaw),
                                           expected, atol=1e-8, rtol=0)
        np.testing.assert_allclose(region.with_world_base(anchor).world_from_scan,
                                   poses['mandibular'], atol=1e-12, rtol=0)
        self.assertFalse(np.allclose(poses['mandibular'], poses['maxillary']))
        self.assertFalse(info['robot_execution_allowed'])

    def test_optical_publication_replay_checks_versions_anchor_and_sources(self):
        *_, info = build_session_simulation(RECALIBRATED_SESSION)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'session.json'
            dump(path, info)
            saved = json.loads(path.read_text(encoding='utf-8'))
        rebuilt = rebuild_session_simulation(saved)
        self.assertEqual(rebuilt[-1]['camera_frame_version'], OPTICAL_CAMERA_FRAME_VERSION)
        for kind in ('version', 'missing_version', 'anchor', 'source', 'jaw_pose'):
            altered = deepcopy(saved)
            if kind == 'version':
                altered['camera_frame_version'] = 'session_camera_frame_interpretation_v1'
            elif kind == 'missing_version':
                altered.pop('camera_frame_version')
                altered['camera_frame'] = 'declared'
            elif kind == 'anchor':
                altered['T_world_controller_base_m'][0][3] += .01
            elif kind == 'source':
                altered['source_files']['camera_extrinsics.json']['sha256'] = 'changed'
            else:
                altered['jaw_transforms_world_m']['maxillary'][1][3] += .01
            with self.subTest(kind=kind), self.assertRaises(ValueError):
                rebuild_session_simulation(altered)

    def test_incomplete_or_mixed_camera_layout_is_rejected(self):
        original = Path.is_file
        for kind in ('missing', 'mixed'):
            def changed(path):
                if kind == 'missing' and path.name == 'T_wrist3_color_optical_m.npy':
                    return False
                if kind == 'mixed' and path.name == 'T_wrist3_color_frame_m.npy':
                    return True
                return original(path)
            with self.subTest(kind=kind), patch.object(Path, 'is_file', changed):
                with self.assertRaisesRegex(ValueError, 'incomplete or mix'):
                    load_session_scan_transform_chain(RECALIBRATED_SESSION, 'mandibular')

    def test_published_optical_sources_and_numeric_chain_are_checked(self):
        original_load = np.load

        def changed_load(path, *args, **kwargs):
            result = original_load(path, *args, **kwargs)
            if Path(path).name == 'T_color_optical_depth_optical_m.npy':
                result = result.copy()
                result[0, 3] += .01
            return result

        with patch('perception.sessions.loader.np.load', side_effect=changed_load):
            with self.assertRaisesRegex(ValueError, 'chain differs from published'):
                load_session_scan_transform_chain(RECALIBRATED_SESSION, 'mandibular')

        def changed_fingerprint(path):
            result = fingerprint(path)
            if Path(path).name == 'handeye_30.yaml':
                result['sha256'] = 'changed'
            return result

        with patch('perception.sessions.loader.fingerprint', side_effect=changed_fingerprint):
            with self.assertRaisesRegex(ValueError, 'source fingerprint changed'):
                load_session_scan_transform_chain(RECALIBRATED_SESSION, 'maxillary')

    def test_single_jaw_session_builds_for_self_collision_and_rejects_full(self):
        import shutil
        from perception.sessions import load_session_published_jaws
        from planning import __main__ as planning_cli

        with tempfile.TemporaryDirectory(prefix='single_jaw_session_') as tmp:
            # Preserve relative path depth under assets/perception/sessions/ by staging a copy
            # with explicit absolute calibration/asset links inside the temporary copy.
            src = RECALIBRATED_SESSION.resolve()
            dst = Path(tmp) / 'single_jaw'
            shutil.copytree(src, dst, ignore=shutil.ignore_patterns('maxillary'))
            manifest_path = dst / 'planning_input_manifest.json'
            manifest = json.loads(manifest_path.read_text(encoding='utf-8'))
            manifest['jaws'].pop('maxillary', None)
            manifest['jaws_published'] = ['mandibular']
            for entry in manifest['calibration_sources'].values():
                p = (src / entry['path']).resolve()
                if not (dst / entry['path']).exists():
                    entry['path'] = str(p)
            manifest_path.write_text(json.dumps(manifest, indent=2), encoding='utf-8')
            for region_file in (dst / 'mandibular/regions').rglob('perception_region.json'):
                rec = json.loads(region_file.read_text(encoding='utf-8'))
                src_region = src / region_file.relative_to(dst)
                for key in ('scan', 'topology', 'prediction'):
                    rec['inputs'][key] = str((src_region.parent / rec['inputs'][key]).resolve())
                region_file.write_text(json.dumps(rec, indent=2), encoding='utf-8')
                geom_file = region_file.parent / 'geometry.json'
                geom = json.loads(geom_file.read_text(encoding='utf-8'))
                for item in geom.get('inputs', {}).values():
                    item['path'] = str((src_region.parent / item['path']).resolve())
                if geom.get('source_metadata', {}).get('dataset_dir'):
                    geom['source_metadata']['dataset_dir'] = str(
                        (src_region.parent / geom['source_metadata']['dataset_dir']).resolve())
                geom_file.write_text(json.dumps(geom, indent=2), encoding='utf-8')
                rec['files']['geometry.json'] = fingerprint(geom_file)['sha256']
                region_file.write_text(json.dumps(rec, indent=2), encoding='utf-8')
                reg_name = region_file.parent.name
                manifest['jaws']['mandibular']['regions'][reg_name]['files']['prepared_region']['sha256'] = (
                    fingerprint(region_file)['sha256'])
            manifest_path.write_text(json.dumps(manifest, indent=2), encoding='utf-8')

            self.assertEqual(load_session_published_jaws(dst), ('mandibular',))
            _, _, _, _, poses, info = build_session_simulation(dst, 'mandibular', 'outer_front')
            self.assertEqual(list(poses), ['mandibular'])
            self.assertEqual(info['published_jaws'], ['mandibular'])
            self.assertFalse(info['opposing_jaw_measured'])
            rebuilt = rebuild_session_simulation(json.loads(json.dumps(info, default=lambda x: x.tolist() if hasattr(x, 'tolist') else str(x))))
            self.assertFalse(rebuilt[-1]['opposing_jaw_measured'])

            with self.assertRaisesRegex(ValueError, 'does not publish requested jaw'):
                build_session_simulation(dst, 'maxillary', 'outer_front')

            # Full collision mode must reject a single-jaw session explicitly.
            code = planning_cli.main([
                '--perception-session', str(dst), '--out', str(Path(tmp) / 'plan_full'),
                '--jaw', 'mandibular', '--region', 'outer_front',
                '--planning-mode', 'simple', '--pose-angles-deg', '6.37', '13.26', '-0.4',
                '--standoff-mm', '1', '--check-mode', 'full', '--headless',
            ])
            self.assertEqual(code, 1)


if __name__ == '__main__':
    unittest.main()
