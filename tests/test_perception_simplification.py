"""Shared IO, regional export and curve-reuse contracts."""
from contextlib import redirect_stderr, redirect_stdout
from copy import deepcopy
from dataclasses import replace
import hashlib
import io
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from scipy.interpolate import BSpline

from perception.infrastructure.io import file_hash, write_json
from perception.infrastructure.polylines import read_xyz
from perception.registration.algorithms import load_line_csv
from perception.regions import PreparedRegion, prepare_region, prepare_regions
from perception.regions.config import RegionConfig
from perception.regions.continuous import SweepPath
from perception.regions.io import Inputs, dump, fingerprint


class SharedIOTests(unittest.TestCase):
    def test_fingerprints_stream_the_complete_file(self):
        payload = b'perception\x00\xff' * 200000
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary)/'source.bin'
            path.write_bytes(payload)
            expected = hashlib.sha256(payload).hexdigest()
            with patch.object(Path, 'read_bytes', side_effect=AssertionError('whole-file read')):
                self.assertEqual(file_hash(path), expected)
                self.assertEqual(fingerprint(path), {'path': str(path.resolve()), 'sha256': expected})

    def test_shared_json_preserves_numpy_paths_and_rejects_nonfinite_numbers(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary)/'report.json'
            values = {'中文': np.array([[1., 2.]]), 'id': np.int64(3), 'path': path}
            for writer in (dump, write_json):
                writer(path, values)
                self.assertEqual(json.loads(path.read_text(encoding='utf-8')),
                                 {'中文': [[1., 2.]], 'id': 3, 'path': str(path.resolve())})
                for bad in (float('nan'), np.float64('inf'), np.array([float('-inf')])):
                    with self.subTest(writer=writer.__name__, value=bad), self.assertRaises(ValueError):
                        writer(path, {'invalid': bad})

    def test_xyz_readers_retain_their_different_minimum_point_counts(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary)/'line.csv'
            path.write_text('x,y,z,label\n1,2,3,4\n', encoding='utf-8-sig')
            np.testing.assert_array_equal(load_line_csv(path), [[1., 2., 3.]])
            with self.assertRaises(ValueError):
                read_xyz(path)
            path.write_text('x,y,z\n1,2,3\n4,5,6\n', encoding='utf-8')
            np.testing.assert_array_equal(read_xyz(path), load_line_csv(path))
            for invalid in ('a,b,c\n1,2,3\n', 'x,y,z\n1,nan,3\n4,5,6\n'):
                path.write_text(invalid, encoding='utf-8')
                for reader in (read_xyz, load_line_csv):
                    with self.assertRaises(ValueError):
                        reader(path)


class RegionalRequestTests(unittest.TestCase):
    def test_invalid_region_requests_fail_before_loading_or_writing(self):
        from perception.regions import result
        with tempfile.TemporaryDirectory() as temporary, \
                patch.object(result, 'validate_region_inputs') as validate:
            output = Path(temporary)/'regions'
            for names in ([], ['outer_front', 'outer_front'], ['unknown']):
                with self.subTest(names=names), self.assertRaises(ValueError):
                    prepare_regions(Inputs.defaults('mandibular'), regions=names, output=output)
                self.assertFalse(output.exists())
            validate.assert_not_called()

    def test_both_apis_refuse_existing_outputs_before_preprocessing(self):
        from perception.regions import result
        with tempfile.TemporaryDirectory() as temporary, \
                patch.object(result, 'validate_region_inputs') as validate:
            directory = Path(temporary)/'existing'
            directory.mkdir()
            marker = directory/'keep.txt'
            marker.write_text('existing data', encoding='utf-8')
            for prepare in (prepare_region, prepare_regions):
                for output in (directory, marker):
                    with self.subTest(api=prepare.__name__, output=output), self.assertRaises(FileExistsError):
                        prepare(Inputs.defaults('mandibular'), output=output)
                self.assertEqual(marker.read_text(encoding='utf-8'), 'existing data')
            validate.assert_not_called()

    def test_cli_keeps_its_existing_output_rejection_exit_code(self):
        from perception.regions.__main__ import main
        from perception.regions import result
        with tempfile.TemporaryDirectory() as temporary, redirect_stderr(io.StringIO()), \
                patch.object(result, 'validate_region_inputs') as validate:
            output = Path(temporary)
            (output/'keep.txt').write_text('existing data', encoding='utf-8')
            with self.assertRaises(SystemExit) as stopped:
                main(['--out', str(output)])
            self.assertEqual(stopped.exception.code, 2)
            validate.assert_not_called()


class CaptureRegistrationTests(unittest.TestCase):
    def test_saved_manual_pairs_preserve_transform_reports_and_world_units(self):
        import perception.registration.registration_workflow as workflow
        from perception.infrastructure.io import make_cloud, save_cloud
        points = np.array([[0, 0, 0], [1, 0, 0], [0, 2, 0], [0, 0, 3],
                           [2, 1, 3], [-2, 4, 1]], dtype=float)
        transform = np.eye(4)
        transform[:3, 3] = [1., 2., 100.]
        with tempfile.TemporaryDirectory() as temporary, redirect_stdout(io.StringIO()):
            root = Path(temporary)
            scan = root/'scan.ply'
            cloud = make_cloud(points)
            save_cloud(scan, cloud)
            save_cloud(root/'camera_mm.ply', make_cloud(points+transform[:3, 3]))
            line = root/'line.csv'
            np.savetxt(line, points, delimiter=',', header='x,y,z', comments='')
            config = {'registration_method': 'manual', 'mandibular_mesh': str(scan),
                      'mandibular_line': str(line), 'minimum_landmarks': 6,
                      'landmark_reject_mm': 2., 'voxel_mm': .7, 'coarse_distance_mm': 8.,
                      'fine_distance_mm': 3., 'icp_iterations': 80,
                      'icp_direction': 'camera_to_scan', 'min_registration_points': 200}
            metadata = {'capture_id': 'isolated-capture', 'mask_mode': 'test', 'roi': [],
                        'T_world_camera_cv_m': np.eye(4).tolist()}
            pairs = root/'pairs.json'
            write_json(pairs, {'capture_id': metadata['capture_id'],
                              'source_hashes': {'mandibular': file_hash(scan)},
                              'source_scan_mm': points, 'target_camera_mm': points+transform[:3, 3],
                              'origin': 'manual'})
            metrics = {'icp_fine_fitness': 1., 'icp_fine_rmse_mm': 0.}
            output = root/'registration'
            with patch.object(workflow, 'load_config', return_value=config), \
                    patch.object(workflow, 'checked_inputs', return_value={'path': root, 'metadata': metadata}), \
                    patch.object(workflow, 'load_scan_cloud', return_value=cloud), \
                    patch.object(workflow, 'register_clouds', return_value=(transform, metrics)) as icp, \
                    patch.object(workflow, 'pick_landmark_pairs', side_effect=AssertionError('unexpected picker')):
                self.assertEqual(workflow.register_capture(root, None, 'mandibular', output, landmarks=pairs), output)
            np.testing.assert_allclose(icp.call_args.args[2], transform, atol=1e-12)
            np.testing.assert_array_equal(np.load(output/'T_camera_scan_estimated.npy'), transform)
            report = json.loads((output/'registration_report.json').read_text(encoding='utf-8'))
            self.assertEqual((report['registration_method'], report['landmark_pairs'], report['landmark_inliers']),
                             ('manual', 6, 6))
            self.assertEqual(report['units'], 'mm')
            world = np.loadtxt(output/'mandibular_line_world_m.csv', delimiter=',', skiprows=1)
            np.testing.assert_allclose(world[:, 1:], (points+transform[:3, 3])*.001, atol=1e-12)
            for name, digest in report['artifact_hashes'].items():
                self.assertEqual(file_hash(output/name), digest)


class RegionalExportTests(unittest.TestCase):
    def test_batch_shares_one_mesh_and_survives_directory_rename_and_cwd_change(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            output = root/'batch'
            results = prepare_regions(Inputs.defaults('mandibular'),
                                      regions=('outer_front', 'inner_front'), output=output)
            self.assertEqual(list(output.rglob('region_mesh.npz')), [output/'shared/region_mesh.npz'])
            self.assertFalse(any(output.rglob('teeth')))
            renamed = root/'renamed'
            output.rename(renamed)
            previous = Path.cwd()
            try:
                os.chdir(root)
                for name, original in results.items():
                    record = json.loads((renamed/name/'perception_region.json').read_text(encoding='utf-8'))
                    self.assertEqual(record['artifact_paths'], {'region_mesh.npz': '../shared/region_mesh.npz'})
                    loaded = PreparedRegion.load_from_manifest(renamed/'perception_regions.json', name)
                    np.testing.assert_array_equal(loaded.geometry.mesh_vertices_m, original.geometry.mesh_vertices_m)
                    np.testing.assert_array_equal(loaded.geometry.mesh_faces, original.geometry.mesh_faces)
                    np.testing.assert_array_equal(loaded.geometry.face_tooth_ids, original.geometry.face_tooth_ids)
                    for key in original.lookup:
                        np.testing.assert_array_equal(loaded.lookup[key], original.lookup[key])
            finally:
                os.chdir(previous)
            with (renamed/'shared/region_mesh.npz').open('ab') as mesh:
                mesh.write(b'changed')
            for name in results:
                with self.assertRaisesRegex(ValueError, 'artifact changed'):
                    PreparedRegion.load_from_manifest(renamed/'perception_regions.json', name)

    def test_single_region_keeps_its_independent_layout_and_explicit_diagnostics(self):
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary)/'single'
            result = prepare_region(Inputs.defaults('mandibular'), RegionConfig(region='inner_front'), output=output)
            self.assertEqual(result.output_dir, output)
            self.assertTrue((output/'region_mesh.npz').is_file())
            self.assertFalse((output/'perception_regions.json').exists())
            self.assertFalse((output/'teeth').exists())
            loaded = PreparedRegion.load(output)
            self.assertEqual(loaded.region, 'inner_front')
            np.testing.assert_array_equal(loaded.geometry.mesh_vertices_m, result.geometry.mesh_vertices_m)
            diagnostics = Path(temporary)/'inspection'
            result.save(diagnostics, diagnostics=True)
            self.assertTrue(list((diagnostics/'teeth').glob('tooth_*_scan_mm.ply')))
            self.assertEqual(PreparedRegion.load(diagnostics).region, result.region)

    def test_cli_exports_diagnostics_once_under_shared(self):
        from perception.regions.__main__ import main
        with tempfile.TemporaryDirectory() as temporary, redirect_stdout(io.StringIO()):
            output = Path(temporary)/'regions'
            self.assertEqual(main(['--region', 'outer_front', '--region', 'inner_front',
                                   '--out', str(output), '--diagnostics']), 0)
            self.assertEqual(list(output.rglob('teeth')), [output/'shared/teeth'])
            loaded = PreparedRegion.load_from_manifest(output/'perception_regions.json', 'outer_front')
            teeth = set(loaded.geometry.face_tooth_ids)-{0}
            self.assertEqual(len(list((output/'shared/teeth').glob('tooth_*_scan_mm.ply'))), len(teeth))
            self.assertEqual(len(list((output/'shared/teeth').glob('tooth_*_source_faces.npy'))), len(teeth))

    def test_source_change_during_saving_prevents_batch_publication(self):
        from perception.regions import preprocessing, result
        from perception.regions.geometry import Geometry
        inputs = Inputs.defaults('mandibular')
        dataset = result.validate_region_inputs(inputs)
        shared = preprocessing.preprocess_regions(inputs, dataset)
        original = Geometry.save
        with tempfile.TemporaryDirectory() as temporary:
            source = Path(temporary)/'isolated-source.txt'
            source.write_text('original', encoding='utf-8')
            shared = replace(shared, sources={**shared.sources, 'test_source': fingerprint(source)})
            def changed(geometry, *args, **kwargs):
                original(geometry, *args, **kwargs)
                source.write_text('changed', encoding='utf-8')
            output = Path(temporary)/'regions'
            with patch.object(preprocessing, 'preprocess_regions', return_value=shared), \
                    patch.object(Geometry, 'save', changed), \
                    self.assertRaisesRegex(ValueError, 'source changed'):
                prepare_regions(inputs, regional_dataset=dataset, regions=('outer_front',), output=output)
            self.assertFalse((output/'perception_regions.json').exists())


class SharedCurveTests(unittest.TestCase):
    def test_repeated_curve_objects_preserve_positions_and_derivatives(self):
        from tests.test_sweep import prepared_region
        reference = prepared_region().reference
        self.assertEqual(len({id(curve) for curve in reference.curves}), 1)
        for station in np.linspace(0, reference.end, 31):
            part = reference.parts[reference.part_index(station)]
            curve = BSpline(part['knots'], part['coefficients_m'], 3, extrapolate=False)
            span = part['end']-part['start']
            ratio = (part['u1']-part['u0'])/span
            parameter = part['u0']+(station-part['start'])*ratio
            for derivative in (0, 1, 2):
                np.testing.assert_allclose(reference.evaluate(station, derivative),
                                           curve(parameter, nu=derivative)*ratio**derivative, atol=1e-12, rtol=1e-12)

    def test_different_curve_coefficients_are_not_merged(self):
        from tests.test_sweep import prepared_region
        record = deepcopy(prepared_region().reference.record)
        record['parts'][1]['coefficients_m'] = np.array(record['parts'][1]['coefficients_m'], copy=True)
        record['parts'][1]['coefficients_m'][1, 1] += .001
        reference = SweepPath(record)
        self.assertIsNot(reference.curves[0], reference.curves[1])
        self.assertIs(reference.curves[0], reference.curves[2])


if __name__ == '__main__':
    unittest.main()
