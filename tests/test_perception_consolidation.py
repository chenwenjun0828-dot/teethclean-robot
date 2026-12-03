"""Regression checks for shared perception geometry and portable exports."""
from copy import deepcopy
from dataclasses import asdict, replace
import json
import os
from pathlib import Path
import shutil
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from perception.infrastructure.camera_geometry import validate_transform as camera_transform
from perception.regions import PreparedRegion, prepare_region, prepare_regions
from perception.regions.config import RegionConfig, REGION_ORDER
from perception.regions.io import Inputs, dump, fingerprint, relative_path, validate_transform
from perception.regions import preprocessing
from tests.test_sweep import prepared_region


class SharedDefinitionTests(unittest.TestCase):
    def test_region_names_share_one_ordered_object(self):
        from perception.regions.names import REGION_ORDER as authoritative
        from perception.regions.sources import REGION_ORDER as source_order
        from perception.sessions import REGIONS as session_order
        self.assertEqual(authoritative, ('outer_left', 'outer_front', 'outer_right',
                                         'inner_right', 'inner_front', 'inner_left'))
        for value in (REGION_ORDER, source_order, session_order):
            self.assertIs(value, authoritative)

    def test_existing_tolerance_boundaries_are_preserved(self):
        np.testing.assert_array_equal(camera_transform(transform=np.eye(4)), np.eye(4))
        np.testing.assert_array_equal(validate_transform(value=np.eye(4)), np.eye(4))
        for kind in ('shear', 'uniform_scale'):
            value = np.eye(4)
            if kind == 'shear':
                value[0, 1] = 5e-7
            else:
                value[:3, :3] *= 1 + 3.5e-6
            with self.subTest(kind=kind):
                np.testing.assert_array_equal(camera_transform(value), value)
                with self.assertRaises(ValueError):
                    validate_transform(value)
        for transform in (camera_transform, validate_transform):
            for bad in (np.eye(3), np.diag([-1., 1., 1., 1.]), np.diag([2., 1., 1., 1.]),
                        np.full((4, 4), np.nan)):
                with self.subTest(transform=transform, bad=bad), self.assertRaises(ValueError):
                    transform(bad)
            bottom = np.eye(4)
            bottom[3, 0] = 2e-8
            with self.assertRaises(ValueError):
                transform(bottom)
            bottom[3, 0] = 5e-9
            np.testing.assert_array_equal(transform(bottom), bottom)
        with self.assertRaises(ValueError):
            validate_transform(bottom, bottom_atol=1e-9, rtol=0)


class PortableRegionTests(unittest.TestCase):
    def test_move_inputs_and_exports_then_load_from_another_working_directory(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)/'original'
            source = root/'inputs'
            source.mkdir(parents=True)
            for name in ('scan.ply', 'topology.obj'):
                (source/name).write_text('test source', encoding='utf-8')
            (source/'prediction').mkdir()
            prepared = prepared_region()
            prepared.inputs = Inputs('mandibular', source/'scan.ply', source/'topology.obj', source/'prediction')
            prepared.geometry.report['inputs'] = {'scan': fingerprint(source/'scan.ply')}
            prepared.geometry.report['source_metadata'] = {'dataset_dir': str(source)}
            report = deepcopy(prepared.geometry.report)
            # dump supports the same arrays as the production report serializer.
            dump(root/'before.json', report)
            manifest = prepared.save(root/'outputs'/'outer_front')
            dump(root/'after.json', prepared.geometry.report)
            self.assertEqual((root/'before.json').read_bytes(), (root/'after.json').read_bytes())
            record = json.loads(manifest.read_text(encoding='utf-8'))
            geometry = json.loads((manifest.parent/'geometry.json').read_text(encoding='utf-8'))
            self.assertEqual(record['path_base'], 'manifest')
            self.assertEqual(geometry['path_base'], 'manifest')
            paths = [record['inputs'][k] for k in ('scan', 'topology', 'prediction')]
            paths += [geometry['inputs']['scan']['path'], geometry['source_metadata']['dataset_dir']]
            self.assertTrue(all(not Path(p).is_absolute() and '\\' not in p for p in paths))
            relocated = Path(temporary)/'relocated'
            shutil.move(str(root), relocated)
            cwd = Path.cwd()
            try:
                os.chdir(temporary)
                restored = PreparedRegion.load(relocated/'outputs'/'outer_front')
            finally:
                os.chdir(cwd)
            self.assertEqual(restored.inputs.scan, relocated/'inputs'/'scan.ply')
            np.testing.assert_array_equal(restored.geometry.strokes[0].points,
                                          prepared.geometry.strokes[0].points)
            (relocated/'inputs'/'scan.ply').write_text('changed', encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'source changed'):
                PreparedRegion.load(relocated/'outputs'/'outer_front')

    def test_historical_absolute_path_outputs_remain_readable(self):
        with tempfile.TemporaryDirectory() as temporary:
            folder = Path(temporary)
            prepared = prepared_region()
            manifest = prepared.save(folder)
            record = json.loads(manifest.read_text(encoding='utf-8'))
            record.pop('path_base')
            record['inputs'] = {'jaw': prepared.inputs.jaw, **{
                key: str(getattr(prepared.inputs, key).resolve()) for key in ('scan', 'topology', 'prediction')}}
            dump(folder/'geometry.json', prepared.geometry.report)
            record['files']['geometry.json'] = fingerprint(folder/'geometry.json')['sha256']
            dump(manifest, record)
            self.assertEqual(PreparedRegion.load(manifest).region, 'outer_front')

    def test_cross_volume_serialization_fails_explicitly(self):
        with patch('perception.regions.io.os.path.relpath', side_effect=ValueError('different volumes')):
            with self.assertRaisesRegex(ValueError, 'same volume'):
                relative_path('input', 'output')

    def test_planning_loader_resolves_geometry_sources_and_rejects_changes(self):
        # Minimal certificates isolate source verification; no trajectory is executed.
        from planning.config import Config, SweepOptions
        from planning.pose_search.constraints import axis_convention, TCP_FRAME_ID
        from planning.motion_planning.execution import load_verified
        cfg = Config(planning_mode='continuous')
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            folder = root/'plan'
            folder.mkdir()
            source = root/'source.txt'
            source.write_text('original', encoding='utf-8')
            geometry = {'config': asdict(cfg), 'path_base': 'manifest',
                        'inputs': {'scan': {**fingerprint(source), 'path': '../source.txt'}}}
            dump(folder/'geometry.json', geometry)
            dump(folder/'tooth_planes.json', {})
            dump(folder/'trajectory.npz', {})
            common = {'config': asdict(cfg), 'path_kind': 'continuous_outer_front_sweep',
                      'sweep_options': asdict(SweepOptions()), 'planning_mode': 'continuous'}
            request = {**common, **{key: fingerprint(folder/'geometry.json')
                                   for key in ('scene', 'robot_model', 'oral_settings')}}
            report = {**common, 'planner': 'planning', 'execution_ready': True,
                      'axis_convention': axis_convention(cfg), 'tcp_frame_id': TCP_FRAME_ID,
                      'trace_audit': {'passed': True}, 'robot_mount_position_m': [0, 0, 0],
                      'planes_file': fingerprint(folder/'tooth_planes.json'),
                      'geometry_file': fingerprint(folder/'geometry.json'),
                      'trajectory_file': fingerprint(folder/'trajectory.npz')}
            dump(folder/'request.json', request)
            dump(folder/'planning_report.json', report)
            with patch('pipeline.simulation.create_simulation', side_effect=RuntimeError('source verified')) as scene:
                with self.assertRaisesRegex(RuntimeError, 'source verified'):
                    load_verified(folder)
                self.assertEqual(scene.call_count, 1)
                source.write_text('changed', encoding='utf-8')
                with self.assertRaisesRegex(ValueError, 'Geometry source changed'):
                    load_verified(folder)
                self.assertEqual(scene.call_count, 1)


class SharedPreprocessingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with patch.object(preprocessing, 'load_prediction', wraps=preprocessing.load_prediction) as prediction, \
                patch.object(preprocessing, 'clean_instances', wraps=preprocessing.clean_instances) as clean, \
                patch.object(preprocessing, 'cKDTree', wraps=preprocessing.cKDTree) as tree, \
                patch.object(preprocessing.o3d.io, 'read_triangle_mesh',
                             wraps=preprocessing.o3d.io.read_triangle_mesh) as mesh, \
                patch.object(preprocessing.o3d.t.geometry, 'RaycastingScene',
                             wraps=preprocessing.o3d.t.geometry.RaycastingScene) as scene:
            cls.regions = prepare_regions(Inputs.defaults('mandibular'))
            cls.counts = (prediction.call_count, clean.call_count, tree.call_count, scene.call_count)
            cls.mesh_reads = [Path(call.args[0]).name for call in mesh.call_args_list]

    def test_six_regions_share_one_heavy_preprocessing(self):
        self.assertEqual(tuple(self.regions), REGION_ORDER)
        self.assertEqual(self.counts, (1, 1, 1, 1))
        self.assertEqual(self.mesh_reads.count('mandibular_scan.ply'), 1)
        self.assertEqual(self.mesh_reads.count('segmentation.ply'), 1)
        first = self.regions[REGION_ORDER[0]].geometry
        for result in self.regions.values():
            self.assertIs(first.mesh_vertices_m, result.geometry.mesh_vertices_m)
            self.assertFalse(result.geometry.mesh_vertices_m.flags.writeable)

    def test_single_region_and_reordered_next_batch_match(self):
        single = prepare_region(Inputs.defaults('mandibular'), RegionConfig(region='outer_front'))
        for actual in (single, prepare_regions(Inputs.defaults('mandibular'),
                                               regions=('inner_front', 'outer_front'))['outer_front']):
            expected = self.regions['outer_front']
            for key in expected.lookup:
                np.testing.assert_array_equal(actual.lookup[key], expected.lookup[key])
            for station in np.linspace(0, expected.reference.end, 31):
                np.testing.assert_array_equal(actual.reference.evaluate(station), expected.reference.evaluate(station))
                np.testing.assert_array_equal(actual.reference.normal(station), expected.reference.normal(station))

    def test_region_reports_are_independent(self):
        a = self.regions['outer_left'].geometry.report
        b = self.regions['outer_front'].geometry.report
        for key in ('inputs', 'source_metadata', 'instances'):
            self.assertIsNot(a[key], b[key])
        original = a['inputs']['scan']['sha256']
        try:
            a['inputs']['scan']['sha256'] = 'test-only'
            self.assertEqual(b['inputs']['scan']['sha256'], original)
        finally:
            a['inputs']['scan']['sha256'] = original

    def test_multi_region_manifest_uses_its_own_directory(self):
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary)/'regions'
            prepare_regions(Inputs.defaults('mandibular'), regions=('outer_front', 'inner_front'), output=output)
            manifest = output/'perception_regions.json'
            record = json.loads(manifest.read_text(encoding='utf-8'))
            self.assertEqual(record['path_base'], 'manifest')
            self.assertEqual(record['regions'], {'outer_front': 'outer_front/perception_region.json',
                                                  'inner_front': 'inner_front/perception_region.json'})
            cwd = Path.cwd()
            try:
                os.chdir(temporary)
                for name in record['regions']:
                    self.assertEqual(PreparedRegion.load_from_manifest(manifest, name).region, name)
            finally:
                os.chdir(cwd)

    def test_input_change_before_manifest_publication_is_rejected(self):
        from perception.regions import result
        inputs = Inputs.defaults('mandibular')
        dataset = result.validate_region_inputs(inputs)
        shared = preprocessing.preprocess_regions(inputs, dataset)
        original = result._prepare_region
        with tempfile.TemporaryDirectory() as temporary:
            source = Path(temporary)/'source.txt'
            source.write_text('original', encoding='utf-8')
            shared = replace(shared, sources={**shared.sources, 'test_source': fingerprint(source)})
            def changed(*args, **kwargs):
                prepared = original(*args, **kwargs)
                source.write_text('changed', encoding='utf-8')
                return prepared
            output = Path(temporary)/'regions'
            with patch.object(result, '_prepare_region', changed), \
                    patch.object(preprocessing, 'preprocess_regions', return_value=shared), \
                    self.assertRaisesRegex(ValueError, 'source changed'):
                prepare_regions(inputs, regional_dataset=dataset, regions=('outer_front',), output=output)
            self.assertFalse((output/'perception_regions.json').exists())


if __name__ == '__main__':
    unittest.main()
