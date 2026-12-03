"""TCP fitting with actual meshes and write failures isolated outside the repository."""
import json
from pathlib import Path
import shutil
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import numpy as np

from assets.tools.fit_tool_tcp import (
    ATTRIBUTES, MANIFEST_REL, PROJECT_ROOT, ROBOT_REL, apply_transaction,
    compile_robot, fit_parameters, inspect_tool, parameters_from_xml, patch_xml, run_fit,
)


class FitMathTests(unittest.TestCase):
    def setUp(self):
        self.current = {'scale': np.full(3, .001),
                        'geom_pos': np.array([-.000154937802447327, .000153591910481055, .119499885559082]),
                        'tcp_pos': np.array([-.007075464783801087, .000180137399687965, .236599998474121])}

    def test_measured_fit_preserves_plane_and_hits_target(self):
        fitted, ratio, shift = fit_parameters(self.current, [-6.58, -2.09, 229.47])
        np.testing.assert_allclose(self.current['tcp_pos']*ratio+shift, [-.00658, -.00209, .22947], atol=1e-14)
        np.testing.assert_allclose(fitted['scale'], np.full(3, .0009698647568888262), atol=1e-16)
        self.assertEqual(shift[2], 0)
        self.assertAlmostEqual(np.linalg.norm(shift)*1000, 2.2822287590586194)

    def test_invalid_targets_and_nonuniform_source_are_rejected(self):
        for target in ([1, 2], [1, 2, 0], [1, 2, -1], [np.nan, 0, 200], [0, np.inf, 200]):
            with self.subTest(target=target), self.assertRaises(ValueError):
                fit_parameters(self.current, target)
        self.current['scale'][0] *= 2
        with self.assertRaises(ValueError):
            fit_parameters(self.current, [0, 0, 200])

    def test_composition_has_no_cumulative_scaling(self):
        a, _, _ = fit_parameters(self.current, [-6.58, -2.09, 229.47])
        same, ratio, shift = fit_parameters(a, [-6.58, -2.09, 229.47])
        self.assertEqual(ratio, 1)
        np.testing.assert_array_equal(shift, np.zeros(3))
        for k in a:
            np.testing.assert_array_equal(a[k], same[k])
        b, _, _ = fit_parameters(a, [3, -4, 210])
        restored, _, _ = fit_parameters(b, [-6.58, -2.09, 229.47])
        for k in a:
            np.testing.assert_allclose(a[k], restored[k], atol=1e-15)


class FitTransactionTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='test-tcp-fit-transaction-')
        self.addCleanup(self.temp.cleanup)
        self.paths = [Path(self.temp.name)/n for n in ('robot.xml', 'manifest.json')]
        self.original = (b'old model', b'old manifest')
        for path, raw in zip(self.paths, self.original):
            path.write_bytes(raw)

    def test_validation_failure_restores_both_files(self):
        def fail():
            raise ValueError('injected reload failure')
        with self.assertRaisesRegex(ValueError, 'injected'):
            apply_transaction(*self.paths, self.original, (b'new model', b'new manifest'), fail)
        self.assertEqual(tuple(p.read_bytes() for p in self.paths), self.original)

    def test_second_write_failure_restores_first(self):
        from assets.tools.fit_tool_tcp import atomic_write
        def fail_manifest(path, raw):
            if path == self.paths[1]:
                raise OSError('injected write failure')
            atomic_write(path, raw)
        with patch('assets.tools.fit_tool_tcp.atomic_write', side_effect=fail_manifest):
            with self.assertRaisesRegex(OSError, 'injected'):
                apply_transaction(*self.paths, self.original, (b'new model', b'new manifest'), lambda: None)
        self.assertEqual(tuple(p.read_bytes() for p in self.paths), self.original)

    def test_concurrent_edit_is_preserved(self):
        self.paths[0].write_bytes(b'other developer edit')
        with self.assertRaisesRegex(ValueError, 'concurrently'):
            apply_transaction(*self.paths, self.original, (b'new model', b'new manifest'), lambda: None)
        self.assertEqual(self.paths[0].read_bytes(), b'other developer edit')
        self.assertEqual(self.paths[1].read_bytes(), self.original[1])


class FitActualModelTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='test-tcp-fit-model-')
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        # Every write targets this isolated copy; source meshes are never transformed.
        shutil.copytree((PROJECT_ROOT/ROBOT_REL).parent, (self.root/ROBOT_REL).parent)
        shutil.copy2(PROJECT_ROOT/MANIFEST_REL, self.root/MANIFEST_REL)
        self.original = {rel: (self.root/rel).read_bytes() for rel in (ROBOT_REL, MANIFEST_REL)}
        preview = patch('assets.tools.fit_tool_tcp.save_preview')
        preview.start()
        self.addCleanup(preview.stop)

    def test_preview_and_same_target_apply_leave_inputs_byte_identical(self):
        target = parameters_from_xml(self.original[ROBOT_REL])['tcp_pos']*1000
        a = run_fit(self.root, target, self.root/'preview')
        b = run_fit(self.root, target, self.root/'noop', apply=True)
        self.assertEqual(a['status'], 'preview')
        self.assertEqual(b['status'], 'unchanged')
        for rel, raw in self.original.items():
            self.assertEqual((self.root/rel).read_bytes(), raw)
        self.assertFalse(b['applied'])

    def test_changed_target_round_trip_actual_mesh_and_manifest(self):
        target_a = parameters_from_xml(self.original[ROBOT_REL])['tcp_pos']*1000
        vertices_a, _, _ = inspect_tool(compile_robot(self.root/ROBOT_REL))
        stl = self.root/ROBOT_REL.parent/'assets/end_scaler.stl'
        stl_bytes = stl.read_bytes()
        result = run_fit(self.root, [3, -4, 210], self.root/'fit_b', apply=True)
        self.assertEqual(result['status'], 'applied')
        _, _, checked = inspect_tool(compile_robot(self.root/ROBOT_REL))
        np.testing.assert_allclose(checked['tcp_flange_mm'], [3, -4, 210], atol=1e-8)
        self.assertLess(checked['tip_vertex_error_m'], 1e-6)
        self.assertGreater(checked['working_faces'], 0)
        self.assertEqual(stl.read_bytes(), stl_bytes)
        old_manifest = json.loads(self.original[MANIFEST_REL])
        new_manifest = json.loads((self.root/MANIFEST_REL).read_bytes())
        for old, new in zip(old_manifest['files'], new_manifest['files']):
            if old['path'] != ROBOT_REL.relative_to('assets').as_posix():
                self.assertEqual(old, new)
        old_tree, new_tree = ET.fromstring(self.original[ROBOT_REL]), ET.parse(self.root/ROBOT_REL).getroot()
        for tag, name, attr in ATTRIBUTES.values():
            old_tree.find(f'.//{tag}[@name="{name}"]').attrib.pop(attr)
            new_tree.find(f'.//{tag}[@name="{name}"]').attrib.pop(attr)
        self.assertEqual(ET.tostring(old_tree), ET.tostring(new_tree))
        run_fit(self.root, target_a, self.root/'back_to_a', apply=True)
        vertices_restored, _, _ = inspect_tool(compile_robot(self.root/ROBOT_REL))
        np.testing.assert_allclose(vertices_restored, vertices_a, atol=1e-7)

    def test_misaligned_existing_tcp_is_rejected_without_writes(self):
        robot = self.root/ROBOT_REL
        parameters = parameters_from_xml(self.original[ROBOT_REL])
        parameters['tcp_pos'] = np.array([0., 0., .15])
        raw = patch_xml(self.original[ROBOT_REL], parameters)
        self.assertNotEqual(raw, self.original[ROBOT_REL])
        robot.write_bytes(raw)
        with self.assertRaisesRegex(ValueError, 'distal'):
            run_fit(self.root, [0, 0, 230], self.root/'rejected', apply=True)
        self.assertEqual(robot.read_bytes(), raw)
        self.assertEqual((self.root/MANIFEST_REL).read_bytes(), self.original[MANIFEST_REL])
        self.assertEqual(json.loads((self.root/'rejected/report.json').read_text())['status'], 'failed')


if __name__ == '__main__':
    unittest.main()
