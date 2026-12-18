import unittest
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np

from perception.sessions import DEFAULT_SESSION
from planning.config import Config
from planning.infrastructure.collision import CollisionChecker
from planning.infrastructure.robot import Robot
from planning.infrastructure.target_surface import TargetCollisionChecker, TargetScreen, TargetSurface
from planning.pose_search.constraints import target_at
from planning.pose_search.target_screen import candidates, screen, tip_frame
from planning.session import build_session_simulation
from planning.visualization.planning_jobs import PlanningJobs


class TargetCacheTests(unittest.TestCase):
    def test_phase_parameter_and_clearance_do_not_alias(self):
        from types import SimpleNamespace
        from planning.infrastructure.collision import Check
        calls = []
        def check(q, phase, s):
            calls.append((phase, s))
            return Check(phase == 'trace' and s == 0., .001, 'test', 0., True)
        checker = TargetCollisionChecker(SimpleNamespace(checker=SimpleNamespace(cache={}), check=check))
        q = np.zeros(6)
        for _ in range(2):
            self.assertTrue(checker.check(q, phase='trace', s=0.).valid)
        self.assertFalse(checker.check(q, .001, phase='trace', s=0.).valid)
        self.assertFalse(checker.check(q, phase='trace', s=.01).valid)
        self.assertFalse(checker.check(q).valid)
        self.assertEqual(checker.finish_search(), dict(hits=1, misses=4))
        self.assertTrue(checker.check(q, phase='trace', s=0.).valid)
        self.assertEqual(len(calls), 5)


class MandibularScreenTests(unittest.TestCase):
    def test_batch_uses_world_frame_and_never_exports_probe_paths(self):
        from planning.tools import mandibular_six_region as batch
        def verify(prepared, output, cfg, **kwargs):
            expected = kwargs['session_info']['jaw_transforms_world_m']['mandibular']
            np.testing.assert_allclose(prepared.world_from_scan, expected, atol=1e-10, rtol=0)
            self.assertTrue(cfg.probes_only)
            return None, None, dict(region=cfg.region, status='probes_only', execution_ready=False), None
        with TemporaryDirectory() as folder, patch.object(batch, 'run', side_effect=verify) as run:
            self.assertEqual(batch.main(['--out', folder, '--probes-only']), 0)
            self.assertEqual(run.call_count, 6)
            summary = json.loads((Path(folder)/'summary.json').read_text())
            self.assertFalse(summary['planned_regions'])
            self.assertFalse(summary['skipped_regions'])
            self.assertFalse((Path(folder)/'six_region_path.npz').exists())

    def test_offset_limits(self):
        for values in ((1.,), (0., 3.1), (0., 1., 1.)):
            with self.assertRaises(ValueError):
                Config(contact_offset_candidates_mm=values)

    @classmethod
    def setUpClass(cls):
        session, model, data, _, transforms, _ = build_session_simulation(DEFAULT_SESSION, region='outer_left')
        cls.world = transforms['mandibular']
        cls.target = TargetSurface(session.prepared)
        cls.checker = CollisionChecker(Robot(model, data), transforms,
                                       contact_policy=Config(standoff_mm=0.).tool_contact_policy())
        cls.probe = TargetScreen(cls.checker, cls.target)
        cls.tip = tip_frame(cls.checker)

    def test_no_permission_outside_trace_or_at_tooth_change(self):
        path = self.target.path
        for phase in ('transfer', 'retreat', None):
            self.assertEqual(self.target.tooth_at(phase, 0.), 0)
        for s in (None, np.nan, -1., path.end+1., path.ends[0]):
            self.assertEqual(self.target.tooth_at('trace', s), 0)
        self.assertEqual(self.target.tooth_at('trace', 0.), 15)

    def test_whole_tip_still_rejects_neighbor_and_transfer(self):
        from planning.infrastructure.scaler_tip import ScalerScreen, permitted_tooth, tip_faces
        from planning.infrastructure.collision import mesh_from_geom
        from planning.pose_search.constraints import pose_at
        screen = ScalerScreen(self.checker, self.target)
        path = self.target.path
        for phase, s in [('transfer', .027), ('retreat', .027), ('trace', 0.),
                         ('trace', path.end), ('trace', path.ends[0])]:
            self.assertEqual(permitted_tooth(self.target, phase, s), 0)
        self.assertEqual(permitted_tooth(self.target, 'trace', .027), 13)
        cfg = Config(region='outer_left', planning_mode='local_surface', standoff_mm=1.,
                     tilt_deg=-46.87, tilt_azimuth_deg=46.88)
        tcp = pose_at(path.evaluate(.027), None, path.normal(.027), -98.13, self.world, cfg)
        self.assertEqual(screen.veto(tcp, 'trace', .027), 'tip / mandibular')
        model = self.checker.model
        vertices, faces = mesh_from_geom(model, model.geom('ur_end_scaler_geom').id)
        mask = tip_faces(vertices, faces, screen.tcp_from_geom)
        self.assertEqual(mask.sum(), 4742)
        with self.assertRaises(ValueError):
            tip_faces(vertices, faces[:-1], screen.tcp_from_geom)

    def test_stl_axis_and_angle_round_trip(self):
        np.testing.assert_allclose(self.tip.T @ self.tip, np.eye(3), atol=1e-12)
        self.assertAlmostEqual(np.linalg.det(self.tip), 1.)
        path = self.target.path
        s = path.end/2
        for item in candidates(path, self.world, self.tip):
            alpha, beta, gamma = item['pose_angles_deg']
            cfg = Config(planning_mode='continuous', tilt_deg=alpha, tilt_azimuth_deg=beta, standoff_mm=0.)
            pose = target_at(path, s, gamma, self.world, cfg)
            axis = pose[:3, :3] @ self.tip[:, 0]
            normal = self.world[:3, :3] @ path.normal(s)
            self.assertAlmostEqual(np.degrees(np.arcsin(abs(axis @ normal))), item['engineering_angle_deg'])

    def test_other_surface_rejected_even_after_cached_working_ball_pass(self):
        request = list(candidates(self.target.path, self.world, self.tip))[5]
        alpha, beta, gamma = request['pose_angles_deg']
        cfg = Config(region='outer_left', planning_mode='continuous', tilt_deg=alpha,
                     tilt_azimuth_deg=beta, standoff_mm=0.)
        pose = target_at(self.target.path, 0., gamma, self.world, cfg)
        q = next(q for q in self.checker.robot.solutions(pose) if self.checker.check(q).valid)
        for phase in ('trace', 'transfer', 'retreat'):
            self.assertFalse(self.probe.check(q, phase, 0.).valid)
        result = screen(self.probe, self.world, self.tip, cfg, gamma)
        self.assertEqual(result['layer'], 0)
        self.assertTrue(any('forbidden mandibular' in pair for pair in result['reasons']))

    def test_screen_cannot_select_partial_checks(self):
        jobs = PlanningJobs(lambda region: dict(perception_session=str(DEFAULT_SESSION), jaw='mandibular'))
        self.addCleanup(jobs.close)
        request = dict(region='outer_left', planning_mode='continuous', pose_angles_deg=[0., 0., 0.],
                       standoff_mm=0., speed_mm_s=1., transfer_speed_mm_s=150., pose_spacing_mm=.05,
                       local_angle_search=False, check_mode='full', target_screen=True)
        self.assertFalse(jobs.configuration(request)['execute'])
        for change in (dict(check_mode='geometry_only'), dict(check_mode='self_collision'),
                       dict(planning_mode='simple'), dict(target_screen=False), dict(target_screen=1)):
            with self.assertRaises(ValueError):
                jobs.configuration({**request, **change})
