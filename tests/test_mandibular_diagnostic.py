from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from control.hardware.trajectory_contract import UR_JOINTS, read_json
from pipeline.real_robot.mandibular import settings
from pipeline.real_robot.mandibular_json import export_batch
from planning.cycle_config import SIDES
from planning.infrastructure.collision import MandibularDiagnosticChecker
from planning.infrastructure.robot import Robot
from planning.infrastructure.trajectory import Trajectory
from planning.motion_planning.diagnostic_replay import check_chain
from planning.motion_planning.mandibular_diagnostic import connect
from planning.pipeline import run
from planning.pose_search.outer_profile import profile, profile_1217
from planning.session import build_session_simulation, rebuild_session_simulation


class MandibularDiagnostic(unittest.TestCase):
    @patch('pipeline.real_robot.mandibular_json.load_diagnostic')
    def test_offline_points_keep_independent_and_side_clocks(self, load):
        names = ['ur_'+n for n in UR_JOINTS]
        plan = Trajectory([0., .01, .02], [np.zeros(6), np.arange(6), np.zeros(6)],
                          ['transfer', 'retreat'], [0, 0], names)
        load.side_effect = lambda root, name: (None, None, None, [plan]*(3 if name in SIDES else 1), [])
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            out = root/'offline_unverified'
            export_batch(root, out)
            self.assertEqual(len(list(out.rglob('trajectory.json'))), 8)
            for side, regions in SIDES.items():
                for folder in [out/side, *(out/'regions'/r for r in regions)]:
                    payload = read_json(folder/'trajectory.json')
                    self.assertEqual(set(payload), {'joint_names', 'points'})
                    self.assertEqual(payload['joint_names'], UR_JOINTS)
                    points = payload['points']
                    self.assertEqual([p['time_from_start'] for p in points],
                                     [i/100 for i in range(7 if folder.name == side else 3)])
                    self.assertEqual(points[1]['positions'], list(range(6)))
            with self.assertRaises(FileExistsError):
                export_batch(root, out)
            load.side_effect = [(None, None, None, [plan]*3, []), ValueError('missing plan')]
            with self.assertRaisesRegex(ValueError, 'missing plan'):
                export_batch(root, root/'incomplete')
            self.assertFalse((root/'incomplete').exists())

    def test_lower_only_fitted_scene(self):
        cfg, sides = settings(Path('config/mandibular_1217.json'))
        self.assertEqual(set(sides), {'inner', 'outer'})
        data, m, d, _, jaws, session = build_session_simulation(
            Path(cfg['session']), tcp_flange_mm=cfg['tcp_flange_mm'])
        np.testing.assert_allclose(m.site('ur_scaler_tcp').pos*1000, [-7.53,-.94,229.35])
        self.assertLess(session['tcp_fit']['tip_vertex_error_m'], 1e-6)
        self.assertFalse(session['robot_execution_allowed'])
        self.assertFalse(session['opposing_jaw_measured'])
        with self.assertRaisesRegex(ValueError, 'both measured jaws'):
            run(data.prepared, None, session_info=session)
        checker = MandibularDiagnosticChecker(Robot(m,d), jaws)
        self.assertEqual(list(checker.dental_transforms), ['mandibular'])
        self.assertEqual(m.geom('dental_maxillary_visual').rgba[3], 0.)
        with self.assertRaises(ValueError):
            MandibularDiagnosticChecker(checker.robot, dict(jaws, maxillary=np.eye(4)))
        with self.assertRaisesRegex(ValueError, 'TCP fit'):
            rebuild_session_simulation(dict(session, tcp_flange_mm=[-6.58,-2.09,229.47]))

    def test_local_angle_change_is_bounded_and_region_specific(self):
        for s in np.linspace(0,.0474,200):
            delta, gap = profile_1217('inner_left', s)
            self.assertLessEqual(abs(delta).max(),20.)
            self.assertEqual(gap, profile('inner_left',s)[1])
            np.testing.assert_array_equal(profile_1217('outer_left',s)[0],profile('outer_left',s)[0])

    def test_detour_and_failure(self):
        robot = SimpleNamespace(lower=-np.ones(6), upper=np.ones(6))
        cfg = SimpleNamespace(clearance_mm=0., sweep_step_rad=.002)
        checker = SimpleNamespace(robot=robot, edge=lambda a,b,*_: SimpleNamespace(valid=a[1]!=0 or b[1]!=0))
        nodes = [np.zeros(6), np.array([.2,0,0,0,0,0])]
        self.assertEqual(len(connect(checker,nodes,cfg)),3)
        checker.edge = lambda *args: SimpleNamespace(valid=False)
        with self.assertRaises(RuntimeError):
            connect(checker,nodes,cfg)
        with self.assertRaises(ValueError):
            check_chain([],robot)
