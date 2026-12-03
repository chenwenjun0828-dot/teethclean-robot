"""Installed assembly, flange alignment and sensor compatibility regressions."""
import hashlib
import json
from pathlib import Path
import unittest

import mujoco
import numpy as np
from scipy.spatial import cKDTree

from control.force.compliance import SensorContactForce
from perception.sessions import DEFAULT_SESSION, load_session_robot_observation
from pipeline.simulation import create_simulation
from planning.infrastructure.collision import mesh_from_geom
from planning.infrastructure.robot import Robot

ROOT = Path(__file__).resolve().parents[1]
ASSEMBLY_SHA256 = '69ba7b70332c8119e575f08a41a6e1653957de005b36eebc46e9770797ace7a9'


class ToolMountTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model, cls.data = create_simulation()
        cls.robot = Robot(cls.model, cls.data)
        cls.geom = cls.model.geom('ur_end_scaler_geom').id
        # The configured calibration is an input; source CAD independently
        # verifies the resulting mesh fit. CLI tests verify requested XYZ values.
        cls.target_tcp_m = cls.model.site_pos[cls.model.site('ur_scaler_tcp').id].copy()
        dtype = np.dtype([('normal', '<f4', (3,)), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')])
        raw = (ROOT/'assets/source_cad/robot/end_scaler.stl').read_bytes()
        cls.cad_faces = np.frombuffer(raw, dtype=dtype, offset=84)['vertices'].astype(float)
        cls.cad = np.unique(cls.cad_faces.reshape(-1, 3), axis=0)
        # A 75 mm sensor rim lies 32.5 mm below the CAD top plane.
        section = cls.cad[np.abs(cls.cad[:, 2]-(cls.cad[:, 2].max()-32.5)) < .001]
        estimate = (section[:, :2].min(0)+section[:, :2].max(0))/2
        rim = section[np.abs(np.linalg.norm(section[:, :2]-estimate, axis=1)-37.5) < .01, :2]
        a = np.column_stack((2*rim, np.ones(len(rim))))
        circle = np.linalg.lstsq(a, np.sum(rim**2, axis=1), rcond=None)[0]
        cls.cad_mount = np.r_[circle[:2], cls.cad[:, 2].max()]
        cls.cad_tip = cls.cad[np.argmin(cls.cad[:, 2])]
        unscaled_tip = (cls.cad_tip-cls.cad_mount)*[1., -1., -1.]*.001
        cls.fit_scale = cls.target_tcp_m[2]/unscaled_tip[2]
        cls.fit_shift = cls.target_tcp_m-cls.fit_scale*unscaled_tip
        cls.fit_shift[2] = 0.

    def fitted_cad(self, points):
        """Reference from source geometry and the measured point, independent of MJCF."""
        return (points-self.cad_mount)*[1., -1., -1.]*(.001*self.fit_scale)+self.fit_shift

    def flange_mesh(self, data):
        vertices, faces = mesh_from_geom(self.model, self.geom)
        world = vertices @ data.geom_xmat[self.geom].reshape(3, 3).T+data.geom_xpos[self.geom]
        flange = self.model.site('ur_attachment_site').id
        return (world-data.site_xpos[flange]) @ data.site_xmat[flange].reshape(3, 3), faces

    def test_single_complete_assembly_is_directly_attached_to_wrist(self):
        model = self.model
        body = model.body('ur_end_scaler_link').id
        self.assertEqual(model.body_parentid[body], model.body('ur_wrist_3_link').id)
        for kind, name in ((mujoco.mjtObj.mjOBJ_BODY, 'ur_force_sensor_link'),
                           (mujoco.mjtObj.mjOBJ_GEOM, 'ur_force_sensor_geom')):
            self.assertEqual(mujoco.mj_name2id(model, kind, name), -1)
        self.assertEqual(np.count_nonzero(model.geom_bodyid == body), 1)
        self.assertEqual(len(self.cad_faces), 60230)
        for relative in ('simulation/robot/assets/end_scaler.stl', 'source_cad/robot/end_scaler.stl'):
            self.assertEqual(hashlib.sha256((ROOT/'assets'/relative).read_bytes()).hexdigest(), ASSEMBLY_SHA256)

    def test_loaded_geometry_matches_cad_and_top_plane_stays_on_flange(self):
        observation = load_session_robot_observation(DEFAULT_SESSION)
        for q in (self.robot.home, np.zeros(6), observation.joint_positions_rad):
            with self.subTest(joints=q.tolist()):
                self.robot.fk(q, full=True)
                data = self.robot.verify_data
                local, _ = self.flange_mesh(data)
                expected = self.fitted_cad(self.cad)
                self.assertLess(cKDTree(local).query(expected)[0].max(), 1e-7)
                self.assertLess(cKDTree(expected).query(local)[0].max(), 1e-7)
                self.assertGreaterEqual(local[:, 2].min(), -1e-7)
                top = local[np.abs(local[:, 2]) < 1e-7]
                self.assertGreater(len(top), 100)
                body = self.model.body('ur_end_scaler_link').id
                flange = self.model.site('ur_attachment_site').id
                np.testing.assert_allclose(data.xpos[body], data.site_xpos[flange], atol=1e-12)
                np.testing.assert_allclose(data.xmat[body], data.site_xmat[flange], atol=1e-12)
                tcp = (data.site_xpos[self.robot.site]-data.site_xpos[flange]) @ data.site_xmat[flange].reshape(3, 3)
                np.testing.assert_allclose(tcp, self.target_tcp_m, atol=1e-12)
                self.assertLess(np.linalg.norm(local-tcp, axis=1).min(), 1e-7)

    def test_tcp_is_on_cad_tip_with_shaft_and_radial_axes(self):
        self.robot.fk(self.robot.home, full=True)
        data = self.robot.verify_data
        flange = self.model.site('ur_attachment_site').id
        rotation = data.site_xmat[flange].reshape(3, 3)
        actual = (data.site_xpos[self.robot.site]-data.site_xpos[flange]) @ rotation
        expected = self.fitted_cad(self.cad_tip)
        np.testing.assert_allclose(actual, expected, atol=1e-10)
        np.testing.assert_allclose(actual, self.target_tcp_m, atol=1e-12)
        local, _ = self.flange_mesh(data)
        self.assertLess(np.linalg.norm(local-actual, axis=1).min(), 1e-7)
        grip = self.cad[(self.cad[:, 2] > self.cad[:, 2].min()+25) &
                        (self.cad[:, 2] < self.cad[:, 2].min()+45)]
        _, _, basis = np.linalg.svd(grip-grip.mean(0), full_matrices=False)
        shaft = basis[0]*np.sign(basis[0, 2])
        tcp_rotation = rotation.T @ data.site_xmat[self.robot.site].reshape(3, 3)
        self.assertGreater(tcp_rotation[:, 0] @ shaft, 1-1e-8)
        bend = actual-self.fitted_cad(np.array([0., 0., self.cad_tip[2]]))
        self.assertGreater(bend @ tcp_rotation[:, 1], .006*self.fit_scale)
        np.testing.assert_allclose(np.cross(tcp_rotation[:, 0], tcp_rotation[:, 1]),
                                   tcp_rotation[:, 2], atol=1e-12)

    def test_virtual_force_sensor_and_camera_keep_flange_reference(self):
        self.robot.fk(self.robot.home, full=True)
        data = self.robot.verify_data
        flange = self.model.site('ur_attachment_site').id
        origin = data.site_xpos[flange]
        rotation = data.site_xmat[flange].reshape(3, 3)
        sensor = self.model.site('ur_scaler_force_site').id
        np.testing.assert_allclose((data.site_xpos[sensor]-origin) @ rotation, [0., 0., .0275], atol=1e-12)
        np.testing.assert_allclose(rotation.T @ data.site_xmat[sensor].reshape(3, 3), np.eye(3), atol=1e-12)
        camera = self.model.camera('ur_scaler_camera').id
        np.testing.assert_allclose((data.cam_xpos[camera]-origin) @ rotation, [.051, 0., .0545], atol=1e-12)
        np.testing.assert_allclose(rotation.T @ data.cam_xmat[camera].reshape(3, 3),
                                   np.diag([1., -1., -1.]), atol=1e-12)
        self.assertTrue(np.isfinite(SensorContactForce(self.model).read(data)['raw_sensor_wrench']).all())

    def test_combined_inertia_preserves_previous_fixed_payload(self):
        body = self.model.body('ur_end_scaler_link').id
        old = ((.26, np.array([.000167704, .000153922, .021011944-.013]),
                np.diag([.000157414, .000171939, .000258275])),
               (.30, np.array([.011516313, -.000035074, .020170779+.0275]),
                np.diag([.000701646, .001073208, .000551428])))
        mass = sum(m for m, _, _ in old)
        center = sum(m*c for m, c, _ in old)/mass
        inertia = sum(i+m*((c-center)@(c-center)*np.eye(3)-np.outer(c-center, c-center)) for m, c, i in old)
        self.assertAlmostEqual(self.model.body_mass[body], mass)
        np.testing.assert_allclose(self.model.body_ipos[body], center, atol=1e-12)
        rotation = np.empty(9)
        mujoco.mju_quat2Mat(rotation, self.model.body_iquat[body])
        rotation = rotation.reshape(3, 3)
        actual = rotation @ np.diag(self.model.body_inertia[body]) @ rotation.T
        np.testing.assert_allclose(actual, inertia, atol=1e-12)

    def test_changed_asset_manifest_entries_match_current_files(self):
        entries = {e['path']: e for e in json.loads((ROOT/'assets/manifest.json').read_text(encoding='utf-8'))['files']}
        for relative in ('simulation/robot/ur7e_with_tool.xml', 'simulation/robot/assets/end_scaler.stl',
                         'source_cad/robot/end_scaler.stl', 'simulation/README.md'):
            path = ROOT/'assets'/relative
            self.assertEqual(entries[relative]['sha256'], hashlib.sha256(path.read_bytes()).hexdigest())
            self.assertEqual(entries[relative]['size_bytes'], path.stat().st_size)


if __name__ == '__main__':
    unittest.main()
