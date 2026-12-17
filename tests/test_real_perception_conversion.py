"""Offline regression tests for D405 capture, manual ICP, UR7e FK and session assembly."""
from __future__ import annotations

import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

import numpy as np
import open3d as o3d

from perception.acquisition.camera_extrinsics import build_report
from perception.acquisition.capture import RGBDFrame, recrop_saved_capture, save_real_capture
from perception.coordinate_conversion.convert_points import convert, project_rigid_transform
from perception.coordinate_conversion.handeye_frames import select_handeye_chain
from perception.coordinate_conversion.session_builder import build_session, publish_session_copy
from perception.coordinate_conversion.ur7e_fk import calculate as calculate_fk
from perception.infrastructure.io import file_hash, load_capture, make_cloud, save_cloud, write_json
from perception.registration.manual_real import register_manual_clouds
from perception.sessions import (
    DEFAULT_SESSION,
    REGIONS,
    load_session_region,
    load_session_robot_observation,
    load_session_scan_transform_chain,
)

ROOT = Path(__file__).resolve().parents[1]
CAL_20261130 = ROOT / "assets/calibration/ur7e_d405/20261130"


def _synthetic_rgbd_frame(serial="335122273144", t_color_depth=None):
    h, w = 40, 50
    depth_scale_m = 0.0001  # 0.1 mm per unit
    u, v = np.meshgrid(np.arange(w), np.arange(h))
    # Depth around 150 mm with gentle curvature so normals are well defined.
    depth_mm = 150.0 + 0.3 * (u - w / 2.0) + 0.02 * (v - h / 2.0) ** 2
    depth_raw = np.rint(depth_mm / (depth_scale_m * 1000.0)).astype(np.uint16)
    z_mm = depth_raw.astype(np.float64) * depth_scale_m * 1000.0
    fx = fy = 400.0
    cx, cy = w / 2.0, h / 2.0
    points_mm = np.stack([(u - cx) * z_mm / fx, (v - cy) * z_mm / fy, z_mm], axis=-1)
    rgb = np.full((h, w, 3), 180, dtype=np.uint8)
    colors = rgb.astype(np.float32) / 255.0
    color_valid = np.ones((h, w), dtype=bool)
    intrinsics = {
        "fx": fx, "fy": fy, "cx": cx, "cy": cy, "width": w, "height": h,
        "distortion_model": "none", "distortion_coeffs": [0.0] * 5,
    }
    metadata = {
        "device": {"name": "Intel RealSense D405", "serial": serial, "firmware": "test"},
        "camera_serial": serial,
        "host_received_at_utc": "2026-12-17T00:00:00+00:00",
        "T_color_depth_m": (np.eye(4) if t_color_depth is None else t_color_depth).tolist(),
    }
    return RGBDFrame(rgb, depth_raw, depth_scale_m, points_mm, colors, color_valid, intrinsics, metadata)


def _capture_cfg(roi=None):
    return {
        "data_source": "realsense",
        "min_depth_mm": 70.0,
        "max_depth_mm": 300.0,
        "mask_mode": "depth_roi",
        "roi": roi,
        "capture_minimum_points": 50,
        "capture_outlier_neighbors": 0,
        "capture_outlier_std_ratio": 2.0,
    }


class RealPerceptionConversionTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="real_perc_test_")
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def test_ur7e_fk_matches_archived_20261130(self):
        session = ROOT / DEFAULT_SESSION
        out = calculate_fk(session / "robot_joint_observation.json", self.root / "fk")
        for name in ("T_controller_base_wrist3_nominal_m.npy", "T_base_link_wrist3_nominal_m.npy"):
            actual = np.load(out / name, allow_pickle=False)
            expected = np.load(session / "transforms" / name, allow_pickle=False)
            np.testing.assert_allclose(actual, expected, atol=1e-12, rtol=0)

    def test_ur7e_fk_rejects_inconsistent_deg_and_rad(self):
        bad = self.root / "bad_obs.json"
        write_json(
            bad,
            dict(
                joint_names=[
                    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
                ],
                joint_positions_deg=[0, 0, 0, 0, 0, 0],
                joint_positions_rad=[1, 0, 0, 0, 0, 0],
            ),
        )
        with self.assertRaises(ValueError):
            calculate_fk(bad, self.root / "fk_bad")

    def test_handeye_frames_modes(self):
        inv = json.loads((CAL_20261130 / "handeye_inventory.json").read_text(encoding="utf-8"))
        sdk = json.loads((CAL_20261130 / "camera_extrinsics.json").read_text(encoding="utf-8"))
        chosen = inv["calibrations"][0]
        he_opt, d_opt, meta_opt = select_handeye_chain(chosen, sdk, "color_optical")
        self.assertEqual(meta_opt["handeye_matrix_name"], "T_wrist3_color_optical_m")
        self.assertEqual(meta_opt["depth_matrix_name"], "T_color_optical_depth_optical_m")
        np.testing.assert_allclose(d_opt, sdk["T_color_optical_depth_optical_m"], atol=1e-12)
        _, d_dec, meta_dec = select_handeye_chain(chosen, sdk, "declared")
        self.assertEqual(meta_dec["handeye_matrix_name"], "T_wrist3_color_frame_m")
        np.testing.assert_allclose(d_dec, sdk["T_color_frame_depth_optical_ros_convention_m"], atol=1e-12)
        np.testing.assert_allclose(he_opt, chosen["T_wrist3_camera_color_frame_m"], atol=1e-12)
        with self.assertRaises(ValueError):
            select_handeye_chain(chosen, sdk, "invalid")

    def test_project_rigid_transform_bounded(self):
        base = np.eye(4)
        base[:3, 3] = [0.123, -0.456, 0.789]
        drifted = base.copy()
        drifted[0, 0] += 5e-8
        rigid, report = project_rigid_transform(drifted)
        np.testing.assert_allclose(rigid[:3, 3], base[:3, 3], atol=0, rtol=0)
        self.assertLess(report["orthogonality_error_after"], 1e-14)
        self.assertFalse(report["translation_modified"])
        corrupted = base.copy()
        corrupted[0, 0] = 1.05
        with self.assertRaises(ValueError):
            project_rigid_transform(corrupted)

    def test_save_real_capture_and_recrop_preserve_acquisition_id(self):
        frame = _synthetic_rgbd_frame()
        cap_mand = self.root / "cap_mand"
        m1 = save_real_capture(cap_mand, frame, "mandibular", _capture_cfg([2, 2, 45, 35]))
        loaded = load_capture(cap_mand)
        self.assertEqual(loaded["metadata"]["acquisition_id"], m1["acquisition_id"])

        cap_max = self.root / "cap_max"
        m2 = recrop_saved_capture(cap_mand, cap_max, _capture_cfg([5, 5, 40, 30]), jaw="maxillary")
        self.assertEqual(m2["jaw"], "maxillary")
        self.assertEqual(m2["acquisition_id"], m1["acquisition_id"])
        self.assertEqual(m2["parent_capture_id"], m1["capture_id"])
        self.assertEqual(m2["host_received_at_utc"], m1["host_received_at_utc"])
        load_capture(cap_max)

    def test_manual_real_registration_with_saved_landmarks_and_hash_rejection(self):
        # Build a curved 3D surface cloud (non-planar so point-to-plane ICP locks all 6 DOF).
        gx, gy = np.meshgrid(np.linspace(-20.0, 20.0, 25), np.linspace(-15.0, 15.0, 20))
        gz = 4.0 * np.sin(gx / 7.0) + 3.0 * np.cos(gy / 6.0) + 0.01 * gx * gy
        pts = np.column_stack([gx.ravel(), gy.ravel(), gz.ravel()])
        scan_path = self.root / "scan.ply"
        save_cloud(scan_path, make_cloud(pts))

        theta = np.deg2rad(12.0)
        true_t = np.eye(4)
        true_t[:3, :3] = np.array([
            [np.cos(theta), -np.sin(theta), 0.0],
            [np.sin(theta), np.cos(theta), 0.0],
            [0.0, 0.0, 1.0],
        ])
        true_t[:3, 3] = [15.0, -8.0, 180.0]
        cam_pts = pts @ true_t[:3, :3].T + true_t[:3, 3]
        cam_path = self.root / "camera.ply"
        save_cloud(cam_path, make_cloud(cam_pts))

        idx = [10, 40, 100, 180, 260, 350, 420, 480]
        # Compute normalized camera hash by running prepare_only first.
        prep_dir = register_manual_clouds(
            cam_path, scan_path, self.root / "prep", units="mm", frame="cv", prepare_only=True
        )
        cam_hash = file_hash(prep_dir / "camera_mm.ply")
        scan_hash = file_hash(scan_path)
        landmarks_path = self.root / "landmarks.json"
        write_json(
            landmarks_path,
            dict(
                scan_sha256=scan_hash,
                camera_sha256=cam_hash,
                source_scan_mm=pts[idx].tolist(),
                target_camera_mm=cam_pts[idx].tolist(),
            ),
        )
        run_dir = self.root / "reg_run"
        run_dir.mkdir()
        out = register_manual_clouds(
            cam_path,
            scan_path,
            run_dir / "registration",
            units="mm",
            frame="cv",
            landmarks=landmarks_path,
            run_dir=run_dir,
            picker="legacy",
        )
        report = json.loads((out / "registration_report.json").read_text(encoding="utf-8"))
        self.assertEqual(report["status"], "completed")
        self.assertFalse(report["robot_execution_allowed"])
        self.assertFalse(report["coordinate_outputs"]["base_coordinates_available"])
        est_m = np.load(run_dir / "transforms/T_camera_scan_m.npy", allow_pickle=False)
        expected_m = true_t.copy()
        expected_m[:3, 3] /= 1000.0
        np.testing.assert_allclose(est_m, expected_m, atol=1e-4)

        # Tampered landmark hash must be rejected.
        bad_lm = self.root / "bad_landmarks.json"
        write_json(
            bad_lm,
            dict(
                scan_sha256="0" * 64,
                camera_sha256=cam_hash,
                source_scan_mm=pts[idx].tolist(),
                target_camera_mm=cam_pts[idx].tolist(),
            ),
        )
        with self.assertRaises(ValueError):
            register_manual_clouds(
                cam_path, scan_path, self.root / "bad_reg", units="mm", frame="cv", landmarks=bad_lm
            )

    def test_camera_extrinsics_build_report(self):
        sdk_ref = json.loads((CAL_20261130 / "camera_extrinsics.json").read_text(encoding="utf-8"))
        raw = sdk_ref["raw_sdk_extrinsics"]
        ext = SimpleNamespace(rotation=raw["rotation_column_major"], translation=raw["translation_m"])
        report = build_report(ext, sdk_ref["device"])
        np.testing.assert_allclose(
            report["T_color_optical_depth_optical_m"],
            sdk_ref["T_color_optical_depth_optical_m"],
            atol=1e-12,
        )

    def _make_fake_jaw_run(self, jaw, session_ref, sdk, acquisition_id="acq_shared_001"):
        run = self.root / f"run_{jaw}"
        (run / "capture").mkdir(parents=True)
        (run / "registration").mkdir()
        (run / "transforms").mkdir()
        scan_path = ROOT / f"assets/source_cad/teeth/{jaw}_scan.ply"
        # Minimal valid camera cloud for conversion diagnostics.
        cam_cloud_path = run / "registration/camera_mm.ply"
        save_cloud(cam_cloud_path, make_cloud(np.linspace(0.0, 10.0, 300).reshape(100, 3)))
        depth_scan = np.load(session_ref / jaw / "T_depth_optical_scan_m.npy", allow_pickle=False)
        np.save(run / "transforms/T_camera_scan_m.npy", depth_scan)
        write_json(
            run / "capture/capture_metadata.json",
            dict(
                camera_serial=sdk["device"]["serial"],
                host_received_at_utc="2026-11-30T08:26:55.378486+00:00",
                acquisition_id=acquisition_id,
                T_color_depth_m=sdk["T_color_optical_depth_optical_m"],
            ),
        )
        write_json(
            run / "registration/registration_report.json",
            dict(
                status="completed",
                scan_sha256=file_hash(scan_path),
                camera_sha256=file_hash(cam_cloud_path),
            ),
        )
        write_json(run / "run_report.json", dict(status="completed", jaw=jaw))
        return run

    def test_convert_rejects_mismatched_acquisition_id(self):
        session_ref = ROOT / DEFAULT_SESSION
        sdk = json.loads((CAL_20261130 / "camera_extrinsics.json").read_text(encoding="utf-8"))
        fk_dir = calculate_fk(session_ref / "robot_joint_observation.json", self.root / "fk")
        mand = self._make_fake_jaw_run("mandibular", session_ref, sdk, acquisition_id="acq_A")
        maxi = self._make_fake_jaw_run("maxillary", session_ref, sdk, acquisition_id="acq_B")
        with self.assertRaises(ValueError):
            convert(
                {"mandibular": mand, "maxillary": maxi},
                fk_dir / "fk_report.json",
                CAL_20261130 / "handeye_inventory.json",
                CAL_20261130 / "camera_extrinsics.json",
                handeye_label="30",
                handeye_frame="color_optical",
                output=self.root / "conv_mismatch",
            )

    def test_full_conversion_and_session_builder_matches_20261130_contract(self):
        session_ref = ROOT / DEFAULT_SESSION
        sdk = json.loads((CAL_20261130 / "camera_extrinsics.json").read_text(encoding="utf-8"))
        fk_dir = calculate_fk(session_ref / "robot_joint_observation.json", self.root / "fk")
        mand = self._make_fake_jaw_run("mandibular", session_ref, sdk)
        maxi = self._make_fake_jaw_run("maxillary", session_ref, sdk)
        conv_dir = convert(
            {"mandibular": mand, "maxillary": maxi},
            fk_dir / "fk_report.json",
            CAL_20261130 / "handeye_inventory.json",
            CAL_20261130 / "camera_extrinsics.json",
            handeye_label="30",
            handeye_frame="color_optical",
            output=self.root / "conversion",
        )
        built = build_session(
            conv_dir,
            session_ref / "robot_joint_observation.json",
            fk_dir,
            CAL_20261130 / "handeye_inventory.json",
            CAL_20261130 / "camera_extrinsics.json",
            self.root / "session",
            handeye_label="30",
            trim_mm={"mandibular": 1.0, "maxillary": 0.25},
            calibration_mode="snapshot",
        )
        obs = load_session_robot_observation(built)
        ref_obs = load_session_robot_observation(session_ref)
        np.testing.assert_allclose(obs.joint_positions_rad, ref_obs.joint_positions_rad, atol=1e-12)

        for jaw in ("mandibular", "maxillary"):
            chain = load_session_scan_transform_chain(built, jaw)
            ref_chain = load_session_scan_transform_chain(session_ref, jaw)
            np.testing.assert_allclose(
                chain["effective_controller_base_from_scan"],
                ref_chain["effective_controller_base_from_scan"],
                atol=1e-11,
            )
            for region in REGIONS:
                loaded = load_session_region(built, jaw, region)
                ref_loaded = load_session_region(session_ref, jaw, region)
                self.assertEqual(loaded.base_points_m.shape, ref_loaded.base_points_m.shape)
                np.testing.assert_allclose(loaded.base_points_m, ref_loaded.base_points_m, atol=1e-9)

        # Publishing a copy into a new location must keep all relative paths and hashes valid.
        published = publish_session_copy(built, self.root / "published_copy")
        load_session_region(published, "mandibular", "outer_front")
        with self.assertRaises(FileExistsError):
            publish_session_copy(built, published)


if __name__ == "__main__":
    unittest.main()
