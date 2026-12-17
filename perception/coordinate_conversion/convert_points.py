"""Compose recorded nominal pose, hand-eye calibration and jaw registrations."""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path

import numpy as np
import open3d as o3d

from perception.infrastructure.camera_geometry import validate_transform
from perception.infrastructure.io import ensure_empty_directory, file_hash, write_json
from perception.infrastructure.transforms import validate_transform as validate_strict_transform
from .handeye_frames import MODES, select_handeye_chain

ROOT = Path(__file__).resolve().parents[2]


def _read(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def _fingerprint(path):
    path = Path(path).resolve()
    name = path.relative_to(ROOT).as_posix() if path.is_relative_to(ROOT) else str(path)
    return dict(path=name, sha256=file_hash(path))


def _transform_points(points, matrix):
    return np.asarray(points, dtype=float) @ matrix[:3, :3].T + matrix[:3, 3]


def _save_matrix(out, name, matrix):
    validate_transform(matrix)
    np.save(out / (name + ".npy"), matrix)
    np.savetxt(
        out / (name + ".txt"),
        matrix,
        fmt="%.12f",
        header=name + "; translation=m; nominal kinematics; not independently validated",
    )


def _save_cloud(path, cloud, matrix):
    result = o3d.geometry.PointCloud(cloud)
    result.scale(0.001, center=(0, 0, 0))
    result.transform(matrix)
    if not o3d.io.write_point_cloud(str(path), result):
        raise RuntimeError("Could not save " + str(path))


def project_rigid_transform(matrix, *, max_rotation_error=1e-5):
    """Project tiny floating-point rotation drift to strict SO(3), keeping translation identical.

    Rejects matrices whose rotation block deviates beyond ``max_rotation_error`` so
    orthogonalization can never mask a corrupted or scaled transform.
    """
    value = np.asarray(matrix, dtype=float)
    if (
        value.shape != (4, 4)
        or not np.isfinite(value).all()
        or not np.allclose(value[3], [0.0, 0.0, 0.0, 1.0], atol=1e-10, rtol=0)
    ):
        raise ValueError("Expected a finite 4x4 homogeneous transform")
    rotation = value[:3, :3]
    det_before = float(np.linalg.det(rotation))
    if det_before <= 0:
        raise ValueError("Transform rotation must have positive determinant")
    orth_before = float(np.max(np.abs(rotation.T @ rotation - np.eye(3))))
    u, singular_values, vt = np.linalg.svd(rotation)
    projected = u @ vt
    if np.linalg.det(projected) < 0:
        u[:, -1] *= -1
        projected = u @ vt
    delta_frob = float(np.linalg.norm(projected - rotation))
    if orth_before > max_rotation_error or delta_frob > max_rotation_error:
        raise ValueError(
            f"Rotation drift exceeds rigid projection threshold ({max_rotation_error}): "
            f"orth={orth_before:.3e}, frob={delta_frob:.3e}"
        )
    rigid = np.eye(4)
    rigid[:3, :3] = projected
    rigid[:3, 3] = value[:3, 3]
    validate_strict_transform(rigid)
    orth_after = float(np.max(np.abs(projected.T @ projected - np.eye(3))))
    report = dict(
        method="svd_nearest_proper_rotation",
        translation_modified=False,
        max_rotation_error_limit=float(max_rotation_error),
        orthogonality_error_before=orth_before,
        orthogonality_error_after=orth_after,
        rotation_frobenius_delta=delta_frob,
        det_before=det_before,
        det_after=float(np.linalg.det(projected)),
        singular_values=[float(x) for x in singular_values],
    )
    return rigid, report


def convert(
    jaw_runs,
    fk_path,
    handeye_path,
    sdk_path,
    *,
    handeye_label="30",
    handeye_frame="color_optical",
    output=None,
    scan_paths=None,
    line_paths=None,
):
    jaw_runs = {jaw: Path(run).resolve() for jaw, run in jaw_runs.items()}
    if not jaw_runs or not set(jaw_runs).issubset({"mandibular", "maxillary"}):
        raise ValueError("Provide at least one valid jaw registration run")
    fk_path, handeye_path, sdk_path = (Path(p).resolve() for p in (fk_path, handeye_path, sdk_path))
    fk, handeye, sdk = _read(fk_path), _read(handeye_path), _read(sdk_path)
    matches = [c for c in handeye["calibrations"] if str(c["label"]) == str(handeye_label)]
    if len(matches) != 1:
        raise ValueError(f"Expected exactly one hand-eye calibration with label={handeye_label}")
    chosen = matches[0]
    wrist_color, color_depth, interpretation = select_handeye_chain(chosen, sdk, handeye_frame)
    base_wrist = validate_transform(fk["T_controller_base_wrist3_nominal_m"])
    ros_wrist = validate_transform(fk["T_base_link_wrist3_nominal_m"])
    base_depth = base_wrist @ wrist_color @ color_depth
    ros_depth = ros_wrist @ wrist_color @ color_depth

    captures = {jaw: _read(run / "capture/capture_metadata.json") for jaw, run in jaw_runs.items()}
    reference_capture = next(iter(captures.values()))
    for jaw, capture in captures.items():
        if capture.get("camera_serial") != sdk["device"]["serial"]:
            raise ValueError(f"{jaw}: capture camera serial differs from camera_extrinsics.json")
        if capture.get("host_received_at_utc") != reference_capture.get("host_received_at_utc"):
            raise ValueError("Upper/lower captures must share the same host capture timestamp")
        if capture.get("acquisition_id") != reference_capture.get("acquisition_id"):
            raise ValueError("Upper/lower captures must share the same acquisition_id")
        if not np.allclose(
            capture["T_color_depth_m"], sdk["T_color_optical_depth_optical_m"], atol=1e-7, rtol=0
        ):
            raise ValueError(f"{jaw}: capture SDK extrinsics differ from camera_extrinsics.json")

    out = (
        Path(output).resolve()
        if output is not None
        else ROOT
        / "outputs/perception/base_conversion_nominal"
        / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    )
    out = ensure_empty_directory(out)
    for name, matrix in (
        ("T_controller_base_wrist3_nominal_m", base_wrist),
        ("T_base_link_wrist3_nominal_m", ros_wrist),
        (interpretation["handeye_matrix_name"], wrist_color),
        (interpretation["depth_matrix_name"], color_depth),
        ("T_controller_base_depth_optical_nominal_m", base_depth),
        ("T_base_link_depth_optical_nominal_m", ros_depth),
    ):
        _save_matrix(out, name, matrix)

    summary = dict(
        status="converted_with_nominal_kinematics",
        robot_execution_allowed=False,
        units="m",
        matrix_convention="p_target = R @ p_source + t",
        camera_serial=sdk["device"]["serial"],
        capture_time_utc=reference_capture["host_received_at_utc"],
        acquisition_id=reference_capture["acquisition_id"],
        handeye_label=str(handeye_label),
        handeye_frame_interpretation=interpretation,
        sources=[_fingerprint(p) for p in (fk_path, handeye_path, sdk_path)],
        jaws={},
        assumptions=[
            "Joint angles correspond to capture pose; robot stationary until angles recorded.",
            f"Hand-eye result {handeye_label} belongs to the same camera and unchanged mounting.",
            interpretation["evidence"],
        ],
        limitations=[
            "Factory robot kinematic correction not applied.",
            "Registration and base coordinates not independently validated.",
            "Gingival CSV is a point set, not a connected or executable robot trajectory.",
            "No tool TCP offsets, target tool orientations or motion planning applied.",
        ],
    )

    for jaw, run in jaw_runs.items():
        folder = out / jaw
        folder.mkdir()
        registration = run / "registration"
        report = _read(registration / "registration_report.json")
        if report.get("status") != "completed":
            raise ValueError(f"{jaw}: registration report is not completed")
        scan_path = (
            Path(scan_paths[jaw]).resolve()
            if scan_paths and jaw in scan_paths
            else (ROOT / f"assets/source_cad/teeth/{jaw}_scan.ply").resolve()
        )
        camera_path = registration / "camera_mm.ply"
        if file_hash(scan_path) != report["scan_sha256"]:
            raise ValueError(f"{jaw}: scan SHA256 differs from registration_report.json")
        if file_hash(camera_path) != report["camera_sha256"]:
            raise ValueError(f"{jaw}: camera cloud SHA256 differs from registration_report.json")
        scan = o3d.io.read_point_cloud(str(scan_path))
        camera = o3d.io.read_point_cloud(str(camera_path))
        depth_scan_path = run / "transforms/T_camera_scan_m.npy"
        depth_scan = validate_transform(np.load(depth_scan_path, allow_pickle=False))
        base_scan = base_depth @ depth_scan
        ros_scan = ros_depth @ depth_scan
        rigid_base_scan, norm_report = project_rigid_transform(base_scan)
        _save_matrix(folder, "T_depth_optical_scan_m", depth_scan)
        _save_matrix(folder, "T_controller_base_scan_nominal_m", base_scan)
        _save_matrix(folder, "T_controller_base_scan_nominal_rigid_m", rigid_base_scan)
        _save_matrix(folder, "T_base_link_scan_nominal_m", ros_scan)
        write_json(
            folder / "regional_transform_normalization.json",
            dict(
                jaw=jaw,
                source_matrix="T_controller_base_scan_nominal_m.npy",
                output_matrix="T_controller_base_scan_nominal_rigid_m.npy",
                source_sha256=file_hash(folder / "T_controller_base_scan_nominal_m.npy"),
                output_sha256=file_hash(folder / "T_controller_base_scan_nominal_rigid_m.npy"),
                **norm_report,
            ),
        )
        points_scan_m = np.asarray(scan.points, dtype=float) / 1000.0
        sequential = _transform_points(
            _transform_points(
                _transform_points(_transform_points(points_scan_m, depth_scan), color_depth),
                wrist_color,
            ),
            base_wrist,
        )
        combined = _transform_points(points_scan_m, base_scan)
        np.testing.assert_allclose(sequential, combined, atol=1e-12)
        np.testing.assert_allclose(_transform_points(combined, np.linalg.inv(base_scan)), points_scan_m, atol=1e-12)
        _save_cloud(folder / "scan_controller_base_nominal_m.ply", scan, rigid_base_scan)
        _save_cloud(folder / "camera_roi_controller_base_nominal_m.ply", camera, base_depth)
        _save_cloud(folder / "scan_base_link_nominal_m.ply", scan, ros_scan)

        line_path = (
            Path(line_paths[jaw]).resolve()
            if line_paths and jaw in line_paths
            else (ROOT / f"assets/perception/{jaw}/gingival_line_points.csv").resolve()
        )
        line = np.genfromtxt(line_path, delimiter=",", names=True, encoding="utf-8-sig")
        points = np.column_stack([np.atleast_1d(line[k]) for k in ("x", "y", "z")]) / 1000.0
        for frame, matrix in (("controller_base", rigid_base_scan), ("base_link", ros_scan)):
            np.savetxt(
                folder / f"gingival_points_{frame}_nominal_m.csv",
                _transform_points(points, matrix),
                delimiter=",",
                header=f"frame={frame}; units=m; status=nominal; point set only\nx_m,y_m,z_m",
            )
        summary["jaws"][jaw] = dict(
            registration_run=_fingerprint(run / "run_report.json")["path"]
            if (run / "run_report.json").is_file()
            else str(run),
            sources=[
                _fingerprint(p)
                for p in (
                    scan_path,
                    camera_path,
                    depth_scan_path,
                    line_path,
                    run / "capture/capture_metadata.json",
                )
            ],
            scan_points=len(scan.points),
            camera_points=len(camera.points),
            gingival_points=len(points),
            rigid_normalization=norm_report,
            checks=[
                "Input fingerprints and capture/device identity checked.",
                "Matrix chain equals sequential point conversion within 1e-12 m.",
                "Inverse transform restores original scan points within 1e-12 m.",
                "SVD rigid projection verified within max_rotation_error.",
            ],
            scan_controller_base_bbox_m=[combined.min(axis=0).tolist(), combined.max(axis=0).tolist()],
        )

    summary["output_sha256"] = {
        p.relative_to(out).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
        for p in sorted(out.rglob("*"))
        if p.is_file()
    }
    write_json(out / "conversion_report.json", summary)
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mandibular-run", type=Path)
    parser.add_argument("--maxillary-run", type=Path)
    parser.add_argument("--fk-report", type=Path, required=True)
    parser.add_argument("--handeye-inventory", type=Path, required=True)
    parser.add_argument("--camera-extrinsics", type=Path, required=True)
    parser.add_argument("--handeye-label", default="30")
    parser.add_argument(
        "--handeye-frame",
        choices=MODES,
        default="color_optical",
        help="Interpret numeric hand-eye as color optical (default) or archived ROS frame",
    )
    parser.add_argument("--out", type=Path)
    args = parser.parse_args(argv)
    runs = {
        jaw: path
        for jaw, path in (("mandibular", args.mandibular_run), ("maxillary", args.maxillary_run))
        if path is not None
    }
    out = convert(
        runs,
        args.fk_report,
        args.handeye_inventory,
        args.camera_extrinsics,
        handeye_label=args.handeye_label,
        handeye_frame=args.handeye_frame,
        output=args.out,
    )
    print("Saved conversion:", out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
