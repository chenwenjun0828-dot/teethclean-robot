"""Manual real-cloud registration with three-scale robust Point-to-Plane ICP."""
from __future__ import annotations

import json
import os
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "4")
import numpy as np
import open3d as o3d

from perception.infrastructure.camera_geometry import validate_transform
from perception.infrastructure.io import (
    ensure_empty_directory,
    file_hash,
    save_cloud,
    write_json,
)
from .algorithms import (
    coarse_from_landmarks,
    load_line_csv,
    load_scan_cloud,
    pick_landmark_pairs,
)
from .registration_math import transform_points
from .registration_workflow import save_overlay_png, save_registration_transforms


def prepare_cloud(path, *, units="mm", frame="cv", roi=None):
    """Normalize to CV camera millimetres; ROI is xmin,ymin,zmin,xmax,ymax,zmax."""
    if units not in ("m", "mm") or frame not in ("cv", "opengl"):
        raise ValueError("Specify units=m/mm and frame=cv/opengl")
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(path)
    cloud = o3d.io.read_point_cloud(str(path))
    points = np.asarray(cloud.points)
    if len(points) < 200 or not np.isfinite(points).all():
        raise ValueError("Camera cloud requires at least 200 finite points")
    scale = 1000.0 if units == "m" else 1.0
    conversion = np.diag([scale, scale, scale, 1.0])
    if frame == "opengl":
        conversion[1, 1] *= -1.0
        conversion[2, 2] *= -1.0
    cloud.transform(conversion)
    if roi is not None:
        bounds = np.asarray(roi, float)
        if bounds.shape != (6,) or not np.isfinite(bounds).all() or np.any(bounds[:3] >= bounds[3:]):
            raise ValueError("ROI needs finite increasing min/max bounds")
        points = np.asarray(cloud.points)
        mask = np.all((points >= bounds[:3]) & (points <= bounds[3:]), axis=1)
        cloud = cloud.select_by_index(np.flatnonzero(mask))
    if len(cloud.points) < 200:
        raise ValueError("Fewer than 200 points in ROI; check units, axes and bounds")
    return cloud, conversion


def refine_manual(scan, camera, initial):
    """Three-scale Tukey robust camera-to-scan Point-to-Plane ICP; return scan-to-camera (mm)."""
    current = np.linalg.inv(validate_transform(initial))
    stages = []
    reg = o3d.pipelines.registration
    for voxel, gate in ((1.0, 3.0), (0.5, 1.5), (0.25, 0.75)):
        source, target = camera.voxel_down_sample(voxel), scan.voxel_down_sample(voxel)
        if min(len(source.points), len(target.points)) < 3:
            raise ValueError("Insufficient points at an ICP scale")
        target.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=3.0, max_nn=40))
        result = reg.registration_icp(
            source,
            target,
            gate,
            current,
            reg.TransformationEstimationPointToPlane(reg.TukeyLoss(k=gate)),
            reg.ICPConvergenceCriteria(max_iteration=100),
        )
        if result.fitness <= 0 or not np.isfinite(result.transformation).all():
            raise ValueError("ICP found no valid correspondences")
        current = result.transformation
        stages.append(
            dict(
                voxel_mm=voxel,
                gate_mm=gate,
                fitness=float(result.fitness),
                inlier_rmse_mm=float(result.inlier_rmse),
            )
        )
    return validate_transform(np.linalg.inv(current)), stages


def export_camera_transform(run_dir, camera_from_scan_mm, *, line=None):
    """Export scan->camera transform in metres (never creates retired fixed-camera base outputs)."""
    camera_from_scan = validate_transform(camera_from_scan_mm).copy()
    camera_from_scan[:3, 3] /= 1000.0
    points_mm = load_line_csv(line) if line is not None else None
    line_source = (
        dict(path=str(Path(line).resolve()), sha256=file_hash(line)) if line is not None else None
    )
    root = Path(run_dir).resolve()
    transforms = ensure_empty_directory(root / "transforms")
    paths = ensure_empty_directory(root / "paths")
    files = {}

    np.save(transforms / "T_camera_scan_m.npy", camera_from_scan)
    np.savetxt(
        transforms / "T_camera_scan_m.txt",
        camera_from_scan,
        header="T_camera_scan_m; translation_unit=m; status=not_provided",
    )
    files["T_camera_scan_m"] = str((transforms / "T_camera_scan_m.npy").relative_to(root).as_posix())

    if points_mm is not None:
        filename = paths / "line_camera_m.csv"
        np.savetxt(
            filename,
            transform_points(points_mm / 1000.0, camera_from_scan),
            delimiter=",",
            header="frame=camera_cv; units=m; status=registered\nx_m,y_m,z_m",
        )
        files["line_camera_m"] = str(filename.relative_to(root).as_posix())

    manifest = dict(
        source_frame="oral_scan",
        camera_frame="camera_cv",
        target_frame=None,
        translation_unit="m",
        external_transform_status="not_provided",
        external_transform=None,
        base_coordinates_available=False,
        placeholder=False,
        line_source=line_source,
        files=files,
        robot_execution_allowed=False,
    )
    manifest["artifact_sha256"] = {name: file_hash(root / rel) for name, rel in files.items()}
    write_json(transforms / "metadata.json", manifest)
    write_json(paths / "metadata.json", manifest)
    return manifest


def register_manual_clouds(
    camera_path,
    scan_path,
    output_dir,
    *,
    units="mm",
    frame="cv",
    roi=None,
    landmarks=None,
    line=None,
    show_view=False,
    prepare_only=False,
    run_dir=None,
    picker="legacy",
    camera_landmarks=None,
    minimum_landmarks=6,
    landmark_reject_mm=2.0,
):
    """Register camera cloud and scan with manual landmarks + 3-scale robust ICP."""
    scan_path, camera_path = Path(scan_path).resolve(), Path(camera_path).resolve()
    if picker not in ("paired", "legacy"):
        raise ValueError("Picker must be paired or legacy")
    if camera_landmarks is not None and (picker != "legacy" or landmarks is not None):
        raise ValueError("Camera-only landmarks require picker=legacy and no full landmarks file")
    camera, conversion = prepare_cloud(camera_path, units=units, frame=frame, roi=roi)
    scan = load_scan_cloud([scan_path], allow_point_cloud=True)
    out = ensure_empty_directory(output_dir)
    camera_file = out / "camera_mm.ply"
    save_cloud(camera_file, camera)
    fingerprints = dict(scan_sha256=file_hash(scan_path), camera_sha256=file_hash(camera_file))
    write_json(
        out / "input.json",
        dict(
            camera_path=str(camera_path),
            scan_path=str(scan_path),
            original_camera_sha256=file_hash(camera_path),
            input_units=units,
            input_frame=frame,
            T_camera_mm_input=conversion.tolist(),
            roi_bounds_mm=roi,
            camera_points=len(camera.points),
            **fingerprints,
        ),
    )
    if prepare_only:
        return out
    report = dict(
        status="running",
        registration_method="manual_multiscale_robust_icp",
        landmark_picker=picker,
        robot_execution_allowed=False,
        units="mm",
        source_frame="oral_scan",
        target_frame="camera_cv",
        **fingerprints,
    )
    try:
        if landmarks is not None:
            pairs = json.loads(Path(landmarks).read_text(encoding="utf-8-sig"))
            if "camera_sha256" not in pairs and "roi_sha256" in pairs:
                pairs["camera_sha256"] = pairs["roi_sha256"]
            if any(pairs.get(key) != value for key, value in fingerprints.items()):
                raise ValueError("Landmarks do not match this scan and normalized camera cloud")
            source = np.asarray(pairs["source_scan_mm"], dtype=float)
            target = np.asarray(pairs["target_camera_mm"], dtype=float)
        else:
            if picker == "legacy":
                from .legacy_landmark_picker import pick_pairs_legacy

                source, target, si, ti = pick_pairs_legacy(
                    scan,
                    camera,
                    minimum_landmarks,
                    reference_path=out / "camera_landmarks_reference.png",
                    camera_landmarks=camera_landmarks,
                )
            else:
                source, target, si, ti = pick_landmark_pairs(scan, camera, minimum_landmarks)
            pairs = dict(
                source_scan_mm=source.tolist(),
                target_camera_mm=target.tolist(),
                source_indices=si,
                target_indices=ti,
                **fingerprints,
            )
        write_json(out / "landmarks.json", pairs)
        initial, inliers, residuals = coarse_from_landmarks(
            source, target, minimum_landmarks, landmark_reject_mm
        )
        np.save(out / "T_camera_scan_initial.npy", initial)
        np.savetxt(out / "T_camera_scan_initial.txt", initial, header="oral_scan_mm -> camera_cv_mm")
        final, stages = refine_manual(scan, camera, initial)
        save_registration_transforms(out, initial, final)
        registered = o3d.geometry.PointCloud(scan).transform(final)
        save_cloud(out / "scan_registered_camera_mm.ply", registered)
        save_overlay_png(out / "registration_overlay.png", camera, registered, {})
        if line is not None:
            points = transform_points(load_line_csv(line), final)
            np.savetxt(out / "line_camera_mm.csv", points, delimiter=",", header="x,y,z", comments="")
        artifacts = export_camera_transform(run_dir or out, final, line=line)
        report.update(
            status="completed",
            landmark_pairs=len(source),
            landmark_inliers=int(inliers.sum()),
            landmark_initial_residuals_mm=residuals.tolist(),
            stages=stages,
            fitness_source_frame="camera_cv",
            fitness_target_frame="oral_scan",
            quality_status="not_independently_validated",
            coordinate_outputs=artifacts,
        )
        if show_view:
            o3d.visualization.draw_geometries(
                [camera, registered.paint_uniform_color([0.2, 0.85, 0.3])],
                window_name="Manual real-cloud registration",
            )
    except Exception as error:
        report.update(status="failed", error=str(error))
        raise
    finally:
        write_json(out / "registration_report.json", report)
    return out
