"""Automatically assemble and validate a compact optical perception session."""
from __future__ import annotations

import copy
import json
import os
from pathlib import Path
import shutil

import numpy as np

from perception.infrastructure.io import ensure_empty_directory, file_hash, write_json
from perception.regions import REGION_ORDER, RegionConfig, SweepOptions, prepare_regions
from perception.regions.io import Inputs, relative_path
from perception.sessions import (
    load_session_region,
    load_session_robot_observation,
    load_session_scan_transform_chain,
)
from .export_regions import export_jaw
from .ur7e_fk import ROBOT_JOINT_NAMES

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_TRIM_MM = {"mandibular": 1.0, "maxillary": 0.25}


def _read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def _manifest_entry(path, base_dir):
    return dict(
        path=Path(os.path.relpath(Path(path).resolve(), Path(base_dir).resolve())).as_posix(),
        sha256=file_hash(path),
    )


def _locate_handeye_yaml(handeye_inventory_path, chosen):
    label = str(chosen["label"])
    expected_hash = chosen.get("source_sha256")
    candidates = [
        handeye_inventory_path.parent / f"handeye_{label}.yaml",
        ROOT / chosen.get("source", ""),
    ]
    for path in candidates:
        if path.is_file():
            if expected_hash and file_hash(path) != expected_hash:
                continue
            return path.resolve(), f"handeye_{label}.yaml"
    raise FileNotFoundError(
        f"Could not locate hand-eye YAML matching label={label} and sha256={expected_hash}"
    )


def _validate_complete_session(session_root, jaws):
    """Run perception.sessions loaders across every jaw and region as a closed-loop gate."""
    load_session_robot_observation(session_root)
    for jaw in jaws:
        load_session_scan_transform_chain(session_root, jaw)
        for region in REGION_ORDER:
            load_session_region(session_root, jaw, region)


def build_session(
    conversion_dir,
    joint_observation_path,
    fk_dir,
    handeye_inventory_path,
    camera_extrinsics_path,
    output_dir,
    *,
    handeye_label="30",
    trim_mm=None,
    calibration_mode="snapshot",
    scan_paths=None,
    jaws=("mandibular", "maxillary"),
):
    """Assemble a compact color_optical session directory and verify via perception.sessions.

    ``calibration_mode="snapshot"`` copies calibration files into ``<output_dir>/calibration/``
    so each pipeline run directory is self-contained. ``calibration_mode="reference"`` links
    existing archived calibration files via relative paths (for publishing under ``assets/``).
    """
    if calibration_mode not in ("snapshot", "reference"):
        raise ValueError("calibration_mode must be 'snapshot' or 'reference'")
    jaws = tuple(jaws)
    if set(jaws) != {"mandibular", "maxillary"}:
        raise ValueError("Optical sessions for planning require both mandibular and maxillary jaws")

    conversion_dir = Path(conversion_dir).resolve()
    joint_observation_path = Path(joint_observation_path).resolve()
    fk_dir = Path(fk_dir).resolve()
    handeye_inventory_path = Path(handeye_inventory_path).resolve()
    camera_extrinsics_path = Path(camera_extrinsics_path).resolve()
    out = ensure_empty_directory(output_dir)

    conversion_report = _read_json(conversion_dir / "conversion_report.json")
    interpretation = conversion_report.get("handeye_frame_interpretation") or {}
    if interpretation.get("mode") != "color_optical":
        raise ValueError("Session builder requires color_optical hand-eye frame interpretation")
    inventory = _read_json(handeye_inventory_path)
    matches = [c for c in inventory["calibrations"] if str(c["label"]) == str(handeye_label)]
    if len(matches) != 1:
        raise ValueError(f"Hand-eye label {handeye_label} not uniquely found in {handeye_inventory_path}")
    yaml_source, yaml_name = _locate_handeye_yaml(handeye_inventory_path, matches[0])

    # 1. Calibration sources + FK + capture joint observation
    if calibration_mode == "snapshot":
        cal_dir = out / "calibration"
        cal_dir.mkdir()
        cal_targets = {
            yaml_name: cal_dir / yaml_name,
            "handeye_inventory.json": cal_dir / "handeye_inventory.json",
            "camera_extrinsics.json": cal_dir / "camera_extrinsics.json",
        }
        shutil.copyfile(yaml_source, cal_targets[yaml_name])
        shutil.copyfile(handeye_inventory_path, cal_targets["handeye_inventory.json"])
        shutil.copyfile(camera_extrinsics_path, cal_targets["camera_extrinsics.json"])
    else:
        cal_targets = {
            yaml_name: yaml_source,
            "handeye_inventory.json": handeye_inventory_path,
            "camera_extrinsics.json": camera_extrinsics_path,
        }

    fk_report_dst = out / "fk_report.json"
    shutil.copyfile(fk_dir / "fk_report.json", fk_report_dst)
    fk_report = _read_json(fk_report_dst)

    observation = copy.deepcopy(_read_json(joint_observation_path))
    observation.update(
        joint_names=list(ROBOT_JOINT_NAMES),
        joint_positions_deg=fk_report["joint_positions_deg"],
        joint_positions_rad=fk_report["joint_positions_rad"],
        path_base="manifest",
        fk_report="fk_report.json",
        camera_intrinsics_extrinsics_report=Path(
            os.path.relpath(cal_targets["camera_extrinsics.json"], out)
        ).as_posix(),
        forward_kinematics_status="computed_nominal_factory_correction_not_applied",
        robot_execution_allowed=False,
    )
    obs_dst = out / "robot_joint_observation.json"
    write_json(obs_dst, observation)

    calibration_sources = {
        name: _manifest_entry(path, out) for name, path in cal_targets.items()
    }
    calibration_sources["robot_joint_observation.json"] = _manifest_entry(obs_dst, out)
    calibration_sources["fk_report.json"] = _manifest_entry(fk_report_dst, out)

    # 2. Shared transforms
    transforms_dir = out / "transforms"
    transforms_dir.mkdir()
    shared_matrix_names = (
        "T_controller_base_wrist3_nominal_m",
        "T_base_link_wrist3_nominal_m",
        "T_wrist3_color_optical_m",
        "T_color_optical_depth_optical_m",
        "T_controller_base_depth_optical_nominal_m",
        "T_base_link_depth_optical_nominal_m",
    )
    shared_transforms = {}
    for name in shared_matrix_names:
        for ext in (".npy", ".txt"):
            src = conversion_dir / f"{name}{ext}"
            if src.is_file():
                shutil.copyfile(src, transforms_dir / f"{name}{ext}")
        npy_path = transforms_dir / f"{name}.npy"
        if not npy_path.is_file():
            raise FileNotFoundError(npy_path)
        shared_transforms[name] = _manifest_entry(npy_path, out)

    # 3. Per-jaw transforms, shared jaw mesh, and six continuous regions
    trim_map = {**DEFAULT_TRIM_MM, **(trim_mm or {})}
    jaws_manifest = {}
    regional_summary = {}
    for jaw in jaws:
        jaw_src = conversion_dir / jaw
        jaw_dst = out / jaw
        jaw_dst.mkdir()
        for path in sorted(jaw_src.glob("T_*.*")):
            if path.suffix in (".npy", ".txt"):
                shutil.copyfile(path, jaw_dst / path.name)
        norm_src = jaw_src / "regional_transform_normalization.json"
        if norm_src.is_file():
            shutil.copyfile(norm_src, jaw_dst / norm_src.name)

        rigid_path = jaw_dst / "T_controller_base_scan_nominal_rigid_m.npy"
        if not rigid_path.is_file():
            raise FileNotFoundError(rigid_path)
        world_from_scan = np.load(rigid_path, allow_pickle=False)

        inputs = Inputs.defaults(jaw)
        if scan_paths and jaw in scan_paths:
            inputs.scan = Path(scan_paths[jaw]).resolve()
        results = prepare_regions(
            inputs,
            RegionConfig(),
            SweepOptions(trim_mm=float(trim_map[jaw])),
            world_from_scan=world_from_scan,
        )

        shared_dir = jaw_dst / "shared"
        shared_dir.mkdir()
        shared_mesh = shared_dir / "region_mesh.npz"
        next(iter(results.values())).geometry.save_mesh(shared_mesh)

        regions_dir = jaw_dst / "regions"
        regions_dir.mkdir()
        for name in REGION_ORDER:
            results[name]._save(regions_dir / name, shared_mesh=shared_mesh, diagnostics=False)

        write_json(
            regions_dir / "perception_regions.json",
            dict(
                schema_version=1,
                module="perception",
                jaw=jaw,
                path_base="manifest",
                coordinate_frame="controller_base",
                position_unit="m",
                region_order=list(REGION_ORDER),
                cross_region_connections=False,
                regions={
                    name: relative_path(regions_dir / name / "perception_region.json", regions_dir)
                    for name in REGION_ORDER
                },
            ),
        )
        regional_summary[jaw] = export_jaw(out, jaw, interpretation=interpretation)

        region_entries = {}
        total_points = 0
        for name in REGION_ORDER:
            folder = regions_dir / name
            coord_meta = _read_json(folder / "base_coordinates.json")
            pts = int(coord_meta["points"])
            total_points += pts
            region_entries[name] = dict(
                points=pts,
                position_unit="m",
                coordinate_frame="controller_base",
                endpoint_trim_mm=float(coord_meta["endpoint_trim_mm"]),
                retained_length_mm=float(coord_meta["retained_length_mm"]),
                files=dict(
                    points_csv=_manifest_entry(folder / "points_controller_base_nominal_m.csv", out),
                    geometry_npz=_manifest_entry(folder / "region_controller_base_nominal.npz", out),
                    prepared_region=_manifest_entry(folder / "perception_region.json", out),
                    coordinate_metadata=_manifest_entry(folder / "base_coordinates.json", out),
                ),
            )
        jaws_manifest[jaw] = dict(
            region_order=list(REGION_ORDER),
            regions=region_entries,
            total_points=total_points,
            shared_artifacts=dict(region_mesh=_manifest_entry(shared_mesh, out)),
        )

    write_json(out / "regional_export_report.json", regional_summary)
    manifest = dict(
        schema_version=1,
        module="perception",
        purpose="geometry_input_for_downstream_planning",
        path_base="manifest",
        coordinate_frame="controller_base",
        position_unit="m",
        kinematics_status="nominal_factory_correction_not_applied",
        region_boundaries_approved=False,
        robot_execution_allowed=False,
        cross_region_connections=False,
        calibration_sources=calibration_sources,
        shared_transforms=shared_transforms,
        jaws=jaws_manifest,
        status="stable_planning_input_snapshot",
        handeye_frame_interpretation=interpretation,
        handeye_label=str(handeye_label),
        raw_capture_included=False,
        source_conversion_id=conversion_dir.name,
        storage="compact_planning_only_shared_jaw_mesh",
    )
    write_json(out / "planning_input_manifest.json", manifest)

    # 4. Closed-loop verification through perception.sessions
    _validate_complete_session(out, jaws)
    return out


def publish_session_copy(source_session, destination_dir):
    """Publish a validated session into a brand-new directory and re-verify."""
    source_session = Path(source_session).resolve()
    destination = Path(destination_dir).resolve()
    if destination.exists():
        raise FileExistsError(f"Publish destination already exists: {destination}")
    _validate_complete_session(source_session, ("mandibular", "maxillary"))
    shutil.copytree(source_session, destination)
    # Re-write relative references in each perception_region.json if needed when moving directories
    manifest = _read_json(destination / "planning_input_manifest.json")
    for jaw in ("mandibular", "maxillary"):
        shared_mesh = destination / jaw / "shared/region_mesh.npz"
        for name in REGION_ORDER:
            folder = destination / jaw / "regions" / name
            prepared = load_session_region(source_session, jaw, name).prepared
            prepared._save(folder, shared_mesh=shared_mesh, diagnostics=False)
        export_jaw(destination, jaw, interpretation=manifest.get("handeye_frame_interpretation"))
        for name in REGION_ORDER:
            folder = destination / jaw / "regions" / name
            files = manifest["jaws"][jaw]["regions"][name]["files"]
            files["points_csv"] = _manifest_entry(folder / "points_controller_base_nominal_m.csv", destination)
            files["geometry_npz"] = _manifest_entry(folder / "region_controller_base_nominal.npz", destination)
            files["prepared_region"] = _manifest_entry(folder / "perception_region.json", destination)
            files["coordinate_metadata"] = _manifest_entry(folder / "base_coordinates.json", destination)
    write_json(destination / "planning_input_manifest.json", manifest)
    _validate_complete_session(destination, ("mandibular", "maxillary"))
    return destination
