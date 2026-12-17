"""Orchestrate real-camera capture, dual-jaw registration, FK and session assembly."""
from __future__ import annotations

from copy import deepcopy
from datetime import datetime, timezone
import importlib
import json
from pathlib import Path

import numpy as np

from control.hardware.trajectory_contract import read_json, write_json
from perception.acquisition.capture import (
    capture_live_frame,
    recrop_saved_capture,
    save_real_capture,
    select_roi_from_colors,
)
from perception.coordinate_conversion.convert_points import convert
from perception.coordinate_conversion.session_builder import build_session, publish_session_copy
from perception.coordinate_conversion.ur7e_fk import ROBOT_JOINT_NAMES, calculate as calculate_fk
from perception.infrastructure.io import ensure_empty_directory, load_capture
from perception.registration.manual_real import register_manual_clouds
from pipeline.simulation import PROJECT_ROOT

DEFAULT_PERCEPTION_CONFIG = PROJECT_ROOT / "config/real_robot_perception.json"
SOURCES = ("camera", "capture", "registrations")


def _resolve_repo_path(value):
    path = Path(value)
    return (path if path.is_absolute() else PROJECT_ROOT / path).resolve()


def load_perception_settings(path=DEFAULT_PERCEPTION_CONFIG):
    """Load and validate perception/calibration settings for real-robot runs."""
    cfg_path = _resolve_repo_path(path)
    cfg = json.loads(cfg_path.read_text(encoding="utf-8-sig"))
    if cfg.get("data_source") != "realsense":
        raise ValueError("Perception configuration requires data_source='realsense'")
    if cfg.get("T_base_camera_m") is not None or cfg.get("base_calibration") is not None:
        raise ValueError(
            "Fixed external-camera calibration is retired; use eye-on-hand optical calibration"
        )
    picker = cfg.get("picker", "legacy")
    if picker not in ("legacy", "paired"):
        raise ValueError("picker must be 'legacy' or 'paired'")
    calibration = cfg.get("calibration") or {}
    if calibration.get("handeye_frame") != "color_optical":
        raise ValueError("Real-robot perception requires calibration.handeye_frame='color_optical'")
    resolved = deepcopy(cfg)
    resolved["scans"] = {
        jaw: str(_resolve_repo_path(cfg["scans"][jaw])) for jaw in ("mandibular", "maxillary")
    }
    for jaw, scan_path in resolved["scans"].items():
        if not Path(scan_path).is_file():
            raise FileNotFoundError(f"Missing {jaw} scan: {scan_path}")
    for key in ("handeye_inventory", "camera_extrinsics"):
        asset = _resolve_repo_path(calibration[key])
        if not asset.is_file():
            raise FileNotFoundError(f"Missing calibration asset ({key}): {asset}")
        resolved["calibration"][key] = str(asset)
    trim = cfg.get("endpoint_trim_mm") or {}
    for jaw in ("mandibular", "maxillary"):
        value = float(trim[jaw])
        if not np.isfinite(value) or value < 0:
            raise ValueError(f"Invalid endpoint_trim_mm for {jaw}: {value}")
    resolved["config_path"] = str(cfg_path)
    return resolved


def read_robot_joints_rtde(
    robot_ip,
    *,
    rtde_frequency_hz=500.0,
    stopped_rad_s=0.01,
    receive_module=None,
):
    """Read current stationary joint angles via read-only RTDEReceiveInterface.

    Never imports or instantiates RTDEControlInterface.
    """
    if not robot_ip or not str(robot_ip).strip():
        raise ValueError("A non-empty robot_ip is required for RTDE joint observation")
    if receive_module is None:
        try:
            receive_module = importlib.import_module("rtde_receive")
        except ImportError as exc:
            raise RuntimeError(
                "rtde_receive (ur_rtde) is not installed; provide --joint-positions-deg "
                "or --joint-observation instead"
            ) from exc
    receiver = receive_module.RTDEReceiveInterface(str(robot_ip), float(rtde_frequency_hz))
    try:
        if not receiver.isConnected():
            raise RuntimeError(f"RTDEReceiveInterface failed to connect to {robot_ip}")
        q = np.asarray(receiver.getActualQ(), dtype=float)
        dq = np.asarray(receiver.getActualQd(), dtype=float)
        if q.shape != (6,) or dq.shape != (6,) or not np.isfinite(q).all() or not np.isfinite(dq).all():
            raise ValueError("Non-finite or malformed joint state from RTDEReceiveInterface")
        max_speed = float(np.max(np.abs(dq)))
        if max_speed > float(stopped_rad_s):
            raise ValueError(
                f"Robot must be stationary during capture (max |dq|={max_speed:.4f} > {stopped_rad_s} rad/s)"
            )
        return dict(
            robot_model_reported="UR7e",
            source="ur_rtde_read_only_capture",
            robot_ip=str(robot_ip),
            joint_names=list(ROBOT_JOINT_NAMES),
            joint_positions_rad=q.tolist(),
            joint_positions_deg=np.rad2deg(q).tolist(),
            max_joint_speed_rad_s=max_speed,
            robot_mode=int(receiver.getRobotMode()),
            safety_mode=int(receiver.getSafetyMode()),
            measurement_timestamp=float(receiver.getTimestamp()),
            recorded_at_utc=datetime.now(timezone.utc).isoformat(),
            capture_time_alignment="read via read-only RTDEReceiveInterface at frame freeze",
            robot_execution_allowed=False,
        )
    finally:
        if hasattr(receiver, "disconnect"):
            receiver.disconnect()


def prompt_joint_positions_deg(input_fn=input):
    """Prompt the operator for the six UR7e teach-pendant angles in degrees."""
    print(
        "Enter the 6 capture-time UR7e joint angles in DEGREES "
        "(base shoulder elbow wrist1 wrist2 wrist3, space or comma separated):",
        flush=True,
    )
    raw = input_fn("joint_positions_deg> ").strip()
    tokens = raw.replace(",", " ").split()
    if len(tokens) != 6:
        raise ValueError(f"Expected 6 joint angles in degrees, got {len(tokens)}")
    values = [float(x) for x in tokens]
    if not np.isfinite(values).all():
        raise ValueError("Joint angles must be finite numbers")
    return values


def resolve_joint_observation(
    output_path,
    *,
    joint_observation=None,
    joint_positions_deg=None,
    robot_ip=None,
    frozen_rtde_obs=None,
    capture_metadata=None,
    interactive=False,
    input_fn=input,
):
    """Validate exactly one joint-angle source and write robot_joint_observation.json."""
    supplied = [
        name
        for name, value in (
            ("joint_observation", joint_observation),
            ("joint_positions_deg", joint_positions_deg),
            ("robot_ip", robot_ip),
        )
        if value is not None
    ]
    if len(supplied) > 1:
        raise ValueError(
            f"Specify only one capture joint source, got: {', '.join(supplied)}"
        )
    if joint_observation is not None:
        obs_path = Path(joint_observation).resolve()
        record = deepcopy(read_json(obs_path))
        names = record.get("joint_names")
        if names is not None and tuple(names) != ROBOT_JOINT_NAMES:
            raise ValueError(f"Invalid joint_names in {obs_path}")
        deg = record.get("joint_positions_deg")
        rad = record.get("joint_positions_rad")
        if deg is None and rad is None:
            raise ValueError(f"Missing joint positions in {obs_path}")
        q_rad = np.deg2rad(np.asarray(deg, float)) if rad is None else np.asarray(rad, float)
        q_deg = np.asarray(deg, float) if deg is not None else np.rad2deg(q_rad)
        if q_rad.shape != (6,) or q_deg.shape != (6,) or not np.isfinite(q_rad).all() or not np.isfinite(q_deg).all():
            raise ValueError(f"Joint positions must be 6 finite values in {obs_path}")
        if not np.allclose(np.deg2rad(q_deg), q_rad, atol=1e-10, rtol=0):
            raise ValueError(f"Degree and radian joint positions disagree in {obs_path}")
        record["joint_names"] = list(ROBOT_JOINT_NAMES)
        record["joint_positions_deg"] = q_deg.tolist()
        record["joint_positions_rad"] = q_rad.tolist()
        record["robot_execution_allowed"] = False
    elif robot_ip is not None:
        record = deepcopy(frozen_rtde_obs) if frozen_rtde_obs is not None else read_robot_joints_rtde(robot_ip)
    elif joint_positions_deg is not None:
        deg = np.asarray(joint_positions_deg, dtype=float)
        if deg.shape != (6,) or not np.isfinite(deg).all():
            raise ValueError("joint_positions_deg must contain 6 finite degrees")
        record = dict(
            robot_model_reported="UR7e",
            source="cli_joint_positions_deg",
            joint_names=list(ROBOT_JOINT_NAMES),
            joint_positions_deg=deg.tolist(),
            joint_positions_rad=np.deg2rad(deg).tolist(),
            recorded_at_utc=datetime.now(timezone.utc).isoformat(),
            capture_time_alignment="operator supplied; valid only if robot remained stationary",
            robot_execution_allowed=False,
        )
    elif interactive:
        deg = np.asarray(prompt_joint_positions_deg(input_fn=input_fn), dtype=float)
        record = dict(
            robot_model_reported="UR7e",
            source="interactive_teach_pendant_deg",
            joint_names=list(ROBOT_JOINT_NAMES),
            joint_positions_deg=deg.tolist(),
            joint_positions_rad=np.deg2rad(deg).tolist(),
            recorded_at_utc=datetime.now(timezone.utc).isoformat(),
            capture_time_alignment="operator entered after freeze; valid only if robot remained stationary",
            robot_execution_allowed=False,
        )
    else:
        raise ValueError(
            "Capture joint angles are required: pass --joint-observation, "
            "--joint-positions-deg, or --robot-ip"
        )

    if capture_metadata is not None:
        record.setdefault("capture_host_received_at_utc", capture_metadata.get("host_received_at_utc"))
        record.setdefault("camera_serial", capture_metadata.get("camera_serial"))
        record.setdefault("acquisition_id", capture_metadata.get("acquisition_id"))

    output_path = Path(output_path).resolve()
    write_json(output_path, record)
    return output_path, record


def _register_jaw_from_capture(
    capture_dir,
    jaw,
    scan_path,
    run_dir,
    settings,
    *,
    picker,
    landmarks=None,
    show_view=False,
):
    run_dir = Path(run_dir).resolve()
    reg_dir = register_manual_clouds(
        capture_dir / "camera_mm.ply",
        scan_path,
        run_dir / "registration",
        units="mm",
        frame="cv",
        landmarks=landmarks,
        show_view=show_view,
        run_dir=run_dir,
        picker=picker,
        minimum_landmarks=int(settings.get("minimum_landmarks", 6)),
        landmark_reject_mm=float(settings.get("landmark_reject_mm", 2.0)),
    )
    report = read_json(reg_dir / "registration_report.json")
    summary = dict(
        status="completed",
        jaw=jaw,
        capture_dir=str(capture_dir),
        registration_dir=str(reg_dir),
        coordinate_outputs=report.get("coordinate_outputs"),
        robot_execution_allowed=False,
    )
    write_json(run_dir / "run_report.json", summary)
    return run_dir


def _validate_existing_registration_run(run_dir, jaw):
    run = Path(run_dir).resolve()
    for rel in (
        "capture/capture_metadata.json",
        "registration/registration_report.json",
        "registration/camera_mm.ply",
        "transforms/T_camera_scan_m.npy",
    ):
        if not (run / rel).is_file():
            raise FileNotFoundError(f"Incomplete {jaw} registration run, missing: {run / rel}")
    report = read_json(run / "registration/registration_report.json")
    if report.get("status") != "completed":
        raise ValueError(f"{jaw} registration is not completed: {run}")
    return run


def run_perception_stage(
    run_root,
    *,
    source,
    perception_config=DEFAULT_PERCEPTION_CONFIG,
    capture_dir=None,
    mandibular_run=None,
    maxillary_run=None,
    joint_observation=None,
    joint_positions_deg=None,
    robot_ip=None,
    serial=None,
    picker=None,
    landmarks_mandibular=None,
    landmarks_maxillary=None,
    show_view=False,
    publish_session=None,
    roi_selector=select_roi_from_colors,
    live_capturer=capture_live_frame,
    input_fn=input,
):
    """Execute capture/registration -> FK -> base conversion -> optical session assembly."""
    if source not in SOURCES:
        raise ValueError(f"Unsupported perception source: {source}")
    settings = load_perception_settings(perception_config)
    chosen_picker = picker or settings.get("picker", "legacy")
    if chosen_picker not in ("legacy", "paired"):
        raise ValueError("picker must be 'legacy' or 'paired'")

    # Validate mutually exclusive joint arguments before any interactive camera/GUI step.
    supplied_joints = [
        name
        for name, val in (
            ("joint_observation", joint_observation),
            ("joint_positions_deg", joint_positions_deg),
            ("robot_ip", robot_ip),
        )
        if val is not None
    ]
    if len(supplied_joints) > 1:
        raise ValueError(f"Specify only one capture joint source, got: {', '.join(supplied_joints)}")
    if source != "camera" and not supplied_joints:
        raise ValueError(
            "Non-camera perception modes require --joint-observation, --joint-positions-deg, or --robot-ip"
        )
    if publish_session is not None and Path(publish_session).resolve().exists():
        raise FileExistsError(f"Publish destination already exists: {Path(publish_session).resolve()}")

    run_root = Path(run_root).resolve()
    perc_root = ensure_empty_directory(run_root / "perception")
    frozen_rtde_obs = None

    if source == "camera":
        on_freeze = (lambda _frame: read_robot_joints_rtde(robot_ip)) if robot_ip is not None else None
        frame, mand_cfg, frozen_rtde_obs = live_capturer(
            settings, serial=serial, preview=True, select_roi=True, on_freeze=on_freeze
        )
        mand_run = ensure_empty_directory(perc_root / "mandibular_registration")
        mand_capture = mand_run / "capture"
        save_real_capture(mand_capture, frame, "mandibular", mand_cfg)
        print("Step 1/2: Registering MANDIBULAR jaw from frozen frame...", flush=True)
        _register_jaw_from_capture(
            mand_capture,
            "mandibular",
            settings["scans"]["mandibular"],
            mand_run,
            settings,
            picker=chosen_picker,
            landmarks=landmarks_mandibular,
            show_view=show_view,
        )

        print("Step 2/2: Select MAXILLARY ROI on the SAME frozen frame...", flush=True)
        max_cfg = deepcopy(settings)
        max_cfg["roi"] = roi_selector(frame.colors, "Frozen frame - select MAXILLARY ROI")
        max_run = ensure_empty_directory(perc_root / "maxillary_registration")
        max_capture = max_run / "capture"
        recrop_saved_capture(mand_capture, max_capture, max_cfg, jaw="maxillary")
        _register_jaw_from_capture(
            max_capture,
            "maxillary",
            settings["scans"]["maxillary"],
            max_run,
            settings,
            picker=chosen_picker,
            landmarks=landmarks_maxillary,
            show_view=show_view,
        )
        jaw_runs = {"mandibular": mand_run, "maxillary": max_run}
    elif source == "capture":
        if capture_dir is None:
            raise ValueError("--source capture requires --capture <capture_dir>")
        loaded = load_capture(capture_dir)
        meta = loaded["metadata"]
        if meta.get("data_source") != "realsense":
            raise ValueError("Saved ROI selection requires a real-camera capture")
        if "point_colors.npy" not in meta["file_hashes"]:
            raise ValueError("Saved capture has no fingerprinted native-depth color map")
        colors = np.load(loaded["path"] / "point_colors.npy", allow_pickle=False)
        jaw_runs = {}
        landmarks_map = {"mandibular": landmarks_mandibular, "maxillary": landmarks_maxillary}
        for jaw in ("mandibular", "maxillary"):
            jaw_cfg = deepcopy(settings)
            jaw_cfg["roi"] = roi_selector(colors, f"Saved frame - select {jaw.upper()} ROI")
            jaw_dir = ensure_empty_directory(perc_root / f"{jaw}_registration")
            jaw_capture = jaw_dir / "capture"
            recrop_saved_capture(loaded["path"], jaw_capture, jaw_cfg, jaw=jaw)
            _register_jaw_from_capture(
                jaw_capture,
                jaw,
                settings["scans"][jaw],
                jaw_dir,
                settings,
                picker=chosen_picker,
                landmarks=landmarks_map[jaw],
                show_view=show_view,
            )
            jaw_runs[jaw] = jaw_dir
    else:
        if mandibular_run is None or maxillary_run is None:
            raise ValueError(
                "--source registrations requires both --mandibular-run and --maxillary-run"
            )
        jaw_runs = {
            "mandibular": _validate_existing_registration_run(mandibular_run, "mandibular"),
            "maxillary": _validate_existing_registration_run(maxillary_run, "maxillary"),
        }

    if show_view and source in ("camera", "capture"):
        from perception.registration.view_overlay import load_layers, show_layers

        layers = load_layers(
            jaw_runs["maxillary"],
            jaw_runs["mandibular"],
            min_depth_mm=float(settings["min_depth_mm"]),
            max_depth_mm=float(settings["max_depth_mm"]),
        )
        show_layers(layers)

    capture_meta = read_json(jaw_runs["mandibular"] / "capture/capture_metadata.json")
    joint_obs_path, joint_obs = resolve_joint_observation(
        perc_root / "robot_joint_observation.json",
        joint_observation=joint_observation,
        joint_positions_deg=joint_positions_deg,
        robot_ip=robot_ip,
        frozen_rtde_obs=frozen_rtde_obs,
        capture_metadata=capture_meta,
        interactive=(source == "camera"),
        input_fn=input_fn,
    )

    fk_dir = calculate_fk(joint_obs_path, perc_root / "fk")
    cal = settings["calibration"]
    conversion_dir = convert(
        jaw_runs,
        fk_dir / "fk_report.json",
        cal["handeye_inventory"],
        cal["camera_extrinsics"],
        handeye_label=str(cal["handeye_label"]),
        handeye_frame=cal["handeye_frame"],
        output=perc_root / "conversion",
        scan_paths=settings["scans"],
    )
    session_dir = build_session(
        conversion_dir,
        joint_obs_path,
        fk_dir,
        cal["handeye_inventory"],
        cal["camera_extrinsics"],
        run_root / "session",
        handeye_label=str(cal["handeye_label"]),
        trim_mm=settings["endpoint_trim_mm"],
        calibration_mode="snapshot",
        scan_paths=settings["scans"],
    )

    published_path = None
    if publish_session is not None:
        published_path = str(publish_session_copy(session_dir, publish_session))

    summary = dict(
        status="completed",
        source=source,
        perception_config=settings["config_path"],
        handeye_label=str(cal["handeye_label"]),
        handeye_frame=cal["handeye_frame"],
        acquisition_id=capture_meta.get("acquisition_id"),
        camera_serial=capture_meta.get("camera_serial"),
        joint_source=joint_obs.get("source"),
        joint_positions_deg=joint_obs["joint_positions_deg"],
        mandibular_run=str(jaw_runs["mandibular"]),
        maxillary_run=str(jaw_runs["maxillary"]),
        fk_dir=str(fk_dir),
        conversion_dir=str(conversion_dir),
        session_dir=str(session_dir),
        published_session=published_path,
        robot_execution_allowed=False,
    )
    return session_dir, summary
