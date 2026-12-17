"""Persist native depth-camera geometry without simulator dependencies."""
from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
import uuid

import numpy as np
from PIL import Image

from perception.infrastructure.io import (
    ensure_empty_directory,
    file_hash,
    load_capture,
    make_cloud,
    save_cloud,
    write_json,
)


@dataclass
class RGBDFrame:
    rgb: np.ndarray
    depth_raw: np.ndarray
    depth_scale_m: float
    points_mm: np.ndarray
    colors: np.ndarray
    color_valid_mask: np.ndarray
    intrinsics: dict
    metadata: dict

    @property
    def depth_m(self):
        return self.depth_raw.astype(np.float64) * self.depth_scale_m


def valid_depth_mask(depth_m, minimum_mm, maximum_mm):
    if not (np.isfinite(minimum_mm) and np.isfinite(maximum_mm) and 0 < minimum_mm < maximum_mm):
        raise ValueError("Invalid depth range")
    return np.isfinite(depth_m) & (depth_m >= minimum_mm / 1000.0) & (depth_m <= maximum_mm / 1000.0)


def depth_roi_mask(depth_m, config):
    mask = valid_depth_mask(depth_m, config["min_depth_mm"], config["max_depth_mm"])
    height, width = mask.shape
    roi = config.get("roi")
    if roi is None:
        roi = [0, 0, width, height]
    values = np.asarray(roi)
    if (values.shape != (4,) or not np.isfinite(values).all()
            or not np.equal(values, values.astype(int)).all()):
        raise ValueError("ROI must contain four integer depth-image coordinates")
    x0, y0, x1, y1 = map(int, roi)
    if not 0 <= x0 < x1 <= width or not 0 <= y0 < y1 <= height:
        raise ValueError("ROI is empty or outside the native depth image")
    region = np.zeros(mask.shape, bool)
    region[y0:y1, x0:x1] = True
    return mask & region, [x0, y0, x1, y1]


def save_real_capture(output_dir, frame: RGBDFrame, jaw, config):
    if jaw not in ("mandibular", "maxillary"):
        raise ValueError("Real captures must select one jaw; capture moving jaws separately")
    if frame.depth_raw.dtype != np.uint16 or frame.depth_raw.ndim != 2:
        raise ValueError("Raw depth must be a two-dimensional Z16 image")
    if not np.isfinite(frame.depth_scale_m) or frame.depth_scale_m <= 0:
        raise ValueError("Invalid measured depth scale")
    shape = frame.depth_raw.shape
    if (frame.points_mm.shape != shape + (3,) or frame.colors.shape != shape + (3,)
            or frame.color_valid_mask.shape != shape):
        raise ValueError("Point/color maps must use the native depth image grid")
    if (frame.rgb.ndim != 3 or frame.rgb.shape[2] != 3 or frame.rgb.dtype != np.uint8
            or not np.isfinite(frame.colors).all()
            or np.any((frame.colors < 0) | (frame.colors > 1))):
        raise ValueError("Invalid RGB image or normalized point colors")
    depth = frame.depth_m
    raw_mask = ((frame.depth_raw > 0) & np.isfinite(frame.points_mm).all(axis=2)
                & (frame.points_mm[:, :, 2] > 0))
    if not np.allclose(frame.points_mm[:, :, 2][raw_mask], depth[raw_mask] * 1000.0,
                       atol=0.01, rtol=1e-5):
        raise ValueError("SDK point geometry and measured depth scale disagree")
    mask, roi = depth_roi_mask(depth, config)
    mask &= raw_mask
    minimum = config.get("capture_minimum_points", 200)
    neighbors = config.get("capture_outlier_neighbors", 20)
    ratio = config.get("capture_outlier_std_ratio", 2.0)
    if (isinstance(minimum, bool) or not isinstance(minimum, int) or minimum < 3
            or isinstance(neighbors, bool) or not isinstance(neighbors, int)
            or neighbors < 0 or neighbors == 1 or not np.isfinite(ratio) or ratio <= 0):
        raise ValueError("Invalid capture minimum points or statistical filter settings")
    if int(mask.sum()) < minimum:
        raise ValueError("Too few dental points; check ROI, depth range, exposure and distance")
    cloud = make_cloud(frame.points_mm[mask], frame.colors[mask])
    if neighbors:
        cloud, indices = cloud.remove_statistical_outlier(
            nb_neighbors=min(neighbors, len(cloud.points) - 1), std_ratio=ratio)
        filtered = np.zeros(mask.size, bool)
        filtered[np.flatnonzero(mask)[np.asarray(indices, int)]] = True
        filtered = filtered.reshape(shape)
    else:
        filtered = mask.copy()
    if int(filtered.sum()) < minimum:
        raise ValueError("Too few dental points after capture outlier removal")
    out = ensure_empty_directory(output_dir)
    Image.fromarray(frame.rgb).save(out / "rgb.png")
    arrays = {
        "depth_raw": frame.depth_raw,
        "depth_m": depth,
        "points_camera_mm": frame.points_mm,
        "point_colors": frame.colors,
        "color_valid_mask": frame.color_valid_mask,
        "roi_mask": mask,
        "valid_mask": filtered,
    }
    for name, array in arrays.items():
        np.save(out / (name + ".npy"), array, allow_pickle=False)
    save_cloud(out / "camera_raw_mm.ply", make_cloud(frame.points_mm[raw_mask], frame.colors[raw_mask]))
    save_cloud(out / "camera_roi_mm.ply", make_cloud(frame.points_mm[mask], frame.colors[mask]))
    save_cloud(out / "camera_mm.ply", cloud)
    preview = np.zeros(shape, np.uint8)
    preview[mask] = np.clip(
        255 * (depth[mask] * 1000.0 - config["min_depth_mm"])
        / (config["max_depth_mm"] - config["min_depth_mm"]),
        0, 255,
    ).astype(np.uint8)
    Image.fromarray(preview).save(out / "depth_preview.png")
    overlay = np.rint(frame.colors * 255).astype(np.uint8)
    overlay[~filtered] //= 4
    Image.fromarray(overlay).save(out / "selection_preview.png")
    files = sorted(path.name for path in out.iterdir() if path.is_file())
    capture_id = uuid.uuid4().hex
    metadata = {
        **frame.metadata,
        "schema_version": 1,
        "data_source": "realsense",
        "capture_id": capture_id,
        "acquisition_id": frame.metadata.get("acquisition_id", capture_id),
        "jaw": jaw,
        "units": "mm",
        "frame": "camera_cv",
        "optical_frame": "depth",
        "depth_unit": "m",
        "camera": "d405_depth_optical",
        "depth_scale_m": float(frame.depth_scale_m),
        "intrinsics": frame.intrinsics,
        "resolution": [shape[1], shape[0]],
        "mask_mode": "depth_roi",
        "roi": roi,
        "min_depth_mm": config["min_depth_mm"],
        "max_depth_mm": config["max_depth_mm"],
        "raw_valid_points": int(raw_mask.sum()),
        "roi_points": int(mask.sum()),
        "valid_points": len(cloud.points),
        "roi_depth_valid_fraction": float(mask.sum() / ((roi[2] - roi[0]) * (roi[3] - roi[1]))),
        "source_hashes": {},
        "reference_line_hashes": {},
        "saved_at_utc": datetime.now(timezone.utc).isoformat(),
        "config": config,
        "file_hashes": {name: file_hash(out / name) for name in files},
    }
    write_json(out / "capture_metadata.json", metadata)
    return metadata


def recrop_saved_capture(capture_dir, output_dir, config, *, jaw=None):
    """Recompute depth ROI and filtering from saved SDK geometry, without hardware."""
    loaded = load_capture(capture_dir)
    metadata, root = deepcopy(loaded["metadata"]), loaded["path"]
    target_jaw = metadata["jaw"] if jaw is None else jaw
    if target_jaw not in ("mandibular", "maxillary"):
        raise ValueError("Unknown target jaw")
    if metadata.get("data_source") != "realsense" or config.get("data_source") != "realsense":
        raise ValueError("Recropping requires real-camera data and configuration")
    names = ("depth_raw", "points_camera_mm", "point_colors", "color_valid_mask")
    if any(name + ".npy" not in metadata["file_hashes"] for name in names):
        raise ValueError("Recropping requires fingerprinted raw depth and SDK point/color maps")
    raw, points, colors, color_valid = [
        np.load(root / (name + ".npy"), allow_pickle=False) for name in names
    ]
    metadata["parent_capture_id"] = metadata["capture_id"]
    metadata["parent_capture_dir"] = str(root)
    metadata["parent_capture_jaw"] = metadata["jaw"]
    metadata["acquisition_id"] = metadata.get("acquisition_id", metadata["capture_id"])
    frame = RGBDFrame(
        loaded["rgb"],
        raw,
        metadata["depth_scale_m"],
        points,
        colors,
        color_valid,
        metadata["intrinsics"],
        metadata,
    )
    return save_real_capture(output_dir, frame, target_jaw, config)


def select_roi_from_colors(colors, title):
    """Select an integer [x0, y0, x1, y1] ROI on a depth-aligned RGB map."""
    import cv2

    image = np.rint(np.asarray(colors)[:, :, ::-1] * 255).astype(np.uint8)
    try:
        cv2.namedWindow(title, cv2.WINDOW_NORMAL)
        x, y, width, height = cv2.selectROI(title, image, showCrosshair=True, fromCenter=False)
    finally:
        cv2.destroyAllWindows()
    if width <= 0 or height <= 0:
        raise ValueError(f"ROI selection cancelled: {title}")
    return [int(x), int(y), int(x + width), int(y + height)]


def capture_live_frame(config, *, serial=None, preview=True, select_roi=True,
                       on_freeze=None, camera_cls=None):
    """Open D405 preview, freeze one frame on S/Space, and optionally select ROI.

    ``on_freeze(frame)`` is invoked immediately when the operator freezes the frame
    so capture-time robot state can be sampled before any ROI interaction.
    """
    import cv2

    if camera_cls is None:
        from .realsense import RealSenseCamera as camera_cls

    options = deepcopy(config)
    if serial:
        options["camera"]["serial"] = serial
    window = "D405 depth-grid selection"
    frozen_extra = None
    try:
        with camera_cls(options["camera"]) as source:
            frame = source.read()
            if preview or select_roi:
                instruction = "S/Space: freeze, then select ROI" if select_roi else "S/Space: freeze"
                print(f"Live preview: {instruction}; Q/Esc: cancel. ROI uses native depth pixels.", flush=True)
                cv2.namedWindow(window, cv2.WINDOW_NORMAL)
                while True:
                    _, roi = depth_roi_mask(frame.depth_m, options)
                    image = np.rint(frame.colors[:, :, ::-1] * 255).astype(np.uint8)
                    cv2.rectangle(image, tuple(roi[:2]), tuple(roi[2:]), (0, 255, 0), 1)
                    cv2.putText(
                        image,
                        instruction + " | Q/Esc: cancel",
                        (8, 20),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.45,
                        (0, 255, 0),
                        1,
                    )
                    cv2.imshow(window, image)
                    key = cv2.waitKey(1) & 0xFF
                    if key in (ord("q"), ord("Q"), 27) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                        raise RuntimeError("Capture cancelled")
                    if key in (ord("s"), ord("S"), 32):
                        if on_freeze is not None:
                            frozen_extra = on_freeze(frame)
                        if select_roi:
                            print(
                                "Frozen frame: drag ROI, Enter/Space confirms; C/Esc cancels ROI and resumes live preview.",
                                flush=True,
                            )
                            frozen = np.rint(frame.colors[:, :, ::-1] * 255).astype(np.uint8)
                            x, y, width, height = cv2.selectROI(
                                window, frozen, showCrosshair=True, fromCenter=False
                            )
                            if cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                                raise RuntimeError("Capture cancelled")
                            if width <= 0 or height <= 0:
                                print("ROI cancelled; resuming live preview.", flush=True)
                                frozen_extra = None
                                frame = source.read()
                                continue
                            options["roi"] = [int(x), int(y), int(x + width), int(y + height)]
                        break
                    frame = source.read()
            elif on_freeze is not None:
                frozen_extra = on_freeze(frame)
    finally:
        if preview or select_roi:
            cv2.destroyAllWindows()
    return frame, options, frozen_extra
