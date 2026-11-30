"""View registered upper/lower oral scans over their shared camera capture."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import open3d as o3d


ROOT = Path(__file__).resolve().parents[2]
REAL = ROOT / "outputs/perception/real"
UPPER = REAL / "20261130_163927_382738"
LOWER = REAL / "20261130_162559_527224"
TITLE = "Registration Overlay | Upper: orange | Lower: cyan | Camera: RGB"


def load_cloud(path):
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(f"Point cloud not found: {path}")
    cloud = o3d.io.read_point_cloud(str(path))
    points = np.asarray(cloud.points)
    if not len(points) or not np.isfinite(points).all():
        raise ValueError(f"Point cloud is empty or has non-finite coordinates: {path}")
    print(f"{path}: {len(points):,} points", flush=True)
    return cloud


def load_layers(upper_dir=UPPER, lower_dir=LOWER, min_depth_mm=70., max_depth_mm=300.):
    if not (np.isfinite(min_depth_mm) and np.isfinite(max_depth_mm)
            and 0 <= min_depth_mm < max_depth_mm):
        raise ValueError("Depth bounds must be finite, nonnegative and increasing")
    upper_dir, lower_dir = Path(upper_dir), Path(lower_dir)
    metadata = []
    for directory in (upper_dir, lower_dir):
        with (directory / "capture/capture_metadata.json").open(encoding="utf-8") as stream:
            metadata.append(json.load(stream))
    upper, lower = metadata
    acquisition = upper.get("acquisition_id")
    raw_hash = upper.get("file_hashes", {}).get("camera_raw_mm.ply")
    if (not acquisition or acquisition != lower.get("acquisition_id")
            or not raw_hash or raw_hash != lower.get("file_hashes", {}).get("camera_raw_mm.ply")):
        raise ValueError("Upper/lower scans must reference the same camera acquisition and raw cloud")
    for directory, meta in zip((upper_dir, lower_dir), metadata):
        with (directory / "registration/registration_report.json").open(encoding="utf-8") as stream:
            report = json.load(stream)
        if (meta.get("units") != "mm" or meta.get("frame") != "camera_cv"
                or report.get("units") != "mm" or report.get("target_frame") != "camera_cv"):
            raise ValueError(f"Expected camera_cv millimetres: {directory}")
    if upper.get("optical_frame") != lower.get("optical_frame"):
        raise ValueError("Upper/lower optical frames do not match")
    # These clouds already contain the registration transform. Never apply it twice.
    upper_cloud = load_cloud(upper_dir / "registration/scan_registered_camera_mm.ply")
    lower_cloud = load_cloud(lower_dir / "registration/scan_registered_camera_mm.ply")
    camera = load_cloud(lower_dir / "capture/camera_raw_mm.ply")
    if not camera.has_colors():
        raise ValueError("Raw camera cloud has no RGB colors")
    depth = np.asarray(camera.points)[:, 2]
    indices = np.flatnonzero((depth >= min_depth_mm) & (depth <= max_depth_mm))
    if not len(indices):
        raise ValueError("No camera points within the selected depth range")
    camera = camera.select_by_index(indices)
    print(f"Full-head RGB camera: {len(indices):,} points, depth {min_depth_mm:g}-{max_depth_mm:g} mm", flush=True)
    upper_cloud.paint_uniform_color([1.0, 0.55, 0.12])
    lower_cloud.paint_uniform_color([0.10, 0.80, 1.0])
    return upper_cloud, lower_cloud, camera


def show_layers(layers):
    viewer = o3d.visualization.VisualizerWithKeyCallback()
    if not viewer.create_window(TITLE, width=1280, height=900):
        raise RuntimeError("Unable to create the Open3D preview window")
    try:
        # Include the full filtered head in both framing and clipping bounds.
        for cloud in layers:
            viewer.add_geometry(cloud)
        viewer.reset_view_point(True)
        view = viewer.get_view_control()
        view.set_front([0., 0., -1.])
        view.set_up([0., -1., 0.])
        view.set_zoom(0.75)
        initial = view.convert_to_pinhole_camera_parameters()
        options = viewer.get_render_option()
        options.background_color = np.array([0.055, 0.065, 0.085])
        options.point_size = 2.0
        options.point_color_option = o3d.visualization.PointColorOption.Color
        visible = [True, True, True]

        def toggle(index):
            def callback(vis):
                action = vis.remove_geometry if visible[index] else vis.add_geometry
                action(layers[index], reset_bounding_box=False)
                visible[index] = not visible[index]
                print(f"{('Upper', 'Lower', 'Camera')[index]}: {'on' if visible[index] else 'off'}", flush=True)
                return False
            return callback

        def reset(vis):
            vis.get_view_control().convert_from_pinhole_camera_parameters(initial, allow_arbitrary=True)
            return False

        for index, key in enumerate("123"):
            viewer.register_key_callback(ord(key), toggle(index))
        viewer.register_key_callback(ord("R"), reset)
        print("Upper=orange; Lower=cyan; Camera=RGB; coordinates=camera_cv mm\n"
              "Mouse: left-drag rotate, wheel zoom, middle-drag pan.\n"
              "1/2/3: toggle upper/lower/camera; R: full-head view; +/-: point size; Q: close.\n"
              "Existing registration only; accuracy has not been independently validated.", flush=True)
        viewer.run()
    finally:
        viewer.destroy_window()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--upper-dir", type=Path, default=UPPER)
    parser.add_argument("--lower-dir", type=Path, default=LOWER)
    parser.add_argument("--min-depth-mm", type=float, default=70., help="Camera depth minimum (default: 70 mm)")
    parser.add_argument("--max-depth-mm", type=float, default=300., help="Camera depth maximum (default: 300 mm)")
    parser.add_argument("--check-only", action="store_true", help="Validate and load data without opening a window")
    args = parser.parse_args()
    try:
        layers = load_layers(args.upper_dir, args.lower_dir, args.min_depth_mm, args.max_depth_mm)
        if not args.check_only:
            show_layers(layers)
    except (OSError, ValueError, RuntimeError) as exc:
        parser.exit(1, f"Overlay viewer: {exc}\n")


if __name__ == "__main__":
    main()
