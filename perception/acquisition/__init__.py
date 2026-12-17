"""RealSense D405 RGB-D acquisition, ROI cropping and SDK extrinsics."""
from importlib import import_module

__all__ = [
    "RGBDFrame",
    "valid_depth_mask",
    "depth_roi_mask",
    "save_real_capture",
    "recrop_saved_capture",
    "select_roi_from_colors",
    "capture_live_frame",
    "RealSenseCamera",
    "list_devices",
    "read_camera_extrinsics",
]


def __getattr__(name):
    if name not in __all__:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    if name in ("RealSenseCamera", "list_devices"):
        module_name = "realsense"
    elif name == "read_camera_extrinsics":
        module_name = "camera_extrinsics"
    else:
        module_name = "capture"
    value = getattr(import_module(f".{module_name}", __name__), name)
    globals()[name] = value
    return value
