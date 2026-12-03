"""Capture integrity and JSON/point-cloud artifact IO without simulator imports."""
import hashlib
import json
from pathlib import Path
import numpy as np


def file_hash(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024*1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def fingerprint(path):
    path = Path(path).resolve()
    return {'path': str(path), 'sha256': file_hash(path)}


def write_json(path, value):
    def convert(item):
        if isinstance(item, np.ndarray):
            return item.tolist()
        if isinstance(item, np.generic):
            return item.item()
        if isinstance(item, Path):
            return str(item.resolve())
        raise TypeError(type(item).__name__)
    Path(path).write_text(json.dumps(value, default=convert, ensure_ascii=False,
                                    indent=2, allow_nan=False), encoding="utf-8")


def ensure_empty_directory(path):
    path=Path(path).resolve()
    if path.exists() and (not path.is_dir() or any(path.iterdir())):
        raise FileExistsError(f"Output directory is not empty: {path}")
    path.mkdir(parents=True,exist_ok=True)
    return path


def make_cloud(points,colors=None):
    import open3d as o3d
    cloud=o3d.geometry.PointCloud()
    cloud.points=o3d.utility.Vector3dVector(np.asarray(points,float))
    if colors is not None:
        cloud.colors=o3d.utility.Vector3dVector(np.asarray(colors,float))
    return cloud


def save_cloud(path,cloud):
    import open3d as o3d
    if not o3d.io.write_point_cloud(str(path),cloud,write_ascii=False):
        raise OSError(f"Could not write point cloud: {path}")


def load_capture(path):
    from PIL import Image
    path=Path(path).resolve()
    metadata=json.loads((path/"capture_metadata.json").read_text(encoding="utf-8"))
    if metadata.get("data_source") == "realsense":
        required = {"rgb.png", "depth_raw.npy", "depth_m.npy", "valid_mask.npy", "camera_mm.ply"}
        if not required.issubset(metadata["file_hashes"]):
            raise ValueError("Real capture is missing required integrity fingerprints")
        if (metadata.get("units") != "mm" or metadata.get("frame") != "camera_cv"
                or metadata.get("optical_frame") != "depth" or not metadata.get("camera_serial")):
            raise ValueError("Real capture must identify its serial and depth optical frame in mm")
    for name,digest in metadata["file_hashes"].items():
        if Path(name).name != name:
            raise ValueError("Capture artifacts must be local filenames")
        if file_hash(path/name)!=digest:
            raise ValueError(f"Capture file integrity check failed: {name}")
    return {
        "rgb":np.asarray(Image.open(path/"rgb.png").convert("RGB")),
        "depth_m":np.load(path/"depth_m.npy",allow_pickle=False),
        "segmentation":(np.load(path/"segmentation.npy",allow_pickle=False)
                        if "segmentation.npy" in metadata["file_hashes"] else None),
        "valid_mask":np.load(path/"valid_mask.npy",allow_pickle=False),
        "intrinsics":metadata["intrinsics"],"metadata":metadata,"path":path,
    }
