"""Existing camera/registration configuration and jaw selection conventions."""
import json
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
JAWS = ("mandibular", "maxillary")


def jaw_names(jaw):
    if jaw == "both":
        return JAWS
    if jaw not in JAWS:
        raise ValueError("Unknown jaw")
    return (jaw,)


def load_config(path=None):
    path = Path(path) if path else PROJECT_ROOT/"config/global_camera_registration.json"
    if not path.is_absolute():
        path = PROJECT_ROOT/path
    config = json.loads(path.read_text(encoding="utf-8-sig"))
    keys = ("model","mandibular_mesh","maxillary_mesh","mandibular_line","maxillary_line")
    if config.get("data_source") == "realsense":
        keys = tuple(key for key in keys if key != "model" and config.get(key))
    for key in keys:
        asset = Path(config[key])
        config[key] = str(asset if asset.is_absolute() else PROJECT_ROOT/asset)
        if not Path(config[key]).is_file():
            raise FileNotFoundError(config[key])
    config["config_path"] = str(path.resolve())
    return config
