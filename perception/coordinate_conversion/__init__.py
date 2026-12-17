"""Offline UR7e nominal FK, eye-on-hand coordinate chain and optical session assembly."""
from importlib import import_module

__all__ = [
    "fk",
    "dh_fk",
    "calculate_fk",
    "MODES",
    "select_handeye_chain",
    "project_rigid_transform",
    "convert",
    "export_jaw",
    "build_session",
    "publish_session_copy",
]


def __getattr__(name):
    if name not in __all__:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    if name in ("fk", "dh_fk"):
        return getattr(import_module(".ur7e_fk", __name__), name)
    if name == "calculate_fk":
        return getattr(import_module(".ur7e_fk", __name__), "calculate")
    if name in ("MODES", "select_handeye_chain"):
        return getattr(import_module(".handeye_frames", __name__), name)
    if name in ("project_rigid_transform", "convert"):
        return getattr(import_module(".convert_points", __name__), name)
    if name == "export_jaw":
        return getattr(import_module(".export_regions", __name__), name)
    return getattr(import_module(".session_builder", __name__), name)
