"""Saved tooth-instance prediction validation and connected-component cleanup."""

from .algorithm import (
    clean_instances,
    face_neighbours,
    load_prediction,
)

__all__ = [
    'clean_instances',
    'face_neighbours',
    'load_prediction',
]
