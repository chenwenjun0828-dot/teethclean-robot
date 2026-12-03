"""Shared direction normalization and the physical tool TCP frame identifier."""
import numpy as np

TCP_FRAME_ID = 'shaft_axial_x_radial_y_v1'


def unit(vector):
    vector = np.asarray(vector, float)
    length = np.linalg.norm(vector)
    if not np.isfinite(length) or length < 1e-12:
        raise ValueError('A direction is zero or non-finite')
    return vector / length
