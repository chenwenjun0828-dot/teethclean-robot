"""Rigid transform validation; callers specify numerical tolerances and units."""
import numpy as np


def validate_transform(value, *, rotation_atol=1e-8, determinant_atol=1e-8,
                       bottom_atol=1e-8, rtol=1e-5):
    """Return a finite proper 4x4 transform without correcting its values.

    Translation units and frame direction belong to the calling interface.
    ``rtol`` applies to all comparisons; the other tolerances are absolute.
    """
    value = np.asarray(value, dtype=float)
    if value.shape != (4, 4) or not np.isfinite(value).all():
        raise ValueError('Transform must be a finite 4x4 matrix')
    if not np.allclose(value[3], [0, 0, 0, 1], atol=bottom_atol, rtol=rtol):
        raise ValueError('Invalid homogeneous transform bottom row')
    rotation = value[:3, :3]
    if (not np.allclose(rotation.T @ rotation, np.eye(3), atol=rotation_atol, rtol=rtol)
            or not np.isclose(np.linalg.det(rotation), 1., atol=determinant_atol, rtol=rtol)):
        raise ValueError('Transform must contain a proper rotation, without scale')
    return value
