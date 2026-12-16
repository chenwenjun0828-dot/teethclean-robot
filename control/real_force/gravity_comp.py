"""Three-axis force gravity model in N. R_A_B maps vectors from B to A.

g_world is the LOAD FORCE in robot base coordinates, not acceleration and not
planning_world. Torque/centre-of-mass compensation is intentionally absent.
"""
import json
import os
from pathlib import Path
import tempfile

import numpy as np

GRAVITY_M_S2 = 9.80665


def rotation_matrix(value, name='rotation'):
    matrix = np.asarray(value, dtype=float)
    if (matrix.shape != (3, 3) or not np.isfinite(matrix).all()
            or not np.allclose(matrix.T@matrix, np.eye(3), rtol=0, atol=1e-8)
            or not np.isclose(np.linalg.det(matrix), 1., rtol=0, atol=1e-8)):
        raise ValueError(name+' must be a finite SO(3) matrix')
    return matrix.copy()


def force_vector(value, name='force'):
    vector = np.asarray(value, dtype=float)
    if vector.shape != (3,) or not np.isfinite(vector).all():
        raise ValueError(name+' must contain three finite values')
    return vector.copy()


def save_json(path, record):
    """Atomically publish a calibration/diagnostic record, never overwrite."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    payload = json.dumps(record, ensure_ascii=False, indent=2, allow_nan=False)+'\n'
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent,
                                         prefix='.gravity-', delete=False) as stream:
            temporary = Path(stream.name)
            stream.write(payload)
            stream.flush()
            os.fsync(stream.fileno())
        # Same-directory hard link is an atomic create-if-absent, avoiding the
        # existence-check / replace race that could overwrite someone else's data.
        os.link(temporary, path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


class GravityCompensator:
    SCHEMA = 'ur7e_force_gravity_v1'

    def __init__(self, force_bias_sensor=None, *, g_world=None, mass_kg=None,
                 R_flange_sensor=None, filter_order=0, cutoff_hz=10., deadband_N=0.):
        self.force_bias_sensor = force_vector(np.zeros(3) if force_bias_sensor is None else force_bias_sensor)
        if mass_kg is not None and (not np.isfinite(mass_kg) or mass_kg < 0):
            raise ValueError('mass_kg must be finite and nonnegative')
        self.g_world = force_vector([0., 0., -(mass_kg or 0.)*GRAVITY_M_S2] if g_world is None else g_world)
        mass = float(np.linalg.norm(self.g_world)/GRAVITY_M_S2)
        if not np.isfinite(mass) or (mass_kg is not None and not np.isclose(mass, mass_kg, rtol=1e-8, atol=1e-10)):
            raise ValueError('mass_kg and g_world are inconsistent')
        self.R_flange_sensor = rotation_matrix(np.eye(3) if R_flange_sensor is None else R_flange_sensor)
        if (isinstance(filter_order, bool) or filter_order not in (0, 1, 2)
                or not np.isfinite([cutoff_hz, deadband_N]).all()
                or cutoff_hz <= 0 or deadband_N < 0):
            raise ValueError('Invalid filter order, cutoff or deadband')
        self.filter_order = int(filter_order)
        self.cutoff_hz, self.deadband_N = float(cutoff_hz), float(deadband_N)
        self.reset_filter()

    @property
    def mass_kg(self):
        return float(np.linalg.norm(self.g_world)/GRAVITY_M_S2)

    def reset_filter(self):
        self._filter_state = None

    def fit_from_samples(self, rotations_base_sensor, raw_forces_sensor):
        rotations = np.asarray(rotations_base_sensor, dtype=float)
        forces = np.asarray(raw_forces_sensor, dtype=float)
        if (rotations.ndim != 3 or rotations.shape[1:] != (3, 3) or len(rotations) < 6
                or forces.shape != (len(rotations), 3) or not np.isfinite(forces).all()):
            raise ValueError('Need at least six paired finite rotations/force vectors')
        distinct = []
        for matrix in rotations:
            rotation_matrix(matrix)
            if not any(np.allclose(matrix, other, rtol=0, atol=1e-8) for other in distinct):
                distinct.append(matrix)
        if len(distinct) < 6:
            raise ValueError('Need at least six different static orientations')
        design = np.vstack([np.column_stack([np.eye(3), matrix.T]) for matrix in rotations])
        parameters, _, rank, singular = np.linalg.lstsq(design, forces.reshape(-1), rcond=None)
        condition = float(singular[0]/singular[-1]) if singular[-1] > 0 else float('inf')
        if rank != 6 or condition > 1e6 or not np.isfinite(parameters).all():
            raise ValueError('Gravity calibration is rank deficient or ill conditioned')
        residuals = forces-(design@parameters).reshape(-1, 3)
        self.force_bias_sensor = parameters[:3].copy()
        self.g_world = parameters[3:].copy()
        self.reset_filter()
        return {'residual_vectors_N': residuals.tolist(),
                'residuals_N': np.linalg.norm(residuals, axis=1).tolist(),
                'rms_N': float(np.sqrt(np.mean(np.sum(residuals**2, axis=1)))),
                'condition_number': condition, 'mass_kg': self.mass_kg}

    def compensate(self, raw_force_sensor, R_base_sensor, dt=None):
        raw = force_vector(raw_force_sensor)
        rotation = rotation_matrix(R_base_sensor)
        if self.filter_order and (dt is None or not np.isfinite(dt) or dt <= 0):
            raise ValueError('Positive finite dt is required when filtering is enabled')
        external = rotation@(raw-self.force_bias_sensor-rotation.T@self.g_world)
        if not np.isfinite(external).all():
            raise ValueError('Compensation overflow')
        if self.filter_order:
            if self._filter_state is None:
                self._filter_state = [external.copy() for _ in range(self.filter_order)]
            alpha = -np.expm1(-2*np.pi*self.cutoff_hz*dt)
            for index in range(self.filter_order):
                self._filter_state[index] += alpha*(external-self._filter_state[index])
                external = self._filter_state[index].copy()
        magnitude = float(np.linalg.norm(external))
        if not np.isfinite(magnitude):
            raise ValueError('External force magnitude overflow')
        return np.zeros(3) if magnitude <= self.deadband_N else external*(1-self.deadband_N/magnitude)

    def save(self, path):
        save_json(path, {'schema': self.SCHEMA, 'force_unit': 'N', 'frame': 'robot_base',
                         'force_bias_sensor': self.force_bias_sensor.tolist(),
                         'g_world': self.g_world.tolist(), 'mass_kg': self.mass_kg,
                         'R_flange_sensor': self.R_flange_sensor.tolist(),
                         'filter_order': self.filter_order, 'cutoff_hz': self.cutoff_hz,
                         'deadband_N': self.deadband_N})

    @classmethod
    def load(cls, path):
        record = json.loads(Path(path).read_text(encoding='utf-8'))
        if (record.get('schema') != cls.SCHEMA or record.get('force_unit') != 'N'
                or record.get('frame') != 'robot_base'):
            raise ValueError('Unsupported gravity calibration schema, units or frame')
        required = ('force_bias_sensor', 'g_world', 'mass_kg', 'R_flange_sensor',
                    'filter_order', 'cutoff_hz', 'deadband_N')
        if any(key not in record for key in required):
            raise ValueError('Incomplete gravity calibration')
        return cls(**{key: record[key] for key in required})
