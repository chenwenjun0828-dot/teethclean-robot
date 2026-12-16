"""Offline timed q (rad) / optional TCP (m, quaternion xyzw) sampling.

No FK, IK, trajectory execution authorization or source-verification bypass.
Slices retain the original interpolation rather than fitting new boundary data.
"""
import json
from pathlib import Path

import numpy as np

from control.hardware.trajectory_contract import UNITS, SCHEMA, quintic, evaluate, unique_json_object


def _pose_between(a, b, u):
    result = (1-u)*a + u*b
    qa, qb = a[3:], b[3:].copy()
    dot = float(qa@qb)
    if dot < 0:
        qb = -qb
        dot = -dot
    dot = np.clip(dot, 0., 1.)
    if dot > .9995:
        q = (1-u)*qa+u*qb
    else:
        angle = np.arccos(dot)
        q = (np.sin((1-u)*angle)*qa+np.sin(u*angle)*qb)/np.sin(angle)
    result[3:] = q/np.linalg.norm(q)
    return result


class TrajectoryLoader:
    def __init__(self, path, *, z_offset_m=0.):
        path = Path(path)
        if path.is_dir():
            path = path/'trajectory.json'
        record = json.loads(path.read_text(encoding='utf-8'), object_pairs_hook=unique_json_object)
        if not isinstance(record, dict):
            raise ValueError('Trajectory must be a JSON object')
        if 'schema' in record and record['schema'] != SCHEMA:
            raise ValueError('Unsupported trajectory schema')
        if 'units' in record and record['units'] != UNITS:
            raise ValueError('Unsupported trajectory units (expected rad, s, m, xyzw)')
        if 'schema' in record and ('units' not in record
                                   or record.get('tcp_reference_frame') != 'planning_world'):
            raise ValueError('Full export requires SI units and planning_world TCP reference')
        self.source_path = path.resolve()
        self.tcp_reference_frame = record.get('tcp_reference_frame')
        self.joint_names = tuple(record.get('joint_names', ()))
        if (len(self.joint_names) != 6 or any(not isinstance(n, str) or not n for n in self.joint_names)
                or len(set(self.joint_names)) != 6):
            raise ValueError('Expected six unique joint names')
        points = record.get('points')
        if not isinstance(points, list) or len(points) < 2 or any(not isinstance(p, dict) for p in points):
            raise ValueError('Expected at least two trajectory points')
        n = len(points)

        def array(key, shape, optional=False):
            present = [key in p for p in points]
            if optional and not any(present):
                return None
            if not all(present):
                raise ValueError('Missing or partial '+key)
            try:
                value = np.asarray([p[key] for p in points], dtype=float)
            except (TypeError, ValueError) as exc:
                raise ValueError('Malformed '+key) from exc
            if value.shape != shape or not np.isfinite(value).all():
                raise ValueError('Invalid shape or nonfinite '+key)
            value.setflags(write=False)
            return value

        self._times = array('time_from_start', (n,))
        if self._times[0] < 0 or np.any(np.diff(self._times) <= 0):
            raise ValueError('Trajectory times must be nonnegative and strictly increasing')
        self._q = array('positions', (n, 6))
        v = array('velocities', (n, 6), optional=True)
        a = array('accelerations', (n, 6), optional=True)
        if (v is None) != (a is None):
            raise ValueError('Quintic derivatives require both velocities and accelerations')
        self._tcp = array('tcp_pose', (n, 7), optional=True)
        if self._tcp is not None and not np.allclose(np.linalg.norm(self._tcp[:, 3:], axis=1),
                                                                    1., rtol=0., atol=1e-8):
            raise ValueError('TCP quaternions must be normalized xyzw')
        if not np.isfinite(z_offset_m):
            raise ValueError('z_offset_m must be finite')
        if z_offset_m != 0 and self._tcp is None:
            raise ValueError('Cannot apply Cartesian z_offset_m: trajectory has no tcp_pose')
        self.z_offset_m = float(z_offset_m)
        self._coefficients = tuple(quintic(self._q[i], self._q[i+1],
                                          np.zeros(6) if v is None else v[i],
                                          np.zeros(6) if v is None else v[i+1],
                                          np.zeros(6) if a is None else a[i],
                                          np.zeros(6) if a is None else a[i+1], dt)
                                   for i, dt in enumerate(np.diff(self._times)))
        self.source_start_s = float(self._times[0])
        self.duration = float(self._times[-1]-self._times[0])

    @property
    def times(self):
        """Local boundary/internal knot times in seconds, returned as a copy."""
        interior = self._times[(self._times > self.source_start_s) &
                               (self._times < self.source_start_s+self.duration)]
        return np.r_[0., interior-self.source_start_s, self.duration]

    def slice(self, start_s, end_s):
        if (not np.isfinite([start_s, end_s]).all()
                or not 0 <= start_s < end_s <= self.duration):
            raise ValueError('Slice must satisfy 0 <= start_s < end_s <= duration')
        # Immutable curve arrays/coefficients are shared, preserving exact source
        # polynomials and TCP parameterization even when a cut is inside a segment.
        view = object.__new__(type(self))
        view.__dict__ = self.__dict__.copy()
        view.source_start_s += float(start_s)
        view.duration = float(end_s-start_s)
        return view

    def sample(self, t, interpolation='linear'):
        if not np.isfinite(t) or not 0 <= t <= self.duration:
            raise ValueError('Virtual time outside trajectory interval')
        if interpolation not in ('linear', 'quintic'):
            raise ValueError('interpolation must be linear or quintic')
        source_t = self.source_start_s+float(t)
        i = int(np.clip(np.searchsorted(self._times, source_t, side='right')-1,
                        0, len(self._times)-2))
        dt = self._times[i+1]-self._times[i]
        u = float(np.clip((source_t-self._times[i])/dt, 0., 1.))
        if interpolation == 'linear':
            q = (1-u)*self._q[i]+u*self._q[i+1]
            progress = u
        else:
            q = evaluate(self._coefficients[i], u, dt)[0]
            progress = u**3*(10.-15.*u+6.*u*u)
        pose = None
        if self._tcp is not None:
            pose = _pose_between(self._tcp[i], self._tcp[i+1], progress)
            pose[2] += self.z_offset_m
        return {'time_s': float(t), 'source_time_s': source_t,
                'positions': q.copy(), 'tcp_pose': pose}
