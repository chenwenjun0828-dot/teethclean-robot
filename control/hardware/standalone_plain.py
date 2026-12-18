"""Paired plain-point input; source bundle verification happens at build time."""
import copy
import hashlib
import json
from pathlib import Path
import time

import numpy as np

from .trajectory_contract import (JointTrajectory, bernstein_bounds, evaluate, quintic, sha256,
                                  unique_json_object)
from .ros_runner import authorization_errors, deployment_errors


PLAIN_CONTRACT = 'ur7e_plain_points_v1'
POINT_FIELDS = ('positions', 'velocities', 'accelerations', 'time_from_start')
SOURCE_HASH_FIELDS = ('trajectory_sha256', 'manifest_sha256', 'export_report_sha256')


def canonical_sha256(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'),
                                     allow_nan=False).encode('utf-8')).hexdigest()


def allocate_output_dir(output, command):
    """Create a fresh non-overlapping output directory even if omitted or already existing."""
    if output is None:
        base = Path.cwd() / (str(command)+'_'+time.strftime('%Y%m%d_%H%M%S'))
    else:
        base = Path(output)
    candidate = base
    suffix = 1
    while True:
        try:
            candidate.mkdir(parents=True, exist_ok=False)
            return candidate
        except FileExistsError:
            candidate = base.parent / (base.name+'_'+str(suffix))
            suffix += 1


class PlainPoints:
    """Plain six-joint quintic trajectory shared by MoveIt and ur_rtde executors."""
    FIELDS = frozenset({'positions', 'velocities', 'accelerations', 'time_from_start'})

    def __init__(self, payload):
        if not isinstance(payload, dict) or set(payload) != {'joint_names', 'points'}:
            raise ValueError('Expected plain joint_names/points JSON')
        self.record = payload
        self.names = payload['joint_names']
        if (not isinstance(self.names, list) or len(self.names) != 6
                or any(not isinstance(n, str) or not n.strip() for n in self.names)
                or len(set(self.names)) != 6):
            raise ValueError('Expected six unique joint names')
        points = payload['points']
        if (not isinstance(points, list) or len(points) < 2
                or any(not isinstance(p, dict) or set(p) != self.FIELDS for p in points)):
            raise ValueError('Expected at least two points with exactly four joint/time fields')
        self.times = np.asarray([p['time_from_start'] for p in points], float)
        self.q, self.v, self.a = [np.asarray([p[k] for p in points], float)
                                  for k in ('positions', 'velocities', 'accelerations')]
        if (self.times.shape != (len(points),) or not np.isfinite(self.times).all()
                or self.times[0] != 0 or np.any(self.times < 0) or np.any(self.times >= 2147483648)
                or np.any(np.diff(np.rint(self.times*1e9).astype(np.int64)) < 1)
                or any(x.shape != (len(points), 6) or not np.isfinite(x).all()
                       for x in (self.q, self.v, self.a))
                or not np.allclose(self.v[[0, -1]], 0, atol=1e-8)
                or not np.allclose(self.a[[0, -1]], 0, atol=1e-8)):
            raise ValueError('Invalid points, nanosecond clock or stopped endpoints')
        self.duration = float(self.times[-1])

    def sample(self, time_s):
        if not np.isfinite(time_s) or not 0 <= time_s <= self.duration:
            raise ValueError('Sample time must be within the trajectory duration')
        i = int(np.clip(np.searchsorted(self.times, time_s, side='right')-1, 0, len(self.times)-2))
        dt = self.times[i+1]-self.times[i]
        c = quintic(self.q[i], self.q[i+1], self.v[i], self.v[i+1], self.a[i], self.a[i+1], dt)
        return evaluate(c, (time_s-self.times[i])/dt, dt)

    def resampled(self, count):
        if count is None:
            return self
        if isinstance(count, bool) or not isinstance(count, int) or count < 2:
            raise ValueError('sample_points must be an integer of at least 2')
        if count-1 > round(self.duration*1e9):
            raise ValueError('sample_points exceeds the nanosecond clock resolution')
        times = np.rint(np.linspace(0., self.duration, count)*1e9)/1e9
        points = []
        for t in times[1:-1]:
            q, v, a = self.sample(float(t))
            points.append(dict(positions=q.tolist(), velocities=v.tolist(),
                               accelerations=a.tolist(), time_from_start=float(t)))
        return type(self)(dict(joint_names=list(self.names), points=[
            copy.deepcopy(self.record['points'][0]), *points,
            copy.deepcopy(self.record['points'][-1])]))

    def retimed(self, factor):
        if isinstance(factor, bool) or not np.isfinite(factor) or factor <= 0:
            raise ValueError('speed_factor must be finite and positive')
        if factor == 1.:
            return self
        payload = copy.deepcopy(self.record)
        with np.errstate(over='raise', invalid='raise'):
            try:
                for p, t, v, a in zip(payload['points'], self.times, self.v, self.a):
                    scaled = t/factor
                    if not np.isfinite(scaled) or scaled >= 2147483648:
                        raise ValueError('Scaled clock exceeds ROS Duration range')
                    p.update(time_from_start=round(scaled*1e9)/1e9,
                             velocities=(v*factor).tolist(), accelerations=(a*factor*factor).tolist())
            except FloatingPointError as error:
                raise ValueError('Scaled derivatives are not finite') from error
        return type(self)(payload)

    def speed_audit(self, limits):
        audit, blockers = {}, []
        for key, derivative in (('velocity', 1), ('acceleration', 2)):
            value = limits.get(key)
            if (not isinstance(value, list) or len(value) != 6 or any(
                    isinstance(x, bool) or not isinstance(x, (int, float)) or not np.isfinite(x) or x <= 0
                    for x in value)):
                blockers.append('missing_joint_'+key+'_limits')
        if blockers:
            return {'passed': False, 'blockers': blockers}
        bounds = {key: np.zeros(6) for key in ('velocity', 'acceleration')}
        with np.errstate(over='raise', invalid='raise', divide='raise'):
            for i, dt in enumerate(np.diff(self.times)):
                c = quintic(self.q[i], self.q[i+1], self.v[i], self.v[i+1], self.a[i], self.a[i+1], dt)
                for key, derivative in (('velocity', 1), ('acceleration', 2)):
                    low, high = bernstein_bounds(c, derivative, dt)
                    bounds[key] = np.maximum(bounds[key], np.maximum(abs(low), abs(high)))
        for key, bound in bounds.items():
            if not np.isfinite(bound).all():
                raise ValueError('Nonfinite continuous speed bounds')
            audit[key+'_bound'] = bound.tolist()
            blockers += ['joint_'+key+'_exceeded.'+self.names[i]
                         for i in range(6) if bound[i] > limits[key][i]]
        return dict(audit, passed=not blockers, blockers=blockers, limits=limits,
                    method='quintic_bernstein_conservative_bounds')

    def reordered(self, target_names):
        if (len(target_names) != 6 or len(set(target_names)) != 6
                or set(self.names) != set(target_names)):
            raise ValueError('Trajectory joints must match expected six UR joints')
        if self.names == list(target_names):
            return self
        order = [self.names.index(name) for name in target_names]
        points = [dict(positions=[p['positions'][i] for i in order],
                       velocities=[p['velocities'][i] for i in order],
                       accelerations=[p['accelerations'][i] for i in order],
                       time_from_start=p['time_from_start']) for p in self.record['points']]
        return type(self)(dict(joint_names=list(target_names), points=points))


class PlainTrajectoryInput:
    """Keep runtime binding checks distinct from original bundle hash checks."""
    def __init__(self, path, config, reference, reference_digest, script_path=None):
        if not isinstance(config, dict) or not isinstance(reference, dict):
            raise ValueError('Plain trajectory requires its paired script configuration and reference')
        self.path = Path(path).resolve()
        self.config = config
        self.reference = reference
        self.reference_digest = reference_digest
        self.script_path = Path(script_path).resolve() if script_path else None
        self.script_digest = sha256(self.script_path) if self.script_path else None
        self.digest = sha256(self.path)
        self.config_digest = canonical_sha256(config)
        self.fingerprints = {
            'trajectory_sha256': self.digest,
            'deployment_sha256': self.config_digest,
            'reference_sha256': reference_digest,
            'input_contract': PLAIN_CONTRACT,
            'source_validation': 'original_bundle_verified_at_build_time',
            'runtime_validation': 'paired_plain_trajectory_and_script_reference',
            'source_fingerprints': reference.get('source_fingerprints'),
        }
        if self.script_digest:
            self.fingerprints['script_sha256'] = self.script_digest

    def unchanged(self):
        if (sha256(self.path) != self.digest
                or canonical_sha256(self.config) != self.config_digest
                or canonical_sha256(self.reference) != self.reference_digest
                or (self.script_path and sha256(self.script_path) != self.script_digest)):
            raise ValueError('plain_input_or_paired_script_changed_before_send')

    def load(self):
        self.unchanged()
        reference = self.reference
        if (reference.get('input_contract') != PLAIN_CONTRACT
                or reference.get('plain_trajectory_sha256') != self.digest):
            raise ValueError('Plain trajectory does not match its paired script reference')
        payload = json.loads(self.path.read_bytes().decode('utf-8'),
                             object_pairs_hook=unique_json_object)
        if not isinstance(payload, dict) or set(payload) != {'joint_names', 'points'}:
            raise ValueError('Plain JSON must contain only joint_names and points')
        points = payload['points']
        if (not isinstance(points, list) or len(points) != reference['points']
                or len(points) != len(reference['tcp_poses'])
                or any(not isinstance(p, dict) or set(p) != set(POINT_FIELDS) for p in points)
                or payload['joint_names'] != reference['record']['joint_names']):
            raise ValueError('Plain point count, joint order or fields do not match reference')
        record = copy.deepcopy(reference['record'])
        record['points'] = [dict(p, tcp_pose=tcp) for p, tcp in zip(points, reference['tcp_poses'])]
        report = copy.deepcopy(reference['export_report'])
        if (record['source'] != report['source']
                or report['trajectory_sha256'] != reference['source_fingerprints']['trajectory_sha256']
                or report['manifest_sha256'] != reference['source_fingerprints']['manifest_sha256']):
            raise ValueError('Paired reference source facts differ')
        curve = JointTrajectory(record)
        self.unchanged()
        return curve, report, self.config

    def deployment_errors(self, config, curve, report, *, require_authorization=True):
        missing = deployment_errors(config, self.path, curve, report, require_authorization=False)
        # Original hashes are retained as source history, never compared with new bytes.
        authorization = config.get('authorization', {})
        for key in SOURCE_HASH_FIELDS:
            if authorization.get(key) != self.reference['source_fingerprints'][key]:
                missing.append('authorization.source_history.'+key)
        if require_authorization:
            expected = {'input_contract': PLAIN_CONTRACT, 'plain_trajectory_sha256': self.digest,
                        'reference_sha256': self.reference_digest}
            for key, value in expected.items():
                if authorization.get(key) != value:
                    missing.append('authorization.'+key)
            missing += authorization_errors(authorization)
        return missing
