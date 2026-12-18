"""Refine conservative controller bounds without changing the source clock."""
import numpy as np
from scipy.spatial.transform import Rotation

from .moveit_runtime import MoveItPoints
from .standalone_plain import POINT_FIELDS, PlainPoints
from .trajectory_contract import JointTrajectory, UR_JOINTS, bernstein_bounds


def audit_rates(curve, limits):
    payload = dict(joint_names=curve.names, points=[{k: p[k] for k in POINT_FIELDS}
                                                  for p in curve.record['points']])
    move = MoveItPoints(payload)
    rtde = PlainPoints(payload).reordered(UR_JOINTS)
    if move.names != rtde.names or any(not np.array_equal(getattr(move, k), getattr(rtde, k))
                                      for k in ('times', 'q', 'v', 'a')):
        raise ValueError('Different MoveIt and ur_rtde inputs')
    return rtde.speed_audit(limits)


def refine_rates(original, limits, robot, inverse):
    curve = original
    for depth in range(6):
        audit = audit_rates(curve, limits)
        if audit['passed']:
            return curve, dict(audit, added_nodes=len(curve.times)-len(original.times), rounds=depth)
        if depth == 5 or not any(reason.startswith('joint_acceleration_exceeded.')
                                 for reason in audit['blockers']):
            break
        rows = curve.record['points']
        points = []
        for i, dt in enumerate(np.diff(curve.times)):
            points.append(rows[i])
            low, high = bernstein_bounds(curve.coefficients[i], 2, dt)
            if np.all(np.maximum(abs(low), abs(high)) <= limits['acceleration']):
                continue
            start, end = map(int, np.rint(curve.times[i:i+2]*1e9))
            if end-start < 2:
                raise ValueError('Cannot subdivide below one nanosecond')
            t = ((start+end)//2)/1e9
            q, v, a, _, _ = original.sample(t)
            pose = robot.fk(q[inverse], full=True)
            tcp = np.r_[pose[:3, 3], Rotation.from_matrix(pose[:3, :3]).as_quat()]
            points.append(dict(positions=q.tolist(), velocities=v.tolist(), accelerations=a.tolist(),
                               time_from_start=t, tcp_pose=tcp.tolist()))
        points.append(rows[-1])
        curve = JointTrajectory(dict(curve.record, points=points))
    raise ValueError('Cycle requires offline retiming and revalidation: '+str(audit['blockers']))
