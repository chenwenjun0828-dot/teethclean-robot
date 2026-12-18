"""Offline necessary-condition screen. Never exports trajectories or grants contact."""
import numpy as np

from planning.infrastructure.poses import unit
from planning.pose_search.constraints import gravity_frame, regional_angle_offsets, target_at
from planning.pose_search.continuous import sample_sweep


def tip_frame(checker):
    """Area-weighted major axis and geometric TCP-facing side, not a clinical calibration."""
    transform = np.asarray(checker.contact_manifest['tcp_from_geom_m'])
    triangles = checker.working_vertices[checker.working_faces] @ transform[:3, :3].T + transform[:3, 3]
    a, b, c = triangles.transpose(1, 0, 2)
    weights = np.linalg.norm(np.cross(b-a, c-a), axis=1)
    center = np.average(triangles.mean(axis=1), axis=0, weights=weights)
    x = triangles-center
    # Exact surface second moment, independent of triangle subdivision.
    moment = x.transpose(0, 2, 1) @ x + x.sum(axis=1)[:, :, None]*x.sum(axis=1)[:, None, :]
    values, vectors = np.linalg.eigh(np.average(moment, axis=0, weights=weights))
    if values[-1] <= values[-2] or abs(vectors[:, -1] @ center) < 1e-10:
        raise ValueError('Ambiguous terminal axis')
    axis = -np.sign(vectors[:, -1] @ center)*vectors[:, -1]
    side = unit(axis*(center @ axis)-center)
    return np.column_stack((axis, side, np.cross(axis, side)))


def candidates(path, world, tip):
    s = path.end/2
    n = path.normal(s)
    t = path.evaluate(s, 1)
    t = unit(t-n*(n @ t))
    frame = gravity_frame(-n, world[:3, :3].T @ np.array([0., 0., -1.]))
    for direction in (1, -1):
        for angle in (0, 5, 10):
            a = np.deg2rad(angle)
            u = direction*t*np.cos(a)-n*np.sin(a)
            side = -n*np.cos(a)-direction*t*np.sin(a)
            rotation = np.column_stack((u, side, np.cross(u, side))) @ tip.T
            angles = regional_angle_offsets(rotation, frame, np.zeros(3))
            yield dict(direction=direction, engineering_angle_deg=angle, pose_angles_deg=angles.tolist())


def screen(probe, world, tip, cfg, gamma):
    target, checker = probe.target, probe.checker
    if (cfg.planning_mode != 'continuous' or cfg.check_mode != 'full' or cfg.standoff_mm != 0 or
            cfg.tool_contact_policy() != checker.contact_policy or cfg.region != target.path.record['region']):
        raise ValueError('Target screening requires matching full, continuous zero-offset contact configuration')
    path = target.path
    stations = sample_sweep(path, cfg)
    # Test mandatory poses first. A rejected pose invalidates every branch through it.
    for i in dict.fromkeys([0, len(stations)-1, len(stations)//2, *range(len(stations))]):
        s = stations[i]
        pose = target_at(path, s, gamma, world, cfg)
        info = dict(layer=i, parameter_m=float(s), tooth=target.tooth_at('trace', s))
        if (world[:3, :3].T @ pose[:3, :3] @ checker.tool_center_tcp) @ path.normal(s) <= .001:
            return dict(info, status='tool_center_orientation')
        solutions = checker.robot.solutions(pose)
        if not solutions:
            return dict(info, status='no_ik')
        rejected = []
        actual = []
        for q in solutions:
            axis = checker.robot.fk(q, full=True)[:3, :3] @ tip[:, 0]
            dot = axis @ world[:3, :3] @ path.normal(s)
            actual.append(float(np.degrees(np.arcsin(np.clip(abs(dot), 0., 1.)))))
            result = probe.check(q, 'trace', s)
            if result.valid:
                break
            rejected.append(result.pair)
        else:
            return dict(info, status='collision_or_unverified', reasons=sorted(set(rejected)),
                        rejected_fk_angles_deg=actual)
    return dict(status='needs_full_validation')
