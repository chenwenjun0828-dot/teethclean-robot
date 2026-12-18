"""Stopped exterior handoffs and single-trace audit for mandibular sweeps."""
import numpy as np
from scipy.spatial.transform import Rotation

from planning.infrastructure.audit import audit_motion
from planning.pose_search.constraints import gravity_frame, regional_angle_offsets
from planning.pose_search.outer_profile import profile, target
from .fixed_path import build


# Absolute displacements from each trace endpoint in world mm, not cumulative.
_ANTERIOR = ((-3, 1, 23), (0, -30, 15))
_LEFT = ((8.03794188, -4.55451483, 7.09163492), (14.71013692, -28.58740002, 39.54396214))
INNER_ROUTES = {
    'inner_right': (((-10, -25, 20), (-21.57403331, -41.71163227, 45.03186163)), _ANTERIOR),
    'inner_front': (_ANTERIOR, ((0.17969011, -1.54344121, 11.67899577),
                                (-8.27014265, -30.44214344, 39.34214333))),
    'inner_left': (_LEFT, _LEFT),
}


def inner_route(robot, q, region, endpoint, displacements=None):
    result = []
    for delta in displacements or INNER_ROUTES[region][endpoint]:
        tcp = robot.fk(q)
        tcp[:3, 3] += np.asarray(delta)*.001
        solutions = robot.solutions(tcp, q)
        if not solutions or max(abs(solutions[0]-q)) > .5:
            raise RuntimeError(f'No nearby exterior pose for {region}')
        result.append(solutions[0])
    return result


def offset_limit(region, s):
    if region == 'inner_front' and .049 <= s <= .057:
        return 4.3
    if region == 'inner_left' and .007 <= s <= .013:
        return 6.5
    return 2 if region == 'outer_front' else 3


def exterior(robot, q, normal, distance_mm):
    tcp = robot.fk(q)
    tcp[:3, 3] += normal*distance_mm*.001
    solutions = robot.solutions(tcp, q)
    if not solutions or max(abs(solutions[0]-q)) > .3:
        raise RuntimeError('No nearby exterior pose')
    return solutions[0]


def transition_metrics(points):
    span = np.degrees(np.ptp(points, axis=0))
    travel = np.degrees(abs(np.diff(points, axis=0)).sum(axis=0))
    if not np.isfinite(span).all() or np.any(span > [45]*3+[90]*3):
        raise RuntimeError(f'Excessive handoff span: {span}')
    return dict(span_deg=span, travel_deg=travel)


def audit_inner_transfers(plan, checker):
    """Check the validated monotone free intervals independently of their clock."""
    rows = []
    for k, phase in enumerate(plan.phases):
        if phase == 'trace':
            continue
        check = checker.edge(plan.joints[k], plan.joints[k+1], 0., .0004)
        if not check.valid or not check.clearance_m > 0:
            raise RuntimeError(f'Inner {phase} collision at interval {k}: {check.pair}')
        rows.append(dict(interval=k, phase=str(phase), minimum_clearance_mm=1000*check.clearance_m))
    return dict(step_rad=.0004, intervals=rows)


def validate_cycle(plans, robot, *, inner=False):
    if len(plans) != 3 or not np.allclose([plans[0].joints[0], plans[-1].joints[-1]],
                                         robot.home, rtol=0, atol=1e-8):
        raise ValueError('Expected three sweeps with capture endpoints')
    metrics = []
    for i, plan in enumerate(plans):
        trace = plan.constant_trace
        entry = 1+int(i == 0)+int(inner)
        leave = 2+int(inner)
        if (trace is None or trace.start != entry or trace.end != len(plan.phases)-leave
                or list(plan.phases[:entry]) != ['transfer']*entry
                or list(plan.phases[-leave:]) != ['retreat']*leave or plan.joint_names != robot.joint_names):
            raise ValueError('Unexpected sweep phases')
        # Free intervals must be monotone joint smoothsteps for node spans to be exact.
        for k in [*range(entry), *range(trace.end, len(plan.phases))]:
            expected = plan._smoothstep_coefficients(plan.joints[k], plan.joints[k+1])
            if not np.array_equal(plan.coefficients[k], expected):
                raise ValueError('Changed transfer polynomial')
        if i:
            prev = plans[i-1]
            end, start = prev.sample(prev.duration), plan.sample(0.)
            if (not np.allclose(end['q'], start['q'], atol=1e-8, rtol=0)
                    or any(not np.allclose(s[k], 0., atol=1e-8) for s in (start, end) for k in ('dq','ddq'))):
                raise ValueError('Broken handoff')
            metrics.append(transition_metrics(np.vstack([prev.joints[prev.constant_trace.end:],
                                                          plan.joints[1:entry+1]])))
    return metrics


def timed_sweep(robot, cfg, path, parameters, joints, entry, exit_points):
    if (not np.array_equal(parameters, path.samples(cfg.pose_spacing_mm*.001))
            or len(parameters) != len(joints) or np.any(np.diff(parameters) <= 0)
            or not np.isfinite(joints).all() or abs(np.diff(joints, axis=0)).max() > cfg.joint_step_rad):
        raise ValueError('Incomplete or discontinuous sweep')
    phases = ['transfer']*len(entry)+['trace']*(len(joints)-1)+['retreat']*len(exit_points)
    teeth = [0]*len(entry)+[path.tooth(s) for s in parameters[:-1]]+[0]*len(exit_points)
    return build(np.vstack([*entry, joints, *exit_points]), phases, teeth, robot, cfg)


def audit_sweep(plan, robot, checker, cfg, path, parameters, world, angles, offset_profile=profile):
    audit = audit_motion(plan, robot, checker, cfg)
    if (audit['max_free_tcp_speed_mm_s'] > cfg.transfer_speed_mm_s+1e-5
            or audit['max_trace_tcp_speed_mm_s'] > cfg.speed_mm_s+1e-5):
        raise RuntimeError('TCP speed exceeded')
    trace = plan.constant_trace
    errors = []
    heights = []
    offsets = []
    # Reconstruct the reference parameter on each chord, including its interior.
    for j, (a, b) in enumerate(zip(parameters, parameters[1:])):
        for f in np.linspace(0., 1., 9):
            s = a+f*(b-a)
            u = trace.knots[j]+f*(trace.knots[j+1]-trace.knots[j])
            actual = robot.fk(trace.path(u))
            expected = target(path, world, cfg, angles, s, offset_profile)
            diff = (actual[:3, 3]-expected[:3, 3])*1000
            angle = Rotation.from_matrix(actual[:3, :3].T@expected[:3, :3]).magnitude()
            errors.append([np.linalg.norm(diff), np.degrees(angle)])
            normal = world[:3, :3]@path.normal(s)
            heights.append(offset_profile(cfg.region, s, cfg.standoff_mm)[1]+diff@normal)
            if not 1 <= heights[-1] <= offset_limit(cfg.region, s):
                raise RuntimeError(f'{cfg.region} offset {heights[-1]} mm at {s*1000} mm')
            offsets.append(regional_angle_offsets(actual[:3, :3], gravity_frame(-normal), angles))
    maximum = np.max(errors, axis=0)
    if not np.isfinite(maximum).all() or np.any(maximum > [cfg.interpolation_position_mm,
                                                           cfg.interpolation_angle_deg]):
        raise RuntimeError(f'Trace interpolation error: {maximum}')
    if not np.max(np.abs(offsets)) <= 20:
        raise RuntimeError(f'Profile exceeded: {min(heights)}, {max(heights)}, {np.max(np.abs(offsets))}')
    audit.update(max_error_mm_deg=maximum, normal_offset_mm=[min(heights), max(heights)],
                 max_abs_adjustment_deg=np.max(np.abs(offsets), axis=0))
    return audit
