"""Independent replay of exported trace references and full motion timing."""
import numpy as np


def audit_motion(trajectory, robot, checker, cfg):
    """Validate the polynomial actually executed, including its interior extrema."""
    geometry_only = getattr(cfg, 'geometry_only', False)
    contact_policy = getattr(checker, 'contact_policy', None)
    working_minimum = np.inf
    working_verified = True
    minimum, samples, max_speed, max_angular, max_free_speed = np.inf, 0, 0., 0., 0.
    import mujoco
    from .posture import ArmPosture
    posture = ArmPosture(robot, cfg)
    posture_minimum, posture_samples, posture_minimum_time = np.inf, 0, None
    trace = trajectory.constant_trace
    if trace is not None:
        trace_duration = trajectory.times[trace.end]-trajectory.times[trace.start]
    jacp, jacr = np.zeros((3, robot.model.nv)), np.zeros((3, robot.model.nv))
    for i in range(len(trajectory.phases)):
        lo, hi = trajectory.position_bounds(i)
        if np.any(lo < robot.lower) or np.any(hi > robot.upper):
            raise RuntimeError('Continuous trajectory exceeds joint limits')
        for t in trajectory.interval_times(i, cfg.sweep_step_rad):
            state = trajectory.sample(t)
            # Geometry-only runs still replay the whole executed curve; they
            # just never ask the (absent) collision checker anything.
            if not geometry_only:
                check = checker.check(state['q'], cfg.clearance_mm*.001)
                minimum = min(minimum, check.clearance_m); samples += 1
                if not check.valid:
                    raise RuntimeError(f'Continuous trajectory collision at {t:.9f} s ({state["phase"]}): '+check.pair)
                if contact_policy is not None:
                    working_verified = working_verified and check.contact_verified
                    if not check.contact_verified:
                        raise RuntimeError('Continuous trajectory contact_unverifiable: '+check.pair)
                    if check.working_gap_m is not None:
                        working_minimum = min(working_minimum, check.working_gap_m)
            robot.fk(state['q'], full=True)
            if posture.enabled:
                margin = posture.margin(data=robot.verify_data)
                if margin <= 0.:
                    raise RuntimeError(f'arm_posture_elbow_up failed at {t:.9f} s '
                                       f'({state["phase"]}): margin_m={margin:.12g}')
                if margin < posture_minimum:
                    posture_minimum, posture_minimum_time = margin, float(t)
                posture_samples += 1
            mujoco.mj_jacSite(robot.model, robot.verify_data, jacp, jacr, robot.site)
            angular = np.degrees(np.linalg.norm(jacr[:, robot.dadr]@state['dq']))
            max_angular = max(max_angular, angular)
            speed = float(np.linalg.norm(jacp[:, robot.dadr]@state['dq'])*1000)
            if state['phase'] in ('trace', 'surface_transfer'):
                max_speed = max(max_speed, speed)
            else:
                max_free_speed = max(max_free_speed, speed)
    limits = trajectory.limits()
    if (limits['max_joint_speed_rad_s'] > cfg.joint_speed_rad_s+1e-8
            or limits['max_joint_accel_rad_s2'] > cfg.joint_accel_rad_s2+1e-8
            or limits['tcp_angular_speed_bound_deg_s'] > cfg.orientation_speed_deg_s+1e-8):
        raise RuntimeError('Continuous trajectory rate limits exceeded')
    report = {'passed': True, 'actual_time_interpolant': True, 'samples': samples,
            'collision_checked': not geometry_only,
            'minimum_clearance_mm': None if geometry_only or getattr(cfg, 'self_collision_only', False) else float(minimum*1000),
            'max_trace_tcp_speed_mm_s': float(max_speed), 'max_tcp_angular_speed_deg_s': float(max_angular),
            'max_free_tcp_speed_mm_s': float(max_free_speed),
            'sweep_max_joint_step_rad': cfg.sweep_step_rad}
    if contact_policy is not None and not geometry_only:
        report.update(working_contact_verified=working_verified,
                      minimum_working_gap_mm=float(working_minimum*1000) if np.isfinite(working_minimum) else None,
                      nonworking_clearance_mm=contact_policy.nonworking_clearance_mm,
                      clearance_scope='nonworking_parts_only')
    if getattr(cfg, 'self_collision_only', False):
        report.update(collision_scope='robot_self', self_collision_verified=True,
                      dental_clearance_verified=False, clearance_measured=False,
                      collision_backend='MuJoCo active collision proxies and existing masks')
    report['arm_posture_audit'] = dict(posture.report(posture_minimum, posture_samples),
                                      minimum_height_time_s=posture_minimum_time)
    from .joint_motion import audit_joint_motion
    report['joint_motion_audit'] = audit_joint_motion(trajectory, cfg)
    if trace is not None and trace.version == 2:
        report['speed_profile'] = {'mode': 'local', 'solver': 'TOPPRA/ECOS',
                                  'path_length_mm': trace.length*1000,
                                  'minimum_certified_trace_duration_s': trace.minimum_duration_s,
                                  'trace_duration_s': trace_duration,
                                  'rate_bounds_method': 'Bernstein bounds on fixed Q(u) composed with C2 scalar clock'}
    return report
