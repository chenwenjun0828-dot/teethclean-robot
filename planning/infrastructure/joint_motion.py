"""Actual unwrapped joint ranges and total variation over polynomial motion."""
import numpy as np


def audit_joint_motion(plan, cfg):
    span_limit = cfg.joint_span_limit_deg
    travel_limit = cfg.joint_travel_limit_deg
    if span_limit is None and travel_limit is None:
        return {'enabled': False}
    low = np.full(len(plan.joint_names), np.inf)
    high = np.full(len(plan.joint_names), -np.inf)
    travel = np.zeros(len(plan.joint_names))
    trace = plan.constant_trace
    for i in range(len(plan.phases)):
        if trace is not None and trace.start <= i < trace.end:
            j = i-trace.start
            width = trace.knots[j+1]-trace.knots[j]
            c = trace.path.c[::-1, j]*width**np.arange(4)[:, None]
        else:
            c = plan.polynomial(i)
        for j, column in enumerate(c.T):
            derivative = np.polynomial.polynomial.polyder(column)
            roots = np.polynomial.polynomial.polyroots(derivative)
            points = np.r_[0., sorted(float(r.real) for r in roots
                                     if abs(r.imag) < 1e-8 and 0 < r.real < 1), 1.]
            values = np.polynomial.polynomial.polyval(points, column)
            if not np.isfinite(values).all():
                raise RuntimeError('Nonfinite continuous joint motion')
            low[j] = min(low[j], float(values.min()))
            high[j] = max(high[j], float(values.max()))
            travel[j] += np.sum(abs(np.diff(values)))
    span, travel = np.degrees(high-low), np.degrees(travel)
    if ((span_limit is not None and np.any(span > span_limit+1e-8)) or
            (travel_limit is not None and np.any(travel >= travel_limit-1e-8))):
        raise RuntimeError(f'Complete-cycle joint winding limits exceeded: span_deg={span.tolist()}, '
                           f'travel_deg={travel.tolist()}')
    return {'enabled': True, 'passed': True, 'joint_names': list(plan.joint_names),
            'span_deg': span.tolist(), 'total_travel_deg': travel.tolist(),
            'span_limit_deg': span_limit, 'strict_travel_limit_deg': travel_limit,
            'method': 'polynomial derivative roots; monotone trace clock', 'scope': 'complete_cycle'}
