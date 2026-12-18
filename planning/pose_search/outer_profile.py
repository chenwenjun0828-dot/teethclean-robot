"""Session 20261130_162655 sweep offsets in local degrees and mm."""
from copy import copy
import numpy as np
from scipy.interpolate import PchipInterpolator

from .constraints import pose_at

INNER_ANGLES = {'inner_right': (-145.63, -106.25, 23.75),
                'inner_front': (-136.25, -81.25, 8.75),
                'inner_left': (143.75, -101.87, -26.25)}
OUTER_ANGLES = {'outer_left': (-46.87, 46.88, -98.13),
                'outer_front': (-17.5, 5., -18.12),
                'outer_right': (135., -116.88, -60.)}

LEFT_HEIGHT = PchipInterpolator(
    [0,5,6,7,8,8.7,9.4,9.7,10,10.5,11,12,13,15,17,20,22.9,26,31,37,40.1,43,47.5],
    [1.005,1.005,1.4,2.1,5.45,6.29,6.39,6.32,5.48,4.4,3.7,3.3,2.4,1.005,1.005,1.6,2.996,1.5,1.005,1.6,2.995,1.6,1.005])
LEFT_ROTATION = PchipInterpolator(
    [0,5,7.1,7.85,8.75,9.45,9.75,10.3,11,13,16,35,40,44,48],
    [[15,10,15],[0,0,0],[-19,-15,-19],[-19,-15,-19],[-19.8,-19.8,19.8],[-19.8,-19.8,19.8],
     [-16,-16,16],[-6,-3,2],[-5,0,0],[-5,0,0],[0,0,0],[0,0,0],[-15,-19,-12],[0,0,0],[0,0,0]])


FRONT = PchipInterpolator([0, 11, 13.4, 16, 22, 26, 31, 35, 40, 46, 49, 53],
                          [[0, 0, 0], [0, 0, 0], [-10, -5, 5], [0, 0, 0], [0, 0, 0],
                           [0, 10, 5], [0, 10, 5], [0, 10, 5], [0, 10, 5], [5, 10, 5],
                           [5, 15, 10], [5, 15, 10]])


def _nominal(region, s):
    x = 1000*s
    # Reserve 2 micrometres at both bounds for the joint cubic interpolant.
    def offset(fraction, ceiling):
        return 1.002+(ceiling-1.004)*fraction

    def bump(center, width):
        return np.exp(-((x-center)/width)**2)

    if region == 'inner_right':
        return np.zeros(3), 1.005+1.1*bump(8.5, 1.6)
    if region == 'inner_front':
        u = np.clip((x-38)/11, 0., 1.)
        return (np.array([-19.8, 19.8, -4.])*u*u*(3-2*u),
                1.005+.35*bump(13, 1)+3.2*np.exp(-((x-52.9)/3.1)**4))
    if region == 'inner_left':
        return LEFT_ROTATION(x), float(LEFT_HEIGHT(x))

    # Blend the adjacent wrist configurations before leaving the tooth surface.
    if region == 'outer_left':
        return np.array([-5*bump(8, 1.4), 0., 0.]), offset(bump(27.3, 2.6), 3)
    if region == 'outer_front':
        u = np.clip((x-45)/6, 0., 1.)
        blend = u*u*(3-2*u)
        return FRONT(x)*(1-blend)+19.98*blend, offset(bump(51.7, 1.2), 2)
    if region == 'outer_right':
        u = np.clip(1-x/8, 0., 1.)
        return np.array([1., -1., -1.])*19.98*u*u*(3-2*u), offset(max(bump(33, 2.8), bump(53.7, 2.8)), 3)
    raise ValueError(region)


def profile(region, s, base_mm=1.):
    delta, height = _nominal(region, s)
    if base_mm == 1.:
        return delta, height
    # Compress below the regular ceiling only. Blend to the original high
    # excursions with a C1 taper, independent of the hard audit window edges.
    ceiling = (2. if region == 'outer_front' else 3.) - .002
    if not 1 <= base_mm < ceiling-.002:
        raise ValueError(f'Invalid standoff for {region}: {base_mm}')
    fraction = np.clip((height-1.002)/(ceiling-1.002), 0., 1.)
    ratio = (base_mm-1.)/(ceiling-1.002)
    return delta, height+(base_mm-1.)*(1.-fraction)**2/(1.-ratio*fraction)


def profile_1217(region, s, base_mm=1.):
    delta, height = profile(region, s, base_mm)
    if region == 'inner_left':
        x = s*1000
        delta = delta + [5*np.exp(-((x-40)/3)**4), 5*np.exp(-((x-8.8)/3)**4), 0.]
    return delta, height


def target(path, world, cfg, angles, s, offsets=profile):
    delta, height = offsets(cfg.region, s, cfg.standoff_mm)
    local = copy(cfg)
    local.tilt_deg, local.tilt_azimuth_deg, flip = angles+delta
    local.standoff_mm = height
    return pose_at(path.evaluate(s), None, path.normal(s), flip, world, local)


def solve(path, world, cfg, angles, robot, checker, offsets=profile):
    parameters = path.samples(cfg.pose_spacing_mm*.001)
    joints = []
    for s in parameters:
        tcp = target(path, world, cfg, angles, s, offsets)
        seed = joints[-1] if joints else robot.home
        candidates = robot.solutions(tcp, seed)
        if not candidates or (joints and max(abs(candidates[0]-seed)) > cfg.joint_step_rad):
            raise RuntimeError(f'{cfg.region}: no continuous IK at {s*1000} mm')
        q = candidates[0]
        if not cfg.geometry_only:
            check = checker.check(q)
            if not check.valid:
                raise RuntimeError(f'{cfg.region}: {check.pair} at {s*1000} mm')
        joints.append(q)
    return parameters, np.asarray(joints)
