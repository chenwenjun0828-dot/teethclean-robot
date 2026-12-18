"""Timed 1217 lower-jaw diagnostics. No hardware or full-scene authorization."""
import numpy as np

from perception.sessions import load_session_region
from planning.cycle_config import SIDES, region_config
from planning.infrastructure.collision import MandibularDiagnosticChecker
from planning.infrastructure.robot import Robot
from planning.pose_search.outer_profile import solve, target, profile_1217
from planning.session import build_session_simulation
from .outer_sweep import INNER_ROUTES, audit_sweep, exterior, inner_route, timed_sweep


def connect(checker, nodes, cfg):
    robot = checker.robot
    gap = cfg.clearance_mm*.001
    def valid(a, b, step=cfg.sweep_step_rad):
        return checker.edge(a, b, gap, step).valid

    def detour(a, b):
        for magnitude in (.05, .1, .2, .35, .5, .7):
            for axis in (1, 2, 0, 3, 4, 5):
                for sign in (1, -1):
                    for fraction in (.8, .2, .5):
                        q = a+fraction*(b-a)
                        q[axis] += sign*magnitude
                        if np.any(q > robot.upper) or np.any(q < robot.lower):
                            continue
                        if valid(a, q, .01) and valid(q, b, .01) and valid(a, q) and valid(q, b):
                            return q
        raise RuntimeError('No sampled collision-free transfer')

    result = [nodes[0]]
    for a, b in zip(nodes, nodes[1:]):
        if not valid(a, b):
            result.append(detour(a, b))
        result.append(b)
    return result


def exterior_nodes(robot, region, q, normal, endpoint):
    if region in INNER_ROUTES:
        route = INNER_ROUTES[region][endpoint]
        if region == 'inner_right' and endpoint == 0:
            route = ((-10, -20, 18), route[1])
        return inner_route(robot, q, region, endpoint, route)
    index = list(SIDES['outer']).index(region)+endpoint
    return [exterior(robot, q, normal, (20, 30, 20, 20)[index])]


def prepare(root, tcp, params, region):
    if root.name != '20261217_231538':
        raise ValueError('Offsets require the 1217 mandibular session')
    data, model, state, _, jaws, session = build_session_simulation(root, region=region, tcp_flange_mm=tcp)
    robot = Robot(model, state)
    checker = MandibularDiagnosticChecker(robot, jaws)
    world = jaws['mandibular']
    path = data.prepared.reference
    cfg = region_config(params, region)
    angles = params['regions'][region]['pose_angles_deg']
    ss, qs = solve(path, world, cfg, angles, robot, checker, profile_1217)
    entry = exterior_nodes(robot, region, qs[0], world[:3,:3]@path.normal(0.), 0)[::-1]
    leave = exterior_nodes(robot, region, qs[-1], world[:3,:3]@path.normal(path.end), 1)
    names = list(SIDES[params['side']])
    index = names.index(region)
    end = robot.home
    if index < 2:
        nxt = names[index+1]
        ref = load_session_region(root, region=nxt).prepared.reference
        pose = target(ref, world, region_config(params, nxt), params['regions'][nxt]['pose_angles_deg'],
                      0., profile_1217)
        solutions = robot.solutions(pose, robot.home)
        if not solutions:
            raise ValueError('Missing next entry IK: '+nxt)
        end = exterior_nodes(robot, nxt, solutions[0], world[:3,:3]@ref.normal(0.), 0)[-1]
    print(region, len(ss), 'IK nodes', flush=True)

    def plans():
        for solo in (True, False):
            start = [robot.home] if solo or index == 0 else []
            stop = robot.home if solo else end
            before = connect(checker, start+entry+[qs[0]], cfg)[:-1]
            after = connect(checker, [qs[-1]]+leave+[stop], cfg)[1:]
            plan = timed_sweep(robot, cfg, path, ss, qs, before, after)
            audit = audit_sweep(plan, robot, checker, cfg, path, ss, world, angles, profile_1217)
            audit.update(collision_scope=checker.mode, trace_nodes=len(ss))
            yield ('independent' if solo else 'cycle'), plan, audit

    return session, model, state, checker, plans()
