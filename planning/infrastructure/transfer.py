"""Cartesian IK connections and adapters for the selected entry/return policy."""
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from .robot import rotation_error
from .posture import ArmPosture


def straight_tcp_motion(robot, checker, start_q, target, cfg, *, target_q=None, refinement=1):
    from planning.pose_search.continuous import whole_path_search
    posture = ArmPosture(robot, cfg)
    start = robot.fk(start_q)
    distance = np.linalg.norm(target[:3, 3]-start[:3, 3])
    angle = np.linalg.norm(rotation_error(target[:3, :3], start[:3, :3]))
    count = refinement*max(2, int(np.ceil(distance/.001)), int(np.ceil(angle/np.deg2rad(3))))
    interpolation = Slerp([0, 1], Rotation.from_matrix([start[:3, :3], target[:3, :3]]))
    nodes = [[{'q': np.array(start_q, float), 'pose': start}]]
    for fraction in np.linspace(0, 1, count+1)[1:]:
        pose = np.eye(4)
        pose[:3, 3] = (1-fraction)*start[:3, 3]+fraction*target[:3, 3]
        pose[:3, :3] = interpolation(fraction).as_matrix()
        seed = start_q if target_q is None else (1-fraction)*start_q+fraction*target_q
        bank = ([np.array(target_q, float)] if target_q is not None and fraction == 1.
                else robot.solutions(pose, seed))
        nodes.append([{'q': q, 'pose': pose} for q in bank])
    def node_valid(node):
        q = node['q']
        valid, reason = posture.check(q)
        if not valid:
            return valid, reason
        if np.any(q < robot.lower) or np.any(q > robot.upper):
            return False, 'joint_limits'
        actual = robot.fk(q)
        if (np.linalg.norm(actual[:3, 3]-node['pose'][:3, 3])*1000 > cfg.interpolation_position_mm
                or np.degrees(np.linalg.norm(rotation_error(node['pose'][:3, :3], actual[:3, :3])))
                > cfg.interpolation_angle_deg):
            return False, 'endpoint_pose_mismatch'
        if cfg.geometry_only:
            return True, ''
        result = checker.check(q, cfg.clearance_mm*.001)
        return result.valid, result.pair
    def edge_valid(a, b):
        valid, reason = posture.edge(a['q'], b['q'])
        if not valid:
            return valid, reason
        if cfg.geometry_only:
            return True, ''
        result = checker.edge(a['q'], b['q'], cfg.clearance_mm*.001, cfg.sweep_step_rad)
        return result.valid, result.pair
    selected = whole_path_search(nodes, cfg, edge_valid, start_q, node_valid)
    return [node['q'] for node in selected]


def initial_approach(robot, checker, cfg, target_q):
    """Prepare straight TCP entry to the selected joint endpoint."""
    from planning.motion_planning.free_motion import prepare_transfer
    from planning.pose_search.continuous import SweepFailure
    try:
        result = prepare_transfer(robot, checker, cfg, robot.home, target_q)
    except SweepFailure as error:
        error.details['phase'] = 'transfer'
        raise
    return dict(result, segments=[('transfer', result['joints'][1:])], retreat_mm=0.,
                method='straight_tcp_entry')


def final_retreat(robot, checker, cfg, start_q):
    """Prepare the explicitly selected return to the exact initial joint state."""
    from planning.motion_planning.free_motion import prepare_transfer, prepare_joint_return
    from planning.pose_search.continuous import SweepFailure
    try:
        if cfg.return_mode == 'joint_home':
            return prepare_joint_return(robot, checker, cfg, start_q, robot.home)
        return prepare_transfer(robot, checker, cfg, start_q, robot.home)
    except SweepFailure as error:
        error.details['phase'] = 'retreat'
        raise
