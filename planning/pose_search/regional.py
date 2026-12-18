"""Regional and local surface frames with bounded angle corrections."""
from itertools import product
from functools import lru_cache
import numpy as np
from ..infrastructure.poses import unit
from perception.regions.continuous import SweepPath
from .constraints import gravity_frame, tool_rotation, regional_angle_offsets


ANGLE_LIMIT_DEG = 5.
POLICY = 'regional_gravity_fixed_z_y_tool_x_y_down_v3'
LOCAL_SURFACE_POLICY = 'local_surface_gravity_fixed_z_y_tool_x_y_down_v1'


def representative_source(geometry):
    strokes = geometry.strokes
    distance = sum(s.length_mm for s in strokes)/2
    for stroke in strokes:
        if distance <= stroke.length_mm:
            arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(stroke.points, axis=0), axis=1))*1000]
            i = int(np.argmin(abs(arc-distance)))
            normal = unit(geometry.planes[stroke.tooth]['normal_scan'])
            tangent = unit(stroke.tangents[i])
            return {'selection': 'midpoint_of_cumulative_principal_source_length',
                    'point_scan_m': stroke.points[i].tolist(), 'tangent_scan': tangent.tolist(),
                    'normal_scan': normal.tolist(), 'tooth': int(stroke.tooth),
                    'stroke_id': int(stroke.id), 'sample_index': i}
        distance -= stroke.length_mm
    raise ValueError('No representative regional source point')


class BoundedOrientationPath(SweepPath):
    def __init__(self, record, cfg):
        super().__init__(record)
        saved = record.get(self.orientation_key, {})
        limit = float(getattr(cfg, 'adaptive_angle_limit_deg', ANGLE_LIMIT_DEG))
        if saved.get('policy') != self.policy or not np.isclose(saved.get('angle_limit_deg', ANGLE_LIMIT_DEG), limit):
            raise ValueError('Bounded orientation reference is missing or retired; replan')
        self.gravity_scan = unit(saved['gravity_scan'])
        if not np.allclose(saved['gravity_world'], cfg.gravity_world, atol=1e-12):
            raise ValueError('Orientation reference gravity differs from the configuration; replan')
        self.base_angles = np.asarray(saved['base_angles_deg'], float)
        expected = [cfg.tilt_deg, cfg.tilt_azimuth_deg, record['options']['fixed_roll_deg']]
        if self.base_angles.shape != (3,) or not np.array_equal(self.base_angles, expected):
            raise ValueError('Orientation reference angles differ from the requested three angles; replan')
        self.contact_offset_parameters = np.asarray(saved.get('contact_offset_parameters_m', [0., self.end]), float)
        self.contact_offsets_mm = np.asarray(saved.get('contact_offsets_mm', [0., 0.]), float)
        if (self.contact_offset_parameters.ndim != 1 or len(self.contact_offset_parameters) < 2
                or self.contact_offsets_mm.shape != self.contact_offset_parameters.shape
                or not np.isfinite(self.contact_offset_parameters).all()
                or not np.isfinite(self.contact_offsets_mm).all()
                or np.any(np.diff(self.contact_offset_parameters) <= 0)
                or self.contact_offset_parameters[0] != 0.
                or not np.isclose(self.contact_offset_parameters[-1], self.end, atol=1e-12)
                or np.any(self.contact_offsets_mm < 0) or np.any(self.contact_offsets_mm > 3.)):
            raise ValueError('Invalid saved normal contact offsets')
        self.set_corrections(saved.get('parameters_m'), saved.get('angle_offsets_deg'))

    @property
    def orientation(self):
        return self.record[self.orientation_key]

    def set_corrections(self, parameters, offsets):
        parameters, offsets = np.asarray(parameters, float), np.asarray(offsets, float)
        if (parameters.ndim != 1 or len(parameters) < 2 or offsets.shape != (len(parameters), 3)
                or not np.isfinite(parameters).all() or not np.isfinite(offsets).all()
                or np.any(np.diff(parameters) <= 0) or parameters[0] != 0.
                or not np.isclose(parameters[-1], self.end, atol=1e-12)
                or np.any(abs(offsets) > float(self.orientation.get('angle_limit_deg', ANGLE_LIMIT_DEG)))):
            raise ValueError('Invalid reference angle corrections: each angle must stay within the configured adaptive limit')
        self.orientation_parameters = parameters.copy()
        self.offsets = offsets.copy()
        self.orientation.update(parameters_m=parameters.tolist(), angle_offsets_deg=offsets.tolist())

    def angle_offset(self, s):
        self.part_index(s)
        i = min(max(int(np.searchsorted(self.orientation_parameters, s, side='right'))-1, 0), len(self.offsets)-2)
        a, b = self.orientation_parameters[i:i+2]
        f = np.clip((s-a)/(b-a), 0., 1.)
        w = f**3*(10-15*f+6*f*f)
        return (1-w)*self.offsets[i]+w*self.offsets[i+1]

    def rotation_for_offset(self, offset, s=0.):
        angle, azimuth, flip = (self.base_angles+np.asarray(offset)+180)%360-180
        return tool_rotation(None, self.orientation_normal(s), angle, flip, azimuth, gravity=self.gravity_scan)

    def rotation(self, s):
        return self.rotation_for_offset(self.angle_offset(s), s)

    def position(self, s, offset_m=0.):
        value = np.interp(s, self.contact_offset_parameters, self.contact_offsets_mm)*.001
        return super().position(s, offset_m) + value*self.normal(s)

    def set_contact_offsets(self, parameters, offsets_mm):
        parameters, offsets = np.asarray(parameters, float), np.asarray(offsets_mm, float)
        if (parameters.ndim != 1 or len(parameters) < 2 or offsets.shape != parameters.shape
                or not np.isfinite(parameters).all() or not np.isfinite(offsets).all()
                or np.any(np.diff(parameters) <= 0) or parameters[0] != 0.
                or not np.isclose(parameters[-1], self.end, atol=1e-12) or np.any(offsets < 0) or np.any(offsets > 3.)):
            raise ValueError('Invalid normal contact offset profile')
        self.contact_offset_parameters = parameters.copy()
        self.contact_offsets_mm = offsets.copy()
        self.orientation.update(contact_offset_parameters_m=parameters.tolist(),
                                contact_offsets_mm=offsets.tolist())

    def measured_offset(self, rotation_scan, s=0.):
        """Recover reference-frame angles from FK, including wrapped azimuth/roll."""
        return regional_angle_offsets(rotation_scan, self.frame_at(s), self.base_angles)


class SimplePath(BoundedOrientationPath):
    orientation_key = 'regional_orientation'
    policy = POLICY

    def __init__(self, record, cfg):
        super().__init__(record, cfg)
        self.anchor = self.orientation['anchor']
        self.tangent = unit(self.anchor['tangent_scan'])
        self.anchor_normal = unit(self.anchor['normal_scan'])
        self.frame = gravity_frame(-self.anchor_normal, self.gravity_scan)

    def orientation_normal(self, s):
        return self.anchor_normal

    def frame_at(self, s):
        return self.frame


class LocalSurfacePath(BoundedOrientationPath):
    orientation_key = 'local_surface_orientation'
    policy = LOCAL_SURFACE_POLICY

    def orientation_normal(self, s):
        return self.normal(s)

    def frame_at(self, s):
        return gravity_frame(-self.normal(s), self.gravity_scan)


def orient_reference(reference, geometry, cfg, options, *, world=None):
    """Attach an orientation policy without changing perception's geometry."""
    from copy import deepcopy
    path = SweepPath(deepcopy(reference.record))
    path.record['options']['fixed_roll_deg'] = options.fixed_roll_deg
    world = np.eye(4) if world is None else np.asarray(world)
    path_type = LocalSurfacePath if cfg.planning_mode == 'local_surface' else SimplePath
    orientation = {
        'policy': path_type.policy,
        'gravity_scan': (world[:3, :3].T@cfg.gravity_world).tolist(),
        'gravity_world': list(cfg.gravity_world),
        'angle_names': ['fixed_z_angle', 'fixed_y_azimuth', 'tool_x_flip'],
        'base_angles_deg': [cfg.tilt_deg, cfg.tilt_azimuth_deg, options.fixed_roll_deg],
        'angle_limit_deg': float(getattr(cfg, 'adaptive_angle_limit_deg', ANGLE_LIMIT_DEG)), 'parameters_m': [0., path.end],
        'angle_offsets_deg': [[0., 0., 0.], [0., 0., 0.]], 'search_mode': 'nominal_fixed'}
    if cfg.planning_mode == 'simple':
        orientation['anchor'] = representative_source(geometry)
    path.record.update(planning_mode=cfg.planning_mode)
    path.record[path_type.orientation_key] = orientation
    return path_type(path.record, cfg)


def target_at(path, s, roll_deg, world, cfg):
    from ..infrastructure.io import validate_transform
    world = validate_transform(world)
    if not np.allclose(path.gravity_scan, world[:3, :3].T@cfg.gravity_world, atol=1e-10):
        raise ValueError('Orientation reference gravity differs from the world transform; rebuild the reference')
    pose = np.eye(4)
    pose[:3, :3] = world[:3, :3]@path.rotation(s)
    pose[:3, 3] = world[:3, :3]@path.position(s, cfg.standoff_mm*.001)+world[:3, 3]
    return pose


def solve_sweep(path, parameters, robot, checker, world, cfg):
    from dataclasses import replace
    from .continuous import whole_path_search, SweepFailure, transition_costs
    from ..infrastructure.posture import ArmPosture
    posture = ArmPosture(robot, cfg)
    if not np.allclose(path.gravity_scan, world[:3, :3].T@cfg.gravity_world, atol=1e-10):
        raise ValueError('Orientation reference gravity differs from the world transform; rebuild the reference')
    limit = float(getattr(cfg, 'adaptive_angle_limit_deg', ANGLE_LIMIT_DEG))
    step = float(getattr(cfg, 'adaptive_angle_step_deg', 2.5))
    positive = np.arange(step, limit, step)
    levels = np.unique(np.r_[-limit, -positive, 0., positive, limit])
    grid = np.array(sorted(product(levels, repeat=3),
                           key=lambda v: (np.dot(v, v), v)))
    label = 'Local surface' if cfg.planning_mode == 'local_surface' else 'Regional'
    positions = [world[:3, :3]@path.position(s, cfg.standoff_mm*.001)+world[:3, 3] for s in parameters]
    targeted = hasattr(checker, 'screen')
    offsets = cfg.contact_offset_candidates_mm if targeted else (0.,)
    from collections import Counter
    rejected = Counter()

    def trace_check(q, clearance, s, offset):
        if targeted and not offset:
            return checker.check(q, clearance, phase='trace', s=s)
        return checker.check(q, clearance)

    normals = [world[:3, :3] @ path.normal(s) for s in parameters]

    @lru_cache(maxsize=4096)
    def inverse(i, angle_tuple, offset_mm):
        pose = np.eye(4)
        pose[:3, :3] = world[:3, :3]@path.rotation_for_offset(angle_tuple, parameters[i])
        if targeted and (pose[:3, :3]@checker.tool_center_tcp) @ normals[i] <= .001:
            return pose, None
        pose[:3, 3] = positions[i]+normals[i]*offset_mm*.001
        return pose, robot.solutions(pose)

    def bank(i, delta, collision=False, first_only=False, offset_subset=None, lazy=False):
        result = []
        for offset_mm in offsets if offset_subset is None else offset_subset:
            pose, solutions = inverse(i, tuple(delta), offset_mm)
            if solutions is None:
                continue
            if not solutions:
                rejected['no_ik'] += 1
            for q in solutions:
                if not posture.check(q)[0]:
                    continue
                # Once feasibility is established, node_valid checks the remaining
                # branches on demand before any selected edge can be accepted.
                if collision and not cfg.geometry_only and not (lazy and result):
                    check = trace_check(q, cfg.clearance_mm*.001, parameters[i], offset_mm)
                    if not check.valid:
                        rejected[getattr(check, 'pair', 'collision')] += 1
                        continue
                result.append({'q': q, 'pose': pose, 'roll': float(path.base_angles[2]+delta[2]),
                               'angle_offset': np.array(delta), 'contact_offset_mm': float(offset_mm),
                               'pose_penalty': .002*float(delta@delta)+.01*float(offset_mm)**2,
                               'layer': i})
                if first_only:
                    return result
        return result

    def node_valid(node):
        check = trace_check(node['q'], cfg.clearance_mm*.001, parameters[node['layer']], node['contact_offset_mm'])
        if not check.valid:
            layer = node['layer']
            if not any(other is not node and trace_check(other['q'], cfg.clearance_mm*.001,
                       parameters[layer], other['contact_offset_mm']).valid for other in nodes[layer]):
                raise SweepFailure('no_collision_free_ik', layer=layer, parameter=float(parameters[layer]),
                                   pair=check.pair)
        return check.valid, check.pair

    def edge_valid(a, b):
        valid, reason = posture.edge(a['q'], b['q'])
        if not valid:
            return valid, reason
        if cfg.geometry_only:
            return True, ''
        if targeted and not (a['contact_offset_mm'] or b['contact_offset_mm']):
            check = checker.edge(a['q'], b['q'], cfg.clearance_mm*.001, cfg.sweep_step_rad,
                                 s=(parameters[a['layer']], parameters[b['layer']]))
        else:
            check = checker.edge(a['q'], b['q'], cfg.clearance_mm*.001, cfg.sweep_step_rad)
        return check.valid, check.pair

    probes = np.unique(np.linspace(0, len(parameters)-1, min(17, len(parameters))).astype(int))
    if targeted and cfg.pose_probe_budget:
        from .target_screen import tip_frame
        axis = tip_frame(checker)[:, 0]
        # All corrections share the same local gravity frame, whose X is inward.
        normal = path.normal(parameters[0])
        angles = np.array([np.degrees(np.arcsin(np.clip(
            -(path.rotation_for_offset(d, parameters[0]) @ axis) @ normal, -1., 1.))) for d in grid])
        grid = grid[np.argsort(abs(angles-15.)+.01*np.linalg.norm(grid, axis=1), kind='stable')]
        evidence = []
        budget = min(cfg.pose_probe_budget, len(grid))
        # Preserve the baseline probes, then spread extra trials over all three axes.
        indices = list(np.linspace(0, len(grid)-1, min(6, budget), dtype=int))
        distance = np.full(len(grid), np.inf)
        for j in indices:
            distance = np.minimum(distance, np.sum((grid-grid[j])**2, axis=1))
        while len(indices) < budget:
            j = int(np.argmax(distance))
            indices.append(j)
            distance = np.minimum(distance, np.sum((grid-grid[j])**2, axis=1))
        sample = grid[sorted(indices)]
        for i in map(int, probes):
            rejected.clear()
            found = None
            for offset in offsets:
                for delta in sample:
                    result = bank(i, delta, collision=True, first_only=True, offset_subset=(offset,))
                    if result:
                        found = result[0]
                        break
                if found:
                    break
            record = dict(layer=i, parameter_m=float(parameters[i]), feasible=bool(found), rejected=dict(rejected))
            if found:
                actual = robot.fk(found['q'], full=True)[:3, :3] @ axis
                dot = actual @ world[:3, :3] @ path.normal(parameters[i])
                record.update(offset_mm=offset, outward_deg=float(np.degrees(np.arcsin(np.clip(-dot, -1., 1.)))),
                              pose_angles_deg=(path.base_angles+found['angle_offset']).tolist(),
                              joints_rad=found['q'].tolist())
            evidence.append(record)
            print('Pose probe', i, 'offset mm:', record.get('offset_mm', 'unresolved'), flush=True)
        path.orientation['probe_results'] = evidence
        if cfg.probes_only:
            raise SweepFailure('probes_only', angles_per_offset=budget)
        failed = [p for p in evidence if not p['feasible']]
        if failed:
            raise SweepFailure('pose_probe_budget_exhausted', failed_layers=[p['layer'] for p in failed],
                               angles_per_offset=budget)
    failures = []
    for index, delta in enumerate(grid):
        if index % 25 == 0:
            print(f'{label} constant-angle candidates {index+1}/{len(grid)}', flush=True)
        failed_probe = next((int(i) for i in probes
                             if not bank(int(i), delta, collision=True, first_only=True,
                                         offset_subset=(offsets[0],))), None)
        if failed_probe is not None:
            failures.append({'reason': 'no_valid_ik_at_probe', 'layer': failed_probe,
                             'parameter_m': float(parameters[failed_probe]),
                             'angle_offset_deg': delta.tolist()})
            probes = np.r_[failed_probe, probes[probes != failed_probe]]
            continue
        nodes = [bank(i, delta, offset_subset=(offsets[0],)) for i in range(len(parameters))]
        try:
            selected = whole_path_search(nodes, cfg, edge_valid, robot.home,
                                         None if cfg.geometry_only else node_valid)
        except SweepFailure as error:
            failures.append(error.details)
            layer = error.details.get('layer')
            if layer is not None:
                probes = np.unique(np.r_[int(layer), probes])
            continue
        path.set_corrections([0., path.end], [delta, delta])
        path.set_contact_offsets([0., path.end], [0., 0.])
        path.orientation.update(
            search_mode='nominal_fixed' if not np.any(delta) else 'adjusted_fixed',
            candidates_tested=index+1, grid_step_deg=step, angle_limit_deg=limit)
        print(f'{label} angle correction {delta.tolist()} degrees', flush=True)
        return selected

    if not cfg.local_angle_search:
        print(f'No common {label.lower()} angle correction; local angle search disabled', flush=True)
        suffix = '5_deg' if np.isclose(limit, ANGLE_LIMIT_DEG) else 'adaptive_limit'
        raise SweepFailure(f'no_common_angle_correction_within_{suffix}', local_angle_search=False,
                           fixed_angle_candidates_tested=len(grid), fixed_attempt_failures=failures[-3:])
    print(f'No common {label.lower()} angle correction on the bounded grid; checking local corrections', flush=True)
    nodes, previous = [], np.zeros(3)
    reachable = []
    for i in range(len(parameters)):
        order = np.argsort(np.sum((grid-previous)**2, axis=1)+.25*np.sum(grid**2, axis=1), kind='stable')
        if targeted and cfg.pose_probe_budget:
            # Try the diverse probe set first at each offset, not just at zero lift.
            order = list(dict.fromkeys([*sorted(indices), *order[:budget]]))
        candidates, orientations = [], 0
        for offset in offsets:
            for j in order:
                delta = grid[j]
                feasible = bank(i, delta, collision=True, offset_subset=(offset,), lazy=targeted)
                if not feasible:
                    continue
                if not orientations:
                    previous = delta
                candidates.extend(feasible)
                orientations += 1
                if orientations == 3:
                    break
            if candidates:
                break
        # Retain axis alternatives so the graph can anticipate a later obstacle.
        alternatives = np.r_[np.zeros((1, 3)), np.eye(3)*step, -np.eye(3)*step,
                             np.eye(3)*limit, -np.eye(3)*limit]
        for delta in alternatives:
            if not any(np.array_equal(n['angle_offset'], delta) for n in candidates):
                candidates.extend(bank(i, delta, collision=True, offset_subset=(offsets[0],), lazy=targeted))
        if not candidates:
            suffix = '5_deg' if np.isclose(limit, ANGLE_LIMIT_DEG) else 'adaptive_limit'
            reason = (f'no_local_surface_pose_within_{suffix}' if cfg.planning_mode == 'local_surface'
                      else f'no_regional_pose_within_{suffix}')
            raise SweepFailure(reason, layer=i, parameter=float(parameters[i]),
                               tooth=path.tooth(parameters[i]), grid_step_deg=step,
                               fixed_attempt_failures=failures[-3:], angle_limit_deg=limit,
                               contact_offset_candidates_mm=list(offsets))
        if targeted:
            # Even counting unchecked branches, an empty prefix cannot be repaired by later layers.
            if i:
                connected = np.isfinite(transition_costs(reachable, candidates, cfg)).any(axis=0)
                reachable = [n for n, ok in zip(candidates, connected) if ok]
                if not reachable:
                    raise SweepFailure('no_continuous_ik_path', layer=i, parameter=float(parameters[i]),
                                       rejected_edges=[], blocked_edge_count=0, blocked_node_count=0,
                                       rejected_nodes=[])
            else:
                reachable = candidates
        nodes.append(candidates)
        if i % 100 == 0:
            print(f'{label} bounded candidates {i+1}/{len(parameters)}', flush=True)
    local_cfg = (replace(cfg, max_orientation_step_deg=min(5., cfg.max_orientation_step_deg))
                 if cfg.planning_mode == 'simple' else cfg)
    selected = whole_path_search(nodes, local_cfg,
                                 edge_valid, robot.home, None if cfg.geometry_only else node_valid)
    path.set_corrections(parameters, [node['angle_offset'] for node in selected])
    path.set_contact_offsets(parameters, [node.get('contact_offset_mm', 0.) for node in selected])
    path.orientation.update(search_mode='bounded_local', grid_step_deg=step,
                            angle_limit_deg=limit, orientations_per_layer_max=16)
    return selected
