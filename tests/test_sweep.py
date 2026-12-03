"""Behavioral checks for continuous cross-tooth geometry, search and audit."""
from dataclasses import asdict, replace
from pathlib import Path
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch
from contextlib import redirect_stdout
import io
import numpy as np
from perception.regions.geometry import Geometry, Stroke
from planning.infrastructure.io import dump, fingerprint
from planning.infrastructure.trajectory import Trajectory
from planning.infrastructure.poses import TCP_FRAME_ID
from planning.config import Config
from planning.pose_search.constraints import AXIS_CONVENTION, tool_rotation
from planning.config import SweepOptions
from perception.regions.frozen import continuous_regional_reference
from planning.pose_search.continuous import candidate_nodes, solve_sweep, whole_path_search, SweepFailure
from planning.motion_planning.contract import validate_sweep_contract, load_sweep_reference
from planning.motion_planning.audit import audit_trace


def straight_geometry():
    strokes, planes = [], {}
    for i in range(4):
        parameters = np.linspace(i/4, (i+1)/4, 21)
        points = np.c_[.024*parameters, np.zeros((21, 2))]
        tangents = np.tile([1., 0., 0.], (len(points), 1))
        strokes.append(Stroke(i, 0, i+1, 'outer_front', points, tangents, parameters, np.arange(len(points))))
        a = .12*i
        planes[i+1] = {'valid': True, 'normal_scan': [0., np.cos(a), np.sin(a)]}
    curve = {'knots': [0]*4+[1]*4,
             'coefficients_m': np.c_[np.linspace(0., .024, 4), np.zeros((4, 2))]}
    return Geometry(strokes, planes, {'regions': {'outer_front': [1, 2, 3, 4]},
                    'curves': [curve], 'preserve_stroke_order': True},
                    np.empty((0, 3)), np.empty((0, 3)), np.empty(0))


def build_reference(geometry, cfg, options, trim_mm=None, *, world=None):
    """Construct a single-region perception fixture, then apply orientation."""
    if trim_mm is not None:
        options = replace(options, trim_mm=trim_mm)
    path = continuous_regional_reference(geometry, cfg, options)
    if cfg.planning_mode in ('simple', 'local_surface'):
        from planning.pose_search.regional import orient_reference
        path = orient_reference(path, geometry, cfg, options, world=world)
    return path


def prepared_region(geometry=None, cfg=None, inputs=None):
    """A perception output for tests of downstream planning and orchestration."""
    from perception.regions import PreparedRegion
    from perception.regions.io import Inputs
    geometry = straight_geometry() if geometry is None else geometry
    cfg = Config(planning_mode='continuous') if cfg is None else cfg
    geometry.report.update(region=cfg.region, config=asdict(cfg), strokes=[
        {'id': s.id, 'curve_id': s.curve_id, 'tooth': s.tooth, 'region': s.region,
         'length_mm': s.length_mm, 'samples': len(s.points)} for s in geometry.strokes])
    path = build_reference(geometry, cfg, SweepOptions(), 1.)
    return PreparedRegion(inputs or Inputs.defaults('mandibular'), geometry, {}, path)


class SweepGeometryTests(unittest.TestCase):
    def test_shared_cubic_preserves_derivatives_at_tooth_boundaries(self):
        geometry = straight_geometry()
        geometry.report['curves'][0]['coefficients_m'][:, 1] = [0, .0008, -.0005, .0004]
        path = build_reference(geometry, Config(planning_mode='continuous'), SweepOptions(), 1.)
        self.assertTrue(all(p['kind'] == 'source' for p in path.parts))
        for seam in path.ends[:-1]:
            for derivative, atol in [(0, 1e-8), (1, 1e-6), (2, .01)]:
                np.testing.assert_allclose(path.evaluate(seam-1e-10, derivative),
                                           path.evaluate(seam+1e-10, derivative), atol=atol)
            np.testing.assert_allclose(path.normal(seam-1e-10), path.normal(seam+1e-10), atol=1e-8)

    def test_only_region_endpoints_are_trimmed_and_coverage_is_honest(self):
        path = build_reference(straight_geometry(), Config(planning_mode='continuous'), SweepOptions(), 1.)
        self.assertAlmostEqual(path.record['retained_length_mm'], 22., places=5)
        self.assertAlmostEqual(path.record['trimmed_or_omitted_length_mm'], 2., places=5)
        self.assertEqual(path.record['synthetic_bridge_length_mm'], 0.)
        self.assertEqual(path.record['trim_scope'], 'region_endpoints_only')
        for tooth in ('2', '3'):
            self.assertAlmostEqual(path.record['per_tooth'][tooth]['coverage_fraction'], 1.)

    def test_synthetic_bridge_artifacts_are_rejected(self):
        from perception.regions.continuous import SweepPath
        path = build_reference(straight_geometry(), Config(planning_mode='continuous'), SweepOptions())
        path.record['parts'][0]['kind'] = 'bridge'
        with self.assertRaisesRegex(ValueError, 'source-preserving'):
            SweepPath(path.record)

    def test_invalid_options_and_missing_plane_fail(self):
        for kwargs in ({'trim_mm': 0}, {'fixed_roll_deg': None}, {'trim_mm': np.nan}):
            with self.assertRaises(ValueError):
                SweepOptions(**kwargs)
        geometry = straight_geometry()
        geometry.planes[4]['valid'] = False
        with self.assertRaisesRegex(ValueError, 'Invalid tooth plane'):
            build_reference(geometry, Config(planning_mode='continuous'), SweepOptions())


def node(q):
    return {'q': np.array([q]), 'pose': np.eye(4), 'roll': 0.}


class SweepSearchTests(unittest.TestCase):
    def test_relaxed_joint_step_still_rejects_colliding_connections(self):
        nodes = [[node(0.)], [node(.2)], [node(.4)]]
        with self.assertRaises(SweepFailure):
            whole_path_search(nodes, Config(planning_mode='continuous'), lambda a, b: (True, ''), np.zeros(1))
        cfg = Config(planning_mode='continuous', joint_step_rad=.25)
        selected = whole_path_search(nodes, cfg, lambda a, b: (True, ''), np.zeros(1))
        self.assertEqual(len(selected), 3)
        with self.assertRaises(SweepFailure) as failed:
            whole_path_search(nodes, cfg, lambda a, b: (a['q'][0] > 0., 'tooth collision'), np.zeros(1))
        self.assertEqual(failed.exception.details['blocked_edge_count'], 1)
        self.assertEqual(failed.exception.details['rejected_edges'][0]['reason'], 'tooth collision')

    def test_disconnected_graph_cannot_be_returned_as_two_runs(self):
        for nodes in ([[node(0)], [], [node(.1)]], [[node(0)], [node(1)], [node(1.1)]]):
            with self.assertRaises(SweepFailure):
                whole_path_search(nodes, Config(planning_mode='continuous'), lambda a, b: (True, ''), np.zeros(1))

    def test_alternate_branch_avoids_blocked_connection_without_splitting(self):
        nodes = [[node(0)], [node(.01), node(.1)], [node(.11)]]
        selected = whole_path_search(nodes, Config(planning_mode='continuous'),
                    lambda a, b: (not (a['q'][0] == .01 and b['q'][0] == .11), 'obstacle'), np.zeros(1))
        self.assertEqual([n['q'][0] for n in selected], [0, .1, .11])

    def test_lazy_node_collision_cannot_reach_output(self):
        nodes = [[node(0)], [node(.01), node(.1)], [node(.11)]]
        selected = whole_path_search(nodes, Config(planning_mode='continuous'), lambda a, b: (True, ''), np.zeros(1),
                                     lambda n: (n['q'][0] != .01, 'tooth'))
        self.assertEqual([n['q'][0] for n in selected], [0, .1, .11])
        with self.assertRaises(SweepFailure):
            whole_path_search(nodes, Config(planning_mode='continuous'), lambda a, b: (True, ''), np.zeros(1),
                              lambda n: (n['q'][0] not in (.01, .1), 'tooth'))


class SweepTurnRepresentationTests(unittest.TestCase):
    """Measured-model boundary: valid next wrist angle 36.28 deg vs -323.72 deg."""
    def setUp(self):
        import mujoco
        from pipeline.simulation import create_simulation
        from planning.infrastructure.robot import Robot
        from perception.sessions import DEFAULT_SESSION, load_session_robot_observation
        model, data = create_simulation()
        observation = load_session_robot_observation(DEFAULT_SESSION)
        qadr = [model.jnt_qposadr[model.joint('ur_'+name).id] for name in observation.joint_names]
        data.qpos[qadr] = observation.joint_positions_rad
        mujoco.mj_forward(model, data)
        self.robot = Robot(model, data)
        self.previous = np.array([-1.4165857515030664, -2.6374773634941877,
                                  -.9729079781864947, 2.323353515736578,
                                  3.132688108089086, .551560400408631])
        self.following = np.array([-1.4165501087130041, -2.6218563370566215,
                                   -.9831214191932802, 2.399467547003005,
                                   3.132289762602607, .6331842968958741])
        self.poses = [self.robot.fk(q, full=True).copy() for q in (self.previous, self.following)]
        self.path = SimpleNamespace(normal=lambda s: np.array([0., 0., 1.]),
                                    tooth=lambda s: 2, part_index=lambda s: 5)
        solutions = self.robot.solutions
        # A reachable prefix has already constrained the first layer to this branch.
        def after_prefix(target, seed=None):
            if np.allclose(target, self.poses[0], rtol=0, atol=1e-12):
                return [self.previous.copy()]
            return solutions(target, seed=seed)
        patches = [patch.object(self.robot, 'solutions', side_effect=after_prefix),
                   patch('planning.pose_search.continuous.target_at',
                         side_effect=lambda path, s, *args: self.poses[int(s)])]
        for active in patches:
            active.start(); self.addCleanup(active.stop)
        self.cfg = Config(planning_mode='continuous', check_mode='geometry_only')

    def candidates(self):
        with redirect_stdout(io.StringIO()):
            return candidate_nodes(self.path, [0, 1], self.robot, None, np.eye(4), self.cfg)

    def test_real_wrap_boundary_keeps_both_turns_and_fk(self):
        banks = self.candidates()
        following = banks[1]
        self.assertTrue(any(n['q'][5] < -5 for n in following))
        self.assertTrue(any(np.max(abs(n['q']-self.following)) < 1e-6 for n in following))
        for bank, target in zip(banks, self.poses):
            for n in bank:
                self.assertTrue(np.all(n['q'] >= self.robot.lower))
                self.assertTrue(np.all(n['q'] <= self.robot.upper))
                np.testing.assert_allclose(self.robot.fk(n['q'], full=True), target, atol=1e-10)
            for i, n in enumerate(bank):
                self.assertFalse(any(np.max(abs(n['q']-other['q'])) < 1e-5 for other in bank[:i]))
        selected = whole_path_search(banks, self.cfg, lambda a, b: (True, ''), self.previous)
        self.assertLess(np.max(abs(selected[1]['q']-selected[0]['q'])), .15)

    def test_absent_equivalent_outside_joint_limit_still_breaks_path(self):
        self.robot.upper[5] = .60  # Previous .55 is legal; following .63 is not.
        banks = self.candidates()
        self.assertTrue(all(n['q'][5] <= .60 for n in banks[1]))
        with self.assertRaisesRegex(SweepFailure, 'no_continuous_ik_path'):
            whole_path_search(banks, self.cfg, lambda a, b: (True, ''), self.previous)

    def test_true_joint_step_limit_is_never_wrapped_or_relaxed(self):
        self.cfg = replace(self.cfg, joint_step_rad=.04)
        with self.assertRaisesRegex(SweepFailure, 'no_continuous_ik_path'):
            whole_path_search(self.candidates(), self.cfg, lambda a, b: (True, ''), self.previous)

    def test_geometry_mode_wrap_fix_does_not_query_collision(self):
        class ForbiddenChecker:
            def __getattr__(self, name):
                raise AssertionError('Geometry-only must not query collision: '+name)
        with redirect_stdout(io.StringIO()):
            selected = solve_sweep(self.path, [0, 1], self.robot, ForbiddenChecker(), np.eye(4), self.cfg)
        self.assertEqual(len(selected), 2)

    def test_full_mode_still_checks_new_turn_candidates(self):
        from unittest.mock import Mock
        checker = Mock(tool_center_tcp=self.poses[0][:3, :3].T@np.array([0., 0., .05]))
        checker.check.return_value = SimpleNamespace(valid=False, pair='tooth / tool')
        with redirect_stdout(io.StringIO()), self.assertRaises(SweepFailure):
            solve_sweep(self.path, [0, 1], self.robot, checker, np.eye(4),
                        replace(self.cfg, check_mode='full'))
        self.assertGreater(checker.check.call_count, 0)


class SweepAuditTests(unittest.TestCase):
    def setup_reference(self, directory, cfg=None):
        cfg = cfg or Config(planning_mode='continuous')
        path = build_reference(straight_geometry(), cfg, SweepOptions(), 1.)
        params = np.unique(np.r_[np.linspace(0, path.end, 30), path.ends])
        teeth = [path.tooth((a+b)/2) for a, b in zip(params[:-1], params[1:])]
        trajectory = Trajectory(np.linspace(0, 10, len(params)), params[:, None],
                                ['trace']*(len(params)-1), teeth, ['progress'])
        dump(directory/'sweep_reference.json', path.record)
        report = {'path_kind': 'continuous_outer_front_sweep', 'axis_convention': AXIS_CONVENTION,
                  'tcp_frame_id': TCP_FRAME_ID, 'world_from_scan_m': np.eye(4), 'config': asdict(cfg),
                  'sweep_options': asdict(SweepOptions()),
                  'sweep_reference_file': fingerprint(directory/'sweep_reference.json'),
                  'motion_segments': [{'status': 'planned', 'reference_kind': 'continuous_outer_front_sweep',
                      'stroke_id': -1, 'tooth': 0, 'teeth': [1, 2, 3, 4], 'parameters': params,
                      'rolls_deg': np.zeros(len(params)), 'trace_start_waypoint': 0,
                      'trace_end_waypoint': len(params)-1}]}
        dump(directory/'planning_report.json', report)
        dump(directory/'geometry.json', {'strokes': []})
        dump(directory/'tooth_planes.json', {})
        return path, trajectory, report

    def test_full_fk_audit_checks_the_whole_region_and_varying_normal(self):
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp)
            path, trajectory, report = self.setup_reference(directory)
            class Robot:
                wrong = False
                def fk(self, q, full=False):
                    s = q[0]; pose = np.eye(4)
                    normal = path.normal(s)
                    if self.wrong and s > path.end/2: normal = np.array([0., 1., 0.])
                    pose[:3, :3] = tool_rotation(path.evaluate(s, 1), normal)
                    pose[:3, 3] = path.position(s, .0015)
                    return pose
            robot = Robot()
            result = audit_trace(directory, trajectory, robot)
            self.assertTrue(result['passed'])
            self.assertEqual(result['continuous_trace_blocks'], 1)
            robot.wrong = True
            with self.assertRaisesRegex(RuntimeError, 'Independent trace audit'):
                audit_trace(directory, trajectory, robot)

    def test_no_transfer_hidden_inside_sweep_and_modified_reference_rejected(self):
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp)
            path, trajectory, report = self.setup_reference(directory)
            validate_sweep_contract(trajectory, report, path)
            trajectory.phases[3] = 'retreat'
            with self.assertRaisesRegex(ValueError, 'Retreat/transfer'):
                validate_sweep_contract(trajectory, report, path)
            (directory/'sweep_reference.json').write_text('{}')
            with self.assertRaisesRegex(ValueError, 'reference changed'):
                load_sweep_reference(directory, report)


if __name__ == '__main__': unittest.main()
