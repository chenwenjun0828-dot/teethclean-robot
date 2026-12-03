"""Preview plain joint JSON and optional uniform-time sampling without ROS."""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace

import mujoco
import numpy as np

from control.hardware.moveit_runtime import MoveItPoints
from control.hardware.trajectory_contract import quintic, unique_json_object
from pipeline.simulation import create_simulation
from planning.infrastructure.robot import Robot, rotation_error
from planning.infrastructure.trajectory import Trajectory
from .view import bounded_curves, draw, make_camera, positive, show


def as_trajectory(points, names):
    order = [points.names.index(name.removeprefix('ur_')) for name in names]
    q, v, a = points.q[:, order], points.v[:, order], points.a[:, order]
    dt = np.diff(points.times)[:, None]
    coefficients = quintic(q[:-1], q[1:], v[:-1], v[1:], a[:-1], a[1:], dt).transpose(1, 0, 2)
    return Trajectory(points.times, q, np.full(len(dt), 'JSON replay'),
                      np.full(len(dt), -1), names, coefficients)


def compare_tcp(original, sampled, robot):
    # Original knots plus interior points of every new segment, not just new knots.
    interior = (sampled.times[:-1, None]
                + np.diff(sampled.times)[:, None]*np.array([.25, .5, .75])).ravel()
    times = np.unique(np.r_[original.times, sampled.times, interior])
    position, angle = 0., 0.
    for t in times:
        before = robot.fk(original.sample(t)['q'])
        after = robot.fk(sampled.sample(t)['q'])
        position = max(position, float(np.linalg.norm(before[:3, 3]-after[:3, 3])))
        angle = max(angle, float(np.linalg.norm(rotation_error(before[:3, :3], after[:3, :3]))))
    return dict(samples=len(times), max_tcp_position_error_mm=position*1000,
                max_tcp_orientation_error_deg=float(np.degrees(angle)),
                continuous_bound_verified=False)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trajectory', type=Path, required=True)
    parser.add_argument('--sample-points', type=int)
    parser.add_argument('--speed-factor', type=positive, default=1., help='Same time scaling as the executor')
    parser.add_argument('--speed', type=positive, default=1., help='Display playback multiplier only')
    parser.add_argument('--paused', action='store_true')
    parser.add_argument('--snapshot', type=Path, help='Render PNG and exit')
    parser.add_argument('--report', type=Path, help='Write offline comparison JSON')
    args = parser.parse_args(argv)
    raw = args.trajectory.read_bytes()
    original = MoveItPoints(json.loads(raw.decode('utf-8'), object_pairs_hook=unique_json_object))
    sampled = original.resampled(args.sample_points).retimed(args.speed_factor)
    model, data = create_simulation()
    robot = Robot(model, data)
    source = as_trajectory(original.retimed(args.speed_factor), robot.joint_names)
    trajectory = as_trajectory(sampled, robot.joint_names)
    curves = []
    comparison = None
    if args.sample_points is not None:
        comparison = compare_tcp(source, trajectory, robot)
        curves.append(([robot.fk(q)[:3, 3] for q in source.joints], (.65, .3, .8, 1.)))
    times = np.unique(np.r_[np.linspace(0, trajectory.duration, 3600), trajectory.times])
    tcp = np.array([robot.fk(trajectory.sample(t)['q'])[:3, 3] for t in times])
    curves.append((tcp, (.03, .8, .65, 1.)))
    geometry = dict(preview_curves=bounded_curves(curves, budget=900))
    # Plain JSON has no dental registration; showing a default jaw would mislead.
    for i in range(model.ngeom):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, i) or ''
        if name.startswith('dental_') or 'chair' in name:
            model.geom_rgba[i, 3] = 0.
    options = mujoco.MjvOption()
    options.geomgroup[3] = 0
    options.sitegroup[:] = 0
    model.vis.map.znear = .0001
    camera = make_camera(geometry, np.eye(4), preset=10)
    report = dict(trajectory_file=str(args.trajectory.resolve()), original_points=len(original.times),
                  points=len(sampled.times), duration_s=trajectory.duration,
                  sampling='uniform_time' if args.sample_points is not None else 'original',
                  comparison=comparison, hardware_validated=False)
    print(json.dumps(report, indent=2), flush=True)
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps(report, indent=2)+'\n', encoding='utf-8')
    if args.trajectory.read_bytes() != raw:
        raise ValueError('Input JSON changed during preview')
    if args.snapshot:
        from PIL import Image
        data.qpos[robot.qadr] = trajectory.sample(trajectory.duration*.7)['q']
        mujoco.mj_forward(model, data)
        with mujoco.Renderer(model, height=720, width=1280) as renderer:
            renderer.update_scene(data, camera=camera, scene_option=options)
            draw(renderer.scene, data, robot, geometry, {}, np.eye(4), report, 0)
            args.snapshot.parent.mkdir(parents=True, exist_ok=True)
            Image.fromarray(renderer.render()).save(args.snapshot)
    else:
        print('Green: sent path; purple: original path; red: current TCP. Preview only.', flush=True)
        scene = (model, data, robot, geometry, {}, np.eye(4), trajectory, report)
        show(scene, camera, options, SimpleNamespace(speed=args.speed, paused=args.paused, waypoint=None), 0.)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
