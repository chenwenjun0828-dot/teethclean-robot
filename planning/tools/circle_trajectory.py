"""Generate and validate a free-space TCP circle; never connects to hardware."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from control.hardware.moveit_runtime import MoveItPoints
from control.hardware.ros_export import sample_grid
from control.hardware.trajectory_contract import sha256, unique_json_object, write_json
from control.position import execute
from pipeline.simulation import PROJECT_ROOT, body_transform, create_simulation
from planning.config import Config
from planning.infrastructure.audit import audit_motion
from planning.infrastructure.collision import CollisionChecker
from planning.infrastructure.robot import Robot, rotation_error
from planning.motion_planning.fixed_path import plan_pose_sequence
from planning.visualization.json_replay import as_trajectory, main as replay


def positive(value):
    value = float(value)
    if not np.isfinite(value) or value <= 0:
        raise ValueError('Circle parameters must be finite and positive')
    return value


def circle_reference(robot, radius_mm=10., spacing_mm=.25):
    """World poses, anchored at home; base_link XY circle, m/rad internally."""
    radius = positive(radius_mm)*.001
    spacing = positive(spacing_mm)*.001
    home = robot.fk(robot.home).copy()
    base = body_transform(robot.model, robot.data, 'ur_base')
    axes = base[:3, :3]
    center = home[:3, 3]-radius*axes[:, 0]
    count = max(32, int(np.ceil(2*np.pi*radius/spacing)))
    angles = np.linspace(0., 2*np.pi, count+1)
    poses = np.repeat(home[None], count+1, axis=0)
    poses[:, :3, 3] = center+radius*(np.cos(angles)[:, None]*axes[:, 0]
                                   + np.sin(angles)[:, None]*axes[:, 1])
    poses[[0, -1]] = home
    reference = dict(radius_mm=radius_mm, plane='base_link XY', direction='counterclockwise_from_positive_Z',
                     center_world_m=center.tolist(), axes_world=axes.tolist(),
                     center_base_link_m=(np.linalg.inv(base)@np.r_[center, 1.])[:3].tolist(),
                     world_from_base_link_m=base.tolist(), tcp_rotation_world=home[:3, :3].tolist(),
                     tcp_site='ur_scaler_tcp', start_joints_rad=robot.home.tolist(),
                     pose_count=len(poses), pose_spacing_mm=spacing_mm)
    return poses, reference


def solve_circle(poses, robot, checker, cfg):
    """Select the nearest valid continuous branch and pin both ends to home."""
    joints = [robot.home.copy()]
    if not checker.check(joints[0], cfg.clearance_mm*.001).valid:
        raise RuntimeError('Circle home is in collision')
    for i, pose in enumerate(poses[1:], 1):
        candidates = ([robot.home.copy()] if i == len(poses)-1
                      else robot.solutions(pose, joints[-1]))
        selected = None
        for q in candidates:
            if np.max(abs(q-joints[-1])) > cfg.joint_step_rad:
                continue
            if checker.edge(joints[-1], q, cfg.clearance_mm*.001, cfg.sweep_step_rad).valid:
                selected = q.copy()
                break
        if selected is None:
            raise RuntimeError(f'Circle has no collision-free continuous IK at pose {i}')
        joints.append(selected)
    return np.asarray(joints)


def circle_audit(poses, reference, tolerance_mm=.05, angle_tolerance_deg=.1):
    """Measure against the prescribed circle, never against a fitted circle."""
    poses = np.asarray(poses, float)
    if poses.ndim != 3 or poses.shape[1:] != (4, 4) or len(poses) < 32 or not np.isfinite(poses).all():
        raise ValueError('Circle audit needs at least 32 finite TCP poses')
    local = (poses[:, :3, 3]-reference['center_world_m'])@np.asarray(reference['axes_world'])
    radial = np.abs(np.linalg.norm(local[:, :2], axis=1)-reference['radius_mm']*.001)*1000
    plane = abs(local[:, 2])*1000
    angles = np.unwrap(np.arctan2(local[:, 1], local[:, 0]))
    orientation = max(np.degrees(np.linalg.norm(rotation_error(
        np.asarray(reference['tcp_rotation_world']), pose[:3, :3]))) for pose in poses)
    sweep = float(angles[-1]-angles[0])
    start_angle = float(angles[0])
    max_step = float(np.max(abs(np.diff(angles))))
    passed = bool(radial.max() <= tolerance_mm and plane.max() <= tolerance_mm
                  and orientation <= angle_tolerance_deg
                  and abs(sweep-2*np.pi) < .01 and abs(start_angle) < .01
                  and np.min(np.diff(angles)) >= -.0002 and max_step < .25)
    return dict(passed=passed, samples=len(poses), max_radius_error_mm=float(radial.max()),
                max_plane_error_mm=float(plane.max()), max_orientation_error_deg=float(orientation),
                sweep_rad=sweep, start_angle_rad=start_angle, max_angle_step_rad=max_step,
                closure_error_mm=float(np.linalg.norm(poses[-1, :3, 3]-poses[0, :3, 3])*1000),
                position_tolerance_mm=tolerance_mm, orientation_tolerance_deg=angle_tolerance_deg,
                continuous_bound_verified=False)


def export_points(plan):
    points = []
    for t in sample_grid(plan, .01, 1.):
        state = plan.sample(t)
        points.append(dict(time_from_start=float(t), positions=state['q'].tolist(),
                           velocities=state['dq'].tolist(), accelerations=state['ddq'].tolist()))
    # Pin the known stopped endpoints rather than retaining floating-point spline noise.
    for point, q in ((points[0], plan.joints[0]), (points[-1], plan.joints[-1])):
        point.update(positions=q.tolist(), velocities=[0.]*6, accelerations=[0.]*6)
    return dict(joint_names=[name.removeprefix('ur_') for name in plan.joint_names], points=points)


def source_fingerprints():
    paths = list((PROJECT_ROOT/'assets/simulation').rglob('*'))
    paths += list((PROJECT_ROOT/'assets/source_cad/teeth').glob('*'))
    paths += [PROJECT_ROOT/'config/oral_settings.py', Path(__file__)]
    return {str(p.relative_to(PROJECT_ROOT)).replace('\\', '/'): sha256(p)
            for p in paths if p.is_file()}


def write_instructions(output, reference, report):
    center = np.asarray(reference['center_base_link_m'])*1000
    text = f'''# TCP 圆轨迹

半径 {reference['radius_mm']:g} mm，base_link XY 平面，TCP 姿态固定，从 +Z 看逆时针一圈。
圆心 base_link 坐标 (mm)：{center.tolist()}。
共 {report['points']} 点，时长 {report['duration_s']:.6f} s，JSON 只含圆周运动。
首末关节角 (deg)：{np.degrees(reference['start_joints_rad']).tolist()}。
模型 ur_base 对应 base_link；controller_base 的轴与其相差 Rz(pi)，不可混用坐标。

使用现有 control/employment/2026_11_16/ur7e_saved_trajectory_executor.py。
以下命令在现场 Linux 工作站、已加载 ROS/MoveIt 环境的终端执行，路径按实际文件位置填写：

```bash
python3 ur7e_saved_trajectory_executor.py inspect --trajectory trajectory.json
python3 ur7e_saved_trajectory_executor.py check --trajectory trajectory.json --out logs/circle_check_001
python3 ur7e_saved_trajectory_executor.py execute --trajectory trajectory.json --keyboard --out logs/circle_run_001
```

执行使用原速和全部原始点，不加 --sample-points 或 --speed-factor。
当前不在起点时，现有脚本按需规划自动就位，check 可能返回 alignment_required。
核对现场工作空间和就位路径后，显示 Ready 时按 S 开始；空格终止，不能续跑。
自动就位默认针对 tool0 原点，工具尖端需要现场正确标定的 TCP link。
本 JSON 的圆轨迹针对当前模型 ur_scaler_tcp，实体工具 TCP 尚无标定验收。

本次只完成仿真验证，未连接真机，hardware_validated=false。
模型 TCP/装配、机器人标定和现场插值会影响实际圆度，需现场测量。

从项目根目录回放最终 JSON：

```powershell
.\\.venv\\Scripts\\python.exe -m planning.visualization.json_replay --trajectory {output.relative_to(PROJECT_ROOT).as_posix()}/trajectory.json
```
'''
    (output/'README.md').write_text(text, encoding='utf-8')


def generate(output, radius_mm=10., duration_s=20.):
    radius_mm, duration_s = positive(radius_mm), positive(duration_s)
    output = Path(output).resolve()
    if output.exists() and any(output.iterdir()):
        raise ValueError('Output directory must be new or empty')
    output.mkdir(parents=True, exist_ok=True)
    report = dict(status='running', hardware_validated=False, simulation_only=True,
                  target_duration_s=duration_s, source_files=source_fingerprints())
    try:
        model, data = create_simulation()
        robot = Robot(model, data)
        checker = CollisionChecker(robot)
        cfg = Config(speed_mm_s=5.)
        poses, reference = circle_reference(robot, radius_mm)
        write_json(output/'circle_reference.json', reference)
        joints = solve_circle(poses, robot, checker, cfg)
        print(f'Circle: {len(poses)} connected IK poses; allocating timing', flush=True)
        plan, report['source_motion_audit'] = plan_pose_sequence(poses, robot, checker, cfg, joints=joints)
        plan.times *= max(1., duration_s/plan.duration)
        plan.save(output/'source_trajectory.npz')
        write_json(output/'trajectory.json', export_points(plan))
        raw = (output/'trajectory.json').read_bytes()
        sent = MoveItPoints(json.loads(raw.decode('utf-8'), object_pairs_hook=unique_json_object))
        if not np.allclose(sent.q[0], sent.q[-1], atol=1e-8, rtol=0):
            raise RuntimeError('JSON joint branch does not close')
        curve = as_trajectory(sent, robot.joint_names)
        curve.phases[:] = 'trace'
        curve.save(output/'sent_trajectory.npz')
        report.update(points=len(sent.times), duration_s=sent.duration, trajectory_sha256=sha256(output/'trajectory.json'),
                      max_point_interval_s=float(np.diff(sent.times).max()))
        report['joint_rate_audit'] = sent.speed_audit(dict(
            velocity=[cfg.joint_speed_rad_s]*6, acceleration=[cfg.joint_accel_rad_s2]*6))
        if not report['joint_rate_audit']['passed']:
            raise RuntimeError('JSON continuous joint-rate bounds failed')
        print(f'Checking final JSON: {len(sent.times)} points, {sent.duration:.3f} s', flush=True)
        report['sent_motion_audit'] = audit_motion(curve, robot, checker, cfg)
        if report['sent_motion_audit']['max_trace_tcp_speed_mm_s'] > cfg.speed_mm_s+1e-8:
            raise RuntimeError('Final JSON TCP speed limit exceeded')
        times = np.unique(np.concatenate([curve.interval_times(i, cfg.sweep_step_rad)
                                         for i in range(len(curve.phases))]))
        tcp = np.asarray([robot.fk(curve.sample(t)['q']).copy() for t in times])
        report['commanded_circle'] = circle_audit(tcp, reference)
        if not report['commanded_circle']['passed']:
            raise RuntimeError('Final JSON circle geometry failed')
        print('Final JSON circle passed; running MuJoCo position dynamics', flush=True)
        report['dynamics'] = execute(model, data, curve, checker, output, headless=True)
        if report['dynamics']['status'] != 'completed' or report['dynamics']['minimum_actual_clearance_mm'] <= 0:
            raise RuntimeError('MuJoCo dynamics did not complete with positive clearance')
        with (output/'execution_trace.csv').open(encoding='utf-8', newline='') as stream:
            rows = list(csv.DictReader(stream))
        actual = [robot.fk(np.array([float(row[name]) for name in robot.joint_names])).copy() for row in rows]
        actual.append(robot.pose(data).copy())
        report['actual_circle'] = circle_audit(actual, reference, .5, 2.)
        if not report['actual_circle']['passed']:
            raise RuntimeError('MuJoCo actual TCP circle failed')
        np.savez_compressed(output/'tcp_circle_samples.npz', commanded_time_s=times,
                            commanded_tcp_world_m=tcp, actual_tcp_world_m=np.asarray(actual))
        if raw != (output/'trajectory.json').read_bytes() or report['source_files'] != source_fingerprints():
            raise RuntimeError('Inputs changed during circle validation')
        replay(['--trajectory', str(output/'trajectory.json'), '--snapshot', str(output/'preview.png')])
        report['status'] = 'simulation_validated'
        write_instructions(output, reference, report)
    except Exception as error:
        report.update(status='failed', error=str(error))
        raise
    finally:
        write_json(output/'circle_report.json', report)
    print(json.dumps(report, indent=2), flush=True)
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--radius-mm', type=positive, default=10.)
    parser.add_argument('--duration-s', type=positive, default=20.)
    args = parser.parse_args(argv)
    generate(args.out, args.radius_mm, args.duration_s)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
