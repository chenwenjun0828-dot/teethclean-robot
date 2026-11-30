"""Play day3 closed-loop speed and contact depth on the UR7e MuJoCo scene.

The scaler tip follows a labial polyline on the maxillary mesh. Group A and group C
use the same replay record; only v_cmd and the contact offset differ. This is a
kinematic preview: joint positions are set from inverse kinematics, not from
contact dynamics.
"""
import argparse
from pathlib import Path

import numpy as np
import mujoco
from PIL import Image, ImageDraw, ImageFont

from pipeline.simulation import create_simulation
from planning.infrastructure.robot import Robot


GINGIVAL = np.array([0.0, 0.0, 1.0])


def maxillary_vertices(model, data):
    geom = model.geom("dental_maxillary_visual").id
    mesh = model.geom_dataid[geom]
    start, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
    local = model.mesh_vert[start:start + count]
    rotation = data.geom_xmat[geom].reshape(3, 3)
    return local @ rotation.T + data.geom_xpos[geom]


def enamel_mask(model):
    """Vertices whose texture is tooth-colored, so the path stays off the gingiva."""
    from PIL import Image as _Image

    geom = model.geom("dental_maxillary_visual").id
    mesh = int(model.geom_dataid[geom])
    vert_count = int(model.mesh_vertnum[mesh])
    face_start, face_count = int(model.mesh_faceadr[mesh]), int(model.mesh_facenum[mesh])
    faces = np.asarray(model.mesh_face[face_start:face_start + face_count])
    corners = np.asarray(model.mesh_facetexcoord[face_start:face_start + face_count]).reshape(-1)
    uv = np.asarray(model.mesh_texcoord)
    texture = np.asarray(_Image.open(
        Path(__file__).resolve().parents[1] / "assets/simulation/teeth/maxillary.png"
    ).convert("RGB"))
    height, width = texture.shape[:2]
    column = np.clip(uv[corners, 0], 0.0, 0.999)
    row = np.clip(uv[corners, 1], 0.0, 0.999)
    colors = texture[
        ((1.0 - row) * (height - 1)).astype(np.int32),
        (column * (width - 1)).astype(np.int32),
    ].astype(np.float64)
    total = np.zeros((vert_count, 3), dtype=np.float64)
    count = np.zeros(vert_count, dtype=np.float64)
    np.add.at(total, faces.reshape(-1), colors)
    np.add.at(count, faces.reshape(-1), 1.0)
    color = total / np.maximum(count, 1.0)[:, None]
    return (
        (color[:, 0] > 175.0)
        & (color[:, 1] > 165.0)
        & (color[:, 2] > 155.0)
        & (np.abs(color[:, 0] - color[:, 2]) < 40.0)
    )


def maxillary_labial_path(model, data, n=16):
    """Labial enamel of the upper incisors, the surface the mouth camera sees."""
    world = maxillary_vertices(model, data)
    enamel = world[enamel_mask(model)]
    center = world.mean(axis=0)
    camera = np.array([0.305579287, -1.177246219, 1.368086855])
    toward = camera - center
    toward = toward / np.linalg.norm(toward)
    lateral = np.cross(toward, np.array([0.0, 0.0, 1.0]))
    lateral = lateral / np.linalg.norm(lateral)
    facing = (enamel - center) @ toward
    front = enamel[facing >= np.percentile(facing, 90)]
    front_lateral = (front - center) @ lateral
    front_height = front[:, 2]
    low, high = np.percentile(front_height, [8, 32])
    keep = (front_height >= low) & (front_height <= high)
    band, band_lateral = front[keep], front_lateral[keep]
    left, right = np.percentile(band_lateral, [12, 88])
    edges = np.linspace(left, right, n + 1)
    points = []
    for start, stop in zip(edges[:-1], edges[1:]):
        slab = band[(band_lateral >= start) & (band_lateral < stop)]
        if len(slab) < 3:
            continue
        points.append(slab[np.argmax((slab - center) @ toward)])
    points = np.asarray(points, dtype=float)
    if len(points) < 8:
        raise RuntimeError(f"labial path has only {len(points)} stations")
    kernel = np.array([1.0, 2.0, 1.0])
    padded = np.pad(points, ((1, 1), (0, 0)), mode="edge")
    smooth = np.vstack([
        np.convolve(padded[:, axis], kernel, mode="valid") / kernel.sum()
        for axis in range(3)
    ]).T
    from scipy.spatial import cKDTree
    _, nearest = cKDTree(band).query(smooth)
    snapped = band[nearest]
    outward = np.repeat(toward.reshape(1, 3), len(snapped), axis=0)
    return snapped, outward


def placement(gt, fz, dg_mm):
    """Standoff along the outward normal and apical shift, both in meters."""
    if int(gt) == 0:
        return 0.012, 0.0
    if dg_mm <= 0.80:
        return 0.0, min(0.006, (0.80 - dg_mm) / 1000.0 * 8.0)
    if fz >= 2.2:
        return -0.0020, 0.0
    if int(gt) == 2:
        return 0.0, 0.0
    return 0.0020, 0.0


def accumulate_distance(speed_mm_s, dt_s):
    distance = np.zeros(len(speed_mm_s), dtype=float)
    cursor = 0.0
    for i, speed in enumerate(speed_mm_s):
        cursor += float(speed) / 1000.0 * dt_s
        distance[i] = cursor
    return distance


def interpolate_station(points, normals, distance):
    segment = np.linalg.norm(np.diff(points, axis=0), axis=1)
    cumulative = np.r_[0.0, np.cumsum(segment)]
    total = float(cumulative[-1])
    cursor = float(np.clip(distance, 0.0, total))
    index = int(np.searchsorted(cumulative, cursor, side="right") - 1)
    index = min(max(index, 0), len(segment) - 1)
    span = max(float(segment[index]), 1e-9)
    weight = (cursor - cumulative[index]) / span
    point = points[index] * (1.0 - weight) + points[index + 1] * weight
    normal = normals[index] * (1.0 - weight) + normals[index + 1] * weight
    normal = normal / np.linalg.norm(normal)
    return point, normal, total


def target_pose(point, normal, standoff, apical):
    position = point + normal * standoff + GINGIVAL * apical
    x_axis = -normal
    y_axis = np.cross(GINGIVAL, x_axis)
    y_norm = np.linalg.norm(y_axis)
    if y_norm < 1e-8:
        y_axis = np.cross(np.array([1.0, 0.0, 0.0]), x_axis)
        y_norm = np.linalg.norm(y_axis)
    y_axis = y_axis / y_norm
    z_axis = np.cross(x_axis, y_axis)
    pose = np.eye(4)
    pose[:3, 0], pose[:3, 1], pose[:3, 2], pose[:3, 3] = x_axis, y_axis, z_axis, position
    return pose


def solve_targets(robot, targets):
    joints = []
    seed = robot.home.copy()
    failed = 0
    for target in targets:
        solutions = robot.solutions(target, seed=seed)
        if solutions:
            seed = solutions[0]
        else:
            failed += 1
        joints.append(seed.copy())
    return np.asarray(joints), failed


def targets_for_group(record, points, normals, group):
    speed = record["v_a"] if group == "A" else record["v_c"]
    dt = float(np.median(np.diff(record["t"])))
    distance = accumulate_distance(speed, dt)
    # Keep the stroke inside the prepared segment even if nominal speed would run past it.
    span = float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())
    if distance.max() > span:
        distance *= span / distance.max()
    targets = []
    for index, cursor in enumerate(distance):
        point, normal, _ = interpolate_station(points, normals, cursor)
        standoff, apical = placement(record["gt"][index], record["fz"][index], record["dg"][index])
        targets.append(target_pose(point, normal, standoff, apical))
    return targets


def free_camera(points, normals, offset):
    """MuJoCo free camera sits at lookat - distance * forward."""
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    forward = -np.asarray(offset, dtype=float)
    forward = forward / np.linalg.norm(forward)
    camera.lookat[:] = points[len(points) // 2]
    camera.distance = 0.055
    camera.azimuth = float(np.degrees(np.arctan2(forward[1], forward[0])))
    camera.elevation = float(np.degrees(np.arcsin(np.clip(forward[2], -1.0, 1.0))))
    return camera


def look_at_path(points, normals):
    """Three-quarter labial view: facial surface visible, shaft not in front of the tip."""
    normal = normals.mean(axis=0)
    normal = normal / np.linalg.norm(normal)
    tangent = np.cross(normal, np.array([0.0, 0.0, 1.0]))
    tangent = tangent / np.linalg.norm(tangent)
    offset = 0.82 * normal + 0.28 * tangent + np.array([0.0, 0.0, 0.22])
    return free_camera(points, normals, offset)


def caption(image, text):
    frame = Image.fromarray(image)
    draw = ImageDraw.Draw(frame)
    try:
        font = ImageFont.truetype("C:/Windows/Fonts/msyh.ttc", 22)
    except OSError:
        font = ImageFont.load_default()
    draw.rectangle((0, 0, frame.width, 36), fill=(247, 248, 250))
    draw.text((12, 6), text, fill=(26, 30, 35), font=font)
    return np.asarray(frame.convert("RGB"))


def render_gif(model, data, robot, joints, record, group, camera, path, fps=10.0):
    step = max(1, int(round(50.0 / fps)))
    indices = np.arange(0, len(joints), step, dtype=int)
    options = mujoco.MjvOption()
    options.geomgroup[3] = 0
    options.sitegroup[:] = 0
    path.parent.mkdir(parents=True, exist_ok=True)
    frames = []
    with mujoco.Renderer(model, height=720, width=960) as renderer:
        for index in indices:
            data.qpos[:] = robot.initial_qpos
            data.qpos[robot.qadr] = joints[index]
            mujoco.mj_forward(model, data)
            renderer.update_scene(data, camera=camera, scene_option=options)
            state = int(record["gt"][index])
            text = (
                f"{record['session']}  {group}组  {record['t'][index]:.2f}s  "
                f"S{state}  v={record['v_a' if group == 'A' else 'v_c'][index]:.2f} mm/s"
            )
            frames.append(Image.fromarray(caption(renderer.render(), text)))
    frames[0].save(
        path, format="GIF", save_all=True, append_images=frames[1:],
        duration=int(round(1000.0 / fps)), loop=0, optimize=False,
    )
    return len(frames)


def play_viewer(model, data, robot, joints, record, group, camera):
    import time
    from mujoco import viewer
    step = max(1, int(round(50.0 / 20.0)))
    indices = np.arange(0, len(joints), step, dtype=int)
    frame = 0
    with viewer.launch_passive(model, data) as window:
        window.cam.lookat[:] = camera.lookat
        window.cam.distance = camera.distance
        window.cam.azimuth = camera.azimuth
        window.cam.elevation = camera.elevation
        window.opt.geomgroup[3] = 0
        window.opt.sitegroup[:] = 0
        while window.is_running():
            index = int(indices[frame % len(indices)])
            with window.lock():
                data.qpos[:] = robot.initial_qpos
                data.qpos[robot.qadr] = joints[index]
                mujoco.mj_forward(model, data)
            window.sync()
            time.sleep(0.1)
            frame += 1


def build_scene():
    model, data = create_simulation()
    mujoco.mj_forward(model, data)
    robot = Robot(model, data)
    points, normals = maxillary_labial_path(model, data)
    return model, data, robot, points, normals


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sessions", nargs="+", default=["session_01", "session_02"])
    parser.add_argument("--groups", nargs="+", choices=("A", "C"), default=["A", "C"])
    parser.add_argument("--view", action="store_true", help="Open the MuJoCo viewer for the first session and group")
    parser.add_argument("--fps", type=float, default=10.0)
    args = parser.parse_args(argv)

    import sys
    import torch

    package_dir = Path(__file__).resolve().parent
    for path in (str(package_dir.parent), str(package_dir)):
        if path not in sys.path:
            sys.path.insert(0, path)
    from replay_closed_loop_day3 import fit_full_model, run_session_replay
    from train_eval_benchmark import set_seed

    set_seed(42)
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    root = Path("data/multimodal_sessions")
    out_dir = Path("outputs/closed_loop_day3")
    model, data, robot, points, normals = build_scene()
    length_mm = float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum() * 1000.0)
    print(f"labial path {len(points)} stations, {length_mm:.1f} mm")
    perception = fit_full_model(root, device)
    camera = look_at_path(points, normals)

    for name in args.sessions:
        record = run_session_replay(perception, root / "day3" / name, device)
        for group in args.groups:
            targets = targets_for_group(record, points, normals, group)
            joints, failed = solve_targets(robot, targets)
            print(f"[{name} {group}] IK failed {failed}/{len(targets)}")
            if args.view and name == args.sessions[0] and group == args.groups[0]:
                play_viewer(model, data, robot, joints, record, group, camera)
                return 0
            destination = out_dir / f"mujoco_{name}_{group}.gif"
            frames = render_gif(model, data, robot, joints, record, group, camera, destination, fps=args.fps)
            print(f"[OK] {destination.resolve()} frames={frames}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
