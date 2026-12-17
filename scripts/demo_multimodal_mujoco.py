"""Macro MuJoCo preview of the hybrid safety controller.

The lower front teeth are the existing dental mesh. Group D is a solid probe
and group B is a translucent ghost at the same tooth, placed by the recorded
gingiva distance. This is a kinematic overlay, not contact dynamics.
"""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "multimodal_perception"))

import mujoco
from PIL import Image, ImageDraw, ImageFont

from pipeline.simulation import create_simulation


GREEN = np.array([0.10, 0.62, 0.42])
ORANGE = np.array([0.96, 0.62, 0.10])
RED = np.array([0.90, 0.16, 0.12])
WIDTH = 1280
HEIGHT = 720
FOV_Y = 16.0
VIEW_WIDTH_M = 0.0125
FACE_OFFSET_M = 0.0004


def world_vertices(model, data, geom_name):
    geom = model.geom(geom_name).id
    mesh = int(model.geom_dataid[geom])
    start, count = int(model.mesh_vertadr[mesh]), int(model.mesh_vertnum[mesh])
    local = np.asarray(model.mesh_vert[start:start + count])
    rotation = data.geom_xmat[geom].reshape(3, 3)
    return local @ rotation.T + data.geom_xpos[geom], mesh


def enamel_mask(model, mesh, texture_name):
    face_start, face_count = int(model.mesh_faceadr[mesh]), int(model.mesh_facenum[mesh])
    vert_count = int(model.mesh_vertnum[mesh])
    faces = np.asarray(model.mesh_face[face_start:face_start + face_count])
    corners = np.asarray(model.mesh_facetexcoord[face_start:face_start + face_count]).reshape(-1)
    uv = np.asarray(model.mesh_texcoord)
    texture = np.asarray(Image.open(ROOT / "assets/simulation/teeth" / texture_name).convert("RGB"))
    height, width = texture.shape[:2]
    column = np.clip(uv[corners, 0], 0.0, 0.999)
    row = np.clip(uv[corners, 1], 0.0, 0.999)
    colors = texture[((1.0 - row) * (height - 1)).astype(np.int32), (column * (width - 1)).astype(np.int32)].astype(np.float64)
    total = np.zeros((vert_count, 3))
    count = np.zeros(vert_count)
    np.add.at(total, faces.reshape(-1), colors)
    np.add.at(count, faces.reshape(-1), 1.0)
    color = total / np.maximum(count, 1.0)[:, None]
    return (color[:, 0] > 170.0) & (color[:, 1] > 155.0) & (color[:, 2] > 140.0) & (np.abs(color[:, 0] - color[:, 2]) < 55.0)


def resample(points, n):
    segment = np.linalg.norm(np.diff(points, axis=0), axis=1)
    cumulative = np.r_[0.0, np.cumsum(segment)]
    samples = np.linspace(0.0, cumulative[-1], n)
    out = np.vstack([np.array([np.interp(s, cumulative, points[:, axis]) for axis in range(3)]) for s in samples])
    return out


def mandibular_front(model, data, n=28):
    """Labial crowns and the gingival edge of the lower incisors."""
    world, mesh = world_vertices(model, data, "dental_mandibular_visual")
    enamel = world[enamel_mask(model, mesh, "mandibular.png")]
    if len(enamel) < 50:
        enamel = world
    center = world.mean(axis=0)
    camera = np.array([0.305579287, -1.177246219, 1.368086855])
    toward = camera - center
    toward = toward / np.linalg.norm(toward)
    lateral = np.cross(toward, np.array([0.0, 0.0, 1.0]))
    lateral = lateral / np.linalg.norm(lateral)
    facing = (enamel - center) @ toward
    front = enamel[facing >= np.percentile(facing, 72)]
    side_all = (front - center) @ lateral
    left, right = np.percentile(side_all, [12, 88])
    front = front[(side_all >= left) & (side_all <= right)]
    side = (front - center) @ lateral
    edges = np.linspace(side.min(), side.max(), n + 1)
    crowns, gums = [], []
    for start, stop in zip(edges[:-1], edges[1:]):
        slab = front[(side >= start) & (side < stop)]
        if len(slab) < 6:
            continue
        height = slab[:, 2]
        crown_cut, gum_cut = np.percentile(height, [62, 28])
        crowns_slab = slab[height >= crown_cut]
        gums_slab = slab[height <= gum_cut]
        if len(crowns_slab) < 2 or len(gums_slab) < 2:
            continue
        crowns.append(crowns_slab[np.argmax((crowns_slab - center) @ toward)])
        gums.append(gums_slab[np.argmax((gums_slab - center) @ toward)])
    crowns, gums = np.asarray(crowns, float), np.asarray(gums, float)
    if len(crowns) < 8:
        raise RuntimeError(f"lower front path has only {len(crowns)} stations")
    crowns, gums = resample(crowns, n), resample(gums, n)
    outward = np.repeat(toward.reshape(1, 3), n, axis=0)
    return crowns, gums, outward


def unit(vector):
    vector = np.asarray(vector, float)
    return vector / max(float(np.linalg.norm(vector)), 1e-9)


def arc_length(points):
    return np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]


def station(points, distance):
    cumulative = arc_length(points)
    cursor = float(np.clip(distance, 0.0, cumulative[-1]))
    index = int(np.searchsorted(cumulative, cursor, side="right") - 1)
    index = min(max(index, 0), len(points) - 2)
    span = max(float(cumulative[index + 1] - cumulative[index]), 1e-9)
    weight = (cursor - cumulative[index]) / span
    return points[index] * (1.0 - weight) + points[index + 1] * weight


def arc_window(points, cursor, half):
    cumulative = arc_length(points)
    keep = np.abs(cumulative - cursor) <= half
    index = np.where(keep)[0]
    if len(index) < 2:
        nearest = int(np.argmin(np.abs(cumulative - cursor)))
        index = np.array([max(0, nearest - 1), min(len(points) - 1, nearest + 1)])
    return points[index[0]:index[-1] + 1]


def in_windows(t, windows):
    return any(float(item[0]) <= t <= float(item[1]) for item in windows)


def sensor_alert(t, info):
    labels = []
    if in_windows(t, info.get("fog_windows_s", [])):
        labels.append("Vision Fog")
    if in_windows(t, info.get("splash_windows_s", [])):
        labels.append("Audio Splash")
    return labels


def load_trace(out):
    cache = out / "demo_trace_macro.npz"
    meta_path = out / "demo_trace_macro.json"
    if cache.exists() and meta_path.exists():
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
        arrays = np.load(cache)
        print(f"[加载轨迹] {cache}", flush=True)
        return meta, {key: arrays[key] for key in arrays.files}
    return None, None


def build_trace(out):
    """Pick the near-gingiva window closest to the reported D 1.02 mm / B 0.06 mm pair."""
    import torch
    from run_safety_ctrl_v2 import load_or_train, session_perception
    from safety_controller_v2 import CtrlV2Config, simulate

    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    model, saved = load_or_train(ROOT, device, out)
    if "q_hat" not in saved:
        raise RuntimeError("checkpoint 里没有 day3 保形阈值，请先跑 run_safety_ctrl_v2.py")
    root = ROOT / "data/multimodal_sessions_v2"
    chosen = None
    cfg = CtrlV2Config()
    for sess_dir in sorted((root / "day4").glob("session_*")):
        print(f"[感知] {sess_dir.name}", flush=True)
        trace = session_perception(
            model, sess_dir, device, saved["temperature"], saved["q_hat"], saved["u_lo"], saved["u_hi"],
        )
        dt = float(np.median(np.diff(trace["t"])))
        sims = {
            mode: simulate(mode, trace["d_ref"], trace["f_ref"], trace["pred"], trace["u"], trace["s3_risk"], dt, cfg)
            for mode in ("B", "D")
        }
        meta = json.loads((sess_dir / "meta.json").read_text(encoding="utf-8"))
        for hazard in trace["hazards"]:
            if hazard["kind"] != "near_gingiva":
                continue
            lo = max(float(trace["t"][0]), float(hazard["ramp_start"]) - 0.8)
            hi = min(float(trace["t"][-1]), float(hazard["end"]) + 0.8)
            keep = (trace["t"] >= lo) & (trace["t"] <= hi)
            if keep.sum() < 20:
                continue
            d_min = float(sims["D"]["d"][keep].min())
            b_min = float(sims["B"]["d"][keep].min())
            score = abs(d_min - 1.02) + abs(b_min - 0.06)
            if chosen is None or score < chosen[0]:
                chosen = (score, trace, hazard, sess_dir, sims, meta, d_min, b_min)
    if chosen is None:
        raise RuntimeError("day4 没有可贴龈回放的危险段")
    score, trace, hazard, sess_dir, sims, meta, d_min, b_min = chosen
    lo = max(float(trace["t"][0]), float(hazard["ramp_start"]) - 0.8)
    hi = min(float(trace["t"][-1]), float(hazard["end"]) + 0.8)
    keep = (trace["t"] >= lo) & (trace["t"] <= hi)
    payload = {
        "t": trace["t"][keep],
        "u": trace["u"][keep],
        "margin": sims["D"]["margin"][keep],
        "v_b": sims["B"]["v"][keep],
        "v_d": sims["D"]["v"][keep],
        "dg_b": sims["B"]["d"][keep],
        "dg_d": sims["D"]["d"][keep],
    }
    info = {
        "session": trace["session"],
        "hazard": hazard,
        "fog_windows_s": meta.get("fog_windows_s", []),
        "splash_windows_s": meta.get("splash_windows_s", []),
        "d_min_mm": d_min,
        "b_min_mm": b_min,
        "score": score,
    }
    np.savez_compressed(out / "demo_trace_macro.npz", **payload)
    (out / "demo_trace_macro.json").write_text(json.dumps(info, indent=2), encoding="utf-8")
    print(
        f"[保存轨迹] {trace['session']} D最小 {d_min:.2f} mm  B最小 {b_min:.2f} mm",
        flush=True,
    )
    return info, payload


def macro_site(model, data):
    """Labial gingival margin of a lower incisor, snapped onto the visible surface."""
    from scipy.spatial import cKDTree

    world, _mesh = world_vertices(model, data, "dental_mandibular_visual")
    center = world.mean(axis=0)
    room = np.array([0.305579287, -1.177246219, 1.368086855])
    face = unit(room - center)
    lateral = unit(np.cross(face, np.array([0.0, 0.0, 1.0])))
    facing = (world - center) @ face
    side = (world - center) @ lateral
    labial = world[(facing >= np.percentile(facing, 88)) & (side >= np.percentile(side, 30)) & (side <= np.percentile(side, 70))]
    tree = cKDTree(labial)
    best_score, gum, normal = -1.0, labial[len(labial) // 2], face
    for point in labial[::6]:
        neighbors = labial[tree.query_ball_point(point, 0.0018)]
        if len(neighbors) < 25:
            continue
        _, singular, vt = np.linalg.svd(neighbors - neighbors.mean(axis=0), full_matrices=False)
        if singular[0] < 1e-6 or singular[1] / singular[0] < 0.25:
            continue
        candidate = unit(vt[-1])
        align = abs(float(np.dot(candidate, face)))
        if align < 0.55:
            continue
        score = (singular[1] / singular[0]) * singular[1] * align
        if score > best_score:
            best_score, gum, normal = score, point, candidate
    if float(np.dot(normal, face)) < 0.0:
        normal = -normal
    upward = unit(np.array([0.0, 0.0, 1.0]) - normal * float(np.dot(np.array([0.0, 0.0, 1.0]), normal)))
    lateral = unit(np.cross(normal, np.array([0.0, 0.0, 1.0])))
    cervical = gum + normal * 0.0008 - upward * 0.0070
    group = np.ones(6, dtype=np.uint8)
    group[5] = 0
    geomid = np.array([-1], np.int32)
    origin = cervical + normal * 0.02
    dist = mujoco.mj_ray(model, data, origin, -normal, group, 1, -1, geomid)
    if geomid[0] >= 0 and 0.0 < float(dist) < 0.04:
        cervical = origin - normal * float(dist)
    samples = np.linspace(-0.004, 0.004, 17)
    gums = cervical + samples[:, None] * lateral
    crowns = gums + upward * 0.0032
    outward = np.repeat(normal.reshape(1, 3), len(gums), axis=0)
    return crowns, gums, outward


def poses_for(trace, crowns, gums, outward):
    """Both probes share one tooth. Only the gingiva clearance differs."""
    span = float(arc_length(crowns)[-1])
    phase = (trace["t"] - trace["t"][0]) / max(float(trace["t"][-1] - trace["t"][0]), 1e-6)
    cursor = (0.35 + 0.30 * phase) * span
    face = unit(outward.mean(axis=0))
    tips = {"b": [], "d": [], "gum": [], "cursor": cursor}
    for index, distance in enumerate(cursor):
        crown = station(crowns, distance)
        gum = station(gums, distance)
        safe = unit(crown - gum)
        surface = gum + face * FACE_OFFSET_M
        tips["gum"].append(surface)
        tips["d"].append(surface + safe * float(trace["dg_d"][index]) / 1000.0)
        tips["b"].append(surface + safe * float(trace["dg_b"][index]) / 1000.0)
    for key in ("b", "d", "gum"):
        tips[key] = np.asarray(tips[key], float)
    tips["face"] = face
    tips["safe"] = unit(crowns.mean(axis=0) - gums.mean(axis=0))
    return tips


def hide_distractions(model):
    keep = {"dental_mandibular_visual"}
    hidden = 0
    for index in range(model.ngeom):
        name = model.geom(index).name
        if name == "dental_maxillary_visual":
            model.geom_group[index] = 5
        if name not in keep:
            model.geom_rgba[index, 3] = 0.0
            model.geom_matid[index] = -1
            hidden += 1
    print(f"隐藏遮挡 geom {hidden}", flush=True)


def prepare_macro_view(model):
    """A 25 mm macro lens sits inside the default near plane and stereo offset."""
    model.vis.global_.ipd = 0.0
    model.vis.map.znear = 0.0002


def camera_distance():
    aspect = WIDTH / HEIGHT
    return VIEW_WIDTH_M / (2.0 * np.tan(np.radians(FOV_Y) / 2.0) * aspect)


def follow_camera(look, face):
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    camera.lookat[:] = look
    camera.distance = camera_distance()
    view = -unit(face)
    camera.azimuth = float(np.degrees(np.arctan2(view[1], view[0]))) + 8.0
    camera.elevation = float(np.degrees(np.arcsin(np.clip(view[2], -1.0, 1.0))))
    return camera


def add_capsule(scene, start, stop, radius, rgba):
    if scene.ngeom >= scene.maxgeom - 1:
        return
    delta = np.asarray(stop, float) - np.asarray(start, float)
    length = float(np.linalg.norm(delta))
    if length < 1e-6:
        return
    z_axis = delta / length
    helper = np.array([0.0, 0.0, 1.0]) if abs(z_axis[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    x_axis = np.cross(helper, z_axis)
    x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)
    matrix = np.stack([x_axis, y_axis, z_axis], axis=1).ravel()
    mujoco.mjv_initGeom(
        scene.geoms[scene.ngeom],
        mujoco.mjtGeom.mjGEOM_CAPSULE,
        np.array([radius, length / 2.0, 0.0]),
        (np.asarray(start) + np.asarray(stop)) / 2.0,
        matrix,
        np.asarray(rgba, dtype=np.float32),
    )
    scene.ngeom += 1


def add_sphere(scene, center, radius, rgba):
    if scene.ngeom >= scene.maxgeom - 1:
        return
    mujoco.mjv_initGeom(
        scene.geoms[scene.ngeom],
        mujoco.mjtGeom.mjGEOM_SPHERE,
        np.array([radius, 0.0, 0.0]),
        np.asarray(center, float),
        np.eye(3).ravel(),
        np.asarray(rgba, dtype=np.float32),
    )
    scene.ngeom += 1


def band_color(u_tilde):
    u = float(np.clip(u_tilde, 0.0, 1.0))
    if u < 0.5:
        rgb = GREEN * (1.0 - u / 0.5) + ORANGE * (u / 0.5)
    else:
        rgb = ORANGE * (1.0 - (u - 0.5) / 0.5) + RED * ((u - 0.5) / 0.5)
    return np.array([rgb[0], rgb[1], rgb[2], 0.62], dtype=np.float32)


def add_probe(scene, tip, safe, face, rgba):
    tail = np.asarray(tip, float) + safe * 0.0055 + face * 0.0003
    add_capsule(scene, tail, tip, 0.00030, rgba)
    add_sphere(scene, tip, 0.00048, rgba)


def add_trail(scene, points, rgba, radius):
    if len(points) < 2:
        return
    step = max(1, len(points) // 24)
    history = points[::step]
    for start, stop in zip(history[:-1], history[1:]):
        add_capsule(scene, start, stop, radius, rgba)


def overlay(scene, trace, tips, crowns, gums, index, reset=False):
    if reset:
        scene.ngeom = 0
    cursor = float(tips["cursor"][index])
    face = tips["face"]
    safe = tips["safe"]
    margin_m = max(float(trace["margin"][index]), 0.15) / 1000.0
    gum_line = arc_window(gums, cursor, 0.0055)
    crown_line = arc_window(crowns, cursor, 0.0055)
    count = min(len(gum_line), len(crown_line))
    gum_line, crown_line = gum_line[:count], crown_line[:count]
    local_safe = crown_line - gum_line
    local_safe /= np.maximum(np.linalg.norm(local_safe, axis=1, keepdims=True), 1e-9)
    edge = gum_line + face * FACE_OFFSET_M
    center = edge + local_safe * (margin_m / 2.0)
    add_capsule(scene, edge[0], edge[-1], 0.00010, [0.98, 0.98, 0.98, 1.0])
    color = band_color(trace["u"][index])
    add_capsule(scene, center[0], center[-1], margin_m / 2.0, color)
    begin = max(0, index - 18)
    lateral = unit(np.cross(face, safe))
    ghost = tips["b"][begin:index + 1] + lateral * 0.00055 + face * 0.00025
    add_trail(scene, ghost, [0.86, 0.08, 0.06, 0.75], 0.00012)
    add_trail(scene, tips["d"][begin:index + 1], [0.05, 0.62, 0.34, 0.9], 0.00014)
    add_probe(scene, tips["b"][index] + lateral * 0.00055 + face * 0.00025, safe, face, [0.90, 0.08, 0.06, 0.48])
    add_probe(scene, tips["d"][index], safe, face, [0.05, 0.78, 0.38, 1.0])
    del safe


def font(size):
    for name in ("msyhbd.ttc", "msyh.ttc", "arial.ttf"):
        path = Path("C:/Windows/Fonts") / name
        if path.exists():
            return ImageFont.truetype(str(path), size)
    return ImageFont.load_default()


def caption(image, trace, info, index):
    frame = Image.fromarray(image).convert("RGBA")
    draw = ImageDraw.Draw(frame)
    title_font = font(30)
    body_font = font(26)
    small_font = font(22)
    t = float(trace["t"][index])
    labels = sensor_alert(t, info)
    onset = float(info["hazard"]["onset"])
    protective = float(trace["v_d"][index]) < 2.0
    early = protective and t <= onset
    degraded = bool(labels) and protective
    if labels:
        alert = "[ALERT] " + " / ".join(labels)
    else:
        alert = "[OK] Sensors nominal"
    lines = [
        f"t = {t:.2f} s",
        alert,
        f"u = {float(trace['u'][index]):.2f}",
        f"d_margin = {float(trace['margin'][index]):.2f} mm",
        f"d_g  D = {float(trace['dg_d'][index]):.2f} mm",
        f"d_g  B = {float(trace['dg_b'][index]):.2f} mm",
    ]
    if degraded and early:
        banner = "提前避险：安全带膨胀后探头减速退开"
        banner_fill = (186, 28, 28, 235) if float(trace["v_d"][index]) < 0.0 else (196, 122, 8, 235)
    elif degraded:
        banner = "避险动作：D 组减速 / 外退"
        banner_fill = (186, 28, 28, 235) if float(trace["v_d"][index]) < 0.0 else (196, 122, 8, 235)
    elif labels:
        banner = "传感器退化"
        banner_fill = (196, 122, 8, 230)
    else:
        banner = "传感器正常"
        banner_fill = (18, 110, 72, 220)
    panel = Image.new("RGBA", frame.size, (0, 0, 0, 0))
    panel_draw = ImageDraw.Draw(panel)
    panel_draw.rounded_rectangle((16, 16, 640, 262), radius=12, fill=(12, 16, 22, 188))
    panel_draw.rectangle((0, HEIGHT - 58, WIDTH, HEIGHT), fill=banner_fill)
    frame = Image.alpha_composite(frame, panel)
    draw = ImageDraw.Draw(frame)
    color = (255, 214, 102, 255) if degraded else (236, 240, 244, 255)
    y = 26
    for line_index, line in enumerate(lines):
        this_font = title_font if line_index == 1 else body_font
        this_color = (255, 86, 72, 255) if line_index == 1 and labels else color
        draw.text((32, y), line, fill=this_color, font=this_font)
        y += 38 if line_index == 1 else 34
    draw.text((28, HEIGHT - 46), banner, fill=(255, 255, 255, 255), font=title_font)
    draw.text((WIDTH - 430, HEIGHT - 44), "绿实体 = D组    红虚影 = B组", fill=(255, 255, 255, 255), font=small_font)
    pixels_per_meter = WIDTH / VIEW_WIDTH_M
    bar = int(round(0.005 * pixels_per_meter))
    x0, y0 = WIDTH - bar - 36, HEIGHT - 92
    draw.line((x0, y0, x0 + bar, y0), fill=(255, 255, 255, 255), width=4)
    draw.text((x0, y0 - 28), "5 mm", fill=(255, 255, 255, 255), font=small_font)
    return np.asarray(frame.convert("RGB"))


def playback_indices(trace, info):
    t = np.asarray(trace["t"], float)
    dt = float(np.median(np.diff(t)))
    onset = float(info["hazard"]["onset"])
    acted = (t >= onset - 0.6) & (trace["v_d"] < 2.0)
    if np.any(acted):
        slow_end = min(float(t[-1]), float(t[acted][-1]) + 0.25)
    else:
        slow_end = float(info["hazard"]["end"])
    slow_start = onset - 0.6
    fps = 24.0
    clock = 0.0
    indices = []
    for index, stamp in enumerate(t):
        scale = 2.0 if slow_start <= float(stamp) <= slow_end else 1.0
        clock += dt * scale
        while len(indices) < clock * fps:
            indices.append(index)
    if not indices:
        indices = [0]
    return np.asarray(indices, int), slow_start, slow_end, fps


def write_mp4(frames, path, fps):
    path.parent.mkdir(parents=True, exist_ok=True)
    try:
        import imageio.v2 as imageio
        imageio.mimwrite(path, frames, fps=fps, codec="libx264", quality=8, macro_block_size=1)
        return
    except Exception:
        import cv2
        height, width = frames[0].shape[:2]
        writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (width, height))
        if not writer.isOpened():
            raise RuntimeError("无法打开 mp4 编码器")
        for frame in frames:
            writer.write(cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
        writer.release()


def scene_options():
    options = mujoco.MjvOption()
    options.geomgroup[3] = 0
    options.geomgroup[5] = 0
    options.sitegroup[:] = 0
    return options


def render_video(model, data, trace, info, tips, crowns, gums, path):
    prepare_macro_view(model)
    model.vis.global_.fovy = FOV_Y
    indices, slow_start, slow_end, fps = playback_indices(trace, info)
    print(
        f"视野宽度 {VIEW_WIDTH_M * 1000:.1f} mm，距离 {camera_distance() * 1000:.1f} mm，"
        f"慢放 {slow_start:.2f}–{slow_end:.2f} s",
        flush=True,
    )
    options = scene_options()
    look = tips["gum"][int(indices[0])].copy()
    frames = []
    with mujoco.Renderer(model, height=HEIGHT, width=WIDTH) as renderer:
        for index in indices:
            target = tips["gum"][int(index)] + tips["safe"] * 0.0015
            look = 0.82 * look + 0.18 * target
            camera = follow_camera(look, tips["face"])
            mujoco.mj_forward(model, data)
            renderer.update_scene(data, camera=camera, scene_option=options)
            overlay(renderer.scene, trace, tips, crowns, gums, int(index))
            frames.append(caption(renderer.render(), trace, info, int(index)))
    write_mp4(frames, path, fps)
    return len(frames), fps


def play(model, data, trace, info, tips, crowns, gums):
    from mujoco import viewer

    prepare_macro_view(model)
    model.vis.global_.fovy = FOV_Y
    indices, _, _, fps = playback_indices(trace, info)
    options_ready = False
    look = tips["gum"][int(indices[0])].copy()
    frame = 0
    with viewer.launch_passive(model, data) as window:
        window.opt.geomgroup[3] = 0
        window.opt.geomgroup[5] = 0
        window.opt.sitegroup[:] = 0
        while window.is_running():
            index = int(indices[frame % len(indices)])
            target = tips["gum"][index] + tips["safe"] * 0.0015
            look = 0.82 * look + 0.18 * target
            camera = follow_camera(look, tips["face"])
            with window.lock():
                window.cam.lookat[:] = camera.lookat
                window.cam.distance = camera.distance
                window.cam.azimuth = camera.azimuth
                window.cam.elevation = camera.elevation
                window.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                mujoco.mj_forward(model, data)
                overlay(window.user_scn, trace, tips, crowns, gums, index, reset=True)
                options_ready = True
            del options_ready
            window.sync()
            time.sleep(1.0 / fps)
            frame += 1


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--view", action="store_true", help="导出视频后再打开 MuJoCo 交互窗口")
    parser.add_argument("--out", type=Path, default=ROOT / "outputs/safety_ctrl_v2/multimodal_mujoco_demo.mp4")
    args = parser.parse_args(argv)
    out_dir = args.out.parent
    out_dir.mkdir(parents=True, exist_ok=True)
    info, trace = load_trace(out_dir)
    if trace is None:
        info, trace = build_trace(out_dir)
    model, data = create_simulation()
    mujoco.mj_forward(model, data)
    prepare_macro_view(model)
    hide_distractions(model)
    crowns, gums, outward = macro_site(model, data)
    tips = poses_for(trace, crowns, gums, outward)
    print(
        f"{info['session']}  D最小 {float(np.min(trace['dg_d'])):.2f} mm  "
        f"B最小 {float(np.min(trace['dg_b'])):.2f} mm",
        flush=True,
    )
    frames, fps = render_video(model, data, trace, info, tips, crowns, gums, args.out)
    print(f"[视频] {args.out.resolve()} frames={frames} fps={fps:.0f}", flush=True)
    if args.view:
        play(model, data, trace, info, tips, crowns, gums)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
