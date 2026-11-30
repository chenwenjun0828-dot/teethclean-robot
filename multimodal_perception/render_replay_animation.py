import io
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Rectangle
from PIL import Image

STATE_COLORS = {0: "#94A3B8", 1: "#2C5E8A", 2: "#1E7A7A", 3: "#B91C1C"}
STATE_NAMES = {0: "S0 非接触", 1: "S1 正常接触", 2: "S2 沉积接触", 3: "S3 危险异常"}


def subsample_indices(n: int, source_hz: float = 50.0, fps: float = 10.0) -> np.ndarray:
    step = max(1, int(round(source_hz / fps)))
    return np.arange(0, n, step, dtype=int)


def tool_tip_y(gt: int, fz: float, dg_mm: float) -> float:
    """画布坐标，向上为正。危险几何优先于过力，过力优先于普通接触。"""
    if int(gt) == 0:
        return 5.05
    if dg_mm <= 0.80:
        return 0.55
    if fz >= 2.20:
        return 1.55
    if int(gt) == 2:
        return 2.55
    return 3.15


def render_frame(rec: dict, index: int) -> np.ndarray:
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    t_now = float(rec["t"][index])
    duration = float(rec["t"][-1])
    gt = int(rec["gt"][index])
    pred = int(rec["pred"][index])
    fz = float(rec["fz"][index])
    dg = float(rec["dg"][index])
    tip_y = tool_tip_y(gt, fz, dg)
    tool_x = 1.55 + (t_now / max(duration, 1e-6)) * 4.7

    fig = plt.figure(figsize=(11.2, 6.2), dpi=110)
    grid = fig.add_gridspec(3, 2, width_ratios=[1.05, 1.35], height_ratios=[1, 1, 1], wspace=0.28, hspace=0.28)
    ax = fig.add_subplot(grid[:, 0])
    ax.set_xlim(0, 8)
    ax.set_ylim(0, 6.2)
    ax.set_aspect("equal")
    ax.axis("off")
    ax.add_patch(Rectangle((0.7, 0.15), 6.6, 1.15, facecolor="#D78287", edgecolor="none"))
    ax.add_patch(Rectangle((1.35, 1.30), 5.3, 2.85, facecolor="#E8E4D2", edgecolor="none"))
    on_calculus = rec["gt"] == 2
    if np.any(on_calculus):
        x_left = 1.55 + (float(rec["t"][on_calculus][0]) / max(duration, 1e-6)) * 4.7
        x_right = 1.55 + (float(rec["t"][on_calculus][-1]) / max(duration, 1e-6)) * 4.7
        ax.add_patch(Rectangle((x_left, 1.85), max(x_right - x_left, 0.35), 0.85, facecolor="#D7A555", edgecolor="none"))
    ax.add_patch(Rectangle((tool_x, tip_y), 0.22, 1.35, facecolor=STATE_COLORS[pred], edgecolor="none"))
    ax.set_title(
        f"{rec['session']}  {t_now:.2f}s\n真值 {STATE_NAMES[gt]} | 预测 {STATE_NAMES[pred]}",
        fontsize=11,
        loc="left",
    )
    ax.text(
        0.0,
        -0.02,
        "示意图：水平位置随时间移动，尖端高度由状态、Fz 和 d_g 决定",
        transform=ax.transAxes,
        fontsize=8,
        color="#334155",
    )

    panels = (
        (rec["fz"], "法向力 Fz (N)", "#1B365D", 2.4),
        (rec["dg"], "牙龈距离 d_g (mm)", "#0F766E", 0.45),
    )
    for row, (values, ylabel, color, guide) in enumerate(panels):
        panel = fig.add_subplot(grid[row, 1])
        panel.plot(rec["t"], values, color=color, lw=1.3)
        panel.axhline(guide, color="#B91C1C", ls=":", lw=0.9)
        panel.axvline(t_now, color="#111827", lw=1.0)
        panel.set_xlim(float(rec["t"][0]), float(rec["t"][-1]))
        panel.set_ylabel(ylabel, fontsize=8)
        panel.grid(True, ls=":", alpha=0.5)

    speed = fig.add_subplot(grid[2, 1])
    speed.step(rec["t"], rec["v_a"], where="post", color="#64748B", lw=1.3, ls="--", label="A")
    speed.step(rec["t"], rec["v_c"], where="post", color="#B91C1C", lw=1.6, label="C")
    speed.axvline(t_now, color="#111827", lw=1.0)
    speed.axhline(0.0, color="#111827", lw=0.6)
    speed.set_xlim(float(rec["t"][0]), float(rec["t"][-1]))
    speed.set_ylabel("指令速度 v_cmd (mm/s)", fontsize=8)
    speed.set_xlabel("相对时间 (s)")
    speed.legend(loc="lower left", fontsize=8, frameon=False)
    speed.grid(True, ls=":", alpha=0.5)

    fig.subplots_adjust(left=0.05, right=0.98, top=0.88, bottom=0.08, wspace=0.32, hspace=0.38)
    buffer = io.BytesIO()
    fig.savefig(buffer, format="png", dpi=110)
    plt.close(fig)
    buffer.seek(0)
    return np.asarray(Image.open(buffer).convert("RGB"))


def write_gif(rec: dict, path: Path, fps: float = 10.0) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    indices = subsample_indices(len(rec["t"]), source_hz=50.0, fps=fps)
    frames = [Image.fromarray(render_frame(rec, int(i))) for i in indices]
    frames[0].save(
        path,
        format="GIF",
        save_all=True,
        append_images=frames[1:],
        duration=int(round(1000.0 / fps)),
        loop=0,
        optimize=False,
    )


def main():
    import torch

    from replay_closed_loop_day3 import fit_full_model, run_session_replay
    from train_eval_benchmark import set_seed

    set_seed(42)
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    root = Path("data/multimodal_sessions")
    out_dir = Path("outputs/closed_loop_day3")
    model = fit_full_model(root, device)
    for name in ("session_01", "session_02"):
        rec = run_session_replay(model, root / "day3" / name, device)
        destination = out_dir / f"replay_{name}.gif"
        write_gif(rec, destination, fps=10.0)
        print(f"[OK] {destination.resolve()}  frames={len(subsample_indices(len(rec['t'])))}")


if __name__ == "__main__":
    main()
