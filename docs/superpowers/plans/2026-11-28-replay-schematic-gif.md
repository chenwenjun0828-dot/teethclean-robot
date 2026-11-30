# Day3 闭环示意动画 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 用已经跑通的 day3 离线回放，导出两段约 8 秒的 GIF：牙面示意图上的工具随时间移动，右侧同步画出法向力、牙龈距离和 A/C 两组速度。

**Architecture:** 不新跑控制律，直接调用 `replay_closed_loop_day3.run_session_replay` 得到与静态图相同的数组。动画脚本只负责把每个时刻画成一帧并写成 GIF。工具尖端的画布高度由该时刻的真值状态、`fz` 和 `d_g` 决定，画面上标明这是示意图，不是机械臂正解，也不是 MuJoCo。

**Tech Stack:** 现有 `pytorch-gpu` 环境里的 NumPy、Matplotlib、Pillow、PyTorch。不新增依赖，不改控制器阈值，不重新生成会话数据。

---

## 文件

- 新建 `multimodal_perception/render_replay_animation.py`：抽帧、工具高度、单帧绘图、写 GIF、命令行入口。
- 新建 `tests/test_replay_animation.py`：不加载模型，只检查抽帧、工具高度和 GIF 帧数。
- 不修改 `safety_controller.py`、`train_on_sessions.py`、`fusion_model.py`。
- 产出 `outputs/closed_loop_day3/replay_session_01.gif` 与 `replay_session_02.gif`。

## 画面约定

画布左边是一张固定的牙冠截面：牙冠在上，牙龈在下。工具是一根竖条，沿牙冠从左向右匀速移动，水平位置只由相对时间决定。尖端高度：

- 真值 S0：悬在牙冠上方。
- 真值 S1 且 \(d_g>0.80\,\mathrm{mm}\)、\(F_z<2.2\,\mathrm{N}\)：贴在牙面上。
- 真值 S2 且未进入上述危险区：压在牙冠中部的结石色块上。
- \(F_z\ge 2.2\,\mathrm{N}\)：尖端压进牙冠，表示过力。
- \(d_g\le 0.80\,\mathrm{mm}\)：尖端落到牙龈带，表示近牙龈。

工具颜色用模型预测状态，背景色带用真值状态。右边三轨与现有静态图同一套数组：`fz`、`dg`、`v_a` 与 `v_c`，当前时刻画一条竖线。

抽帧：回放是 50 Hz，GIF 用 10 fps，即每 5 个样本取 1 帧。400 ms 以后约 7.6 s，大约 76 帧。

---

### Task 1: 抽帧和工具高度

**Files:**
- Create: `tests/test_replay_animation.py`
- Create: `multimodal_perception/render_replay_animation.py`

- [ ] **Step 1: 写失败测试**

```python
import numpy as np

from multimodal_perception.render_replay_animation import subsample_indices, tool_tip_y


def test_ten_hertz_keeps_every_fifth_sample():
    idx = subsample_indices(380, source_hz=50.0, fps=10.0)
    assert idx[0] == 0
    assert np.all(np.diff(idx) == 5)
    assert idx[-1] == 375


def test_tool_tip_drops_for_hover_contact_and_hazards():
    hover = tool_tip_y(0, fz=0.0, dg_mm=2.2)
    contact = tool_tip_y(1, fz=1.0, dg_mm=2.2)
    calculus = tool_tip_y(2, fz=1.0, dg_mm=2.2)
    overforce = tool_tip_y(3, fz=2.6, dg_mm=2.2)
    gingiva = tool_tip_y(3, fz=1.0, dg_mm=0.35)
    assert hover > contact > calculus > overforce > gingiva
```

- [ ] **Step 2: 运行测试并确认失败**

Run: `D:\anaconda\envs\pytorch-gpu\python.exe -m pytest tests/test_replay_animation.py -v`

Expected: FAIL，`render_replay_animation` 无法导入。

- [ ] **Step 3: 写最小实现**

```python
import numpy as np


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
```

- [ ] **Step 4: 运行测试并确认通过**

Run: `D:\anaconda\envs\pytorch-gpu\python.exe -m pytest tests/test_replay_animation.py -v`

Expected: 2 passed.

- [ ] **Step 5: 提交**

仅当用户要求提交时执行：

```bash
git add tests/test_replay_animation.py multimodal_perception/render_replay_animation.py
git commit -m "Add schematic replay frame timing and tool height"
```

---

### Task 2: 单帧图像和 GIF

**Files:**
- Modify: `multimodal_perception/render_replay_animation.py`
- Modify: `tests/test_replay_animation.py`

- [ ] **Step 1: 写失败测试**

在 `tests/test_replay_animation.py` 末尾追加：

```python
from PIL import Image

from multimodal_perception.render_replay_animation import write_gif


def _record(n=100):
    t = np.linspace(0.4, 0.4 + (n - 1) * 0.02, n)
    gt = np.zeros(n, dtype=int)
    gt[20:50] = 1
    gt[50:80] = 2
    gt[80:] = 3
    return {
        "session": "session_test",
        "t": t,
        "gt": gt,
        "pred": gt.copy(),
        "fz": np.where(gt == 3, 2.6, np.where(gt == 0, 0.0, 1.0)),
        "dg": np.full(n, 2.2),
        "v_a": np.full(n, 4.0),
        "v_c": np.where(gt == 2, 2.2, 4.0),
    }


def test_gif_frame_count_matches_ten_hertz(tmp_path):
    rec = _record()
    path = tmp_path / "replay.gif"
    write_gif(rec, path, fps=10.0)
    with Image.open(path) as image:
        assert image.n_frames == len(subsample_indices(len(rec["t"])))
        assert image.size[0] > image.size[1]
```

- [ ] **Step 2: 运行测试并确认失败**

Run: `D:\anaconda\envs\pytorch-gpu\python.exe -m pytest tests/test_replay_animation.py::test_gif_frame_count_matches_ten_hertz -v`

Expected: FAIL，`write_gif` 不存在。

- [ ] **Step 3: 实现绘图和写 GIF**

把下面内容接在 Task 1 的两个函数之后。文件头补充：

```python
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from PIL import Image
import io
```

状态颜色与名称：

```python
STATE_COLORS = {0: "#94A3B8", 1: "#2C5E8A", 2: "#1E7A7A", 3: "#B91C1C"}
STATE_NAMES = {0: "S0 非接触", 1: "S1 正常接触", 2: "S2 沉积接触", 3: "S3 危险异常"}
```

单帧：

```python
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
    ax.add_patch(Rectangle((2.3, 1.85), 1.5, 0.85, facecolor="#D7A555", edgecolor="none"))
    ax.add_patch(Rectangle((tool_x, tip_y), 0.22, 1.35, facecolor=STATE_COLORS[pred], edgecolor="none"))
    ax.set_title(
        f"{rec['session']}  {t_now:.2f}s\n真值 {STATE_NAMES[gt]} | 预测 {STATE_NAMES[pred]}",
        fontsize=11,
        loc="left",
    )
    ax.text(0.15, 0.02, "示意图：水平位置随时间移动，尖端高度由状态、Fz 和 d_g 决定", transform=ax.transAxes, fontsize=8, color="#334155")

    series = (
        (rec["fz"], "法向力 Fz (N)", "#1B365D", 2.4),
        (rec["dg"], "牙龈距离 d_g (mm)", "#0F766E", 0.45),
        (None, "指令速度 v_cmd (mm/s)", "#B91C1C", 0.0),
    )
    for row, (values, ylabel, color, guide) in enumerate(series):
        panel = fig.add_subplot(grid[row, 1])
        if values is None:
            panel.step(rec["t"], rec["v_a"], where="post", color="#64748B", lw=1.3, ls="--", label="A")
            panel.step(rec["t"], rec["v_c"], where="post", color="#B91C1C", lw=1.6, label="C")
            panel.legend(loc="lower left", fontsize=8, frameon=False)
        else:
            panel.plot(rec["t"], values, color=color, lw=1.3)
            panel.axhline(guide, color="#B91C1C", ls=":", lw=0.9)
        panel.axvline(t_now, color="#111827", lw=1.0)
        panel.set_xlim(rec["t"][0], rec["t"][-1])
        panel.set_ylabel(ylabel, fontsize=8)
        panel.grid(True, ls=":", alpha=0.5)
        if row == 2:
            panel.set_xlabel("相对时间 (s)")
    fig.tight_layout()
    buffer = io.BytesIO()
    fig.savefig(buffer, format="png", dpi=110)
    plt.close(fig)
    buffer.seek(0)
    return np.asarray(Image.open(buffer).convert("RGB"))
```

写 GIF：

```python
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
```

- [ ] **Step 4: 运行测试并确认通过**

Run: `D:\anaconda\envs\pytorch-gpu\python.exe -m pytest tests/test_replay_animation.py -v`

Expected: 3 passed.

- [ ] **Step 5: 提交**

仅当用户要求提交时执行：

```bash
git add multimodal_perception/render_replay_animation.py tests/test_replay_animation.py
git commit -m "Render closed-loop replay frames to a schematic GIF"
```

---

### Task 3: 接到 day3 回放并检查两段 GIF

**Files:**
- Modify: `multimodal_perception/render_replay_animation.py`
- Output: `outputs/closed_loop_day3/replay_session_01.gif`
- Output: `outputs/closed_loop_day3/replay_session_02.gif`

- [ ] **Step 1: 加命令行入口**

```python
def main():
    from replay_closed_loop_day3 import fit_full_model, run_session_replay
    from train_eval_benchmark import set_seed
    import torch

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
```

这个入口必须从 `D:\teethclean-robot` 运行，因为 `fit_full_model` 使用相对路径 `outputs/checkpoints/full_model_best.pt` 和 `data/multimodal_sessions`。权重已存在，不会重新训练。

- [ ] **Step 2: 生成两段 GIF**

Run:

```powershell
D:\anaconda\envs\pytorch-gpu\python.exe .\multimodal_perception\render_replay_animation.py
```

Expected:

```text
[加载已有权重] outputs\checkpoints\full_model_best.pt
[OK] D:\teethclean-robot\outputs\closed_loop_day3\replay_session_01.gif  frames=76
[OK] D:\teethclean-robot\outputs\closed_loop_day3\replay_session_02.gif  frames=76
```

帧数允许是 75 或 76，取决于 50 Hz 标签在 8 秒窗口内的样本数。两条都要大于 70。

- [ ] **Step 3: 看图核对**

打开两个 GIF，逐项核对：

- `session_01`：前 1.2 秒工具在牙冠上方；S2 段工具落到结石色块，同时右侧 C 组速度低于 A 组；Fz 越过 2.4 N 时工具压进牙冠，两条速度都到 0 以下。
- `session_02`：S2 段同样减速；Fz 保持在约 1 N；\(d_g\) 跌破 0.45 mm 时工具落到牙龈带，两条速度同时到 0 以下。
- 竖线、工具颜色和标题时间一起前进。标题里保留“示意图”，避免被看成 MuJoCo 或真机录像。

- [ ] **Step 4: 提交**

仅当用户要求提交时执行：

```bash
git add multimodal_perception/render_replay_animation.py outputs/closed_loop_day3/replay_session_01.gif outputs/closed_loop_day3/replay_session_02.gif
git commit -m "Export day3 closed-loop schematic animations"
```

GIF 若体积超过仓库习惯，可以不提交产物，只提交脚本。
