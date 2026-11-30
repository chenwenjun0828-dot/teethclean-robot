from pathlib import Path
from typing import Dict
import matplotlib.pyplot as plt
import numpy as np
import torch
import torch.nn.functional as F
from torch.utils.data import DataLoader

from async_session_dataset import AsyncSessionDataset, build_mel_filterbank
from fusion_model import FusionConfig, GeometryEventReliabilityFusion
from safety_controller import SafetyControllerConfig, TwoLayerSafetyController
from train_eval_benchmark import evaluate_model, set_seed

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

STATE_NAMES = {0: "S0 非接触", 1: "S1 正常接触", 2: "S2 沉积接触", 3: "S3 危险异常"}
STATE_COLORS = {0: "#94A3B8", 1: "#2C5E8A", 2: "#1E7A7A", 3: "#B91C1C"}


def fit_full_model(root: Path, device: torch.device) -> GeometryEventReliabilityFusion:
    ckpt_path = Path("outputs/checkpoints/full_model_best.pt")
    model = GeometryEventReliabilityFusion(FusionConfig()).to(device)
    if ckpt_path.exists():
        model.load_state_dict(torch.load(ckpt_path, map_location=device, weights_only=True))
        print(f"[加载已有权重] {ckpt_path}")
        return model

    train_loader = DataLoader(AsyncSessionDataset([root / "day1"], stride_steps=2), batch_size=32, shuffle=True)
    val_loader = DataLoader(AsyncSessionDataset([root / "day2"], stride_steps=2), batch_size=32, shuffle=False)
    opt = torch.optim.AdamW(model.parameters(), lr=1.5e-3, weight_decay=1e-4)

    best_f1, best_state = -1.0, None
    for _ in range(15):
        model.train()
        for batch in train_loader:
            *inputs, y = [x.to(device) for x in batch]
            opt.zero_grad()
            loss = F.cross_entropy(model(*inputs)["logits"], y, label_smoothing=0.05)
            loss.backward()
            opt.step()
        val_res = evaluate_model(model, val_loader, device)
        if val_res["macro_f1"] > best_f1:
            best_f1 = val_res["macro_f1"]
            best_state = {k: v.cpu().clone() for k, v in model.state_dict().items()}

    model.load_state_dict(best_state)
    ckpt_path.parent.mkdir(parents=True, exist_ok=True)
    torch.save(best_state, ckpt_path)
    print(f"[训练并保存最优权重] Val Macro-F1={best_f1:.4f} -> {ckpt_path}")
    return model


def _dataset_for_session(sess_dir: Path) -> tuple:
    """只加载这一段会话，按 20 ms 一步回放。不扫描同日其他 session。"""
    ds = AsyncSessionDataset.__new__(AsyncSessionDataset)
    ds.window_s = 0.40
    ds.max_age_s = 0.45
    ds.mel_fb = build_mel_filterbank()
    sess = ds._load_session(sess_dir)
    ds.sessions = [sess]
    valid_idxs = np.where(sess["t_lbl"] >= sess["t0"] + 0.40)[0]
    ds.index_map = [(0, int(k)) for k in valid_idxs]
    return ds, sess, valid_idxs


@torch.no_grad()
def run_session_replay(model: GeometryEventReliabilityFusion, sess_dir: Path, device: torch.device) -> Dict:
    single_ds, sess, valid_idxs = _dataset_for_session(sess_dir)

    model.eval()
    ctrl_cfg = SafetyControllerConfig()
    ctrl_a = TwoLayerSafetyController(ctrl_cfg)
    ctrl_c = TwoLayerSafetyController(ctrl_cfg)

    t0 = sess["t0"]
    times, gt_states, pred_states, confs = [], [], [], []
    probs_list, rho_means, fz_vals, dg_vals = [], [], [], []
    v_a_list, v_c_list, dwell_c_list, guard_a_list, guard_c_list = [], [], [], [], []

    for i in range(len(single_ds)):
        vis, frc, aud, geo, ages, ev, rel, mask, y = single_ds[i]
        t_rel = float(sess["t_lbl"][valid_idxs[i]] - t0)

        out = model(
            vis.unsqueeze(0).to(device),
            frc.unsqueeze(0).to(device),
            aud.unsqueeze(0).to(device),
            geo.unsqueeze(0).to(device),
            ages.unsqueeze(0).to(device),
            ev.unsqueeze(0).to(device),
            rel.unsqueeze(0).to(device),
            mask.unsqueeze(0).to(device),
        )
        p = out["probs"][0].cpu().numpy()
        pred = int(out["pred"][0].item())
        conf = float(out["confidence"][0].item())

        # 当前窗口平均有效可靠性与物理信号
        valid_rel = rel[mask].numpy()
        rho_mean = float(valid_rel.mean()) if len(valid_rel) > 0 else 0.0
        fz_now = float(frc[-1, 2].item())
        # geom_prior 第 0 维存的是 d_g (m) * 250，还原回 mm:
        dg_mm = float(geo[0].item() / 250.0 * 1000.0)

        res_a = ctrl_a.step_baseline_a(fz_now, dg_mm)
        res_c = ctrl_c.step_adaptive_c(p, conf, rho_mean, fz_now, dg_mm)

        times.append(t_rel)
        gt_states.append(int(y.item()))
        pred_states.append(pred)
        confs.append(conf)
        probs_list.append(p)
        rho_means.append(rho_mean)
        fz_vals.append(fz_now)
        dg_vals.append(dg_mm)
        v_a_list.append(res_a["v_cmd"])
        v_c_list.append(res_c["v_cmd"])
        dwell_c_list.append(res_c["dwell_factor"])
        guard_a_list.append(res_a["hard_guard"])
        guard_c_list.append(res_c["hard_guard"])

    return {
        "session": sess_dir.name,
        "t": np.array(times),
        "gt": np.array(gt_states),
        "pred": np.array(pred_states),
        "conf": np.array(confs),
        "probs": np.array(probs_list),
        "rho": np.array(rho_means),
        "fz": np.array(fz_vals),
        "dg": np.array(dg_vals),
        "v_a": np.array(v_a_list),
        "v_c": np.array(v_c_list),
        "dwell_c": np.array(dwell_c_list),
        "guard_a": np.array(guard_a_list),
        "guard_c": np.array(guard_c_list),
    }


def plot_replay(rec: Dict, save_path: Path):
    t = rec["t"]
    fig, axes = plt.subplots(4, 1, figsize=(11.5, 8.8), dpi=170, sharex=True)
    fig.subplots_adjust(hspace=0.32)

    # 1. 状态真值 vs 模型预测
    ax = axes[0]
    for s in range(4):
        m = rec["gt"] == s
        if m.any():
            ax.fill_between(t, -0.3, 3.3, where=m, color=STATE_COLORS[s], alpha=0.18, label=f"真值 {STATE_NAMES[s]}")
    ax.step(t, rec["pred"], where="post", color="#111827", lw=1.8, label="模型预测状态")
    ax.set_yticks([0, 1, 2, 3])
    ax.set_yticklabels(["S0", "S1", "S2", "S3"])
    ax.set_ylim(-0.3, 3.3)
    ax.set_ylabel("接触状态")
    ax.set_title(f"day3 离线闭环控制回放对比 ({rec['session']})", fontsize=11.5, fontweight="bold")
    ax.legend(loc="upper left", ncol=3, fontsize=8, framealpha=0.92)
    ax.grid(True, ls=":", alpha=0.5)

    # 2. 物理信号（法向力 Fz 与牙龈距离 d_g）
    ax = axes[1]
    l1, = ax.plot(t, rec["fz"], color="#1B365D", lw=1.4, label="法向力 Fz (N)")
    l3 = ax.axhline(2.4, color="#B91C1C", ls="--", lw=1.0, label="硬力停机阈值 2.4 N")
    ax.set_ylabel("力 Fz (N)", color="#1B365D")
    ax.grid(True, ls=":", alpha=0.5)

    ax2 = ax.twinx()
    l2, = ax2.plot(t, rec["dg"], color="#0F766E", lw=1.4, ls="-.", label="牙龈距离 d_g (mm)")
    l4 = ax2.axhline(0.45, color="#D97706", ls=":", lw=1.1, label="牙龈硬红线 0.45 mm")
    ax2.set_ylabel("距离 d_g (mm)", color="#0F766E")
    lines = [l1, l2, l3, l4]
    ax.legend(lines, [x.get_label() for x in lines], loc="upper left", fontsize=8)

    # 3. 模态可靠性 rho_t 与预测置信度
    ax = axes[2]
    ax.plot(t, rec["rho"], color="#2563EB", lw=1.5, label="平均有效可靠性 ρ_t")
    ax.plot(t, rec["conf"], color="#7C3AED", lw=1.3, ls="--", label="状态预测置信度")
    ax.set_ylim(0, 1.08)
    ax.set_ylabel("置信度 / ρ_t")
    ax.legend(loc="lower right", ncol=2, fontsize=8)
    ax.grid(True, ls=":", alpha=0.5)

    # 4. A 组 vs C 组速度指令 v_cmd 响应
    ax = axes[3]
    ax.step(t, rec["v_a"], where="post", color="#64748B", lw=1.5, ls="--", label="A组：固定速度 + 硬阈值 v_cmd")
    ax.step(t, rec["v_c"], where="post", color="#B91C1C", lw=1.9, label="C组：感知自适应安全控制 v_cmd")
    ax.axhline(0.0, color="#000000", lw=0.8)
    ax.set_ylabel("指令速度 v_cmd (mm/s)")
    ax.set_xlabel("会话相对时间 (s)")
    ax.legend(loc="upper right", ncol=2, fontsize=8)
    ax.grid(True, ls=":", alpha=0.5)

    save_path.parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(save_path, dpi=170, bbox_inches="tight")
    plt.close()


def main():
    set_seed(42)
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    root = Path("data/multimodal_sessions")
    out_dir = Path("outputs/closed_loop_day3")

    model = fit_full_model(root, device)

    print("\n=== day3 会话离线闭环回放统计 (A组 vs C组) ===")
    for sess_dir in sorted((root / "day3").glob("session_*")):
        rec = run_session_replay(model, sess_dir, device)

        # 统计 S2 沉积段平均速度与停留倍率、以及 S3/危险段平均速度与触发步数
        s2_mask = rec["gt"] == 2
        s3_mask = rec["gt"] == 3
        v_a_s2 = rec["v_a"][s2_mask].mean() if s2_mask.any() else np.nan
        v_c_s2 = rec["v_c"][s2_mask].mean() if s2_mask.any() else np.nan
        dwell_s2 = rec["dwell_c"][s2_mask].mean() if s2_mask.any() else np.nan

        v_a_s3 = rec["v_a"][s3_mask].mean() if s3_mask.any() else np.nan
        v_c_s3 = rec["v_c"][s3_mask].mean() if s3_mask.any() else np.nan
        acc_day3_sess = float((rec["pred"] == rec["gt"]).mean())

        print(
            f"[{rec['session']}] Acc={acc_day3_sess:.3f} | "
            f"S2均速 A:{v_a_s2:.2f} -> C:{v_c_s2:.2f} mm/s (停留倍率 {dwell_s2:.2f}x) | "
            f"S3均速 A:{v_a_s3:.2f} -> C:{v_c_s3:.2f} mm/s"
        )

        if sess_dir.name in ("session_01", "session_02"):
            plot_replay(rec, out_dir / f"replay_{sess_dir.name}.png")

    print(f"\n[完成] 闭环响应对比图已保存至: {out_dir.resolve()}")


if __name__ == "__main__":
    main()
