"""Closed-loop comparison of four safety policies on day4 of the v2 sessions.

Perception is one v2-hybrid checkpoint (seed 42, online reliability). The plant
is kinematic: nominal speed reproduces the recorded gingiva distance and force.
"""
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import torch
from torch.utils.data import DataLoader

from async_session_dataset import AsyncSessionDataset, build_mel_filterbank
from conformal import fit_threshold, prediction_sets
from evidential_fusion import EvidentialFusion, scale_dirichlet
from safety_controller_v2 import CtrlV2Config, session_metrics, simulate
from train_eval_benchmark import set_seed
from train_fusion_v2 import fit_temperature, loaders, train_v2

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

MODES = ("A", "B", "C", "D")
MODE_NAME = {
    "A": "A 固定轨迹",
    "B": "B 仅力阈值",
    "C": "C 状态+固定夹具",
    "D": "D 状态+不确定度",
}
COLORS = {"A": "#64748B", "B": "#0369A1", "C": "#B45309", "D": "#B91C1C"}


def load_or_train(root, device, out):
    ckpt = out / "hybrid_seed42.pt"
    model = EvidentialFusion(use_reliability=True, fusion="hybrid_evidential", kl_scale=0.2).to(device)
    if ckpt.exists():
        saved = torch.load(ckpt, map_location=device, weights_only=False)
        model.load_state_dict(saved["state"])
        model.evidence_temperature.fill_(saved["temperature"])
        print(f"[加载] {ckpt} T={saved['temperature']:.3f}", flush=True)
        return model, saved
    set_seed(42)
    model, val_f1, temperature = train_v2(
        root, {}, device, 12, "estimate", True, "[hybrid seed 42]",
        fusion="hybrid_evidential", kl_scale=0.2, calibrate=True,
    )
    payload = {
        "state": {k: v.detach().cpu() for k, v in model.state_dict().items()},
        "temperature": temperature,
        "val_f1": val_f1,
        "seed": 42,
    }
    torch.save(payload, ckpt)
    print(f"[保存] {ckpt} val F1={val_f1:.3f} T={temperature:.3f}", flush=True)
    return model, payload


@torch.no_grad()
def collect_alpha(model, loader, device):
    model.evidence_temperature.fill_(1.0)
    model.eval()
    alphas, labels = [], []
    for batch in loader:
        *inputs, y = [x.to(device) for x in batch]
        alphas.append(model(*inputs)["alpha"].cpu())
        labels.append(y.cpu())
    return torch.cat(alphas), torch.cat(labels).numpy()


def calibrate(model, root, device, saved):
    if "q_hat" in saved and "u_lo" in saved:
        model.evidence_temperature.fill_(saved["temperature"])
        return saved
    _, val_ds = loaders({}, root, ["day3"], "estimate", False)
    alpha, y = collect_alpha(model, DataLoader(val_ds, batch_size=32, shuffle=False), device)
    temperature, val_ece = fit_temperature(model, DataLoader(val_ds, batch_size=32, shuffle=False), device)
    _, probs, _ = scale_dirichlet(alpha, alpha.new_tensor(temperature))
    q_hat = fit_threshold(probs.numpy(), y, alpha=0.05)
    raw_u = (4.0 / alpha.sum(-1)).numpy()
    u_lo, u_hi = np.quantile(raw_u, [0.10, 0.90])
    saved.update({
        "temperature": temperature,
        "val_ece": val_ece,
        "q_hat": q_hat,
        "u_lo": float(u_lo),
        "u_hi": float(u_hi),
    })
    print(
        f"[校准] T={temperature:.3f} day3 ECE={val_ece:.3f} q={q_hat:.3f} "
        f"u10={u_lo:.4f} u90={u_hi:.4f}",
        flush=True,
    )
    return saved


def normalize_u(raw_u, u_lo, u_hi):
    span = max(float(u_hi - u_lo), 1e-6)
    return np.clip((raw_u - u_lo) / span, 0.0, 1.0)


def session_perception(model, sess_dir, device, temperature, q_hat, u_lo, u_hi):
    ds = AsyncSessionDataset.__new__(AsyncSessionDataset)
    ds.window_s, ds.max_age_s, ds.reliability = 0.40, 0.45, "estimate"
    ds.mel_fb = build_mel_filterbank()
    ds.sessions = [ds._load_session(sess_dir)]
    sess = ds.sessions[0]
    valid = np.where(sess["t_lbl"] >= sess["t0"] + 0.40)[0]
    ds.index_map = [(0, int(k)) for k in valid]
    model.evidence_temperature.fill_(1.0)
    model.eval()
    alphas = []
    with torch.no_grad():
        for batch in DataLoader(ds, batch_size=64, shuffle=False):
            *inputs, _ = [x.to(device) for x in batch]
            alphas.append(model(*inputs)["alpha"].cpu())
    alpha = torch.cat(alphas)
    raw_u = (4.0 / alpha.sum(-1)).numpy()
    _, probs, _ = scale_dirichlet(alpha, alpha.new_tensor(temperature))
    prob = probs.numpy()
    sets = prediction_sets(prob, q_hat)
    t_rel = sess["t_lbl"][valid] - sess["t0"]
    geo = np.load(sess_dir / "robot_geom.npz")
    force = np.load(sess_dir / "force_stream.npz")
    g_t = geo["timestamps_s"] - sess["t0"]
    f_t = force["timestamps_s"] - sess["t0"]
    d_ref = np.interp(t_rel, g_t, geo["geom_6d"][:, 0] * 1000.0)
    f_ref = np.interp(t_rel, f_t, force["wrench_6d"][:, 2])
    meta = json.loads((sess_dir / "meta.json").read_text(encoding="utf-8"))
    return {
        "t": t_rel,
        "d_ref": d_ref,
        "f_ref": np.clip(f_ref, 0.0, None),
        "pred": prob.argmax(axis=1),
        "u_raw": raw_u,
        "u": normalize_u(raw_u, u_lo, u_hi),
        "s3_risk": sets[:, 3],
        "hazards": meta["hazards"],
        "session": sess_dir.name,
    }


def aggregate(rows):
    out = {}
    for mode in MODES:
        part = [r[mode] for r in rows]
        delays = [x for r in part for x in r["response_s"]]
        finite = [x for x in delays if np.isfinite(x)]
        out[mode] = {
            "max_force_n": max(r["max_force_n"] for r in part),
            "overforce_count": sum(r["overforce_count"] for r in part),
            "overforce_s": sum(r["overforce_s"] for r in part),
            "min_dg_mm": min(r["min_dg_mm"] for r in part),
            "intrusion_count": sum(r["intrusion_count"] for r in part),
            "intrusion_s": sum(r["intrusion_s"] for r in part),
            "response_ms": 1000.0 * float(np.median(finite)) if finite else float("nan"),
            "early": sum(r["early_count"] for r in part),
            "hazards": sum(r["hazard_n"] for r in part),
            "missed": int(np.sum(~np.isfinite(delays))),
            "completion": 100.0 * float(np.mean([r["completion"] for r in part])),
        }
    return out


def render(summary, saved):
    lines = [
        "# 安全控制器 v2",
        "",
        "感知是 `v2-hybrid 在线 ρ̂` 的 seed 42。概率和保形集合用 day3 上选定的证据温度；"
        "虚拟夹具用温度缩放前的原始 `u_fused`，再按 day3 的 10%–90% 分位归一化到 0–1。",
        "执行层是运动学场景回放：感知沿记录的因果窗口走，名义速度原样跟上记录的牙龈距离和法向力。"
        "只把参考轨迹的靠近分量按指令速度缩放，回退则拉开距离。这不是 MuJoCo 接触动力学。",
        f"硬边界 d_hard = 0.45 mm，裕度膨胀系数 κ = 0.70 mm，停止时间 τ = 0.25 s，"
        f"力软/硬阈值 1.6 / 2.0 N。day3 证据温度 {saved['temperature']:.2f}，"
        f"保形阈值 q = {saved['q_hat']:.3f}，u 的 10%/90% 分位是 {saved['u_lo']:.4f} / {saved['u_hi']:.4f}。",
        "",
        "| 组别 | 最大力 N | 超阈值次数 | 超阈值时长 s | 最小 d_g mm | 侵入次数 | 侵入时长 s | 响应中位 ms | 提前次数 | 漏响应 | 完成率 % |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for mode in MODES:
        r = summary[mode]
        resp = "—" if not np.isfinite(r["response_ms"]) else f"{r['response_ms']:.0f}"
        lines.append(
            f"| {MODE_NAME[mode]} | {r['max_force_n']:.2f} | {r['overforce_count']} | {r['overforce_s']:.2f} | "
            f"{r['min_dg_mm']:.2f} | {r['intrusion_count']} | {r['intrusion_s']:.2f} | {resp} | "
            f"{r['early']}/{r['hazards']} | {r['missed']}/{r['hazards']} | {r['completion']:.1f} |"
        )
    lines += [
        "",
        "响应时间从危险段 onset 算起，负值表示动作落在 onset 之前的爬升段。提前次数是爬升段内已经降速、回退或限力的危险段数。",
        "A 组名义速度全程跟上记录。B 组只在法向力越过 1.6 N 后缩放参考力，越过 2.0 N 后回退。",
        "C 组用固定 0.45 mm 夹具，按 argmax 在牙石段降速、在 S3 时回退。",
        "D 组把夹具裕度写成 d_hard + κ·σ(ũ)，S3 或保形风险都触发回退，风险连续 3 步或力越过软阈值时缩放参考力。",
        "",
    ]
    return "\n".join(lines)


def pick_window(traces):
    best, score = None, -1.0
    for tr in traces:
        for h in tr["hazards"]:
            if h["kind"] != "near_gingiva":
                continue
            ramp = (tr["t"] >= h["ramp_start"]) & (tr["t"] <= h["onset"])
            if ramp.sum() < 5:
                continue
            value = float(tr["u"][ramp].mean())
            if value > score:
                score = value
                best = (tr, h, score)
    return best


def plot_case(tr, hazard, sims, path):
    t = tr["t"]
    lo = max(0.0, hazard["ramp_start"] - 0.4)
    hi = min(float(t[-1]), hazard["end"] + 0.4)
    m = (t >= lo) & (t <= hi)
    fig, axes = plt.subplots(4, 1, figsize=(11.2, 8.6), dpi=160, sharex=True)
    fig.subplots_adjust(hspace=0.28)
    ax = axes[0]
    ax.plot(t[m], tr["u"][m], color="#7C3AED", lw=1.6, label="归一化不确定度")
    ax.axvspan(hazard["ramp_start"], hazard["onset"], color="#FDE68A", alpha=0.45, label="爬升段")
    ax.axvspan(hazard["onset"], hazard["end"], color="#FECACA", alpha=0.45, label="危险段")
    ax.set_ylabel("ũ")
    ax.set_ylim(-0.05, 1.05)
    ax.legend(loc="upper right", fontsize=8, ncol=3)
    ax.set_title(f"day4 {tr['session']} 贴龈危险：不确定度膨胀夹具并提前减速", fontsize=12)
    ax.grid(True, ls=":", alpha=0.5)

    ax = axes[1]
    ax.plot(t[m], sims["A"]["d"][m], color=COLORS["A"], lw=1.3, ls="--", label="A 组 d_g")
    ax.plot(t[m], sims["D"]["d"][m], color=COLORS["D"], lw=1.7, label="D 组 d_g")
    ax.plot(t[m], sims["D"]["margin"][m], color="#0F766E", lw=1.3, label="D 组夹具裕度")
    ax.axhline(0.45, color="#D97706", ls=":", lw=1.1, label="硬边界 0.45 mm")
    ax.set_ylabel("d_g (mm)")
    ax.legend(loc="upper right", fontsize=8, ncol=2)
    ax.grid(True, ls=":", alpha=0.5)

    ax = axes[2]
    for mode in MODES:
        ax.step(t[m], sims[mode]["v"][m], where="post", color=COLORS[mode], lw=1.4, label=MODE_NAME[mode])
    ax.axhline(0.0, color="black", lw=0.6)
    ax.set_ylabel("v_cmd (mm/s)")
    ax.legend(loc="lower left", fontsize=8, ncol=2)
    ax.grid(True, ls=":", alpha=0.5)

    ax = axes[3]
    ax.plot(t[m], sims["A"]["f"][m], color=COLORS["A"], lw=1.3, ls="--", label="A 组 Fz")
    ax.plot(t[m], sims["B"]["f"][m], color=COLORS["B"], lw=1.3, label="B 组 Fz")
    ax.plot(t[m], sims["D"]["f"][m], color=COLORS["D"], lw=1.6, label="D 组 Fz")
    ax.axhline(1.6, color="#B45309", ls=":", lw=1.0, label="软阈值 1.6 N")
    ax.set_ylabel("Fz (N)")
    ax.set_xlabel("会话相对时间 (s)")
    ax.legend(loc="upper right", fontsize=8, ncol=2)
    ax.grid(True, ls=":", alpha=0.5)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, bbox_inches="tight")
    plt.close(fig)


def main():
    if not torch.cuda.is_available():
        raise SystemExit("需要 CUDA")
    device = torch.device("cuda")
    root = Path("data/multimodal_sessions_v2")
    out = Path("outputs/safety_ctrl_v2")
    out.mkdir(parents=True, exist_ok=True)
    model, saved = load_or_train(root, device, out)
    saved = calibrate(model, root, device, saved)
    torch.save({**saved, "state": {k: v.detach().cpu() for k, v in model.state_dict().items()}}, out / "hybrid_seed42.pt")
    cfg = CtrlV2Config()
    rows = []
    traces = []
    for sess_dir in sorted((root / "day4").glob("session_*")):
        tr = session_perception(
            model, sess_dir, device, saved["temperature"], saved["q_hat"], saved["u_lo"], saved["u_hi"],
        )
        dt = float(np.median(np.diff(tr["t"])))
        sims = {
            mode: simulate(mode, tr["d_ref"], tr["f_ref"], tr["pred"], tr["u"], tr["s3_risk"], dt, cfg)
            for mode in MODES
        }
        rows.append({mode: session_metrics(sims[mode], tr["t"], tr["hazards"], dt, cfg) for mode in MODES})
        traces.append((tr, sims))
        print(
            f"[{tr['session']}] D min d_g={rows[-1]['D']['min_dg_mm']:.2f} "
            f"A min d_g={rows[-1]['A']['min_dg_mm']:.2f} "
            f"D max F={rows[-1]['D']['max_force_n']:.2f} completion={100 * rows[-1]['D']['completion']:.1f}%",
            flush=True,
        )
    summary = aggregate(rows)
    text = render(summary, saved)
    (out / "summary.md").write_text(text, encoding="utf-8")
    (out / "summary.json").write_text(json.dumps({"saved": {k: saved[k] for k in saved if k != "state"}, "summary": summary}, indent=2), encoding="utf-8")
    chosen = pick_window([tr for tr, _ in traces])
    if chosen is not None:
        tr, hazard, score = chosen
        sims = next(sims for item, sims in traces if item["session"] == tr["session"])
        plot_case(tr, hazard, sims, out / "case_gingiva.png")
        print(f"[图] {tr['session']} ramp u={score:.2f} -> {out / 'case_gingiva.png'}", flush=True)
    print(text, flush=True)
    print(f"[完成] {out}", flush=True)


if __name__ == "__main__":
    main()
