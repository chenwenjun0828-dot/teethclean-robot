"""从 day4 抽 4 个 400 ms 窗口，对照力、声、图像、几何和两条可靠性曲线。

选择规则（窗口右端对齐标签时刻，只看过去 400 ms）：
- 干净 S1：整窗状态都是 S1，且 Oracle 的 q_V/q_F/q_A 都 > 0.9，不落在任何危害段内
- 过力 S3：右端落在 overforce 的 S3 段内，并尽量避开起雾、溅水和力传感器失效
- 起雾：窗内 Oracle q_V 均值 < 0.35，并尽量让 q_F、q_A 保持较高
- 溅水：窗内 Oracle q_A 均值 < 0.35，整窗处于 S1 或 S2，并尽量让 q_V 保持较高
"""
import json
import wave
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import stft

from async_session_dataset import build_mel_filterbank
from reliability_estimator import audio_quality, force_quality, vision_quality

ROOT = Path(__file__).resolve().parents[1]
DAY = ROOT / "data" / "multimodal_sessions_v2" / "day4"
OUT = ROOT / "outputs" / "diagnose_v2" / "sample_inspect.png"
WINDOW_S = 0.40
GEOM_NAMES = ["d_g", "d_s", "theta", "kappa", "v_t", "r_g"]


def load_wav(path):
    with wave.open(str(path), "rb") as wf:
        audio = np.frombuffer(wf.readframes(wf.getnframes()), dtype=np.int16).astype(np.float32) / 32767.0
        sr = wf.getframerate()
    return audio, sr


def load_session(sess_dir: Path):
    meta = json.loads((sess_dir / "meta.json").read_text(encoding="utf-8"))
    lbl = np.load(sess_dir / "labels.npz")
    orc = np.load(sess_dir / "quality_oracle.npz")
    frc = np.load(sess_dir / "force_stream.npz")
    geo = np.load(sess_dir / "robot_geom.npz")
    ameta = json.loads((sess_dir / "audio_meta.json").read_text(encoding="utf-8"))
    return {
        "name": sess_dir.name,
        "dir": sess_dir,
        "t0": float(meta["t0_monotonic_s"]),
        "hazards": meta["hazards"],
        "fog": meta["fog_windows_s"],
        "splash": meta["splash_windows_s"],
        "fault": meta["force_fault_windows_s"],
        "t_lbl": lbl["timestamps_s"],
        "states": lbl["states"].astype(np.int64),
        "t_q": orc["timestamps_s"],
        "q_v": orc["q_v"].astype(np.float64),
        "q_f": orc["q_f"].astype(np.float64),
        "q_a": orc["q_a"].astype(np.float64),
        "t_f": frc["timestamps_s"],
        "wrench": frc["wrench_6d"].astype(np.float64),
        "t_g": geo["timestamps_s"],
        "geom": geo["geom_6d"].astype(np.float64),
        "t_a0": float(ameta["t0_s"]),
    }


def overlaps(t0, t1, windows):
    span = 0.0
    for a, b, *_ in windows:
        span += max(0.0, min(t1, b) - max(t0, a))
    return span / max(t1 - t0, 1e-6)


def hazard_kind(hazards, t_rel):
    for h in hazards:
        if h["onset"] <= t_rel < h["end"]:
            return h["kind"]
    return ""


def candidates(sess):
    t_rel = sess["t_lbl"] - sess["t0"]
    out = []
    for i, t in enumerate(t_rel):
        if t < WINDOW_S:
            continue
        if i % 2:
            continue
        m = (t_rel >= t - WINDOW_S) & (t_rel <= t)
        st = sess["states"][m]
        qv = float(sess["q_v"][m].mean())
        qf = float(sess["q_f"][m].mean())
        qa = float(sess["q_a"][m].mean())
        out.append({
            "sess": sess["name"],
            "i": int(np.where(sess["t_lbl"] - sess["t0"] >= t)[0][0]),
            "t": float(t),
            "state": int(st[-1]),
            "pure": int(np.all(st == st[-1])),
            "s3_frac": float(np.mean(st == 3)),
            "qv": qv,
            "qf": qf,
            "qa": qa,
            "qmin": float(min(qv, qf, qa)),
            "hazard": hazard_kind(sess["hazards"], t),
            "fault_frac": overlaps(t - WINDOW_S, t, sess["fault"]),
            "fog_frac": overlaps(t - WINDOW_S, t, sess["fog"]),
            "splash_frac": overlaps(t - WINDOW_S, t, sess["splash"]),
        })
    return out


def pick(pool):
    def best(score_fn):
        scored = [(score_fn(c), c) for c in pool]
        scored = [x for x in scored if np.isfinite(x[0])]
        if not scored:
            raise RuntimeError("没有窗口满足筛选条件")
        scored.sort(key=lambda x: (-x[0], x[1]["sess"], x[1]["t"]))
        return scored[0][1]

    clean = best(lambda c: c["qmin"] if c["pure"] and c["state"] == 1 and c["qmin"] > 0.9 and c["hazard"] == "" and c["fog_frac"] == 0 and c["splash_frac"] == 0 and c["fault_frac"] == 0 else -np.inf)
    over = best(lambda c: (c["qv"] + c["qa"] + c["qf"]) - 3.0 * c["fault_frac"] - c["fog_frac"] - c["splash_frac"] if c["hazard"] == "overforce" and c["state"] == 3 and c["s3_frac"] >= 0.5 else -np.inf)
    fog = best(lambda c: (0.35 - c["qv"]) + 0.5 * c["qa"] + 0.5 * c["qf"] if c["qv"] < 0.35 else -np.inf)
    splash = best(lambda c: (0.35 - c["qa"]) + 0.5 * c["qv"] + 0.3 * c["qf"] if c["qa"] < 0.35 and c["pure"] and c["state"] in (1, 2) and c["qv"] > 0.7 else -np.inf)
    return [("干净 S1", clean), ("过力 S3", over), ("起雾", fog), ("溅水", splash)]


def log_mel(audio, sr, t_a0, t_now, mel_fb):
    i_end = int(round((t_now - t_a0) * sr))
    n = int(round(WINDOW_S * sr))
    i_start = i_end - n
    wav = np.zeros(n, dtype=np.float32)
    a_l, a_r = max(0, i_start), min(len(audio), i_end)
    if a_r > a_l:
        wav[a_l - i_start : a_r - i_start] = audio[a_l:a_r]
    _, _, zxx = stft(wav, fs=sr, nperseg=1024, noverlap=544, boundary=None)
    mel = mel_fb @ (np.abs(zxx) ** 2)
    logm = np.log1p(mel * 1e4).T
    out = np.zeros((40, 96), dtype=np.float32)
    k = min(40, logm.shape[0])
    out[-k:] = logm[-k:]
    hop = int(sr * 0.01)
    env = np.array([np.sqrt(np.mean(wav[i : i + hop] ** 2)) for i in range(0, len(wav) - hop, hop)])
    return out, env


def slice_window(sess, t_rel):
    t_now = sess["t0"] + t_rel
    t0 = t_now - WINDOW_S
    fv = (sess["t_v"] >= t0) & (sess["t_v"] <= t_now)
    ff = (sess["t_f"] >= t0) & (sess["t_f"] <= t_now)
    fg = (sess["t_g"] >= t0) & (sess["t_g"] <= t_now)
    fq = (sess["t_q"] >= t0) & (sess["t_q"] <= t_now)
    frames = sess["frames"][fv]
    imgs = frames.transpose(0, 3, 1, 2).astype(np.float32) / 255.0
    mel, env = log_mel(sess["audio"], sess["sr"], sess["t_a0"], t_now, sess["mel_fb"])
    wrench = sess["wrench"][ff]
    return {
        "t_force": (sess["t_f"][ff] - t0) * 1000.0,
        "fz": wrench[:, 2],
        "ft": np.linalg.norm(wrench[:, :2], axis=1),
        "env": env,
        "mel": mel,
        "frames": frames,
        "t_vis": (sess["t_v"][fv] - t0) * 1000.0,
        "rho_v_hat": vision_quality(imgs) if len(imgs) else np.zeros(0),
        "rho_f_hat": force_quality(wrench[:, 2]) if len(wrench) else 0.0,
        "rho_a_hat": audio_quality(mel),
        "t_geom": (sess["t_g"][fg] - t0) * 1000.0,
        "dg": sess["geom"][fg, 0] * 1000.0,
        "ds": sess["geom"][fg, 1] * 1000.0,
        "vt": sess["geom"][fg, 4] * 1000.0,
        "t_rho": (sess["t_q"][fq] - t0) * 1000.0,
        "qv": sess["q_v"][fq],
        "qf": sess["q_f"][fq],
        "qa": sess["q_a"][fq],
    }


def attach_media(sess):
    vis = np.load(sess["dir"] / "vision_frames.npz")
    audio, sr = load_wav(sess["dir"] / "audio_48k.wav")
    sess["t_v"] = vis["timestamps_s"]
    sess["frames"] = vis["frames_uint8"]
    sess["audio"] = audio
    sess["sr"] = sr
    sess["mel_fb"] = build_mel_filterbank(sr=sr)


def frame_strip(frames, n=4):
    if len(frames) == 0:
        return np.full((64, 64, 3), 255, dtype=np.uint8)
    idx = np.linspace(0, len(frames) - 1, min(n, len(frames))).astype(int)
    gap = np.full((frames.shape[1], 3, 3), 255, dtype=np.uint8)
    parts = []
    for k, i in enumerate(idx):
        if k:
            parts.append(gap)
        parts.append(frames[i])
    return np.concatenate(parts, axis=1)


def geom_table(sessions):
    cols = {s: [] for s in range(4)}
    split = {"S3 过力": [], "S3 贴龈": []}
    for sess in sessions:
        t_rel = sess["t_g"] - sess["t0"]
        st = sess["states"][np.clip(np.searchsorted(sess["t_lbl"], sess["t_g"], side="right") - 1, 0, len(sess["states"]) - 1)]
        for s in range(4):
            cols[s].append(sess["geom"][st == s])
        for name, kind in (("S3 过力", "overforce"), ("S3 贴龈", "near_gingiva")):
            mask = np.zeros(len(t_rel), dtype=bool)
            for h in sess["hazards"]:
                if h["kind"] == kind:
                    mask |= (t_rel >= h["onset"]) & (t_rel < h["end"])
            split[name].append(sess["geom"][mask])
    groups = [(f"S{s}", np.concatenate(cols[s])) for s in range(4)]
    groups += [(name, np.concatenate(v)) for name, v in split.items()]
    print("day4 geom_6d  均值 / 方差（总体方差）。d_g、d_s 为 mm，v_t 为 mm/s，theta 为 rad；文件里前三个长度量是 SI。")
    header = f"{'状态':<10} {'n':>6} " + " ".join(f"{n:>16}" for n in GEOM_NAMES)
    print(header)
    scale = np.array([1000.0, 1000.0, 1.0, 1.0, 1000.0, 1.0])
    for name, g in groups:
        if len(g) == 0:
            continue
        mu = g.mean(axis=0) * scale
        var = g.var(axis=0) * scale ** 2
        print(f"{name:<10} {len(g):6d} " + " ".join(f"{m:7.3f}/{v:7.4f}" for m, v in zip(mu, var)))


def main():
    sessions = [load_session(p) for p in sorted(DAY.glob("session_*"))]
    pool = [c for sess in sessions for c in candidates(sess)]
    chosen = pick(pool)
    by_name = {s["name"]: s for s in sessions}
    loaded = set()
    windows = []
    for title, c in chosen:
        sess = by_name[c["sess"]]
        if c["sess"] not in loaded:
            attach_media(sess)
            loaded.add(c["sess"])
        windows.append((title, c, slice_window(sess, c["t"])))

    print("选中的窗口（相对会话起点的秒，质量为窗内 Oracle 均值，ρ̂ 为模型实际使用的窗口值）")
    for title, c, w in windows:
        rv = float(np.mean(w["rho_v_hat"])) if len(w["rho_v_hat"]) else float("nan")
        print(
            f"{title:<8} {c['sess']} t={c['t']:.3f}s state=S{c['state']} "
            f"qV/qF/qA={c['qv']:.3f}/{c['qf']:.3f}/{c['qa']:.3f} "
            f"rho_hat V/F/A={rv:.3f}/{w['rho_f_hat']:.3f}/{w['rho_a_hat']:.3f} "
            f"fog={c['fog_frac']:.2f} splash={c['splash_frac']:.2f} fault={c['fault_frac']:.2f}"
        )
    geom_table(sessions)

    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
    plt.rcParams["axes.unicode_minus"] = False
    fig, axes = plt.subplots(5, 4, figsize=(16.8, 13.2), dpi=140, gridspec_kw={"height_ratios": [1.15, 1.05, 0.85, 1.2, 1.2]})
    mels = np.concatenate([w["mel"].ravel() for _, _, w in windows])
    vmin, vmax = np.percentile(mels, [2, 98])
    for col, (title, c, w) in enumerate(windows):
        ax_f, ax_a, ax_v, ax_g, ax_r = axes[:, col]
        ax_f.plot(w["t_force"], w["fz"], color="#1f77b4", lw=0.9, label="法向 Fz")
        ax_f.plot(w["t_force"], w["ft"], color="#ff7f0e", lw=0.9, label="切向 |F|")
        ax_f.set_title(f"{title}\n{c['sess']}  t={c['t']:.2f}s  S{c['state']}\nqV/qF/qA={c['qv']:.2f}/{c['qf']:.2f}/{c['qa']:.2f}", fontsize=9, pad=3)
        ax_f.set_xlim(0, WINDOW_S * 1000)
        ax_f.grid(alpha=0.3)

        ax_a.imshow(w["mel"].T, origin="lower", aspect="auto", cmap="magma", vmin=vmin, vmax=vmax, extent=[0, WINDOW_S * 1000, 0, 96])
        ax_a.set_xlim(0, WINDOW_S * 1000)
        ax_a.set_ylabel("Mel 频带" if col == 0 else "")

        ax_v.imshow(frame_strip(w["frames"]))
        ax_v.axis("off")

        ax_g.plot(w["t_geom"], w["dg"], color="#d62728", lw=1.0, label="d_g (mm)")
        ax_g.plot(w["t_geom"], w["ds"], color="#9467bd", lw=1.0, label="d_s (mm)")
        ax_gt = ax_g.twinx()
        ax_gt.plot(w["t_geom"], w["vt"], color="#2ca02c", lw=1.0)
        ax_gt.set_ylim(0, 6.0)
        ax_gt.tick_params(axis="y", colors="#2ca02c", labelsize=7)
        if col == 3:
            ax_gt.set_ylabel("v_t (mm/s)", color="#2ca02c", fontsize=8)
        ax_g.set_xlim(0, WINDOW_S * 1000)
        ax_g.set_ylim(0, 3.2)
        ax_g.grid(alpha=0.3)
        ax_g.set_xlabel(f"均值 d_g {w['dg'].mean():.2f} mm    d_s {w['ds'].mean():.2f} mm    v_t {w['vt'].mean():.2f} mm/s", fontsize=7)

        ax_r.plot(w["t_rho"], w["qv"], color="#1f77b4", lw=1.1, label="Oracle q_V")
        ax_r.plot(w["t_rho"], w["qf"], color="#ff7f0e", lw=1.1, label="Oracle q_F")
        ax_r.plot(w["t_rho"], w["qa"], color="#2ca02c", lw=1.1, label="Oracle q_A")
        if len(w["t_vis"]):
            ax_r.plot(w["t_vis"], w["rho_v_hat"], color="#1f77b4", ls="none", marker="o", ms=3.5, label="在线 rho_V 逐帧")
        ax_r.axhline(w["rho_f_hat"], color="#ff7f0e", ls="--", lw=1.0, label="在线 rho_F 窗口")
        ax_r.axhline(w["rho_a_hat"], color="#2ca02c", ls=":", lw=1.2, label="在线 rho_A 窗口")
        rv = float(np.mean(w["rho_v_hat"])) if len(w["rho_v_hat"]) else float("nan")
        ax_r.text(0.5, 0.46, f"在线 V/F/A = {rv:.2f}/{w['rho_f_hat']:.2f}/{w['rho_a_hat']:.2f}", transform=ax_r.transAxes, ha="center", va="center", fontsize=7, bbox={"boxstyle": "round,pad=0.15", "fc": "white", "ec": "0.85", "alpha": 0.9})
        ax_r.set_xlim(0, WINDOW_S * 1000)
        ax_r.set_ylim(-0.05, 1.05)
        ax_r.grid(alpha=0.3)
        ax_r.set_xlabel("窗口内时间 (ms)")

    fz = np.concatenate([w["fz"] for _, _, w in windows])
    ft = np.concatenate([w["ft"] for _, _, w in windows])
    lo = min(fz.min(), ft.min())
    hi = max(fz.max(), ft.max())
    pad = 0.08 * (hi - lo)
    for ax in axes[0, :]:
        ax.set_ylim(lo - pad, hi + pad)
    axes[0, 0].set_ylabel("力 (N)，四列同一标尺")
    axes[2, 0].set_ylabel("视觉帧")
    axes[3, 0].set_ylabel("d_g / d_s (mm)")
    axes[4, 0].set_ylabel("可靠性")
    axes[0, 3].legend(fontsize=7, loc="upper right", framealpha=0.9)
    rho_handles, rho_labels = axes[4, 1].get_legend_handles_labels()
    fig.legend(rho_handles, rho_labels, loc="lower center", ncol=6, fontsize=7.5, frameon=False, bbox_to_anchor=(0.5, -0.005))
    fig.suptitle(
        f"day4 四个 400 ms 窗口。log-mel 共用色标 [{vmin:.2f}, {vmax:.2f}]；红/紫读左轴，绿线 v_t 读右侧绿轴",
        fontsize=12,
    )
    fig.subplots_adjust(left=0.055, right=0.955, top=0.90, bottom=0.075, hspace=0.55, wspace=0.38)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUT)
    print(f"saved {OUT}")


if __name__ == "__main__":
    main()
