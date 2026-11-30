import json
import wave
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import spectrogram

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

STATE_COLORS = {0: "#94A3B8", 1: "#2C5E8A", 2: "#1E7A7A", 3: "#B91C1C"}
STATE_NAMES = {0: "S0 非接触", 1: "S1 正常接触", 2: "S2 沉积接触", 3: "S3 危险异常"}


def get_state_schedule(t: np.ndarray, mode: str) -> np.ndarray:
    """生成一段 8 秒连续洁牙操作的状态时间轴 (0=S0, 1=S1, 2=S2, 3=S3)"""
    s = np.zeros_like(t, dtype=np.int64)
    if mode == "overforce":
        # 接近(S0) -> 正常牙面(S1) -> 牙结石清洁(S2) -> 突发过力异常(S3) -> 回退(S0)
        s[(t >= 1.2) & (t < 3.0)] = 1
        s[(t >= 3.0) & (t < 5.5)] = 2
        s[(t >= 5.5) & (t < 6.6)] = 3
    else:
        # 接近(S0) -> 牙结石清洁(S2) -> 正常牙面(S1) -> 近牙龈风险(S3) -> 回退(S0)
        s[(t >= 1.0) & (t < 3.4)] = 2
        s[(t >= 3.4) & (t < 5.2)] = 1
        s[(t >= 5.2) & (t < 6.5)] = 3
    return s


def save_wav_16bit(path: Path, samples: np.ndarray, sr: int = 48000):
    clipped = np.clip(samples, -1.0, 1.0)
    pcm = (clipped * 32767.0).astype(np.int16)
    with wave.open(str(path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(sr)
        wf.writeframes(pcm.tobytes())


def generate_one_session(out_dir: Path, day_name: str, sess_idx: int, seed: int, duration_s: float = 8.0):
    out_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.RandomState(seed)

    # 模拟统一主机单调时钟起点（例如开机后第 1000+ 秒）
    t0 = 1000.0 + sess_idx * 30.0
    mode = "overforce" if (sess_idx % 2 == 0) else "near_gingiva"

    # 随机生成水雾遮挡时段 & 强水流噪声时段
    fog_start = rng.uniform(2.2, 4.2)
    fog_end = fog_start + rng.uniform(1.0, 1.5)
    splash_start = rng.uniform(3.5, 5.2)
    splash_end = splash_start + rng.uniform(0.8, 1.2)

    # 1. 参考状态标注 (50 Hz)
    t_lbl = np.arange(0.0, duration_s, 0.02)
    states_lbl = get_state_schedule(t_lbl, mode)
    np.savez_compressed(out_dir / "labels.npz", timestamps_s=t0 + t_lbl, states=states_lbl)

    # 2. 机器人与几何先验流 (125 Hz，带微小异步抖动)
    t_r = np.arange(0.0, duration_s, 1.0 / 125.0) + rng.uniform(-0.001, 0.001, size=int(duration_s * 125))
    t_r = np.clip(np.sort(t_r), 0.0, duration_s)
    st_r = get_state_schedule(t_r, mode)

    d_g = np.full_like(t_r, 2.2) + 0.15 * np.sin(1.2 * t_r) + rng.normal(0, 0.03, len(t_r))  # mm
    d_s = np.where(st_r == 0, 2.0 + 0.5 * np.cos(t_r), rng.normal(0.02, 0.04, len(t_r)))     # mm
    if mode == "near_gingiva":
        d_g = np.where(st_r == 3, 0.35 + rng.normal(0, 0.05, len(t_r)), d_g)                 # 逼近牙龈线 <0.5mm
    theta = np.deg2rad(15.0 + 2.0 * np.sin(0.8 * t_r) + rng.normal(0, 0.5, len(t_r)))        # rad
    kappa = 0.12 + 0.03 * np.cos(0.5 * t_r)
    v_t = np.where(st_r == 0, 1.5, np.where(st_r == 2, 2.5, 4.0)) + rng.normal(0, 0.15, len(t_r))
    r_g = float(rng.uniform(0.88, 0.97))
    geom_6d = np.stack([d_g / 1000.0, d_s / 1000.0, theta, kappa, v_t / 1000.0, np.full_like(t_r, r_g)], axis=-1).astype(np.float32)
    np.savez_compressed(out_dir / "robot_geom.npz", timestamps_s=t0 + t_r, geom_6d=geom_6d)

    # 3. 六维力传感器流 (200 Hz)
    t_f = np.arange(0.0, duration_s, 1.0 / 200.0) + rng.uniform(-0.0005, 0.0005, size=int(duration_s * 200))
    t_f = np.clip(np.sort(t_f), 0.0, duration_s)
    st_f = get_state_schedule(t_f, mode)

    wrench = rng.normal(0.0, 0.03, size=(len(t_f), 6)).astype(np.float32)
    # 法向力 Fz (索引 2) 与切向摩擦力 Fx (索引 0)
    fz = np.zeros_like(t_f)
    fx = np.zeros_like(t_f)
    fz[st_f == 1] = 1.0 + 0.08 * np.sin(8 * t_f[st_f == 1])
    fx[st_f == 1] = 0.25
    # S2 与 S1 在法向力上高度接近（制造真实物理歧义），仅微幅高频颤动略大
    fz[st_f == 2] = 1.03 + 0.12 * np.sin(35 * t_f[st_f == 2])
    fx[st_f == 2] = 0.34 + 0.08 * np.sin(50 * t_f[st_f == 2])
    if mode == "overforce":
        fz[st_f == 3] = 2.55 + 0.35 * np.sin(12 * t_f[st_f == 3])  # 过力异常 (>2.2N)
        fx[st_f == 3] = 0.70
    else:
        fz[st_f == 3] = 1.05 + 0.08 * np.sin(8 * t_f[st_f == 3])   # 近牙龈风险（力值看似正常！）
        fx[st_f == 3] = 0.28
    wrench[:, 0] += fx
    wrench[:, 2] += fz
    rho_f = np.full(len(t_f), 0.96, dtype=np.float32)
    np.savez_compressed(out_dir / "force_stream.npz", timestamps_s=t0 + t_f, wrench_6d=wrench, rho_f=rho_f)

    # 4. 视觉 ROI 流 (30 Hz，模拟轻微随机丢帧)
    t_v_all = np.arange(0.0, duration_s, 1.0 / 30.0)
    keep = rng.rand(len(t_v_all)) > 0.03  # 3% 丢帧率
    t_v = t_v_all[keep]
    st_v = get_state_schedule(t_v, mode)
    frames = np.zeros((len(t_v), 64, 64, 3), dtype=np.uint8)
    rho_v = np.ones(len(t_v), dtype=np.float32)

    for i, (ti, si) in enumerate(zip(t_v, st_v)):
        img = rng.normal(130, 12, size=(64, 64, 3))
        # 画牙齿底色（偏象牙白）
        img[14:52, 12:52] = [232, 228, 210]
        # 底部画粉红牙龈线
        img[50:, :] = [215, 130, 135]
        # 按状态绘制特征
        if si == 0:
            # 悬空：工具尖端偏上远离
            img[4:16, 30:35] = [90, 95, 105]
        elif si == 1:
            # 正常牙面接触：工具贴合干净牙面
            img[20:42, 30:34] = [80, 85, 95]
        elif si == 2:
            # 沉积接触：牙面带模拟人工结石（偏黄/粉斑块）+ 工具接触
            img[26:44, 20:44] = [215, 165, 85]
            img[20:42, 30:34] = [80, 85, 95]
        elif si == 3:
            # 异常：工具下压侵入牙龈边缘或大幅偏移
            y_shift = 44 if mode == "near_gingiva" else 34
            img[y_shift - 12 : y_shift + 12, 30:35] = [190, 40, 40]

        # 注入水雾遮挡（白雾叠加 + 显著降低视觉可靠性 rho_v）
        if fog_start <= ti <= fog_end:
            img = 0.25 * img + 0.75 * 240.0 + rng.normal(0, 15, size=(64, 64, 3))
            rho_v[i] = float(rng.uniform(0.04, 0.12))
        else:
            rho_v[i] = float(rng.uniform(0.88, 0.98))

        frames[i] = np.clip(img, 0, 255).astype(np.uint8)
    np.savez_compressed(out_dir / "vision_frames.npz", timestamps_s=t0 + t_v, frames_uint8=frames, rho_v=rho_v)

    # 5. 非接触麦克风原始音频流 (48 kHz WAV)
    sr = 48000
    n_a = int(duration_s * sr)
    t_a = np.arange(n_a) / sr
    st_a = get_state_schedule(t_a, mode)

    # 超声洁牙器本底啸叫 (3.2 kHz + 6.4 kHz 谐波模拟可听亚谐波) + 微弱环境白噪
    audio = 0.12 * np.sin(2 * np.pi * 3200 * t_a) + 0.06 * np.sin(2 * np.pi * 6400 * t_a) + rng.normal(0, 0.03, n_a)
    # S1: 中频稳定摩擦 (5.2 kHz)
    m1 = st_a == 1
    audio[m1] += 0.18 * np.sin(2 * np.pi * 5200 * t_a[m1])
    # S2: 接触结石产生显著高频刮擦能量 (9.5 kHz + 12.8 kHz 调制)
    m2 = st_a == 2
    audio[m2] += (0.28 * np.sin(2 * np.pi * 9500 * t_a[m2]) + 0.22 * np.sin(2 * np.pi * 12800 * t_a[m2])) * (0.6 + 0.4 * np.sin(2 * np.pi * 18 * t_a[m2]))
    # S3 过力：尖锐刮擦冲击
    m3 = st_a == 3
    if mode == "overforce":
        audio[m3] += 0.35 * np.sin(2 * np.pi * 7800 * t_a[m3]) + rng.normal(0, 0.15, m3.sum())
    else:
        audio[m3] += 0.16 * np.sin(2 * np.pi * 5200 * t_a[m3])

    # 注入强水流/吸唾宽带噪声（降低声学可靠性 rho_a）
    m_splash = (t_a >= splash_start) & (t_a <= splash_end)
    audio[m_splash] += rng.normal(0, 0.45, m_splash.sum())
    save_wav_16bit(out_dir / "audio_48k.wav", audio, sr=sr)

    t_rho_a = np.arange(0.0, duration_s, 0.02)
    rho_a = np.where((t_rho_a >= splash_start) & (t_rho_a <= splash_end), 0.08, 0.92).astype(np.float32)
    with open(out_dir / "audio_meta.json", "w", encoding="utf-8") as f:
        json.dump(
            {
                "t0_s": t0,
                "sample_rate": sr,
                "duration_s": duration_s,
                "splash_window_s": [round(splash_start, 2), round(splash_end, 2)],
                "rho_a_timestamps_s": (t0 + t_rho_a).tolist(),
                "rho_a": rho_a.tolist(),
            },
            f,
            indent=2,
        )

    # 6. 元数据
    with open(out_dir / "meta.json", "w", encoding="utf-8") as f:
        json.dump(
            {
                "day": day_name,
                "session": out_dir.name,
                "source": "mock_sim_v1",
                "scenario_mode": mode,
                "t0_monotonic_s": t0,
                "duration_s": duration_s,
                "registration_quality_rg": round(r_g, 4),
                "fog_window_s": [round(fog_start, 2), round(fog_end, 2)],
                "splash_window_s": [round(splash_start, 2), round(splash_end, 2)],
                "rates_hz": {"vision": 30, "force": 200, "audio": 48000, "robot_geom": 125},
            },
            f,
            ensure_ascii=False,
            indent=2,
        )


def visualize_session(session_dir: Path, save_path: Path):
    """生成五轨异步时间对齐总览图，直观检查多模态数据质量"""
    meta = json.loads((session_dir / "meta.json").read_text(encoding="utf-8"))
    t0 = meta["t0_monotonic_s"]
    vis = np.load(session_dir / "vision_frames.npz")
    frc = np.load(session_dir / "force_stream.npz")
    geo = np.load(session_dir / "robot_geom.npz")
    lbl = np.load(session_dir / "labels.npz")
    ameta = json.loads((session_dir / "audio_meta.json").read_text(encoding="utf-8"))

    with wave.open(str(session_dir / "audio_48k.wav"), "rb") as wf:
        raw = np.frombuffer(wf.readframes(wf.getnframes()), dtype=np.int16).astype(np.float32) / 32767.0
        sr = wf.getframerate()

    fig = plt.figure(figsize=(12.5, 9.2), dpi=170)
    gs = fig.add_gridspec(5, 1, height_ratios=[1.1, 1.3, 1.4, 1.2, 0.95], hspace=0.42)

    # 1. 视觉 ROI 关键帧条带 (30 Hz)
    ax0 = fig.add_subplot(gs[0])
    n_show = 8
    idxs = np.linspace(0, len(vis["frames_uint8"]) - 1, n_show, dtype=int)
    strip = np.concatenate([vis["frames_uint8"][k] for k in idxs], axis=1)
    ax0.imshow(strip)
    ax0.set_title(f"1. 视觉 ROI 关键帧采样 (30 Hz) | 灰白段为水雾遮挡 {meta['fog_window_s']} s", fontsize=10, fontweight="bold")
    ax0.set_yticks([])
    ticks = np.linspace(32, strip.shape[1] - 32, n_show)
    ax0.set_xticks(ticks)
    ax0.set_xticklabels([f"{vis['timestamps_s'][k]-t0:.1f}s" for k in idxs], fontsize=8.5)

    # 2. 六维力时序 (200 Hz)
    ax1 = fig.add_subplot(gs[1])
    tf = frc["timestamps_s"] - t0
    ax1.plot(tf, frc["wrench_6d"][:, 2], color="#1B365D", lw=1.3, label="法向力 Fz (N)")
    ax1.plot(tf, frc["wrench_6d"][:, 0], color="#C87D20", lw=1.1, alpha=0.85, label="切向力 Fx (N)")
    ax1.axhline(2.0, color="#B91C1C", ls="--", lw=1.0, alpha=0.7, label="2.0 N 安全预警线")
    ax1.set_title("2. 六维力觉原始高频流 (200 Hz) — 注意 S1 与 S2 在法向力高度接近", fontsize=10, fontweight="bold")
    ax1.set_ylabel("力 (N)")
    ax1.set_xlim(0, meta["duration_s"])
    ax1.grid(True, ls=":", alpha=0.6)
    ax1.legend(loc="upper left", fontsize=8, ncol=3)

    # 3. 声学 48 kHz 频谱图
    ax2 = fig.add_subplot(gs[2])
    freqs, times, sxx = spectrogram(raw, fs=sr, nperseg=1024, noverlap=512)
    ax2.pcolormesh(times, freqs / 1000.0, 10 * np.log10(sxx + 1e-10), shading="gouraud", cmap="magma")
    ax2.set_ylim(0, 16)
    ax2.set_title(f"3. 非接触麦克风 48 kHz 频谱图 — S2 高频刮擦 (9.5–13 kHz) 与水流强噪 {meta['splash_window_s']} s", fontsize=10, fontweight="bold")
    ax2.set_ylabel("频率 (kHz)")
    ax2.set_xlim(0, meta["duration_s"])

    # 4. 几何先验流 (125 Hz)
    ax3 = fig.add_subplot(gs[3])
    tr = geo["timestamps_s"] - t0
    ax3.plot(tr, geo["geom_6d"][:, 0] * 1000.0, color="#1E7A7A", lw=1.5, label="到牙龈线距离 d_g (mm)")
    ax3.plot(tr, geo["geom_6d"][:, 1] * 1000.0, color="#2C5E8A", lw=1.5, label="牙面有符号间隙 d_s (mm)")
    ax3.axhline(0.6, color="#B91C1C", ls=":", lw=1.1, label="牙龈高风险边界 (0.6 mm)")
    ax3.set_title("4. 几何先验特征流 (125 Hz) — 提供空间间隙与牙龈风险约束", fontsize=10, fontweight="bold")
    ax3.set_ylabel("距离 (mm)")
    ax3.set_xlim(0, meta["duration_s"])
    ax3.grid(True, ls=":", alpha=0.6)
    ax3.legend(loc="upper right", fontsize=8, ncol=3)

    # 5. 状态真值条 + 模态可靠性曲线
    ax4 = fig.add_subplot(gs[4])
    tl = lbl["timestamps_s"] - t0
    st = lbl["states"]
    for s_val in range(4):
        mask = st == s_val
        if mask.any():
            ax4.fill_between(tl, 0, 1, where=mask, color=STATE_COLORS[s_val], alpha=0.35, label=STATE_NAMES[s_val])
    ax4.plot(vis["timestamps_s"] - t0, vis["rho_v"], color="#1D4ED8", lw=1.6, label="视觉可靠性 ρ_V")
    ax4.plot(np.array(ameta["rho_a_timestamps_s"]) - t0, ameta["rho_a"], color="#0F766E", lw=1.6, ls="--", label="声学可靠性 ρ_A")
    ax4.set_title("5. 接触状态真值 (S0–S3) 与实时模态可靠性曲线", fontsize=10, fontweight="bold")
    ax4.set_xlabel("相对时间 (s)", labelpad=3)
    ax4.set_ylabel("可靠性 ρ")
    ax4.set_ylim(0, 1.08)
    ax4.set_xlim(0, meta["duration_s"])
    ax4.legend(loc="upper center", bbox_to_anchor=(0.5, -0.62), ncol=6, fontsize=8, frameon=False)

    fig.suptitle(f"异步多模态原始采集数据校验图 ({meta['day']} / {meta['session']} / 工况: {meta['scenario_mode']})", fontsize=12, fontweight="bold", y=0.995)
    save_path.parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(save_path, dpi=170, bbox_inches="tight")
    plt.close()


def main():
    root = Path("data/multimodal_sessions")
    days = ["day1", "day2", "day3"]
    sess_per_day = 4  # 3天 × 4段 = 12段（共 96 秒连续异步多模态流，足够验证全链路）

    count = 0
    for d_idx, day in enumerate(days):
        for s_idx in range(sess_per_day):
            sess_dir = root / day / f"session_{s_idx+1:02d}"
            generate_one_session(sess_dir, day, s_idx, seed=1000 * d_idx + s_idx + 7, duration_s=8.0)
            count += 1

    print(f"[OK] 已生成 {count} 段异步多模态原始会话数据，保存至: {root.resolve()}")

    # 分别画两张不同异常工况（过力 vs 近牙龈）的五轨校验图
    out_fig_dir = Path("outputs/mock_data_preview")
    visualize_session(root / "day1" / "session_01", out_fig_dir / "preview_overforce_session.png")
    visualize_session(root / "day1" / "session_02", out_fig_dir / "preview_near_gingiva_session.png")
    print(f"[OK] 五轨时间对齐预览图已保存至: {out_fig_dir.resolve()}")


if __name__ == "__main__":
    main()
