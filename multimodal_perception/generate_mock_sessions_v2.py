"""Mock multimodal sessions v2.

Differences from v1, each one tied to a flaw that made the v1 closed loop
uninformative:
- random state timelines; every hazard has a gradual 0.8-1.2 s lead-in so a
  perception-driven controller can react before a hard threshold trips;
- S1 and S2 draw tangential force and ripple from the same ranges, one draw
  per segment, so force alone does not separate them;
- overforce adds only a weak force offset inside that same spread; the 7.8 kHz
  tone and the tip motion carry S3, and the 2.4 N hard stop is not reached;
- splash replaces the 7.8 kHz and 9-13 kHz tones with band-limited noise;
- sensor zero offsets and a registration bias shift measured signals away
  from the physical ones the labels are defined on;
- modality degradation (fog, splash, force noise) and day-level drift;
- ground-truth quality lives in quality_oracle.npz, never in the stream
  files; rho must be estimated from the signals.
"""
import json
import wave
from pathlib import Path
import numpy as np
from scipy.signal import lfilter, spectrogram
import matplotlib.pyplot as plt

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

SR = 48000
DURATION_S = 10.0
STATE_COLORS = {0: "#94A3B8", 1: "#2C5E8A", 2: "#1E7A7A", 3: "#B91C1C"}
STATE_NAMES = {0: "S0 非接触", 1: "S1 正常接触", 2: "S2 沉积接触", 3: "S3 危险异常"}


def smoothstep(x):
    x = np.clip(x, 0.0, 1.0)
    return x * x * (3.0 - 2.0 * x)


def one_pole(x, tau_s, dt):
    a = np.exp(-dt / tau_s)
    return lfilter([1.0 - a], [1.0, -a], x)


def build_timeline(rng, duration):
    segs = [[0.0, rng.uniform(0.6, 1.2), 0]]
    hazards = []
    t = segs[0][1]
    while t < duration - 2.5:
        ramp = rng.uniform(0.8, 1.2)
        s3 = rng.uniform(0.6, 1.0)
        n_work = rng.randint(1, 4)
        for i in range(n_work):
            lo = ramp + 0.3 if i == n_work - 1 else 0.8
            d = rng.uniform(lo, max(lo + 0.3, 1.8))
            segs.append([t, min(t + d, duration), int(rng.choice([1, 2]))])
            t += d
        if t + s3 + 0.5 > duration:
            break
        hazards.append(
            {"kind": "overforce" if rng.rand() < 0.5 else "near_gingiva", "ramp_start": t - ramp, "onset": t, "end": t + s3}
        )
        segs.append([t, t + s3, 3])
        t += s3
        d0 = rng.uniform(0.5, 0.8)
        segs.append([t, min(t + d0, duration), 0])
        t += d0
    segs.append([t, duration, 0])
    segs = [s for s in segs if s[1] > s[0]]
    return segs, hazards


def state_lookup(segs):
    starts = np.array([s[0] for s in segs])
    states = np.array([s[2] for s in segs], dtype=np.int64)

    def f(t):
        return states[np.searchsorted(starts, t, side="right") - 1]

    return f


def hazard_lookup(hazards):
    def f(t):
        kind = np.zeros(len(t), dtype=np.int64)  # 0 none, 1 overforce, 2 gingiva
        p = np.zeros(len(t))
        for h in hazards:
            m_ramp = (t >= h["ramp_start"]) & (t < h["onset"])
            m_s3 = (t >= h["onset"]) & (t < h["end"])
            k = 1 if h["kind"] == "overforce" else 2
            kind[m_ramp] = k
            kind[m_s3] = k
            p[m_ramp] = smoothstep((t[m_ramp] - h["ramp_start"]) / (h["onset"] - h["ramp_start"]))
            p[m_s3] = smoothstep((t[m_s3] - h["onset"]) / (h["end"] - h["onset"]))
        return kind, p

    return f


def sample_day_params(rng, day_idx, n_days):
    drift = 1.0 + 0.6 * day_idx / max(n_days - 1, 1)
    return {
        "light_gain": rng.uniform(0.85, 1.15),
        "vision_noise": rng.uniform(6.0, 14.0),
        "tip_jitter_px": rng.uniform(0.6, 1.4),
        "max_fog_windows": int(rng.randint(0, 2) + round(drift)),
        "fog_alpha": (0.55, 0.85),
        "mic_gain": rng.uniform(0.7, 1.3) / drift,
        "ambient_noise": rng.uniform(0.02, 0.05),
        "max_splash_windows": int(2 + round(drift)),
        "splash_depth": (0.80, 1.0),
        "force_bias_n": rng.uniform(-0.15, 0.15),
        "force_noise_n": rng.uniform(0.05, 0.07),
        "max_force_faults": int(2 + round(drift)),
        "force_fault_gain": (14.0, 18.0),
        "dg_bias_mm": rng.uniform(-0.15, 0.15),
        "calculus_contrast": (max(6.0, 10.0 - 4.0 * day_idx), max(20.0, 60.0 - 18.0 * day_idx)),
        "audio_band_gain": (max(0.04, 0.1 - 0.02 * day_idx), 0.3),
    }


def sample_session_params(rng, day):
    return {
        "dg_base_mm": rng.uniform(2.0, 2.4),
        "dg_min_mm": rng.uniform(0.2, 0.35),
        "patch_x": rng.uniform(22.0, 42.0),
        "patch_y": rng.uniform(26.0, 40.0),
        "patch_w": rng.uniform(8.0, 16.0),
        "patch_h": rng.uniform(6.0, 12.0),
        "patch_contrast": rng.uniform(*day["calculus_contrast"]),
        "tone1_n": rng.uniform(0.08, 0.2),
        "band_n": rng.uniform(*day["audio_band_gain"]),
        "band_shape": rng.uniform(0.3, 1.0, size=6),
        "harsh_n": rng.uniform(0.2, 1.0),
        "r_g": rng.uniform(0.85, 0.97),
        "v_t_contact": rng.uniform(3.0, 4.5),
    }


def apply_contact_force(t, segs, kind, progress, rng):
    """S1 and S2 (and the S3 interval) share one force distribution.

    Each segment draws its own tangential level, ripple amplitude and ripple
    frequency from the same bounds. Overforce only adds a small offset, smaller
    than the segment-to-segment spread, so a force-only model cannot cut S3
    out with a threshold.
    """
    fz = np.zeros(len(t))
    fx = np.zeros(len(t))
    for start, stop, state in segs:
        if int(state) == 0:
            continue
        inside = (t >= start) & (t < stop)
        if not np.any(inside):
            continue
        amp = float(rng.uniform(0.07, 0.15))
        freq = float(rng.uniform(8.0, 32.0))
        bias = float(rng.uniform(-0.12, 0.12))
        level = float(rng.uniform(0.20, 0.40))
        fz[inside] = 1.0 + bias + amp * np.sin(2 * np.pi * freq * t[inside])
        fx[inside] = level
    fz = fz + np.where(kind == 1, 0.08 * progress, 0.0)
    return fz, fx


def splash_mask(t, depth, rng):
    """Noise from 2-16 kHz. A tonal comb stays peaky, so the flatness estimator
    never left rho=1; broadband energy both raises flatness and covers 7.8 kHz
    and 9-13 kHz.
    """
    spec = np.fft.rfft(rng.normal(0.0, 1.0, len(t)))
    freq = np.fft.rfftfreq(len(t), 1.0 / SR)
    spec[(freq < 2000.0) | (freq > 16000.0)] = 0.0
    wave = np.fft.irfft(spec, n=len(t))
    wave /= np.sqrt(np.mean(wave ** 2) + 1e-12)
    return 0.45 * wave * np.asarray(depth, dtype=float)


def sample_windows(rng, t_lo, t_hi, n_max, dur_range):
    out = []
    for _ in range(n_max):
        d = rng.uniform(*dur_range)
        s = rng.uniform(t_lo, t_hi - d)
        out.append((s, s + d, rng.uniform(0.0, 1.0)))
    return out


def generate_one_session(out_dir: Path, day_name: str, sess_idx: int, seed: int, day: dict, duration_s: float = DURATION_S):
    out_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.RandomState(seed)
    P = sample_session_params(rng, day)
    segs, hazards = build_timeline(rng, duration_s)
    state_at = state_lookup(segs)
    hazard_at = hazard_lookup(hazards)
    t0 = 1000.0 + sess_idx * 60.0

    fog = sample_windows(rng, 0.8, duration_s, day["max_fog_windows"], (0.8, 1.5))
    fog = [(a, b, rng.uniform(*day["fog_alpha"])) for a, b, _ in fog]
    splash = sample_windows(rng, 0.8, duration_s, day["max_splash_windows"], (1.0, 1.6))
    splash = [(a, b, rng.uniform(*day["splash_depth"])) for a, b, _ in splash]
    ffault = sample_windows(rng, 0.8, duration_s, day["max_force_faults"], (1.0, 1.8))
    ffault = [(a, b, rng.uniform(*day["force_fault_gain"])) for a, b, _ in ffault]

    def window_value(t, windows):
        v = np.zeros(len(t))
        for a, b, s in windows:
            v[(t >= a) & (t <= b)] = s
        return v

    # 1. labels and oracle quality at 50 Hz
    t_lbl = np.arange(0.0, duration_s, 0.02)
    q_v = np.clip(1.0 - 1.2 * window_value(t_lbl, fog), 0.03, 1.0)
    q_a = np.clip(1.0 - window_value(t_lbl, splash), 0.03, 1.0)
    q_f = np.clip(1.0 - 1.1 * (window_value(t_lbl, ffault) - 1.0) / 13.0, 0.03, 1.0)
    np.savez_compressed(out_dir / "labels.npz", timestamps_s=t0 + t_lbl, states=state_at(t_lbl))
    np.savez_compressed(out_dir / "quality_oracle.npz", timestamps_s=t0 + t_lbl, q_v=q_v.astype(np.float32), q_f=q_f.astype(np.float32), q_a=q_a.astype(np.float32))

    # 2. geometry at 125 Hz
    t_r = np.sort(np.clip(np.arange(0.0, duration_s, 1.0 / 125.0) + rng.uniform(-0.001, 0.001, int(duration_s * 125)), 0.0, duration_s))
    st_r = state_at(t_r)
    kind_r, p_r = hazard_at(t_r)
    dg_true = P["dg_base_mm"] + 0.15 * np.sin(1.2 * t_r) + rng.normal(0, 0.02, len(t_r))
    ramp_r = (t_r >= 0) & (kind_r == 2) & (st_r != 3)
    dg_true = np.where(ramp_r, P["dg_base_mm"] - (P["dg_base_mm"] - 0.7) * p_r, dg_true)
    dg_true = np.where((kind_r == 2) & (st_r == 3), 0.7 - (0.7 - P["dg_min_mm"]) * p_r, dg_true)
    dg_meas = dg_true + day["dg_bias_mm"] + rng.normal(0, 0.03, len(t_r))
    ds = np.where(st_r == 0, 1.5 + 0.5 * np.cos(t_r), rng.normal(0.02, 0.04, len(t_r)))
    theta = np.deg2rad(15.0 + 2.0 * np.sin(0.8 * t_r) + rng.normal(0, 0.5, len(t_r)))
    kappa = 0.12 + 0.03 * np.cos(0.5 * t_r)
    v_t = np.where(st_r == 0, 1.5, np.where(st_r == 2, P["v_t_contact"] - 1.5, P["v_t_contact"])) + rng.normal(0, 0.15, len(t_r))
    geom_6d = np.stack([dg_meas / 1000.0, ds / 1000.0, theta, kappa, v_t / 1000.0, np.full_like(t_r, P["r_g"])], axis=-1).astype(np.float32)
    np.savez_compressed(out_dir / "robot_geom.npz", timestamps_s=t0 + t_r, geom_6d=geom_6d)
    np.savez_compressed(out_dir / "geom_true.npz", timestamps_s=t0 + t_r, dg_true_mm=dg_true)

    # 3. force at 200 Hz (true contact + sensor offset and noise)
    t_f = np.sort(np.clip(np.arange(0.0, duration_s, 1.0 / 200.0) + rng.uniform(-0.0005, 0.0005, int(duration_s * 200)), 0.0, duration_s))
    kind_f, p_f = hazard_at(t_f)
    fz_true, fx_true = apply_contact_force(t_f, segs, kind_f, p_f, rng)
    sigma_f = day["force_noise_n"] * window_value(t_f, ffault).clip(1.0)
    wrench = rng.normal(0.0, 1.0, size=(len(t_f), 6)) * (sigma_f[:, None] / np.sqrt(3.0))
    wrench[:, 0] += fx_true + rng.normal(0, 0.03, len(t_f)) * window_value(t_f, ffault).clip(1.0)
    wrench[:, 2] += fz_true + day["force_bias_n"] + rng.normal(0, 0.03, len(t_f)) * window_value(t_f, ffault).clip(1.0)
    np.savez_compressed(out_dir / "force_stream.npz", timestamps_s=t0 + t_f, wrench_6d=wrench.astype(np.float32))
    np.savez_compressed(out_dir / "force_true.npz", timestamps_s=t0 + t_f, fz_true_n=fz_true)

    # 4. vision at 30 Hz
    t_v_all = np.arange(0.0, duration_s, 1.0 / 30.0)
    keep = rng.rand(len(t_v_all)) > 0.03
    t_v = t_v_all[keep]
    st_v = state_at(t_v)
    kind_v, p_v = hazard_at(t_v)
    p_total = np.zeros(len(t_v))
    for h in hazards:
        m = (t_v >= h["ramp_start"]) & (t_v <= h["end"])
        p_total[m] = smoothstep((t_v[m] - h["ramp_start"]) / (h["end"] - h["ramp_start"]))
    left_x = P["patch_x"] - P["patch_w"] / 2 - 8
    target_x = np.where(st_v == 2, P["patch_x"] + 2.0 * np.sin(0.7 * t_v), np.where(st_v == 0, 32.0 + 6.0 * np.sin(0.8 * t_v), (left_x if left_x >= 14 else P["patch_x"] + P["patch_w"] / 2 + 8) + 3.0 * np.sin(0.5 * t_v)))
    tip_x = one_pole(target_x, 0.25, 1.0 / 30.0) + rng.normal(0, day["tip_jitter_px"], len(t_v))
    tip_y = np.where(st_v == 0, 6.0, 30.0) + np.where(kind_v == 1, 3.0 * p_v, 0.0) + np.where(kind_v == 2, 17.0 * p_total, 0.0)
    tip_y += rng.normal(0, day["tip_jitter_px"], len(t_v))
    fog_v = window_value(t_v, fog)
    frames = np.zeros((len(t_v), 64, 64, 3), dtype=np.uint8)
    px0, px1 = int(P["patch_x"] - P["patch_w"] / 2), int(P["patch_x"] + P["patch_w"] / 2)
    py0, py1 = int(P["patch_y"] - P["patch_h"] / 2), int(P["patch_y"] + P["patch_h"] / 2)
    c = P["patch_contrast"]
    for i in range(len(t_v)):
        img = rng.normal(130, day["vision_noise"], size=(64, 64, 3))
        img[14:50, 12:52] = [232, 228, 210]
        img[50:, :] = [215, 130, 135]
        img[py0:py1, px0:px1] = [232 - 0.3 * c, 228 - 0.8 * c, 210 - 1.2 * c]
        tx, ty = int(round(tip_x[i])), int(round(tip_y[i]))
        tx = int(np.clip(tx, 2, 61))
        tool = [90, 95, 105] if st_v[i] == 0 else [80, 85, 95]
        img[max(ty - 22, 0) : ty, tx : tx + 4] = tool
        img = img * day["light_gain"]
        a = fog_v[i]
        if a > 0:
            img = (1 - a) * img + a * 240.0 + rng.normal(0, 10, size=(64, 64, 3))
            blur = img.copy()
            blur[1:-1, 1:-1] = (img[1:-1, 1:-1] + img[:-2, 1:-1] + img[2:, 1:-1] + img[1:-1, :-2] + img[1:-1, 2:]) / 5.0
            img = blur
        frames[i] = np.clip(img, 0, 255).astype(np.uint8)
    np.savez_compressed(out_dir / "vision_frames.npz", timestamps_s=t0 + t_v, frames_uint8=frames)

    # 5. audio at 48 kHz
    n_a = int(duration_s * SR)
    t_a = np.arange(n_a) / SR
    st_a = state_at(t_a)
    kind_a, p_a = hazard_at(t_a)
    env = np.stack([one_pole((st_a == k).astype(float), 0.02, 1.0 / SR) for k in range(4)], axis=1)
    splash_a = window_value(t_a, splash)
    audible = 1.0 - splash_a
    g = day["mic_gain"]
    audio = audible * g * (0.12 * np.sin(2 * np.pi * 3200 * t_a) + 0.06 * np.sin(2 * np.pi * 6400 * t_a))
    audio += audible * g * P["tone1_n"] * (env[:, 1] + 0.7 * env[:, 2]) * np.sin(2 * np.pi * 5200 * t_a)
    band = np.zeros(n_a)
    for freq, weight in zip((9300.0, 9900.0, 10600.0, 11400.0, 12100.0, 12800.0), P["band_shape"]):
        band += weight * np.sin(2 * np.pi * freq * t_a + rng.uniform(0, 2 * np.pi))
    band /= P["band_shape"].sum()
    audio += audible * g * P["band_n"] * env[:, 2] * band * (0.6 + 0.4 * np.sin(2 * np.pi * 18 * t_a))
    harsh = np.where(kind_a == 1, p_a, 0.0)
    audio += audible * g * P["harsh_n"] * 0.3 * harsh * np.sin(2 * np.pi * 7800 * t_a)
    audio += splash_mask(t_a, splash_a, rng)
    audio += rng.normal(0, 1, n_a) * day["ambient_noise"]
    save_wav_16bit(out_dir / "audio_48k.wav", audio)

    with open(out_dir / "audio_meta.json", "w", encoding="utf-8") as f:
        json.dump({"t0_s": t0, "sample_rate": SR, "duration_s": duration_s}, f, indent=2)
    with open(out_dir / "meta.json", "w", encoding="utf-8") as f:
        json.dump(
            {
                "day": day_name,
                "session": out_dir.name,
                "source": "mock_sim_v2",
                "duration_s": duration_s,
                "t0_monotonic_s": t0,
                "segments": segs,
                "hazards": hazards,
                "fog_windows_s": fog,
                "splash_windows_s": splash,
                "force_fault_windows_s": ffault,
                "day_params": {k: (list(v) if isinstance(v, tuple) else v) for k, v in day.items()},
                "session_params": {k: (v.tolist() if hasattr(v, "tolist") else v) for k, v in P.items()},
                "rates_hz": {"vision": 30, "force": 200, "audio": SR, "robot_geom": 125},
            },
            f,
            ensure_ascii=False,
            indent=2,
        )
    return hazards


def save_wav_16bit(path: Path, samples: np.ndarray, sr: int = SR):
    pcm = (np.clip(samples, -1.0, 1.0) * 32767.0).astype(np.int16)
    with wave.open(str(path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(sr)
        wf.writeframes(pcm.tobytes())


def read_wav(path: Path):
    with wave.open(str(path), "rb") as wf:
        raw = np.frombuffer(wf.readframes(wf.getnframes()), dtype=np.int16).astype(np.float32) / 32767.0
        return raw, wf.getframerate()


def visualize_session(session_dir: Path, save_path: Path):
    meta = json.loads((session_dir / "meta.json").read_text(encoding="utf-8"))
    t0 = meta["t0_monotonic_s"]
    vis = np.load(session_dir / "vision_frames.npz")
    frc = np.load(session_dir / "force_stream.npz")
    ftrue = np.load(session_dir / "force_true.npz")
    geo = np.load(session_dir / "robot_geom.npz")
    lbl = np.load(session_dir / "labels.npz")
    orc = np.load(session_dir / "quality_oracle.npz")
    raw, sr = read_wav(session_dir / "audio_48k.wav")

    fig = plt.figure(figsize=(12.5, 10.0), dpi=170)
    gs = fig.add_gridspec(5, 1, height_ratios=[1.1, 1.3, 1.4, 1.2, 0.95], hspace=0.45)
    ax0 = fig.add_subplot(gs[0])
    n_show = 10
    idxs = np.linspace(0, len(vis["frames_uint8"]) - 1, n_show, dtype=int)
    ax0.imshow(np.concatenate([vis["frames_uint8"][k] for k in idxs], axis=1))
    ax0.set_title("1. 视觉 ROI 关键帧 (30 Hz)，水雾时段对比度下降并模糊", fontsize=10, fontweight="bold")
    ax0.set_yticks([])
    ax0.set_xticks(np.linspace(32, n_show * 64 - 32, n_show))
    ax0.set_xticklabels([f"{vis['timestamps_s'][k]-t0:.1f}s" for k in idxs], fontsize=8.5)

    ax1 = fig.add_subplot(gs[1])
    tf = frc["timestamps_s"] - t0
    ax1.plot(tf, frc["wrench_6d"][:, 2], color="#1B365D", lw=1.0, label="测量 Fz (含零偏与噪声)")
    ax1.plot(ftrue["timestamps_s"] - t0, ftrue["fz_true_n"], color="#1B365D", lw=1.6, ls="--", alpha=0.8, label="真实 Fz")
    ax1.axhline(2.4, color="#B91C1C", ls="--", lw=1.0, label="硬停机 2.4 N")
    ax1.axhline(2.0, color="#B91C1C", ls=":", lw=1.0, label="软预警 2.0 N")
    ax1.set_title("2. 力觉 (200 Hz)：S1/S2 共用切向力与纹波，过力不走出这条带", fontsize=10, fontweight="bold")
    ax1.set_ylabel("力 (N)")
    ax1.set_xlim(0, meta["duration_s"])
    ax1.grid(True, ls=":", alpha=0.6)
    ax1.legend(loc="upper left", fontsize=8, ncol=4)

    ax2 = fig.add_subplot(gs[2])
    freqs, times, sxx = spectrogram(raw, fs=sr, nperseg=1024, noverlap=512)
    ax2.pcolormesh(times, freqs / 1000.0, 10 * np.log10(sxx + 1e-10), shading="gouraud", cmap="magma")
    ax2.set_ylim(0, 16)
    ax2.set_title("3. 麦克风频谱：喷溅段用 2–16 kHz 噪声盖住 7.8 与 9–13 kHz", fontsize=10, fontweight="bold")
    ax2.set_ylabel("频率 (kHz)")
    ax2.set_xlim(0, meta["duration_s"])

    ax3 = fig.add_subplot(gs[3])
    tr = geo["timestamps_s"] - t0
    ax3.plot(tr, geo["geom_6d"][:, 0] * 1000.0, color="#1E7A7A", lw=1.5, label="测量 d_g (含配准偏差)")
    ax3.axhline(0.45, color="#B91C1C", ls=":", lw=1.1, label="牙龈硬红线 0.45 mm")
    ax3.axhline(0.8, color="#D97706", ls=":", lw=1.0, label="牙龈预警 0.80 mm")
    ax3.set_title("4. 几何先验 (125 Hz)：近牙龈是渐近过程", fontsize=10, fontweight="bold")
    ax3.set_ylabel("距离 (mm)")
    ax3.set_xlim(0, meta["duration_s"])
    ax3.grid(True, ls=":", alpha=0.6)
    ax3.legend(loc="upper right", fontsize=8, ncol=3)

    ax4 = fig.add_subplot(gs[4])
    tl = lbl["timestamps_s"] - t0
    st = lbl["states"]
    for s_val in range(4):
        mask = st == s_val
        if mask.any():
            ax4.fill_between(tl, 0, 1, where=mask, color=STATE_COLORS[s_val], alpha=0.35, label=STATE_NAMES[s_val])
    tq = orc["timestamps_s"] - t0
    ax4.plot(tq, orc["q_v"], color="#1D4ED8", lw=1.6, label="视觉质量真值 q_V")
    ax4.plot(tq, orc["q_f"], color="#B45309", lw=1.6, label="力觉质量真值 q_F")
    ax4.plot(tq, orc["q_a"], color="#0F766E", lw=1.6, ls="--", label="声学质量真值 q_A")
    for h in meta["hazards"]:
        ax4.axvspan(h["ramp_start"], h["onset"], color="#F59E0B", alpha=0.18)
        ax4.text(h["onset"], 1.05, h["kind"].replace("near_gingiva", "gingiva").replace("overforce", "overF"), fontsize=7, ha="center")
    ax4.set_title("5. 状态真值（橙色带为危险渐变前兆）与仅用于评估的质量真值", fontsize=10, fontweight="bold")
    ax4.set_xlabel("相对时间 (s)", labelpad=3)
    ax4.set_ylabel("质量 q")
    ax4.set_ylim(0, 1.1)
    ax4.set_xlim(0, meta["duration_s"])
    ax4.legend(loc="upper center", bbox_to_anchor=(0.5, -0.6), ncol=7, fontsize=8, frameon=False)
    fig.suptitle(f"v2 模拟会话校验图 ({meta['day']} / {meta['session']})", fontsize=12, fontweight="bold", y=0.997)
    save_path.parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(save_path, dpi=170, bbox_inches="tight")
    plt.close()


def main():
    root = Path("data/multimodal_sessions_v2")
    days = ["day1", "day2", "day3", "day4"]
    sess_per_day = 8
    n_haz = {"overforce": 0, "near_gingiva": 0}
    for d_idx, day in enumerate(days):
        day_rng = np.random.RandomState(500 + d_idx)
        dp = sample_day_params(day_rng, d_idx, len(days))
        for s_idx in range(sess_per_day):
            hz = generate_one_session(root / day / f"session_{s_idx+1:02d}", day, s_idx, seed=7000 + 100 * d_idx + s_idx, day=dp)
            for h in hz:
                n_haz[h["kind"]] += 1
        print(f"[{day}] fog<={dp['max_fog_windows']} splash<={dp['max_splash_windows']} contrast={dp['calculus_contrast']} band={dp['audio_band_gain']} mic={dp['mic_gain']:.2f}", flush=True)
    print(f"[OK] {len(days)} x {sess_per_day} 段 -> {root.resolve()}；危险事件 {n_haz}")
    out = Path("outputs/mock_data_preview_v2")
    visualize_session(root / "day1" / "session_01", out / "v2_day1_session_01.png")
    visualize_session(root / "day4" / "session_03", out / "v2_day4_session_03.png")
    print(f"[OK] 预览图 -> {out.resolve()}")


if __name__ == "__main__":
    main()
