"""把真机预采集按 400 ms / 40 ms 对齐，并画出三张图。

给出 --segments_csv 时，每个工况向前寻找最近的 1 秒悬空静止窗做局部力零点。
真机声觉可靠性在本脚本里单独标定：窗口 RMS 低于 0.0009 视为可靠，
发声窗再按 2–16 kHz 平坦度 [0.10, 0.42] 线性映射。仿真估计器的阈值不动。
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager, patheffects
from matplotlib.patches import Rectangle
from matplotlib.transforms import blended_transform_factory
from scipy.signal import stft, welch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "multimodal_perception"))

from async_session_dataset import build_mel_filterbank
from reliability_estimator import force_quality, vision_quality


WINDOW_S = 0.4
HOP_S = 0.04
STATE_ORDER = (0, 1, 2, 3)
STATE_LABELS = {0: "S0 空载", 1: "S1 正常釉质", 2: "S2 人工牙石", 3: "S3 牙龈/过力"}
CONDITION_ORDER = (
    "S0_silent",
    "S0_air",
    "S1_dry",
    "S2_dry",
    "S3a_gingiva",
    "S3b_overforce",
    "S1_wet",
    "S2_wet",
)
# session_20261212_220732：安静、空载气吹和牙龈轻触的窗口 RMS 低于此门，
# 发声窗再用 2–16 kHz 平坦度做线性映射。仿真估计器的阈值不在这里改。
REAL_RMS_GATE = 0.0009
REAL_FLAT_LO = 0.10
REAL_FLAT_HI = 0.42
HI_BAND_HZ = (6000.0, 16000.0)
MID_BAND_HZ = (2000.0, 6000.0)
FIG2_FOCUS = ("S1_dry", "S2_dry", "S3a_gingiva", "S1_wet")
FIG2_TITLES = {
    "S1_dry": "S1_dry",
    "S2_dry": "S2_dry",
    "S3a_gingiva": "S3a",
    "S1_wet": "S1_wet",
}
# 口内牙弓在画面中下部。分数坐标是相对整幅原始彩色帧的 (x0, x1, y0, y1)。
ROI_BOX = (0.28, 0.68, 0.48, 0.88)
STILL_WINDOW_S = 1.0
STILL_LOOK_S = 12.0
STILL_STD_MAX = 0.05
STILL_HOP_S = 0.05
MIN_BIAS_SAMPLES = 10
STFT_NPERSEG = 1024
STFT_NOVERLAP = 544
# fig2 频谱只用于显示，不参与 rho_A 或 Hi/Mid 计算。
SPEC_WIN_S = 4.0
SPEC_HOP_S = 0.10
SPEC_FRAME_S = 0.05
SPEC_NFFT = 2048
SPEC_HOP = 256
SPEC_FMAX_HZ = 16000.0
SPEC_DB_SPAN = 68.0
SPEC_DB_Q = 99.5
SPEC_COLORS = ("#1B365D", "#C47B4A", "#0E6B4F", "#5B8FA8")


def use_chinese_font():
    path = Path("C:/Windows/Fonts/msyh.ttc")
    if path.exists():
        font_manager.fontManager.addfont(str(path))
        plt.rcParams["font.sans-serif"] = ["Microsoft YaHei"]
    plt.rcParams["axes.unicode_minus"] = False


def read_csv(path):
    with path.open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def latest_session(root):
    sessions = sorted(p for p in root.glob("session_*") if (p / "meta.json").exists())
    if not sessions:
        raise FileNotFoundError(f"{root} 下没有带 meta.json 的 session")
    return sessions[-1]


def load_segments(path):
    rows = read_csv(path)
    if not rows:
        raise ValueError(f"{path} 是空的")
    missing = [name for name in ("label", "water", "t_start", "t_end") if name not in rows[0]]
    if missing:
        raise ValueError(f"{path} 缺少列: {', '.join(missing)}")
    segments = []
    for row in rows:
        label = row["label"].strip()
        if not label:
            continue
        start = float(row["t_start"])
        end = float(row["t_end"])
        if end <= start:
            raise ValueError(f"{label} 的 t_end 必须大于 t_start")
        water = int(float(row["water"]))
        if water not in (0, 1):
            raise ValueError(f"{label} 的 water 只能是 0 或 1")
        segments.append({"label": label, "water": water, "t_start": start, "t_end": end})
    if not segments:
        raise ValueError(f"{path} 没有有效时间段")
    return segments


def load_session(path):
    meta_path = path / "meta.json"
    meta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.exists() else {}
    force_rows = read_csv(path / "force_stream.csv")
    force_t = np.array([int(row["t_mono_ns"]) for row in force_rows], dtype=np.int64)
    force_raw = np.array(
        [[float(row[k]) for k in ("fx", "fy", "fz", "tx", "ty", "tz")] for row in force_rows],
        dtype=np.float64,
    )
    labels = read_csv(path / "labels_events.csv") if (path / "labels_events.csv").exists() else []
    events = [{
        "t": int(row["t_mono_ns"]),
        "state": int(row["state"]),
        "water": int(row["water_on"]),
        "suction": int(row["suction_on"]),
    } for row in labels]
    vision_rows = read_csv(path / "vision_index.csv") if (path / "vision_index.csv").exists() else []
    vision_t = np.array([int(row["t_mono_ns"]) for row in vision_rows], dtype=np.int64)
    laplacian = np.array([float(row["laplacian"]) for row in vision_rows], dtype=np.float64)
    chunk_rows = read_csv(path / "audio_chunks.csv") if (path / "audio_chunks.csv").exists() else []
    if "t0_mono_ns" in meta:
        t0 = int(meta["t0_mono_ns"])
    else:
        stamps = []
        if len(force_t):
            stamps.append(int(force_t[0]))
        if len(vision_t):
            stamps.append(int(vision_t[0]))
        if chunk_rows:
            stamps.append(int(chunk_rows[0]["t_mono_ns"]))
        if not stamps:
            raise FileNotFoundError(f"{path} 没有 meta.json，也没有可用的时间戳")
        t0 = min(stamps)
    bias = np.asarray(meta.get("ft", {}).get("bias", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]), dtype=np.float64)
    audio_t, audio, sr = load_audio(path, meta)
    frame_hw, frame_rho, lap_roi = load_vision(path, len(vision_rows))
    n_vision = min(len(vision_t), len(frame_rho))
    return {
        "path": path,
        "meta": meta,
        "t0": t0,
        "bias": bias,
        "force_t": force_t,
        "force_raw": force_raw,
        "force": force_raw - bias,
        "events": events,
        "segments": None,
        "bias_notes": [],
        "vision_t": vision_t[:n_vision],
        "laplacian": laplacian[:n_vision],
        "frame_hw": frame_hw,
        "frame_rho": frame_rho[:n_vision],
        "lap_roi": lap_roi[:n_vision],
        "audio_t": audio_t,
        "audio": audio,
        "sr": sr,
    }


def std3d(block):
    """三维力分量标准差的模长，单位与力读数相同。"""
    if len(block) < 2:
        return float("inf")
    return float(np.linalg.norm(np.std(block[:, :3], axis=0)))


def find_still_window(rel, raw, t_lo, t_hi, nearest_to):
    """在 [t_lo, t_hi) 内找 1 秒静止窗。nearest_to='end' 取最靠近 t_hi 的，'start' 取最靠近 t_lo 的。"""
    if t_hi - t_lo < STILL_WINDOW_S:
        return None
    if nearest_to == "end":
        ends = np.arange(t_hi, t_lo + STILL_WINDOW_S - 1e-9, -STILL_HOP_S)
    else:
        ends = np.arange(t_lo + STILL_WINDOW_S, t_hi + 1e-9, STILL_HOP_S)
    for end in ends:
        start = float(end - STILL_WINDOW_S)
        end = float(end)
        if start < t_lo - 1e-9 or end > t_hi + 1e-9:
            continue
        mask = (rel >= start) & (rel < end)
        block = raw[mask]
        if len(block) < MIN_BIAS_SAMPLES:
            continue
        sigma = std3d(block)
        if sigma < STILL_STD_MAX:
            return {
                "start": start,
                "end": end,
                "std": sigma,
                "mean": block.mean(axis=0),
                "n": int(len(block)),
            }
    return None


def apply_local_bias(session, segments):
    """每个工况用最近的 1 秒悬空静止窗做局部零点，找不到再用全局零点。"""
    session["segments"] = segments
    notes = []
    rel = (session["force_t"].astype(np.float64) - session["t0"]) / 1e9
    raw = session["force_raw"]
    force = raw - session["bias"]
    for index, seg in enumerate(segments):
        prev_end = segments[index - 1]["t_end"] if index else -np.inf
        next_start = segments[index + 1]["t_start"] if index + 1 < len(segments) else seg["t_end"] + STILL_LOOK_S
        before = find_still_window(
            rel, raw,
            max(seg["t_start"] - STILL_LOOK_S, prev_end),
            seg["t_start"],
            "end",
        )
        after = None if before is not None else find_still_window(
            rel, raw,
            seg["t_end"],
            min(seg["t_end"] + STILL_LOOK_S, next_start),
            "start",
        )
        found = before or after
        inside = (rel >= seg["t_start"]) & (rel < seg["t_end"])
        if found is None:
            notes.append(
                f"{seg['label']} [{seg['t_start']:.2f}, {seg['t_end']:.2f}] "
                "前后 12 s 内没有 Std_3D < 0.05 N 的 1 秒静止窗，沿用全局零点"
            )
            seg["bias"] = [float(v) for v in session["bias"]]
            seg["bias_samples"] = 0
            seg["bias_window"] = None
            seg["bias_std3d"] = None
            seg["bias_source"] = "global"
            continue
        force[inside] = raw[inside] - found["mean"]
        seg["bias"] = [float(v) for v in found["mean"]]
        seg["bias_samples"] = found["n"]
        seg["bias_window"] = [round(found["start"], 2), round(found["end"], 2)]
        seg["bias_std3d"] = found["std"]
        seg["bias_source"] = "before" if before is not None else "after"
    session["force"] = force
    session["bias_notes"] = notes


def load_audio(path, meta):
    wav_path = path / "audio.wav"
    chunk_rows = read_csv(path / "audio_chunks.csv")
    sr = int(meta.get("audio", {}).get("samplerate") or 48000)
    if not wav_path.exists() or wav_path.stat().st_size == 0 or not chunk_rows:
        return np.zeros(0, np.int64), np.zeros(0, np.float32), sr
    import soundfile as sf

    audio, file_sr = sf.read(wav_path, dtype="float32", always_2d=False)
    audio = np.asarray(audio, dtype=np.float32).reshape(-1)
    sr = int(file_sr)
    stamps = []
    cursor = 0
    for row in chunk_rows:
        n = int(row["n_samples"])
        if cursor >= len(audio):
            break
        stamps.append(int(row["t_mono_ns"]))
        cursor += n
    # 块回调的时间戳会挤在一起。以第一块的时间戳为第 0 个采样，按采样率均匀铺开。
    origin = int(chunk_rows[0]["t_mono_ns"])
    sample_t = origin + np.rint(np.arange(len(audio)) * (1e9 / sr)).astype(np.int64)
    return sample_t, audio, sr


def roi_slice(height, width):
    x0, x1, y0, y1 = ROI_BOX
    return (
        slice(int(height * y0), int(height * y1)),
        slice(int(width * x0), int(width * x1)),
    )


def load_vision(path, n_index):
    """逐帧计算 rho_V 和牙弓 ROI 的拉普拉斯方差，不把整段彩色视频留在内存里。"""
    video = cv2.VideoCapture(str(path / "color.mp4"))
    rhos = []
    laps = []
    frame_hw = None
    while True:
        ok, bgr = video.read()
        if not ok:
            break
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        if frame_hw is None:
            frame_hw = [int(gray.shape[0]), int(gray.shape[1])]
        box = roi_slice(*gray.shape)
        laps.append(float(cv2.Laplacian(gray[box], cv2.CV_64F).var()))
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        small = cv2.resize(rgb, (64, 64), interpolation=cv2.INTER_AREA)
        chw = np.transpose(small.astype(np.float32) / 255.0, (2, 0, 1))
        rhos.append(float(vision_quality(chw[None, ...])[0]))
    video.release()
    n = min(len(rhos), n_index) if n_index else len(rhos)
    return frame_hw, np.asarray(rhos[:n], dtype=np.float64), np.asarray(laps[:n], dtype=np.float64)


def read_video_frame(path, index):
    video = cv2.VideoCapture(str(path / "color.mp4"))
    video.set(cv2.CAP_PROP_POS_FRAMES, int(index))
    ok, bgr = video.read()
    video.release()
    if not ok:
        return None
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


def label_at(events, stamp):
    current = events[0] if events else {"state": 0, "water": 0, "suction": 0}
    for event in events:
        if event["t"] <= stamp:
            current = event
        else:
            break
    return current


def condition_name(label, water):
    water = int(water)
    if label == "S1":
        return "S1_wet" if water else "S1_dry"
    if label == "S2":
        return "S2_wet" if water else "S2_dry"
    return label


def segment_labels(session):
    if not session["segments"]:
        return [STATE_LABELS[state] for state in STATE_ORDER]
    seen = []
    for seg in session["segments"]:
        name = condition_name(seg["label"], seg["water"])
        if name not in seen:
            seen.append(name)
    ordered = [name for name in CONDITION_ORDER if name in seen]
    ordered += [name for name in seen if name not in ordered]
    return ordered


def mark_at(session, stamp):
    if session["segments"]:
        rel = (int(stamp) - session["t0"]) / 1e9
        hit = None
        for seg in session["segments"]:
            if seg["t_start"] <= rel < seg["t_end"]:
                hit = seg
        if hit is None:
            return {"label": "", "condition": "", "water": 0, "suction": 0, "state": -1}
        return {
            "label": hit["label"],
            "condition": condition_name(hit["label"], hit["water"]),
            "water": int(hit["water"]),
            "suction": 0,
            "state": -1,
        }
    event = label_at(session["events"], stamp)
    return {
        "label": STATE_LABELS.get(event["state"], str(event["state"])),
        "condition": STATE_LABELS.get(event["state"], str(event["state"])),
        "water": event["water"],
        "suction": event["suction"],
        "state": event["state"],
    }


def window_ends(stamps, t0):
    if len(stamps) == 0:
        return np.zeros(0)
    t_end = (int(stamps.max()) - t0) / 1e9
    if t_end < WINDOW_S:
        return np.zeros(0)
    return np.arange(WINDOW_S, t_end + 1e-9, HOP_S)


def slice_mask(stamps, t0, end_s):
    start = t0 + int(round((end_s - WINDOW_S) * 1e9))
    stop = t0 + int(round(end_s * 1e9))
    return (stamps >= start) & (stamps < stop)


def log_mel(wav, sr):
    fmax = min(18000.0, sr / 2.0 - 200.0)
    fb = build_mel_filterbank(sr=sr, n_fft=STFT_NPERSEG, n_mels=96, fmin=100.0, fmax=fmax)
    _, _, zxx = stft(wav, fs=sr, nperseg=STFT_NPERSEG, noverlap=STFT_NOVERLAP, boundary=None)
    mel = fb @ (np.abs(zxx) ** 2)
    return np.log1p(mel * 1e4)


def flatness_frames(wav, sr):
    """每个 STFT 帧在 2–16 kHz 上的频谱平坦度。"""
    if len(wav) < STFT_NPERSEG:
        return np.zeros(0, np.float64)
    freq, _, zxx = stft(wav, fs=sr, nperseg=STFT_NPERSEG, noverlap=STFT_NOVERLAP, boundary=None)
    power = np.abs(zxx) ** 2
    band = np.maximum(power[(freq >= 2000.0) & (freq < 16000.0)], 1e-18)
    return np.exp(np.mean(np.log(band), axis=0)) / np.mean(band, axis=0)


def map_flatness(flat):
    return np.clip((REAL_FLAT_HI - np.asarray(flat, dtype=np.float64)) / (REAL_FLAT_HI - REAL_FLAT_LO), 0.0, 1.0)


def hi_mid_ratio(wav, sr):
    if len(wav) < 256:
        return float("nan")
    spec = np.abs(np.fft.rfft(wav.astype(np.float64))) ** 2
    freq = np.fft.rfftfreq(len(wav), 1.0 / sr)
    hi = spec[(freq >= HI_BAND_HZ[0]) & (freq < HI_BAND_HZ[1])].mean()
    mid = spec[(freq >= MID_BAND_HZ[0]) & (freq < MID_BAND_HZ[1])].mean()
    if not np.isfinite(mid) or mid <= 0:
        return float("nan")
    return float(hi / mid)


def align(session):
    t0 = session["t0"]
    clocks = [session["force_t"]]
    if len(session["vision_t"]):
        clocks.append(session["vision_t"])
    if len(session["audio_t"]):
        clocks.append(session["audio_t"][:1])
    ends = window_ends(np.concatenate(clocks), t0)
    audio_rel = (session["audio_t"].astype(np.float64) - t0) / 1e9 if len(session["audio_t"]) else np.zeros(0)
    hop = STFT_NPERSEG - STFT_NOVERLAP
    flat = flatness_frames(session["audio"], session["sr"]) if len(session["audio"]) else np.zeros(0)
    rows = []
    for end_s in ends:
        stop_ns = t0 + int(round(end_s * 1e9))
        mark = mark_at(session, stop_ns)
        f_mask = slice_mask(session["force_t"], t0, end_s)
        v_mask = slice_mask(session["vision_t"], t0, end_s)
        fz = session["force"][f_mask, 2]
        rho_f = force_quality(fz) if np.count_nonzero(f_mask) else float("nan")
        rho_v = float(np.mean(session["frame_rho"][v_mask])) if np.count_nonzero(v_mask) else float("nan")
        rho_a = float("nan")
        rms = float("nan")
        if len(audio_rel):
            i0 = int(np.searchsorted(audio_rel, end_s - WINDOW_S, side="left"))
            i1 = int(np.searchsorted(audio_rel, end_s, side="left"))
            if i1 - i0 >= STFT_NPERSEG:
                wav = session["audio"][i0:i1]
                f0 = int(i0 / hop)
                f1 = max(f0 + 1, int(i1 / hop))
                rms = float(np.sqrt(np.mean(np.square(wav.astype(np.float64)))))
                if rms < REAL_RMS_GATE:
                    rho_a = 1.0
                elif f0 < len(flat):
                    rho_a = float(np.mean(map_flatness(flat[f0:min(len(flat), f1)])))
        rows.append({
            "t": end_s,
            "label": mark["label"],
            "condition": mark["condition"],
            "state": mark["state"],
            "water": mark["water"],
            "suction": mark["suction"],
            "rms": rms,
            "rho_v": rho_v,
            "rho_f": rho_f,
            "rho_a": rho_a,
        })
    return rows


def segments_named(session, name):
    return [seg for seg in session["segments"] if condition_name(seg["label"], seg["water"]) == name]


def group_masks(session):
    rel = (session["force_t"].astype(np.float64) - session["t0"]) / 1e9
    masks = []
    if session["segments"]:
        for name in segment_labels(session):
            mask = np.zeros(len(rel), dtype=bool)
            for seg in segments_named(session, name):
                mask |= (rel >= seg["t_start"]) & (rel < seg["t_end"])
            masks.append((name, mask))
        return masks
    for state in STATE_ORDER:
        mask = np.array([mark_at(session, int(stamp))["state"] == state for stamp in session["force_t"]], dtype=bool)
        masks.append((STATE_LABELS[state], mask))
    return masks


def force_tick(name, count):
    text = {
        "S0_silent": "S0\nsilent",
        "S0_air": "S0\nair",
        "S1_dry": "S1\ndry",
        "S2_dry": "S2\ndry",
        "S3a_gingiva": "S3a\ngingiva",
        "S3b_overforce": "S3b\noverforce",
        "S1_wet": "S1\nwet",
        "S2_wet": "S2\nwet",
    }.get(name, name)
    return f"{text}\nn={count}"


def save_fig1(session, out):
    fig, axes = plt.subplots(1, 2, figsize=(11.6, 5.4), dpi=160)
    series = []
    for name, mask in group_masks(session):
        block = session["force"][mask]
        magnitude = np.linalg.norm(block[:, :3], axis=1) if np.any(mask) else np.zeros(0)
        tangent = np.linalg.norm(block[:, :2], axis=1) if np.any(mask) else np.zeros(0)
        series.append((name, magnitude, tangent, int(mask.sum())))
    for axis, part, title, ylabel in (
        (axes[0], 1, r"局部去偏置合力 $\|F\|$", r"$\|F\|$ (N)"),
        (axes[1], 2, r"切向力", r"$\sqrt{F_x^2+F_y^2}$ (N)"),
    ):
        kept = [item for item in series if item[3] > 0]
        if kept:
            axis.boxplot(
                [item[part] for item in kept],
                tick_labels=[force_tick(item[0], item[3]) for item in kept],
                showfliers=False,
            )
        axis.set_title(title)
        axis.set_ylabel(ylabel)
        axis.tick_params(axis="x", labelsize=8, pad=2)
        axis.grid(axis="y", alpha=0.3)
    if session["segments"]:
        fig.suptitle(r"静止窗去偏置后的力分布。干刷 S1 与 S2 的 $\|F\|$ 若重叠，单靠力阈值分不开。")
    else:
        fig.suptitle(r"真实接触的力分布。S1 与 S2 的 $\|F\|$ 若重叠，单靠力阈值分不开。")
    fig.tight_layout()
    fig.savefig(out / "fig1_real_force_ambiguity.png")
    plt.close(fig)


def audio_between(session, t_start, t_end):
    if len(session["audio"]) == 0 or len(session["audio_t"]) == 0:
        return np.zeros(0, np.float32)
    rel = (session["audio_t"][:len(session["audio"])].astype(np.float64) - session["t0"]) / 1e9
    return session["audio"][(rel >= t_start) & (rel < t_end)]


def audio_excerpt(session, name):
    if session["segments"]:
        pieces = segments_named(session, name)
        if not pieces:
            return np.zeros(0, np.float32)
        seg = max(pieces, key=lambda item: item["t_end"] - item["t_start"])
        middle = 0.5 * (seg["t_start"] + seg["t_end"])
        start = max(seg["t_start"], middle - 0.75)
        stop = min(seg["t_end"], start + 1.5)
        return audio_between(session, start, stop)
    if len(session["audio_t"]) == 0:
        return np.zeros(0, np.float32)
    mask = np.array([
        mark_at(session, int(stamp))["condition"] == name
        for stamp in session["audio_t"][:len(session["audio"])]
    ])
    return session["audio"][mask][:int(session["sr"] * 1.5)]


def steady_rms_score(wav, sr):
    """50 ms 帧 RMS 的 75 分位，用来挑持续发声的 4 秒，而不是单次尖峰。"""
    frame = max(1, int(SPEC_FRAME_S * sr))
    count = len(wav) // frame
    if count < 4:
        return float(np.sqrt(np.mean(np.square(wav.astype(np.float64)))))
    frames = wav[:count * frame].astype(np.float64).reshape(count, frame)
    rms = np.sqrt(np.mean(np.square(frames), axis=1))
    return float(np.percentile(rms, 75))


def active_excerpt(session, name):
    """在该工况各标注段内滑动，取 75 分位 RMS 最高的连续 4 秒。"""
    best_wav = np.zeros(0, np.float32)
    best_t = None
    best_score = -1.0
    sr = session["sr"]
    need = int(round(SPEC_WIN_S * sr))
    hop = max(1, int(round(SPEC_HOP_S * sr)))
    if len(session["audio"]) == 0 or len(session["audio_t"]) == 0 or sr <= 0:
        return best_wav, best_t
    rel = (session["audio_t"][:len(session["audio"])].astype(np.float64) - session["t0"]) / 1e9
    audio = session["audio"]
    for seg in segments_named(session, name):
        mask = (rel >= seg["t_start"]) & (rel < seg["t_end"])
        wav = audio[mask]
        times = rel[mask]
        if len(wav) < 1024:
            continue
        if len(wav) <= need:
            score = steady_rms_score(wav, sr)
            if score > best_score:
                best_score = score
                best_wav = wav
                best_t = float(times[0])
            continue
        for start in range(0, len(wav) - need + 1, hop):
            clip = wav[start:start + need]
            score = steady_rms_score(clip, sr)
            if score > best_score:
                best_score = score
                best_wav = clip
                best_t = float(times[start])
    return best_wav, best_t


def stft_power_db(wav, sr):
    """Hann STFT 功率，只保留 0–16 kHz，单位 dB。"""
    freq, _, zxx = stft(
        wav.astype(np.float64),
        fs=sr,
        window="hann",
        nperseg=SPEC_NFFT,
        noverlap=SPEC_NFFT - SPEC_HOP,
        nfft=SPEC_NFFT,
        boundary=None,
        padded=False,
    )
    keep = freq <= SPEC_FMAX_HZ
    power = np.abs(zxx[keep]) ** 2
    return 10.0 * np.log10(power + 1e-12)


def welch_density_db(wav, sr):
    freq, density = welch(
        wav.astype(np.float64),
        fs=sr,
        window="hann",
        nperseg=SPEC_NFFT,
        noverlap=SPEC_NFFT // 2,
        nfft=SPEC_NFFT,
        scaling="density",
    )
    keep = freq <= SPEC_FMAX_HZ
    return freq[keep] / 1000.0, 10.0 * np.log10(density[keep] + 1e-12)


def shade_labeled_work(axis, segments):
    seen = set()
    for seg in segments:
        name = condition_name(seg["label"], seg["water"])
        if seg["water"]:
            color, key, label = "#D6EAF8", "wet", "喷水作业"
        elif name in ("S1_dry", "S2_dry"):
            color, key, label = "#E5F6EC", "dry", "干刷作业"
        else:
            color, key, label = "#F4F1EA", "other", "其余标注段"
        axis.axvspan(
            seg["t_start"],
            seg["t_end"],
            color=color,
            alpha=0.95,
            zorder=0,
            label=label if key not in seen else None,
        )
        seen.add(key)


def save_fig2(session, windows, out):
    if not session["segments"]:
        save_fig2_states(session, windows, out)
        return None
    focus = [name for name in FIG2_FOCUS if segments_named(session, name)]
    excerpts = [active_excerpt(session, name) for name in focus]
    panels = []
    for wav, _t0 in excerpts:
        panels.append(None if len(wav) < SPEC_NFFT else stft_power_db(wav, session["sr"]))
    finite = [panel for panel in panels if panel is not None]
    if finite:
        pooled = np.concatenate([panel.ravel() for panel in finite])
        vmax = float(np.percentile(pooled, SPEC_DB_Q))
        vmin = vmax - SPEC_DB_SPAN
    else:
        vmin, vmax = -120.0, -52.0
    fig = plt.figure(figsize=(12.8, 10.6), dpi=160)
    outer = fig.add_gridspec(3, 1, height_ratios=[1.35, 1.2, 1.25], hspace=0.42)
    top = outer[0].subgridspec(1, 4, wspace=0.22)
    mid = outer[1].subgridspec(1, 2, width_ratios=[3, 2], wspace=0.28)
    stroke = [patheffects.withStroke(linewidth=2.2, foreground="black")]
    image = None
    spec_axes = []
    for index, (name, panel) in enumerate(zip(focus, panels)):
        axis = fig.add_subplot(top[0, index])
        spec_axes.append(axis)
        if panel is not None:
            image = axis.imshow(
                panel,
                origin="lower",
                aspect="auto",
                cmap="inferno",
                vmin=vmin,
                vmax=vmax,
                extent=(0.0, SPEC_WIN_S, 0.0, SPEC_FMAX_HZ),
                interpolation="bilinear",
            )
            axis.axhline(2000.0, color="white", ls=(0, (2, 2)), lw=0.7)
            axis.axhline(6000.0, color="white", ls=(0, (2, 2)), lw=0.7)
            axis.set_xlim(0.0, SPEC_WIN_S)
            axis.set_ylim(0.0, SPEC_FMAX_HZ)
            axis.set_xticks([0, 1, 2, 3, 4])
            axis.set_yticks([0, 2000, 6000, 16000])
            if index == 0:
                axis.set_yticklabels(["0", "2", "6", "16"])
                axis.set_ylabel("频率 (kHz)")
            else:
                axis.set_yticklabels([])
            axis.set_xlabel("时间 (s)", fontsize=8)
            if index == len(focus) - 1:
                trans = blended_transform_factory(axis.transAxes, axis.transData)
                axis.text(
                    0.97, 4000.0, "Mid (2–6 kHz)", transform=trans, color="white",
                    ha="right", va="center", fontsize=7, path_effects=stroke,
                )
                axis.text(
                    0.97, 11000.0, "Hi (6–16 kHz)", transform=trans, color="white",
                    ha="right", va="center", fontsize=7, path_effects=stroke,
                )
        else:
            axis.text(0.5, 0.5, "无足够音频", ha="center", va="center")
            axis.set_xticks([])
            axis.set_yticks([])
        axis.set_title(FIG2_TITLES.get(name, name))
    if image is not None:
        fig.colorbar(image, ax=spec_axes, fraction=0.018, pad=0.015, label="PSD (dB)")
    welch_ax = fig.add_subplot(mid[0, 0])
    welch_ax.axvspan(2.0, 6.0, color="#F6E7C1", alpha=0.7, zorder=0)
    welch_ax.axvspan(6.0, 16.0, color="#D9E6F2", alpha=0.7, zorder=0)
    for index, name in enumerate(focus):
        pieces = segments_named(session, name)
        wavs = [audio_between(session, seg["t_start"], seg["t_end"]) for seg in pieces]
        wav = np.concatenate(wavs) if wavs else np.zeros(0, np.float32)
        if len(wav) < SPEC_NFFT:
            continue
        freq_khz, density_db = welch_density_db(wav, session["sr"])
        welch_ax.plot(
            freq_khz,
            density_db,
            color=SPEC_COLORS[index % len(SPEC_COLORS)],
            lw=1.3,
            zorder=3,
            label=FIG2_TITLES.get(name, name),
        )
    welch_ax.set_xlim(0.0, 16.0)
    welch_ax.set_xlabel("频率 (kHz)")
    welch_ax.set_ylabel("PSD (dB/Hz)")
    welch_ax.set_title("整段 Welch 平均功率谱。淡色带为 Mid 与 Hi。")
    band_trans = blended_transform_factory(welch_ax.transData, welch_ax.transAxes)
    welch_ax.text(4.0, 0.97, "Mid (2–6 kHz)", transform=band_trans, ha="center", va="top", fontsize=8, color="#6B5428")
    welch_ax.text(11.0, 0.97, "Hi (6–16 kHz)", transform=band_trans, ha="center", va="top", fontsize=8, color="#3D5A73")
    welch_ax.legend(loc="upper left", fontsize=7.5, framealpha=0.92, ncol=1)
    welch_ax.grid(axis="y", alpha=0.3)
    bars = fig.add_subplot(mid[0, 1])
    ratios = []
    for name in focus:
        pieces = segments_named(session, name)
        wavs = [audio_between(session, seg["t_start"], seg["t_end"]) for seg in pieces]
        wav = np.concatenate(wavs) if wavs else np.zeros(0, np.float32)
        ratios.append(hi_mid_ratio(wav, session["sr"]))
    x = np.arange(len(focus))
    bars.bar(x, ratios, color=SPEC_COLORS[:len(focus)], width=0.62)
    bars.set_xticks(x, [FIG2_TITLES.get(name, name) for name in focus])
    bars.set_ylabel("Hi/Mid  6–16 kHz / 2–6 kHz")
    bars.set_title("整段功率谱密度之比")
    finite_ratios = [value for value in ratios if np.isfinite(value) and value > 0]
    if finite_ratios and max(finite_ratios) > 5 * max(min(finite_ratios), 1e-6):
        bars.set_yscale("log")
        bars.set_ylim(min(finite_ratios) * 0.55, max(finite_ratios) * 3.2)
    for xpos, value in zip(x, ratios):
        if np.isfinite(value):
            bars.text(xpos, value, f"{value:.2f}", ha="center", va="bottom", fontsize=8)
    bars.grid(axis="y", alpha=0.3)
    curve = fig.add_subplot(outer[2, 0])
    if windows:
        shade_labeled_work(curve, session["segments"])
        t = np.array([row["t"] for row in windows])
        rho = np.array([row["rho_a"] for row in windows], dtype=np.float64)
        curve.plot(t, rho, color="#1B365D", lw=1.2, zorder=3, label=r"真机 $\hat{\rho}_A$")
        curve.set_ylim(-0.05, 1.12)
        curve.legend(loc="lower right", ncol=2, framealpha=0.92)
    curve.set_xlabel("录制时间 (s)")
    curve.set_ylabel(r"$\hat{\rho}_A$")
    curve.set_title(r"浅色区是标注作业段，空白是报幕或换位。RMS < 0.0009 保持 1")
    curve.grid(axis="y", alpha=0.3)
    fig.suptitle("真机声学：干刷 S1/S2 的频带差，以及喷水后的宽带退化")
    fig.savefig(out / "fig2_real_audio_spectrogram.png", bbox_inches="tight")
    plt.close(fig)
    picked = []
    for name, (wav, t0) in zip(focus, excerpts):
        duration = (len(wav) / session["sr"]) if session["sr"] else 0.0
        picked.append({
            "name": FIG2_TITLES.get(name, name),
            "t_start": None if t0 is None else round(float(t0), 3),
            "t_end": None if t0 is None else round(float(t0) + duration, 3),
            "samples": int(len(wav)),
        })
    return {
        "window_s": SPEC_WIN_S,
        "vmin_db": round(float(vmin), 2),
        "vmax_db": round(float(vmax), 2),
        "windows": picked,
    }


def save_fig2_states(session, windows, out):
    labels = segment_labels(session)
    cols = 2 if len(labels) > 1 else 1
    panel_rows = max(1, (len(labels) + cols - 1) // cols)
    fig = plt.figure(figsize=(11.2, 2.35 * panel_rows + 2.8), dpi=160)
    grid = fig.add_gridspec(panel_rows + 1, cols, height_ratios=[1.0] * panel_rows + [1.15])
    for index, name in enumerate(labels):
        axis = fig.add_subplot(grid[index // cols, index % cols])
        wav = audio_excerpt(session, name)
        if len(wav) >= 1024:
            axis.imshow(log_mel(wav, session["sr"]), origin="lower", aspect="auto", cmap="magma")
        else:
            axis.text(0.5, 0.5, "无足够音频", ha="center", va="center")
            axis.set_xticks([])
            axis.set_yticks([])
        axis.set_title(name)
    curve = fig.add_subplot(grid[panel_rows, :])
    if windows:
        t = np.array([row["t"] for row in windows])
        rho = np.array([row["rho_a"] for row in windows], dtype=np.float64)
        curve.plot(t, rho, color="#1B365D", lw=1.4, label=r"$\hat{\rho}_A$")
        draw_spans(curve, windows, "water", "#5B8FA8", "水雾")
        draw_spans(curve, windows, "suction", "#C47B4A", "吸唾")
        curve.set_ylim(-0.05, 1.05)
        if curve.get_legend_handles_labels()[0]:
            curve.legend(loc="upper right", ncol=3)
    curve.set_xlabel("录制时间 (s)")
    curve.set_ylabel(r"$\hat{\rho}_A$")
    curve.grid(alpha=0.3)
    fig.suptitle("真实工况的梅尔频谱与声觉可靠性")
    fig.tight_layout()
    fig.savefig(out / "fig2_real_audio_spectrogram.png")
    plt.close(fig)


def draw_segment_water(axis, segments):
    labeled = False
    for seg in segments:
        if not seg["water"]:
            continue
        axis.axvspan(
            seg["t_start"],
            seg["t_end"],
            color="#5B8FA8",
            alpha=0.18,
            label="喷水" if not labeled else None,
        )
        labeled = True


def draw_spans(axis, windows, key, color, name):
    spans = []
    start = None
    previous = None
    for row in windows:
        if row[key] and start is None:
            start = row["t"] - WINDOW_S
        if start is not None and not row[key]:
            spans.append((start, previous["t"]))
            start = None
        previous = row
    if start is not None and previous is not None:
        spans.append((start, previous["t"]))
    for index, (a, b) in enumerate(spans):
        axis.axvspan(a, b, color=color, alpha=0.18, label=name if index == 0 else None)


def frame_water(session, n):
    if n == 0:
        return np.zeros(0, int)
    return np.array([mark_at(session, int(session["vision_t"][i]))["water"] for i in range(n)], dtype=int)


def frame_indices(session, t_start, t_end):
    if len(session["vision_t"]) == 0:
        return np.zeros(0, int)
    rel = (session["vision_t"].astype(np.float64) - session["t0"]) / 1e9
    return np.flatnonzero((rel >= t_start) & (rel < t_end))


def typical_frame(session, name):
    pieces = segments_named(session, name)
    if not pieces:
        return None
    chosen = None
    for seg in pieces:
        pool = frame_indices(session, seg["t_start"], seg["t_end"])
        if len(pool) == 0:
            continue
        laps = session["lap_roi"][pool]
        index = int(pool[np.argmin(np.abs(laps - np.median(laps)))])
        if chosen is None:
            chosen = index
    return chosen


def save_fig3(session, windows, out):
    if not session["segments"]:
        save_fig3_events(session, windows, out)
        return
    names = [name for name in ("S1_dry", "S2_dry", "S1_wet") if segments_named(session, name)]
    fig, axes = plt.subplots(2, 3, figsize=(12.4, 7.6), dpi=160, gridspec_kw={"height_ratios": [1.35, 1.0]})
    titles = {
        "S1_dry": "干刷 S1",
        "S2_dry": "干刷 S2，外观与 S1 不可分",
        "S1_wet": "喷水 S1，镜头未被直溅",
    }
    for axis, name in zip(axes[0], names):
        index = typical_frame(session, name)
        image = None if index is None else read_video_frame(session["path"], index)
        lap = None if index is None else float(session["lap_roi"][index])
        title = titles.get(name, name)
        if lap is not None:
            title = f"{title}\nLapVar_ROI={lap:.0f}"
        show(axis, image, title)
        if image is not None:
            height, width = image.shape[:2]
            x0, x1, y0, y1 = ROI_BOX
            axis.add_patch(Rectangle(
                (width * x0, height * y0),
                width * (x1 - x0),
                height * (y1 - y0),
                fill=False,
                edgecolor="#F4C95D",
                linewidth=1.2,
            ))
    for axis in axes[0, len(names):]:
        axis.axis("off")
    rel = (session["vision_t"].astype(np.float64) - session["t0"]) / 1e9 if len(session["vision_t"]) else np.zeros(0)
    lap_axis = axes[1, 0]
    if len(rel):
        lap_axis.plot(rel, session["lap_roi"], color="#0E6B4F", lw=0.8)
        draw_segment_water(lap_axis, session["segments"])
    lap_axis.set_xlabel("录制时间 (s)")
    lap_axis.set_ylabel("LapVar_ROI")
    lap_axis.set_title("牙弓 ROI 的清晰度在喷水段保持平稳")
    lap_axis.grid(alpha=0.3)
    curve = axes[1, 1]
    if windows:
        t = np.array([row["t"] for row in windows])
        curve.plot(t, [row["rho_v"] for row in windows], color="#1B365D", lw=1.2)
        draw_segment_water(curve, session["segments"])
        curve.set_ylim(-0.05, 1.05)
    curve.set_xlabel("录制时间 (s)")
    curve.set_ylabel(r"$\hat{\rho}_V$")
    curve.set_title(r"原估计器的 $\hat{\rho}_V$，喷水段没有额外降权")
    curve.grid(alpha=0.3)
    axes[1, 2].axis("off")
    axes[1, 2].text(
        0.0,
        0.55,
        "外置 D405 工作距离较远，水雾没有糊住镜头。\n"
        "干刷 S1 与 S2 的画面高度相似，\n"
        "术中细状态判别交给力和声。\n"
        "视觉保留给前期标定和牙龈线几何。",
        transform=axes[1, 2].transAxes,
        va="center",
        fontsize=11,
    )
    fig.suptitle("外置 D405：干/湿清晰度平稳，S1 与 S2 视觉上不可分")
    fig.tight_layout()
    fig.savefig(out / "fig3_real_vision_degradation.png")
    plt.close(fig)


def save_fig3_events(session, windows, out):
    n = len(session["vision_t"])
    water = frame_water(session, n)
    sharp = session["lap_roi"][:n]
    clear_pool = np.where(water == 0)[0] if n else np.zeros(0, int)
    fog_pool = np.where(water == 1)[0] if n else np.zeros(0, int)
    clear_i = int(clear_pool[np.argmax(sharp[clear_pool])]) if len(clear_pool) else None
    fog_i = int(fog_pool[np.argmin(sharp[fog_pool])]) if len(fog_pool) else (int(np.argmin(sharp)) if n else None)
    fig, axes = plt.subplots(2, 2, figsize=(10.6, 7.4), dpi=160, gridspec_kw={"height_ratios": [1.35, 1.0]})
    show(axes[0, 0], None if clear_i is None else read_video_frame(session["path"], clear_i), "未喷水")
    show(axes[0, 1], None if fog_i is None else read_video_frame(session["path"], fog_i), "喷水或清晰度最低帧")
    curve = axes[1, 0]
    axes[1, 1].axis("off")
    if windows:
        t = np.array([row["t"] for row in windows])
        curve.plot(t, [row["rho_v"] for row in windows], color="#0E6B4F", lw=1.4)
        draw_spans(curve, windows, "water", "#5B8FA8", "水雾")
        curve.set_ylim(-0.05, 1.05)
        if curve.get_legend_handles_labels()[0]:
            curve.legend(loc="upper right")
    curve.set_xlabel("录制时间 (s)")
    curve.set_ylabel(r"$\hat{\rho}_V$")
    curve.grid(alpha=0.3)
    fig.suptitle(r"D405 实拍与视觉可靠性 $\hat{\rho}_V$")
    fig.tight_layout()
    fig.savefig(out / "fig3_real_vision_degradation.png")
    plt.close(fig)


def show(axis, image, title):
    axis.set_title(title)
    axis.axis("off")
    if image is not None:
        axis.imshow(image)


def _finite_stat(values, fn):
    values = np.asarray(values, dtype=np.float64)
    values = values[np.isfinite(values)]
    if len(values) == 0:
        return None
    return float(fn(values))


def condition_summary(session, windows):
    rel_f = (session["force_t"].astype(np.float64) - session["t0"]) / 1e9
    rel_v = (session["vision_t"].astype(np.float64) - session["t0"]) / 1e9 if len(session["vision_t"]) else np.zeros(0)
    rows = []
    for name in segment_labels(session):
        pieces = segments_named(session, name)
        force_mask = np.zeros(len(rel_f), dtype=bool)
        vision_mask = np.zeros(len(rel_v), dtype=bool)
        wavs = []
        for seg in pieces:
            force_mask |= (rel_f >= seg["t_start"]) & (rel_f < seg["t_end"])
            if len(rel_v):
                vision_mask |= (rel_v >= seg["t_start"]) & (rel_v < seg["t_end"])
            wavs.append(audio_between(session, seg["t_start"], seg["t_end"]))
        wav = np.concatenate(wavs) if wavs else np.zeros(0, np.float32)
        magnitude = np.linalg.norm(session["force"][force_mask, :3], axis=1) if np.any(force_mask) else np.zeros(0)
        flat = flatness_frames(wav, session["sr"]) if len(wav) >= STFT_NPERSEG else np.zeros(0)
        matched = [row for row in windows if row["condition"] == name and np.isfinite(row["rho_a"])]
        sounding = [row["rho_a"] for row in matched if np.isfinite(row["rms"]) and row["rms"] >= REAL_RMS_GATE]
        lap = session["lap_roi"][vision_mask] if np.any(vision_mask) else np.zeros(0)
        rho_v = session["frame_rho"][vision_mask] if np.any(vision_mask) else np.zeros(0)
        rows.append({
            "name": name,
            "label": pieces[0]["label"],
            "water": int(pieces[0]["water"]),
            "t_start": min(seg["t_start"] for seg in pieces),
            "t_end": max(seg["t_end"] for seg in pieces),
            "force_norm": {
                "mean": _finite_stat(magnitude, np.mean),
                "median": _finite_stat(magnitude, np.median),
                "p95": _finite_stat(magnitude, lambda values: np.percentile(values, 95)),
                "max": _finite_stat(magnitude, np.max),
            },
            "hi_mid": None if len(wav) < 256 else hi_mid_ratio(wav, session["sr"]),
            "flat_p50": None if len(flat) == 0 else float(np.percentile(flat, 50)),
            "flat_p90": None if len(flat) == 0 else float(np.percentile(flat, 90)),
            "rho_a_mean": None if not matched else float(np.mean([row["rho_a"] for row in matched])),
            "rho_a_sounding": None if not sounding else float(np.mean(sounding)),
            "lapvar_roi_mean": _finite_stat(lap, np.mean),
            "rho_v_mean": _finite_stat(rho_v, np.mean),
        })
    return rows


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session", type=Path, default=None)
    parser.add_argument("--root", type=Path, default=ROOT / "data" / "real_pilot")
    parser.add_argument("--segments_csv", type=Path, default=None, help="列：label,water,t_start,t_end")
    parser.add_argument("--out", type=Path, default=ROOT / "outputs" / "real_pilot_figs")
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    use_chinese_font()
    session_path = args.session if args.session is not None else latest_session(args.root)
    session = load_session(session_path)
    if args.segments_csv is not None:
        apply_local_bias(session, load_segments(args.segments_csv))
    windows = align(session)
    args.out.mkdir(parents=True, exist_ok=True)
    save_fig1(session, args.out)
    fig2_meta = save_fig2(session, windows, args.out)
    save_fig3(session, windows, args.out)
    finite = lambda key: [row[key] for row in windows if np.isfinite(row[key])]
    conditions = condition_summary(session, windows) if session["segments"] else []
    summary = {
        "session": str(session_path),
        "segments_csv": None if args.segments_csv is None else str(args.segments_csv),
        "windows": len(windows),
        "frame_hw": session["frame_hw"],
        "audio_gate": {
            "rms": REAL_RMS_GATE,
            "flat_lo": REAL_FLAT_LO,
            "flat_hi": REAL_FLAT_HI,
            "hi_hz": list(HI_BAND_HZ),
            "mid_hz": list(MID_BAND_HZ),
        },
        "rho_v_mean": None if not finite("rho_v") else float(np.mean(finite("rho_v"))),
        "rho_f_mean": None if not finite("rho_f") else float(np.mean(finite("rho_f"))),
        "rho_a_mean": None if not finite("rho_a") else float(np.mean(finite("rho_a"))),
        "conditions": conditions,
        "local_bias": None if not session["segments"] else [
            {
                "label": seg["label"],
                "t_start": seg["t_start"],
                "t_end": seg["t_end"],
                "water": seg["water"],
                "bias_samples": seg.get("bias_samples", 0),
                "bias": seg.get("bias"),
                "bias_window": seg.get("bias_window"),
                "bias_std3d": seg.get("bias_std3d"),
                "bias_source": seg.get("bias_source"),
            }
            for seg in session["segments"]
        ],
        "bias_notes": session["bias_notes"],
        "fig2_spec": fig2_meta,
        "figures": [
            str(args.out / "fig1_real_force_ambiguity.png"),
            str(args.out / "fig2_real_audio_spectrogram.png"),
            str(args.out / "fig3_real_vision_degradation.png"),
        ],
    }
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
