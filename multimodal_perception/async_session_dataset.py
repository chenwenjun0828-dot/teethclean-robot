import json
import wave
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np
import torch
from scipy.signal import stft
from torch.utils.data import Dataset

from reliability_estimator import audio_quality, force_quality, vision_quality


def build_mel_filterbank(sr: int = 48000, n_fft: int = 1024, n_mels: int = 96, fmin: float = 100.0, fmax: float = 18000.0) -> np.ndarray:
    """纯 NumPy 构建 Mel 滤波器组，避免依赖 librosa/torchaudio"""
    def hz_to_mel(hz): return 2595.0 * np.log10(1.0 + hz / 700.0)
    def mel_to_hz(mel): return 700.0 * (10.0 ** (mel / 2595.0) - 1.0)

    mels = np.linspace(hz_to_mel(fmin), hz_to_mel(fmax), n_mels + 2)
    hz = mel_to_hz(mels)
    bins = np.floor((n_fft + 1) * hz / sr).astype(int)
    fb = np.zeros((n_mels, n_fft // 2 + 1), dtype=np.float32)
    for i in range(1, n_mels + 1):
        left, center, right = bins[i - 1], bins[i], bins[i + 1]
        for j in range(left, center):
            if center > left:
                fb[i - 1, j] = (j - left) / (center - left)
        for j in range(center, right):
            if right > center:
                fb[i - 1, j] = (right - j) / (right - center)
    return fb


class AsyncSessionDataset(Dataset):
    """
    通用异步多模态 400 ms 滑窗数据集（仿真/真机 100% 通用）：
    - 按目标时刻 t，严格只截取 [t - 0.4s, t] 的历史观测，杜绝未来信息泄漏。
    - 保留各模态真实观测年龄 (t - tau)、缺失/丢帧 Mask、实时可靠性 rho 与信号驱动接触事件分数。
    """
    def __init__(
        self,
        day_dirs: List[Path],
        window_s: float = 0.40,
        stride_steps: int = 2,   # labels 为 50Hz(20ms)，stride_steps=2 即每 40ms 切一个窗口
        max_age_s: float = 0.45,
        reliability: str = "file",  # "file": 流文件里的 rho；"oracle": quality_oracle.npz；"estimate": 由信号估计
    ):
        self.window_s = window_s
        self.max_age_s = max_age_s
        self.reliability = reliability
        self.mel_fb = build_mel_filterbank(sr=48000, n_fft=1024, n_mels=96)

        self.sessions: List[Dict] = []
        self.index_map: List[Tuple[int, int]] = []  # (session_id, label_idx)

        for day_dir in day_dirs:
            for sess_dir in sorted(day_dir.glob("session_*")):
                sess = self._load_session(sess_dir)
                s_id = len(self.sessions)
                self.sessions.append(sess)

                t0 = sess["t0"]
                t_lbl = sess["t_lbl"]
                # 从 t0 + window_s 开始切片，确保有完整 400 ms 历史窗口
                valid_idxs = np.where(t_lbl >= t0 + window_s)[0][::stride_steps]
                for l_idx in valid_idxs:
                    self.index_map.append((s_id, int(l_idx)))

    def _load_session(self, sess_dir: Path) -> Dict:
        meta = json.loads((sess_dir / "meta.json").read_text(encoding="utf-8"))
        vis = np.load(sess_dir / "vision_frames.npz")
        frc = np.load(sess_dir / "force_stream.npz")
        geo = np.load(sess_dir / "robot_geom.npz")
        lbl = np.load(sess_dir / "labels.npz")
        ameta = json.loads((sess_dir / "audio_meta.json").read_text(encoding="utf-8"))

        with wave.open(str(sess_dir / "audio_48k.wav"), "rb") as wf:
            raw_audio = np.frombuffer(wf.readframes(wf.getnframes()), dtype=np.int16).astype(np.float32) / 32767.0
            sr = wf.getframerate()

        # 预计算 10 维力觉特征：[6D wrench, |F_tan|, Fz, dFz/dt, |dF/dt|]
        w6 = frc["wrench_6d"].astype(np.float32)
        tf = frc["timestamps_s"]
        dt = np.maximum(np.gradient(tf), 1e-4)[:, None]
        dw = np.gradient(w6, axis=0) / dt
        f_tan = np.linalg.norm(w6[:, :2], axis=1, keepdims=True)
        fz = w6[:, 2:3]
        dfz = np.clip(dw[:, 2:3] / 20.0, -5.0, 5.0)
        df_norm = np.clip(np.linalg.norm(dw[:, :3], axis=1, keepdims=True) / 20.0, 0.0, 5.0)
        force_10d = np.concatenate([w6, f_tan, fz, dfz, df_norm], axis=1).astype(np.float32)

        # v1 流文件自带 rho；v2 流文件不带，退化到 quality_oracle.npz（只用于评估）
        oracle_path = sess_dir / "quality_oracle.npz"
        if "rho_v" in vis.files:
            rho_v, rho_f, rho_a, t_rho_a = vis["rho_v"], frc["rho_f"], np.array(ameta["rho_a"], dtype=np.float32), np.array(ameta["rho_a_timestamps_s"], dtype=np.float64)
        else:
            orc = np.load(oracle_path)
            tq = orc["timestamps_s"]
            rho_v = np.interp(vis["timestamps_s"], tq, orc["q_v"]).astype(np.float32)
            rho_f = np.interp(tf, tq, orc["q_f"]).astype(np.float32)
            t_rho_a = np.arange(0.0, len(raw_audio) / sr, 0.02) + float(ameta["t0_s"])
            rho_a = np.interp(t_rho_a, tq, orc["q_a"]).astype(np.float32)

        return {
            "t0": float(meta["t0_monotonic_s"]),
            "t_v": vis["timestamps_s"],
            "frames": vis["frames_uint8"],
            "rho_v": rho_v,
            "t_f": tf,
            "force_10d": force_10d,
            "raw_fz": w6[:, 2],
            "rho_f": rho_f,
            "t_r": geo["timestamps_s"],
            "geom_6d": geo["geom_6d"].astype(np.float32),
            "audio": raw_audio,
            "sr": sr,
            "t_a0": float(ameta["t0_s"]),
            "t_rho_a": t_rho_a,
            "rho_a": rho_a,
            "t_lbl": lbl["timestamps_s"],
            "states": lbl["states"].astype(np.int64),
        }

    def __len__(self) -> int:
        return len(self.index_map)

    def __getitem__(self, idx: int):
        s_id, l_idx = self.index_map[idx]
        s = self.sessions[s_id]
        t_now = float(s["t_lbl"][l_idx])
        t_start = t_now - self.window_s
        y = int(s["states"][l_idx])

        # 1. 视觉切片 (最多取最近 12 帧，不足则前向零填充并置 valid_mask=False)
        n_v = 12
        v_mask_idx = np.where((s["t_v"] >= t_start) & (s["t_v"] <= t_now))[0][-n_v:]
        vis_imgs = np.zeros((n_v, 3, 64, 64), dtype=np.float32)
        ages_v = np.full(n_v, self.max_age_s + 0.1, dtype=np.float32)
        rho_v = np.zeros(n_v, dtype=np.float32)
        valid_v = np.zeros(n_v, dtype=bool)
        if len(v_mask_idx) > 0:
            k = len(v_mask_idx)
            # 归一化到 [0, 1] 并转为 (k, C, H, W)
            imgs = s["frames"][v_mask_idx].transpose(0, 3, 1, 2).astype(np.float32) / 255.0
            vis_imgs[-k:] = imgs
            ages_v[-k:] = (t_now - s["t_v"][v_mask_idx]).astype(np.float32)
            rho_v[-k:] = s["rho_v"][v_mask_idx]
            valid_v[-k:] = ages_v[-k:] <= self.max_age_s

        # 2. 力觉切片 (取最近 80 点，对应 200 Hz × 0.4 s)
        n_f = 80
        f_idx = np.where((s["t_f"] >= t_start) & (s["t_f"] <= t_now))[0][-n_f:]
        force_seq = np.zeros((n_f, 10), dtype=np.float32)
        f_times = np.full(n_f, t_start, dtype=np.float64)
        f_rel = np.zeros(n_f, dtype=np.float32)
        if len(f_idx) > 0:
            k = len(f_idx)
            force_seq[-k:] = s["force_10d"][f_idx]
            f_times[-k:] = s["t_f"][f_idx]
            f_rel[-k:] = s["rho_f"][f_idx]
        # ForceTCN 下采样 4 倍 -> 20 个 Token
        ages_f = (t_now - f_times[3::4]).astype(np.float32)
        rho_f = f_rel[3::4]
        valid_f = ages_f <= self.max_age_s

        # 3. 声觉 48 kHz WAV 切片 -> Log-Mel (40, 96)
        sr = s["sr"]
        i_end = int(round((t_now - s["t_a0"]) * sr))
        i_start = i_end - int(round(self.window_s * sr))
        wav_seg = np.zeros(int(round(self.window_s * sr)), dtype=np.float32)
        a_l, a_r = max(0, i_start), min(len(s["audio"]), i_end)
        if a_r > a_l:
            wav_seg[a_l - i_start : a_r - i_start] = s["audio"][a_l:a_r]

        _, _, Zxx = stft(wav_seg, fs=sr, nperseg=1024, noverlap=544, boundary=None)
        power = np.abs(Zxx) ** 2  # (513, T_stft)
        mel = self.mel_fb @ power  # (96, T_stft)
        log_mel = np.log1p(mel * 1e4).T  # (T_stft, 96)
        # 统一对齐到 40 帧
        audio_mel = np.zeros((40, 96), dtype=np.float32)
        t_m = min(40, log_mel.shape[0])
        audio_mel[-t_m:] = log_mel[-t_m:]

        # AudioEncoder 下采样 2 倍 -> 20 个 Token
        ages_a = np.linspace(self.window_s, 0.01, 20, dtype=np.float32)
        a_tok_times = t_now - ages_a
        rho_a = np.interp(a_tok_times, s["t_rho_a"], s["rho_a"]).astype(np.float32)
        valid_a = np.ones(20, dtype=bool)

        if self.reliability == "estimate":
            if len(v_mask_idx) > 0:
                rho_v[-len(v_mask_idx):] = vision_quality(imgs)
            q_f = force_quality(s["raw_fz"][f_idx]) if len(f_idx) > 0 else 0.0
            rho_f[:] = q_f
            rho_a[:] = audio_quality(audio_mel)

        # 4. 最新几何先验 G_t (6 维，做温和尺度归一化)
        r_idx = int(np.searchsorted(s["t_r"], t_now, side="right") - 1)
        r_idx = int(np.clip(r_idx, 0, len(s["geom_6d"]) - 1))
        g = s["geom_6d"][r_idx].copy()
        geom_prior = np.array([g[0] * 250.0, g[1] * 300.0, g[2], g[3], g[4] * 200.0, g[5]], dtype=np.float32)

        # 5. 信号驱动的接触事件证据 c(tau)（不偷看标签，纯由力变化率与声谱能量突变计算）
        ev_v = np.full(12, 0.3, dtype=np.float32)
        ev_f = np.clip(np.abs(force_seq[3::4, 9]) * 0.5 + np.clip(force_seq[3::4, 2], 0, 3) / 3.0, 0.0, 1.0)
        mel_flux = np.maximum(np.diff(audio_mel, axis=0, prepend=audio_mel[:1]), 0.0).mean(axis=1)
        ev_a = np.clip(mel_flux[1::2] / (mel_flux.max() + 1e-5), 0.0, 1.0)

        token_ages = np.concatenate([ages_v, ages_f, ages_a]).astype(np.float32)
        event_scores = np.concatenate([ev_v, ev_f, ev_a]).astype(np.float32)
        reliabilities = np.concatenate([rho_v, rho_f, rho_a]).astype(np.float32)
        valid_mask = np.concatenate([valid_v, valid_f, valid_a])

        return (
            torch.from_numpy(vis_imgs),
            torch.from_numpy(force_seq),
            torch.from_numpy(audio_mel),
            torch.from_numpy(geom_prior),
            torch.from_numpy(token_ages),
            torch.from_numpy(event_scores),
            torch.from_numpy(reliabilities),
            torch.from_numpy(valid_mask),
            torch.tensor(y, dtype=torch.long),
        )
