"""Train the frozen v2-hybrid model on two real pilot sessions.

Windows are 0.4 s causal and step by 40 ms. Mode A splits every labeled
segment 70/15/15 with a 0.5 s gap so a test window cannot see train samples.
Mode B trains on session 220732 and tests on session 222400. The prototype
checkpoint written by mode A is not replaced by mode B.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np
import torch
from torch.utils.data import DataLoader, Dataset

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "multimodal_perception"))
sys.path.insert(0, str(ROOT / "scripts"))

from conformal import fit_threshold, summarize
from diagnose_v2 import confusion, ece, f1_per_class
from evidential_fusion import EvidentialFusion
from inspect_pilot_session import (
    HOP_S,
    REAL_RMS_GATE,
    ROI_BOX,
    STFT_NOVERLAP,
    STFT_NPERSEG,
    WINDOW_S,
    apply_local_bias,
    flatness_frames,
    load_segments,
    load_session,
    log_mel,
    map_flatness,
)
from reliability_estimator import force_quality, vision_quality
from train_eval_benchmark import set_seed
from train_fusion_v2 import fit_temperature

SESSIONS = {
    "220732": ROOT / "data" / "real_pilot" / "session_20261212_220732",
    "222400": ROOT / "data" / "real_pilot" / "session_20261212_222400",
}
STATE_OF = {
    "S0_silent": 0,
    "S0_air": 0,
    "S1": 1,
    "S2": 2,
    "S3a_gingiva": 3,
    "S3b_overforce": 3,
}
CLASS_NAMES = ("S0", "S1", "S2", "S3")
PRED_TEXT = ("S0 Air", "S1 Enamel", "S2 Calculus", "S3 Risk")
TRUE_TEXT = {
    "S0_silent": "S0 Silent",
    "S0_air": "S0 Air",
    "S1": "S1 Enamel",
    "S2": "S2 Calculus",
    "S3a_gingiva": "S3 Gingiva",
    "S3b_overforce": "S3 Overforce",
}
SPLIT_TEXT = {
    "train": "TRAIN",
    "cal": "CAL",
    "test": "UNSEEN TEST",
    "buffer": "BUFFER",
    "unlabeled": "UNLABELED",
}


def split_segment(segment):
    """70/15/15 of the time left after two 0.5 s isolation gaps."""
    span = segment["t_end"] - segment["t_start"]
    remain = span - 1.0
    if remain <= 0.4:
        raise ValueError(f"{segment['label']} is too short for a 0.5 s buffer")
    train_len = 0.70 * remain
    cal_len = 0.15 * remain
    start = segment["t_start"]
    train = (start, start + train_len)
    cal = (train[1] + 0.5, train[1] + 0.5 + cal_len)
    test = (cal[1] + 0.5, segment["t_end"])
    stamped = dict(segment)
    stamped["train"] = train
    stamped["cal"] = cal
    stamped["test"] = test
    return stamped


def which_split(segment, t_end):
    if segment["train"][0] <= t_end < segment["train"][1]:
        return "train"
    if segment["cal"][0] <= t_end < segment["cal"][1]:
        return "cal"
    if segment["test"][0] <= t_end < segment["test"][1]:
        return "test"
    if segment["t_start"] <= t_end < segment["t_end"]:
        return "buffer"
    return "unlabeled"


def mark_window(session, t_end):
    for segment in session.segments:
        if segment["t_start"] <= t_end < segment["t_end"]:
            return STATE_OF[segment["label"]], segment["label"], which_split(segment, t_end)
    return -1, "", "unlabeled"


def cache_roi(path):
    capture = cv2.VideoCapture(str(path / "color.mp4"))
    frames = []
    width = height = 0
    while True:
        ok, bgr = capture.read()
        if not ok:
            break
        height, width = bgr.shape[:2]
        x0, x1 = int(width * ROI_BOX[0]), int(width * ROI_BOX[1])
        y0, y1 = int(height * ROI_BOX[2]), int(height * ROI_BOX[3])
        crop = bgr[y0:y1, x0:x1]
        small = cv2.resize(crop, (64, 64), interpolation=cv2.INTER_AREA)
        frames.append(cv2.cvtColor(small, cv2.COLOR_BGR2RGB))
    capture.release()
    if not frames:
        raise FileNotFoundError(f"{path / 'color.mp4'} has no frames")
    return np.stack(frames), (height, width)


class RealSession:
    def __init__(self, key, path):
        loaded = load_session(path)
        segments = [split_segment(seg) for seg in load_segments(path / "segments.csv")]
        apply_local_bias(loaded, segments)
        self.key = key
        self.path = path
        self.t0 = loaded["t0"]
        self.segments = loaded["segments"]
        self.bias_notes = list(loaded["bias_notes"])
        self.force_rel = (loaded["force_t"].astype(np.float64) - self.t0) / 1e9
        self.force6 = np.asarray(loaded["force"], dtype=np.float64)
        self.audio = loaded["audio"]
        self.audio_rel = (loaded["audio_t"].astype(np.float64) - self.t0) / 1e9 if len(loaded["audio_t"]) else np.zeros(0)
        self.sr = int(loaded["sr"])
        self.flat = flatness_frames(self.audio, self.sr) if len(self.audio) else np.zeros(0)
        self.vision_rel = (loaded["vision_t"].astype(np.float64) - self.t0) / 1e9
        roi, self.frame_hw = cache_roi(path)
        n = min(len(roi), len(self.vision_rel))
        self.roi = roi[:n]
        self.vision_rel = self.vision_rel[:n]
        clocks = [self.force_rel, self.vision_rel, self.audio_rel[:1] if len(self.audio_rel) else np.zeros(0)]
        self.duration = float(max(np.max(clock) if len(clock) else 0.0 for clock in clocks))

    def grid(self):
        if self.duration < WINDOW_S:
            return np.zeros(0)
        return np.arange(WINDOW_S, self.duration + 1e-9, HOP_S)


def force_tokens(session, t_end):
    times = t_end - WINDOW_S + (np.arange(80) + 1) * (WINDOW_S / 80.0)
    wrench = np.stack([np.interp(times, session.force_rel, session.force6[:, col]) for col in range(6)], axis=1)
    dw = np.gradient(wrench, times, axis=0)
    force = np.concatenate([
        wrench,
        np.linalg.norm(wrench[:, :2], axis=1, keepdims=True),
        wrench[:, 2:3],
        np.clip(dw[:, 2:3] / 20.0, -5.0, 5.0),
        np.clip(np.linalg.norm(dw[:, :3], axis=1, keepdims=True) / 20.0, 0.0, 5.0),
    ], axis=1).astype(np.float32)
    ages = (t_end - times[3::4]).astype(np.float32)
    events = np.clip(np.abs(force[3::4, 9]) * 0.5 + np.clip(force[3::4, 2], 0.0, 3.0) / 3.0, 0.0, 1.0).astype(np.float32)
    rho = force_quality(wrench[:, 2])
    if not np.isfinite(rho):
        rho = 0.0
    return force, ages, events, np.full(20, rho, np.float32), np.ones(20, dtype=bool)


def audio_tokens(session, t_end):
    mel = np.zeros((40, 96), np.float32)
    rho = 0.0
    if len(session.audio_rel) == 0:
        ages = np.linspace(WINDOW_S, 0.01, 20).astype(np.float32)
        return mel, ages, np.zeros(20, np.float32), np.zeros(20, dtype=bool)
    i0 = int(np.searchsorted(session.audio_rel, t_end - WINDOW_S, side="left"))
    i1 = int(np.searchsorted(session.audio_rel, t_end, side="left"))
    wav = session.audio[i0:i1]
    need = int(round(WINDOW_S * session.sr))
    if len(wav) == 0:
        wav = np.zeros(need, np.float32)
    elif len(wav) < need:
        padded = np.zeros(need, np.float32)
        padded[-len(wav):] = wav
        wav = padded
    elif len(wav) > need:
        wav = wav[-need:]
    if len(wav) >= STFT_NPERSEG:
        spec = log_mel(wav, session.sr).T
        count = min(40, spec.shape[0])
        mel[-count:] = spec[-count:]
        rms = float(np.sqrt(np.mean(np.square(wav.astype(np.float64)))))
        hop = STFT_NPERSEG - STFT_NOVERLAP
        if rms < REAL_RMS_GATE:
            rho = 1.0
        else:
            f0 = int(i0 / hop)
            f1 = max(f0 + 1, int(i1 / hop))
            piece = session.flat[f0:min(len(session.flat), f1)]
            rho = float(np.mean(map_flatness(piece))) if len(piece) else 0.0
    ages = np.linspace(WINDOW_S, 0.01, 20).astype(np.float32)
    flux = np.maximum(np.diff(mel, axis=0, prepend=mel[:1]), 0.0).mean(axis=1)
    events = np.clip(flux[1::2] / (flux.max() + 1e-5), 0.0, 1.0).astype(np.float32)
    return mel.astype(np.float32), ages, events, np.full(20, rho, np.float32), np.ones(20, dtype=bool)


def vision_tokens(session, t_end):
    images = np.zeros((12, 3, 64, 64), np.float32)
    ages = np.full(12, 0.55, np.float32)
    rho = np.zeros(12, np.float32)
    valid = np.zeros(12, dtype=bool)
    events = np.full(12, 0.3, np.float32)
    if len(session.vision_rel) == 0:
        return images, ages, events, rho, valid
    chosen = np.where((session.vision_rel >= t_end - WINDOW_S) & (session.vision_rel <= t_end))[0][-12:]
    if len(chosen) == 0:
        return images, ages, events, rho, valid
    count = len(chosen)
    chw = np.transpose(session.roi[chosen].astype(np.float32) / 255.0, (0, 3, 1, 2))
    images[-count:] = chw
    ages[-count:] = (t_end - session.vision_rel[chosen]).astype(np.float32)
    rho[-count:] = vision_quality(chw).astype(np.float32)
    valid[-count:] = ages[-count:] <= 0.45
    return images, ages, events, rho, valid


def make_inputs(session, t_end):
    images, ages_v, events_v, rho_v, valid_v = vision_tokens(session, t_end)
    force, ages_f, events_f, rho_f, valid_f = force_tokens(session, t_end)
    mel, ages_a, events_a, rho_a, valid_a = audio_tokens(session, t_end)
    arrays = (
        images,
        force,
        mel,
        np.zeros(6, np.float32),
        np.concatenate([ages_v, ages_f, ages_a]).astype(np.float32),
        np.concatenate([events_v, events_f, events_a]).astype(np.float32),
        np.concatenate([rho_v, rho_f, rho_a]).astype(np.float32),
        np.concatenate([valid_v, valid_f, valid_a]),
    )
    extras = {
        "force_norm": float(np.linalg.norm(force[-1, :3])),
        "rho_a": float(rho_a[0]),
        "rho_v": float(np.mean(rho_v[valid_v])) if valid_v.any() else 0.0,
    }
    return arrays, extras


def to_tensors(arrays):
    out = []
    for array in arrays:
        tensor = torch.from_numpy(np.ascontiguousarray(array))
        if array.dtype == np.bool_:
            tensor = tensor.to(torch.bool)
        out.append(tensor)
    return tuple(out)


class WindowDataset(Dataset):
    def __init__(self, items):
        self.items = items

    def __len__(self):
        return len(self.items)

    def __getitem__(self, index):
        session, t_end, label = self.items[index]
        arrays, _extras = make_inputs(session, t_end)
        return to_tensors(arrays) + (torch.tensor(label, dtype=torch.long),)


def collect_items(sessions, predicate):
    items = []
    for session in sessions:
        for t_end in session.grid():
            label, _name, split = mark_window(session, float(t_end))
            if predicate(session, int(label), split):
                items.append((session, float(t_end), int(label)))
    return items


def new_model():
    return EvidentialFusion(use_reliability=True, fusion="hybrid_evidential", kl_scale=0.2)


def train_model(train_set, cal_set, device, epochs, seed):
    set_seed(seed)
    sample = train_set[0]
    if tuple(sample[0].shape) != (12, 3, 64, 64) or tuple(sample[1].shape) != (80, 10) or tuple(sample[2].shape) != (40, 96):
        raise RuntimeError(f"window shapes {[tuple(x.shape) for x in sample]}")
    if tuple(sample[7].shape) != (52,):
        raise RuntimeError(f"token mask {tuple(sample[7].shape)}")
    model = new_model().to(device)
    opt = torch.optim.AdamW(model.parameters(), lr=1.5e-3, weight_decay=1e-4)
    train_loader = DataLoader(train_set, batch_size=32, shuffle=True)
    cal_loader = DataLoader(cal_set, batch_size=32, shuffle=False)
    best_f1, best_state = -1.0, None
    for epoch in range(epochs):
        model.train()
        for batch in train_loader:
            *inputs, target = [x.to(device) for x in batch]
            opt.zero_grad()
            loss = model.loss(model(*inputs), target, epoch)
            loss.backward()
            opt.step()
        scored = predict(model, cal_loader, device)
        score = float(np.mean(f1_per_class(confusion(scored["y"], scored["pred"]))))
        print(f"  epoch {epoch + 1}/{epochs} cal Macro-F1={score:.3f}", flush=True)
        if score > best_f1:
            best_f1 = score
            best_state = {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}
    model.load_state_dict(best_state)
    temperature, val_ece = fit_temperature(model, cal_loader, device)
    print(f"  temperature={temperature:.3f} cal ECE={val_ece:.3f}", flush=True)
    return model, temperature, best_f1


def predict(model, loader, device):
    model.eval()
    probs, preds, labels = [], [], []
    with torch.no_grad():
        for batch in loader:
            *inputs, target = [x.to(device) for x in batch]
            out = model(*inputs)
            probs.append(out["probs"].cpu())
            preds.append(out["pred"].cpu())
            labels.append(target.cpu())
    prob = torch.cat(probs).numpy()
    pred = torch.cat(preds).numpy()
    y = torch.cat(labels).numpy()
    return {"y": y, "pred": pred, "prob": prob}


def metric_block(scored, q_hat):
    y, pred, prob = scored["y"], scored["pred"], scored["prob"]
    per_class = f1_per_class(confusion(y, pred))
    confset = summarize(prob, y, q_hat)
    return {
        "n": int(len(y)),
        "support": [int(np.sum(y == i)) for i in range(4)],
        "macro_f1": float(np.mean(per_class)),
        "f1_per_class": {name: per_class[i] for i, name in enumerate(CLASS_NAMES)},
        "ece": ece(prob.max(axis=1), pred == y),
        "coverage": confset["coverage"],
        "set_size": confset["set_size"],
        "s3_risk_recall": confset["s3_risk_recall"],
        "s3_false_alarm": confset["s3_false_alarm"],
        "q_hat": float(q_hat),
    }


def run_mode(name, train_items, cal_items, test_items, device, epochs, seed):
    print(f"[{name}] train={len(train_items)} cal={len(cal_items)} test={len(test_items)}", flush=True)
    model, temperature, val_f1 = train_model(WindowDataset(train_items), WindowDataset(cal_items), device, epochs, seed)
    cal_loader = DataLoader(WindowDataset(cal_items), batch_size=32, shuffle=False)
    test_loader = DataLoader(WindowDataset(test_items), batch_size=32, shuffle=False)
    calibrated = predict(model, cal_loader, device)
    q_hat = fit_threshold(calibrated["prob"], calibrated["y"], alpha=0.05)
    tested = predict(model, test_loader, device)
    metrics = metric_block(tested, q_hat)
    metrics["temperature"] = temperature
    metrics["cal_f1"] = val_f1
    metrics["n_train"] = len(train_items)
    metrics["n_cal"] = len(cal_items)
    print(
        f"[{name}] Macro-F1={metrics['macro_f1']:.3f} ECE={metrics['ece']:.3f} "
        f"cov={metrics['coverage']:.3f} s3_risk={metrics['s3_risk_recall']:.3f} "
        f"s3_fa={metrics['s3_false_alarm']:.3f}",
        flush=True,
    )
    return model, metrics


def split_payload(sessions):
    payload = {}
    for session in sessions:
        payload[session.key] = [{
            "label": seg["label"],
            "water": seg["water"],
            "t_start": seg["t_start"],
            "t_end": seg["t_end"],
            "train": list(seg["train"]),
            "cal": list(seg["cal"]),
            "test": list(seg["test"]),
            "bias_window": seg.get("bias_window"),
            "bias_std3d": seg.get("bias_std3d"),
            "bias_source": seg.get("bias_source"),
        } for seg in session.segments]
    return payload


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--epochs", type=int, default=12)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--out", type=Path, default=ROOT / "outputs" / "real_model")
    args = parser.parse_args()
    if not torch.cuda.is_available():
        raise SystemExit("需要 CUDA")
    device = torch.device("cuda")
    args.out.mkdir(parents=True, exist_ok=True)
    print(f"device={torch.cuda.get_device_name(0)}", flush=True)
    sessions = [RealSession(key, path) for key, path in SESSIONS.items()]
    for session in sessions:
        print(f"{session.key} duration={session.duration:.1f}s frames={len(session.roi)}", flush=True)
        for seg in session.segments:
            print(
                f"  {seg['label']} water={seg['water']} "
                f"train={seg['train'][0]:.2f}-{seg['train'][1]:.2f} "
                f"cal={seg['cal'][0]:.2f}-{seg['cal'][1]:.2f} "
                f"test={seg['test'][0]:.2f}-{seg['test'][1]:.2f} "
                f"bias={seg.get('bias_source')} {seg.get('bias_window')}",
                flush=True,
            )
    by_key = {session.key: session for session in sessions}
    block_train = collect_items(sessions, lambda _s, y, split: y >= 0 and split == "train")
    block_cal = collect_items(sessions, lambda _s, y, split: y >= 0 and split == "cal")
    block_test = collect_items(sessions, lambda _s, y, split: y >= 0 and split == "test")
    model, block_metrics = run_mode("block_split", block_train, block_cal, block_test, device, args.epochs, args.seed)
    torch.save({
        "state_dict": model.state_dict(),
        "fusion": "hybrid_evidential",
        "use_reliability": True,
        "kl_scale": 0.2,
        "seed": args.seed,
        "epochs": args.epochs,
    }, args.out / "real_v2_hybrid.pt")
    calibration = {
        "alpha": 0.05,
        "temperature": block_metrics["temperature"],
        "q_hat": block_metrics["q_hat"],
        "pred_text": list(PRED_TEXT),
        "true_text": TRUE_TEXT,
        "splits": split_payload(sessions),
        "geometry": "zeros",
        "rho_a": {"rms": REAL_RMS_GATE, "flat_lo": 0.10, "flat_hi": 0.42},
    }
    (args.out / "calibration.json").write_text(json.dumps(calibration, ensure_ascii=False, indent=2), encoding="utf-8")
    del model
    torch.cuda.empty_cache()
    source = by_key["220732"]
    held = by_key["222400"]
    loso_train = collect_items([source], lambda _s, y, split: y >= 0 and split in ("train", "test"))
    loso_cal = collect_items([source], lambda _s, y, split: y >= 0 and split == "cal")
    loso_test = collect_items([held], lambda _s, y, split: y >= 0)
    _loso_model, loso_metrics = run_mode("leave_session_out", loso_train, loso_cal, loso_test, device, args.epochs, args.seed)
    summary = {
        "block_split": block_metrics,
        "leave_session_out": loso_metrics,
        "notes": {
            "block_split": "两个会话的每个标注段按时间 70/15/15，段内两处 0.5 s 隔离带不进任何集合。",
            "leave_session_out": "220732 的训练段加盲测段用于训练，220732 校准段拟合温度和保形阈值，222400 全部标注窗做测试。不覆盖原型权重。",
        },
    }
    (args.out / "eval_summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=2), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
