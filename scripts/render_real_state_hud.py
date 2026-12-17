"""Draw a causal state HUD on a real pilot color video.

Inference uses the mode-A v2-hybrid checkpoint. Each video frame shows the
latest 40 ms window that has already ended, and the split tag of that window.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "multimodal_perception"))
sys.path.insert(0, str(ROOT / "scripts"))

from inspect_pilot_session import ROI_BOX
from train_real_evidential import (
    PRED_TEXT,
    SPLIT_TEXT,
    TRUE_TEXT,
    RealSession,
    SESSIONS,
    make_inputs,
    mark_window,
    new_model,
    to_tensors,
)

PANEL_H = 176
ALERT_H = 36


def load_model(out_dir, device):
    blob = torch.load(out_dir / "real_v2_hybrid.pt", map_location=device)
    model = new_model().to(device)
    model.load_state_dict(blob["state_dict"])
    model.eval()
    calibration = json.loads((out_dir / "calibration.json").read_text(encoding="utf-8"))
    return model, float(calibration["q_hat"])


def infer_grid(session, model, device):
    rows = []
    times = []
    grid = session.grid()
    for index, t_end in enumerate(grid):
        row, elapsed = _run_window(session, float(t_end), model, device)
        rows.append(row)
        if index >= 10:
            times.append(elapsed)
        if index == 10 or index % 400 == 0:
            print(f"  {session.key} window {index}/{len(grid)} {elapsed:.1f} ms", flush=True)
    mean_ms = float(np.mean(times)) if times else float("nan")
    print(f"{session.key} mean window {mean_ms:.2f} ms over {len(times)} steps", flush=True)
    return rows, mean_ms


def _run_window(session, t_end, model, device):
    torch.cuda.synchronize()
    started = time.perf_counter()
    arrays, extras = make_inputs(session, t_end)
    tensors = [item.unsqueeze(0).to(device) for item in to_tensors(arrays)]
    with torch.no_grad():
        out = model(*tensors)
    torch.cuda.synchronize()
    elapsed = (time.perf_counter() - started) * 1000.0
    label, name, split = mark_window(session, t_end)
    probs = out["probs"][0].detach().cpu().numpy()
    pred = int(out["pred"][0].item())
    return {
        "t": t_end,
        "probs": probs,
        "pred": pred,
        "u": float(out["u"][0].item()),
        "latency_ms": elapsed,
        "label": label,
        "true_name": name,
        "split": split,
        "force_norm": extras["force_norm"],
        "rho_a": extras["rho_a"],
    }, elapsed


def lookup(rows, t_frame):
    if not rows or t_frame < rows[0]["t"]:
        return None
    lo, hi = 0, len(rows) - 1
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if rows[mid]["t"] <= t_frame:
            lo = mid
        else:
            hi = mid - 1
    return rows[lo]


def draw_bar(frame, origin, text, value, color):
    x, y = origin
    cv2.putText(frame, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (230, 230, 230), 1, cv2.LINE_AA)
    x0, width = x + 78, 180
    cv2.rectangle(frame, (x0, y - 12), (x0 + width, y + 4), (40, 44, 52), -1)
    cv2.rectangle(frame, (x0, y - 12), (x0 + int(width * float(np.clip(value, 0.0, 1.0))), y + 4), color, -1)
    cv2.putText(frame, f"{value:.2f}", (x0 + width + 8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 230, 230), 1, cv2.LINE_AA)


def draw_hud(frame, row, q_hat, mean_ms):
    height, width = frame.shape[:2]
    x0, x1 = int(width * ROI_BOX[0]), int(width * ROI_BOX[1])
    y0, y1 = int(height * ROI_BOX[2]), int(height * ROI_BOX[3])
    cv2.rectangle(frame, (x0, y0), (x1, y1), (80, 220, 180), 2)
    cv2.putText(frame, "ROI", (x0 + 4, y0 + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (80, 220, 180), 1, cv2.LINE_AA)
    alert = row is not None and float(row["probs"][3]) >= 1.0 - q_hat
    banner = frame[0:ALERT_H].copy()
    if alert:
        banner[:] = (40, 40, 210)
        title, color = "S3 RISK ALERT", (255, 255, 255)
    else:
        banner[:] = (24, 28, 32)
        title, color = "no s3 alert", (170, 170, 170)
    frame[0:ALERT_H] = banner
    cv2.putText(frame, title, (16, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2, cv2.LINE_AA)
    panel = frame[ALERT_H:ALERT_H + PANEL_H].copy()
    shade = np.zeros_like(panel)
    shade[:] = (16, 18, 22)
    frame[ALERT_H:ALERT_H + PANEL_H] = cv2.addWeighted(shade, 0.72, panel, 0.28, 0)
    if row is None:
        cv2.putText(frame, "warming up", (16, ALERT_H + 32), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (220, 220, 220), 1, cv2.LINE_AA)
        return frame
    true_text = TRUE_TEXT.get(row["true_name"], "unlabeled")
    split_text = SPLIT_TEXT.get(row["split"], "UNLABELED")
    pred_text = PRED_TEXT[row["pred"]]
    lines = [
        f"t={row['t']:06.1f}s   {split_text}   mean {mean_ms:.1f} ms",
        f"TRUE  {true_text}",
        f"PRED  {pred_text}",
        f"||F|| {row['force_norm']:.2f} N    rho_A {row['rho_a']:.2f}",
        f"u {row['u']:.3f}    this window {row['latency_ms']:.1f} ms",
    ]
    for index, line in enumerate(lines):
        cv2.putText(frame, line, (16, ALERT_H + 28 + index * 28), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (245, 245, 245), 1, cv2.LINE_AA)
    colors = ((180, 180, 180), (90, 180, 90), (60, 150, 230), (70, 70, 220))
    for index, (name, color) in enumerate(zip(("S0", "S1", "S2", "S3"), colors)):
        draw_bar(frame, (width - 330, ALERT_H + 32 + index * 34), name, row["probs"][index], color)
    return frame


def render_session(session, rows, q_hat, mean_ms, out_path):
    capture = cv2.VideoCapture(str(session.path / "color.mp4"))
    fps = float(capture.get(cv2.CAP_PROP_FPS) or 30.0)
    width = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
    out_path.parent.mkdir(parents=True, exist_ok=True)
    writer = cv2.VideoWriter(str(out_path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (width, height))
    n_vision = len(session.vision_rel)
    index = 0
    while True:
        ok, frame = capture.read()
        if not ok:
            break
        if index < n_vision:
            t_frame = float(session.vision_rel[index])
        else:
            t_frame = index / fps
        draw_hud(frame, lookup(rows, t_frame), q_hat, mean_ms)
        writer.write(frame)
        index += 1
    capture.release()
    writer.release()
    print(f"wrote {out_path} frames={index}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model_dir", type=Path, default=ROOT / "outputs" / "real_model")
    parser.add_argument("--out_dir", type=Path, default=ROOT / "outputs" / "real_demo")
    parser.add_argument("--sessions", nargs="+", default=["220732", "222400"])
    args = parser.parse_args()
    if not torch.cuda.is_available():
        raise SystemExit("需要 CUDA")
    device = torch.device("cuda")
    model, q_hat = load_model(args.model_dir, device)
    print(f"device={torch.cuda.get_device_name(0)} q_hat={q_hat:.4f}", flush=True)
    for key in args.sessions:
        session = RealSession(key, SESSIONS[key])
        rows, mean_ms = infer_grid(session, model, device)
        render_session(session, rows, q_hat, mean_ms, args.out_dir / f"state_pred_hud_{key}.mp4")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
