"""v3 data health check: geometry overlap, day4 rho bins, three single-modality baselines.

Does not train the concat ablation. Single-modality runs drop the other two
sensors and set geom_mode to none, so a coordinate cannot stand in for the modality.
"""
import json
from pathlib import Path

import numpy as np
import torch
from torch.utils.data import DataLoader

from async_session_dataset import AsyncSessionDataset
from diagnose_v2 import class_recall, confusion, f1_per_class, predict, slice_scores, train_one, window_quality
from train_eval_benchmark import set_seed

ROOT = Path("data/multimodal_sessions_v3")
OUT = Path("outputs/diagnose_v3")
NAMES = ["d_g_mm", "d_s_mm", "theta_rad", "kappa", "v_t_mm_s", "r_g"]
SCALE = np.array([1000.0, 1000.0, 1.0, 1.0, 1000.0, 1.0])
MODES = [
    ("仅视觉", {"drop": ("f", "a"), "cfg": {"geom_mode": "none"}}),
    ("仅力觉", {"drop": ("v", "a"), "cfg": {"geom_mode": "none"}}),
    ("仅声学", {"drop": ("v", "f"), "cfg": {"geom_mode": "none"}}),
]


def collect_geom():
    rows = {s: [] for s in range(4)}
    for day in sorted(ROOT.glob("day*")):
        for sess in sorted(day.glob("session_*")):
            geo = np.load(sess / "robot_geom.npz")
            lbl = np.load(sess / "labels.npz")
            st = lbl["states"][np.clip(np.searchsorted(lbl["timestamps_s"], geo["timestamps_s"], side="right") - 1, 0, len(lbl["states"]) - 1)]
            for s in range(4):
                rows[s].append(geo["geom_6d"][st == s])
    return {s: np.concatenate(v) for s, v in rows.items()}


def geom_report(groups):
    lines = ["## 几何 geom_6d（全部 4 天，均值 ± 标准差，p10–p90）", ""]
    for s, g in groups.items():
        mu, sd = g.mean(0) * SCALE, g.std(0) * SCALE
        p10, p90 = np.percentile(g, [10, 90], axis=0) * SCALE
        cells = "  ".join(f"{n} {m:.2f}±{d:.2f} [{a:.2f},{b:.2f}]" for n, m, d, a, b in zip(NAMES, mu, sd, p10, p90))
        lines.append(f"- S{s} n={len(g)}  {cells}")
    lines.append("")
    return lines


def bins(x):
    x = np.asarray(x, dtype=float)
    x = x[np.isfinite(x)]
    n = len(x)
    mid = (x >= 0.25) & (x <= 0.65)
    return {
        "n": n,
        "<0.35": float((x < 0.35).mean()),
        "0.35-0.65": float(((x >= 0.35) & (x <= 0.65)).mean()),
        ">0.65": float((x > 0.65).mean()),
        "0.25-0.65": float(mid.mean()),
    }


def rho_report(est_q, orc_q):
    lines = ["## day4 窗口可靠性占比", "", "| 来源 | 模态 | <0.35 | 0.35–0.65 | >0.65 | 0.25–0.65 |", "|---|---|---:|---:|---:|---:|"]
    for title, q in (("Oracle", orc_q), ("在线 ρ̂", est_q)):
        for m in "vfa":
            b = bins(q[m])
            lines.append(f"| {title} | {m.upper()} | {b['<0.35']:.1%} | {b['0.35-0.65']:.1%} | {b['>0.65']:.1%} | {b['0.25-0.65']:.1%} |")
    lines.append("")
    return lines


def main():
    if not torch.cuda.is_available():
        raise SystemExit("需要 CUDA")
    device = torch.device("cuda")
    OUT.mkdir(parents=True, exist_ok=True)
    groups = collect_geom()
    print("\n".join(geom_report(groups)), flush=True)
    print("loading day4 windows", flush=True)
    est = AsyncSessionDataset([ROOT / "day4"], stride_steps=2, reliability="estimate")
    orc = AsyncSessionDataset([ROOT / "day4"], stride_steps=2, reliability="oracle")
    est_q, orc_q = window_quality(est), window_quality(orc)
    clean = np.min(np.stack([orc_q[m] for m in "vfa"]), axis=0) > 0.9
    fail = {m: orc_q[m] < 0.35 for m in "vfa"}
    print(f"windows {len(clean)} clean {int(clean.sum())} " + " ".join(f"q{m.upper()} {int(fail[m].sum())}" for m in "vfa"), flush=True)

    cache = {"estimate": {}}

    def loader(days, shuffle):
        key = tuple(days)
        if key not in cache["estimate"]:
            cache["estimate"][key] = AsyncSessionDataset([ROOT / d for d in days], stride_steps=2, reliability="estimate")
        return DataLoader(cache["estimate"][key], batch_size=32, shuffle=shuffle)

    runs = {}
    for name, spec in MODES:
        print(f"start {name}", flush=True)
        set_seed(42)
        drop = spec["drop"]
        model, val_f1 = train_one(spec, loader(["day1", "day2"], True), loader(["day3"], False), device, 12, log_prefix=name)
        y, pred, *_ = predict(model, loader(["day4"], False), device, drop)
        cm = confusion(y, pred)
        own = {"v": "v", "f": "f", "a": "a"}["v" if "f" in drop and "a" in drop else "f" if "v" in drop and "a" in drop else "a"]
        row = {
            "val_f1": val_f1,
            "test_f1": float(np.mean(f1_per_class(cm))),
            "s3_recall": class_recall(cm)[3],
            "f1_per_class": f1_per_class(cm),
            "clean": slice_scores(y, pred, clean),
            "fail": slice_scores(y, pred, fail[own]),
            "own": own,
        }
        runs[name] = row
        print(f"done {name} clean F1={row['clean']['f1']:.3f} S3={row['clean']['s3_recall']:.3f} fail F1={row['fail']['f1']:.3f} S3={row['fail']['s3_recall']:.3f}", flush=True)
        del model
        torch.cuda.empty_cache()

    lines = ["# v3 数据体检", "", f"设备 {torch.cuda.get_device_name(0)}。单模态为 seed 42、12 epoch，几何不进模型。失效窗用 Oracle 窗口均值 < 0.35，清洁窗为三相 Oracle 都 > 0.9。", ""]
    lines += geom_report(groups)
    lines += rho_report(est_q, orc_q)
    lines += ["## 单模态基线（day4）", "", "| 模型 | 干净窗 n | 干净 F1 | 干净 S3召回 | 失效窗 | 失效 n | 失效 F1 | 失效 S3召回 | 全测试 F1 |", "|---|---:|---:|---:|---|---:|---:|---:|---:|"]
    for name, row in runs.items():
        lines.append(
            f"| {name} | {row['clean']['n']} | {row['clean']['f1']:.3f} | {row['clean']['s3_recall']:.3f} | q_{row['own'].upper()}<0.35 | {row['fail']['n']} | {row['fail']['f1']:.3f} | {row['fail']['s3_recall']:.3f} | {row['test_f1']:.3f} |"
        )
    text = "\n".join(lines) + "\n"
    (OUT / "health.md").write_text(text, encoding="utf-8")
    (OUT / "health.json").write_text(json.dumps({"runs": runs, "clean_n": int(clean.sum()), "fail_n": {m: int(fail[m].sum()) for m in fail}}, indent=2), encoding="utf-8")
    print(text, flush=True)


if __name__ == "__main__":
    main()
