"""Concat 门控消融、Oracle 锐化和多种子稳定性。不改 diagnose_v2 的配置表。

beta=1 是原公式 min(0, log(rho/0.45))。beta=5 把 Oracle 下限 rho=0.03 的惩罚放到约 -13.5。
seed 42 的 concat + 在线 rho 直接沿用 outputs/diagnose_v2 的 Geometry concat，不再重训。
"""
import argparse
import gc
import json
import traceback
from pathlib import Path

import numpy as np
import torch
from torch.utils.data import DataLoader

from async_session_dataset import AsyncSessionDataset
from diagnose_v2 import (
    ROOT,
    class_recall,
    confusion,
    f1_per_class,
    hazard_timing,
    predict,
    slice_scores,
    train_one,
    window_quality,
)
from fusion_model import RELIABILITY_FLOOR, reliability_penalty
from train_eval_benchmark import set_seed

PRIOR = Path("outputs/diagnose_v2/results.json")
OUT = Path("outputs/diagnose_v2_check")
EPOCHS = 12

CONCAT_OFF = {"cfg": {"geom_mode": "concat", "use_reliability_gate": False}}
CONCAT_EST = {"cfg": {"geom_mode": "concat"}}
CONCAT_ORACLE = {"reliability": "oracle", "cfg": {"geom_mode": "concat"}}
QUERY_SHARP = {"reliability": "oracle", "cfg": {"geom_mode": "query", "reliability_beta": 5.0}}
CONCAT_SHARP = {"reliability": "oracle", "cfg": {"geom_mode": "concat", "reliability_beta": 5.0}}

# 先跑 seed 42 的四个问题，再补 43/44。concat + 在线 rho 的 seed 42 不在此列。
RUNS = [
    (42, "concat + 无门控", CONCAT_OFF),
    (42, "concat + Oracle ρ", CONCAT_ORACLE),
    (42, "query + 锐化 Oracle (beta=5)", QUERY_SHARP),
    (42, "concat + 锐化 Oracle (beta=5)", CONCAT_SHARP),
    (43, "concat + 无门控", CONCAT_OFF),
    (43, "concat + 在线 ρ̂", CONCAT_EST),
    (43, "concat + 锐化 Oracle (beta=5)", CONCAT_SHARP),
    (44, "concat + 无门控", CONCAT_OFF),
    (44, "concat + 在线 ρ̂", CONCAT_EST),
    (44, "concat + 锐化 Oracle (beta=5)", CONCAT_SHARP),
]
STABILITY = ["concat + 无门控", "concat + 在线 ρ̂", "concat + 锐化 Oracle (beta=5)"]
METRICS = [
    ("test_f1", "Macro-F1"),
    ("s3_f1", "S3 F1"),
    ("s3_recall", "S3 召回"),
    ("f1_clean", "清洁 F1"),
    ("qv_f1", "q_V F1"),
    ("qv_s3", "q_V S3 召回"),
    ("qf_f1", "q_F F1"),
    ("qf_s3", "q_F S3 召回"),
    ("qa_f1", "q_A F1"),
    ("qa_s3", "q_A S3 召回"),
    ("missed", "漏报数"),
]


def flat(row):
    return {
        "test_f1": row["test_f1"],
        "s3_f1": row["f1_per_class"][3],
        "s3_recall": row["s3_recall"],
        "f1_clean": row["f1_clean"],
        "qv_f1": row["fail"]["v"]["f1"],
        "qv_s3": row["fail"]["v"]["s3_recall"],
        "qf_f1": row["fail"]["f"]["f1"],
        "qf_s3": row["fail"]["f"]["s3_recall"],
        "qa_f1": row["fail"]["a"]["f1"],
        "qa_s3": row["fail"]["a"]["s3_recall"],
        "missed": row["hazard"]["missed"],
    }


def mean_std(values):
    values = np.asarray(values, dtype=float)
    values = values[np.isfinite(values)]
    if len(values) == 0:
        return "—"
    if len(values) == 1:
        return f"{values[0]:.3f}"
    return f"{values.mean():.3f} ± {values.std(ddof=1):.3f}"


def reuse_concat_est(results):
    """seed 42 的 concat + 在线 rho 与 diagnose_v2 的 Geometry concat 是同一配置。"""
    results.setdefault("concat + 在线 ρ̂", {})
    if "42" in results["concat + 在线 ρ̂"]:
        return
    prior = json.loads(PRIOR.read_text(encoding="utf-8"))["results"]["Geometry concat"]["42"]
    results["concat + 在线 ρ̂"]["42"] = prior
    results["concat + 在线 ρ̂"]["42"]["source"] = "outputs/diagnose_v2 Geometry concat seed 42"


def render_summary(results, reference):
    lines = [
        "# diagnose_v2_check",
        "",
        "训练 day1+day2，按 day3 Macro-F1 选模型，测试 day4。12 epoch。",
        "门控原公式 `min(0, log((rho+1e-6)/0.45))`。锐化是把这个负值乘 5，rho=0.03 时约为 -13.54。",
        "标准差是 3 个 seed 的样本标准差（ddof=1）。`concat + 在线 ρ̂` 的 seed 42 沿用 `outputs/diagnose_v2` 的 Geometry concat，没有重训。",
        "",
        "## 各种子原始值",
        "",
        "| 配置 | seed | Macro-F1 | S3 F1 | S3 召回 | 清洁 F1 | q_V F1 | q_V S3召回 | q_F F1 | q_F S3召回 | q_A F1 | q_A S3召回 | 漏报 |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    order = []
    for _, name, _ in RUNS:
        if name not in order:
            order.append(name)
    if "concat + 在线 ρ̂" not in order:
        order.insert(1, "concat + 在线 ρ̂")
    for name in order:
        for seed, row in sorted(results.get(name, {}).items(), key=lambda kv: int(kv[0])):
            m = flat(row)
            cells = " | ".join(f"{m[k]:.3f}" if k != "missed" else f"{int(m[k])}/14" for k, _ in METRICS)
            note = "（沿用）" if row.get("source") else ""
            lines.append(f"| {name}{note} | {seed} | {cells} |")

    lines += [
        "",
        "## 对照基线（diagnose_v2，seed 42，几何 Query，未重训）",
        "",
        "| 配置 | Macro-F1 | S3 F1 | S3 召回 | 清洁 F1 | q_V F1 | q_V S3召回 | q_F F1 | q_F S3召回 | q_A F1 | q_A S3召回 | 漏报 |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for name, row in reference.items():
        m = flat(row)
        cells = " | ".join(f"{m[k]:.3f}" if k != "missed" else f"{int(m[k])}/14" for k, _ in METRICS)
        lines.append(f"| {name} | {cells} |")

    lines += [
        "",
        "## concat 三种子均值 ± 标准差",
        "",
        "| 配置 | " + " | ".join(title for _, title in METRICS) + " |",
        "|---|" + "|".join("---:" for _ in METRICS) + "|",
    ]
    for name in STABILITY:
        rows = [flat(v) for v in results.get(name, {}).values()]
        cells = " | ".join(mean_std([r[k] for r in rows]) for k, _ in METRICS)
        lines.append(f"| {name} | {cells} |")
    lines += [
        "",
        "漏报数的均值是三次实验各自漏报个数的均值，每次分母都是 14 个 day4 危害段。",
        "",
    ]
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--epochs", type=int, default=EPOCHS)
    args = ap.parse_args()
    if not torch.cuda.is_available():
        raise SystemExit("需要 CUDA，当前 torch.cuda.is_available() 为 False")
    device = torch.device("cuda")
    device_info = {"type": "cuda", "name": torch.cuda.get_device_name(0)}
    sharp = float(reliability_penalty(torch.tensor([0.03]), beta=5.0))
    print(f"device={device_info['name']} floor={RELIABILITY_FLOOR} beta5(rho=0.03)={sharp:.3f}", flush=True)

    OUT.mkdir(parents=True, exist_ok=True)
    results = {}
    result_path = OUT / "results.json"
    if result_path.exists():
        results = json.loads(result_path.read_text(encoding="utf-8")).get("results", {})
    reuse_concat_est(results)

    cache = {}

    def dataset(days, reliability):
        key = (tuple(days), reliability)
        if key not in cache:
            cache[key] = AsyncSessionDataset([ROOT / d for d in days], stride_steps=2, reliability=reliability)
        return cache[key]

    def loader(days, reliability, shuffle):
        return DataLoader(dataset(days, reliability), batch_size=32, shuffle=shuffle)

    print("indexing day4 oracle windows", flush=True)
    q_test = window_quality(dataset(["day4"], "oracle"))
    fail = {m: q_test[m] < 0.35 for m in q_test}
    clean = np.min(np.stack([q_test[m] for m in q_test]), axis=0) > 0.9
    print(
        f"test windows {len(clean)} clean {int(clean.sum())} "
        + " ".join(f"q{m.upper()} {int(fail[m].sum())}" for m in fail),
        flush=True,
    )
    prior = json.loads(PRIOR.read_text(encoding="utf-8"))["results"]
    reference = {"query + 在线 ρ̂": prior["Full (rho_est)"]["42"], "query + Oracle ρ": prior["Oracle rho"]["42"]}

    def dump():
        payload = {
            "device": device_info,
            "epochs": args.epochs,
            "gate": "beta * min(0, log((rho+1e-6)/0.45)); beta=1 is the original penalty",
            "beta5_at_rho_0.03": sharp,
            "results": results,
            "reference_seed42": reference,
        }
        result_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
        (OUT / "summary.md").write_text(render_summary(results, reference), encoding="utf-8")

    dump()
    for seed, name, spec in RUNS:
        if str(seed) in results.get(name, {}):
            print(f"[seed {seed}] skip {name}", flush=True)
            continue
        print(f"[seed {seed}] start {name}", flush=True)
        try:
            set_seed(seed)
            rel = spec.get("reliability", "estimate")
            model, val_f1 = train_one(
                spec,
                loader(["day1", "day2"], rel, True),
                loader(["day3"], rel, False),
                device,
                args.epochs,
                log_prefix=f"[seed {seed}] {name}",
            )
            y, pred, *_ = predict(model, loader(["day4"], rel, False), device)
            cm = confusion(y, pred)
            row = {
                "val_f1": val_f1,
                "test_f1": float(np.mean(f1_per_class(cm))),
                "test_acc": float((y == pred).mean()),
                "f1_per_class": f1_per_class(cm),
                "s3_recall": class_recall(cm)[3],
                "f1_clean": float(np.mean(f1_per_class(confusion(y[clean], pred[clean])))),
                "fail": {m: slice_scores(y, pred, fail[m]) for m in fail},
                "hazard": hazard_timing(model, device, (), rel),
                "spec": spec,
            }
            results.setdefault(name, {})[str(seed)] = row
            print(
                f"[seed {seed}] done {name} test F1={row['test_f1']:.3f} S3 R={row['s3_recall']:.3f} "
                f"qV S3={row['fail']['v']['s3_recall']:.3f} missed={row['hazard']['missed']}/14",
                flush=True,
            )
            del model
            gc.collect()
            torch.cuda.empty_cache()
            dump()
        except Exception:
            dump()
            traceback.print_exc()
            raise
    print(render_summary(results, reference), flush=True)
    print(f"[完成] {OUT}", flush=True)


if __name__ == "__main__":
    main()
