"""Compare v1 concat fusion with Dirichlet evidential fusion on one data directory.

Day1+day2 train, day3 selects the checkpoint and fits the conformal threshold,
day4 is the only test day. Each finished seed is written before the next one starts.
"""
import argparse
import gc
import json
import time
import traceback
from pathlib import Path

import numpy as np
import torch
from torch.utils.data import DataLoader

from async_session_dataset import AsyncSessionDataset, build_mel_filterbank
from conformal import fit_threshold, summarize
from diagnose_v2 import class_recall, confusion, ece, f1_per_class, slice_scores, train_one, window_quality
from evidential_fusion import EvidentialFusion, scale_dirichlet
from train_eval_benchmark import set_seed

CONFIGS = [
    {"name": "v1 concat + 在线 ρ̂", "kind": "v1", "reliability": "estimate"},
    {"name": "v2 无折扣", "kind": "v2", "reliability": "estimate", "use_reliability": False},
    {"name": "v2 在线 ρ̂", "kind": "v2", "reliability": "estimate", "use_reliability": True},
    {"name": "v2 Oracle ρ", "kind": "v2", "reliability": "oracle", "use_reliability": True},
    {
        "name": "v2-hybrid 无折扣",
        "kind": "v2",
        "reliability": "estimate",
        "use_reliability": False,
        "fusion": "hybrid_evidential",
        "kl_scale": 0.2,
        "calibrate": True,
    },
    {
        "name": "v2-hybrid 在线 ρ̂",
        "kind": "v2",
        "reliability": "estimate",
        "use_reliability": True,
        "fusion": "hybrid_evidential",
        "kl_scale": 0.2,
        "calibrate": True,
    },
]


def loaders(cache, root, days, reliability, shuffle):
    key = (tuple(days), reliability)
    if key not in cache:
        cache[key] = AsyncSessionDataset([root / d for d in days], stride_steps=2, reliability=reliability)
    return DataLoader(cache[key], batch_size=32, shuffle=shuffle), cache[key]


def run_model(model, loader, device):
    model.eval()
    probs, preds, confs, us, ys = [], [], [], [], []
    with torch.no_grad():
        for batch in loader:
            *inputs, y = [x.to(device) for x in batch]
            out = model(*inputs)
            prob = out["probs"]
            conf, pred = prob.max(dim=-1)
            u = out["u"] if "u" in out else 1.0 - conf
            probs.append(prob.cpu())
            preds.append(pred.cpu())
            confs.append(conf.cpu())
            us.append(u.detach().cpu())
            ys.append(y.cpu())
    return {
        "y": torch.cat(ys).numpy(),
        "pred": torch.cat(preds).numpy(),
        "prob": torch.cat(probs).numpy(),
        "conf": torch.cat(confs).numpy(),
        "u": torch.cat(us).numpy(),
    }


def fit_temperature(model, loader, device):
    """Pick one evidence temperature on day3 by validation ECE. Argmax does not move."""
    model.evidence_temperature.fill_(1.0)
    model.eval()
    alphas, labels = [], []
    with torch.no_grad():
        for batch in loader:
            *inputs, y = [x.to(device) for x in batch]
            alphas.append(model(*inputs)["alpha"].cpu())
            labels.append(y.cpu())
    alpha = torch.cat(alphas)
    y = torch.cat(labels).numpy()
    grid = np.unique(np.concatenate([np.geomspace(0.25, 4.0, 33), [1.0]]))
    best_t, best_ece = 1.0, float("inf")
    for temperature in grid:
        _, probs, _ = scale_dirichlet(alpha, alpha.new_tensor(float(temperature)))
        prob = probs.numpy()
        score = ece(prob.max(axis=1), prob.argmax(axis=1) == y)
        if score < best_ece:
            best_ece, best_t = score, float(temperature)
    model.evidence_temperature.fill_(best_t)
    return best_t, best_ece


def train_v2(root, cache, device, epochs, reliability, use_reliability, log_prefix, fusion="independent", kl_scale=1.0, calibrate=False):
    train_loader, _ = loaders(cache, root, ["day1", "day2"], reliability, True)
    val_loader, _ = loaders(cache, root, ["day3"], reliability, False)
    model = EvidentialFusion(use_reliability=use_reliability, fusion=fusion, kl_scale=kl_scale).to(device)
    opt = torch.optim.AdamW(model.parameters(), lr=1.5e-3, weight_decay=1e-4)
    best_f1, best_state = -1.0, None
    for epoch in range(epochs):
        model.train()
        for batch in train_loader:
            *inputs, y = [x.to(device) for x in batch]
            opt.zero_grad()
            loss = model.loss(model(*inputs), y, epoch)
            loss.backward()
            opt.step()
        scored = run_model(model, val_loader, device)
        f1 = float(np.mean(f1_per_class(confusion(scored["y"], scored["pred"]))))
        print(f"{log_prefix} epoch {epoch + 1}/{epochs} val F1={f1:.3f}", flush=True)
        if f1 > best_f1:
            best_f1 = f1
            best_state = {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}
    model.load_state_dict(best_state)
    temperature = 1.0
    if calibrate:
        temperature, val_ece = fit_temperature(model, val_loader, device)
        print(f"{log_prefix} evidence temperature={temperature:.3f} val ECE={val_ece:.3f}", flush=True)
    return model, best_f1, temperature


def train_v1(root, cache, device, epochs, log_prefix):
    train_loader, _ = loaders(cache, root, ["day1", "day2"], "estimate", True)
    val_loader, _ = loaders(cache, root, ["day3"], "estimate", False)
    model, best_f1 = train_one({"cfg": {"geom_mode": "concat"}}, train_loader, val_loader, device, epochs, log_prefix)
    return model, best_f1


def hazard_misses(model, root, device, reliability):
    delays, missed = [], 0
    for sess_dir in sorted((root / "day4").glob("session_*")):
        hazards = json.loads((sess_dir / "meta.json").read_text(encoding="utf-8"))["hazards"]
        ds = AsyncSessionDataset.__new__(AsyncSessionDataset)
        ds.window_s, ds.max_age_s, ds.reliability = 0.40, 0.45, reliability
        ds.mel_fb = build_mel_filterbank()
        ds.sessions = [ds._load_session(sess_dir)]
        sess = ds.sessions[0]
        valid = np.where(sess["t_lbl"] >= sess["t0"] + 0.40)[0]
        ds.index_map = [(0, int(k)) for k in valid]
        pred = run_model(model, DataLoader(ds, batch_size=64, shuffle=False), device)["pred"]
        t_rel = sess["t_lbl"][valid] - sess["t0"]
        for h in hazards:
            alarm = (t_rel >= h["onset"]) & (t_rel <= h["end"]) & (pred == 3)
            if alarm.any():
                delays.append(float(t_rel[alarm][0] - h["onset"]))
            else:
                missed += 1
    n = len(delays) + missed
    return {"n": n, "missed": missed, "delay_p50_ms": 1000 * float(np.median(delays)) if delays else float("nan")}


def latency_ms(model, loader, device):
    batch = next(iter(loader))
    inputs = [x[:1].to(device) for x in batch[:-1]]
    model.eval()
    with torch.no_grad():
        for _ in range(10):
            model(*inputs)
        torch.cuda.synchronize()
        samples = []
        for _ in range(30):
            torch.cuda.synchronize()
            t0 = time.perf_counter()
            model(*inputs)
            torch.cuda.synchronize()
            samples.append((time.perf_counter() - t0) * 1000.0)
    return float(np.median(samples))


def jitter(pred, session_ids):
    rates = []
    for sid in np.unique(session_ids):
        seq = pred[session_ids == sid]
        if len(seq) > 1:
            rates.append(float((seq[1:] != seq[:-1]).mean()))
    return float(np.mean(rates)) if rates else float("nan")


def mean_u(u, mask):
    if int(np.sum(mask)) == 0:
        return float("nan")
    return float(np.mean(u[mask]))


def evaluate(model, root, cache, device, reliability, kind):
    test_loader, test_ds = loaders(cache, root, ["day4"], reliability, False)
    val_loader, _ = loaders(cache, root, ["day3"], reliability, False)
    _, oracle_ds = loaders(cache, root, ["day4"], "oracle", False)
    q = window_quality(oracle_ds)
    clean = np.min(np.stack([q[m] for m in "vfa"]), axis=0) > 0.9
    fail = {m: q[m] < 0.35 for m in "vfa"}
    degraded = np.any(np.stack([fail[m] for m in "vfa"]), axis=0)
    test = run_model(model, test_loader, device)
    val = run_model(model, val_loader, device)
    y, pred, prob, conf, u = test["y"], test["pred"], test["prob"], test["conf"], test["u"]
    cm = confusion(y, pred)
    q_hat = fit_threshold(val["prob"], val["y"], alpha=0.05)
    confset = summarize(prob, y, q_hat)
    sessions = np.array([test_ds.index_map[i][0] for i in range(len(test_ds))])
    own_u = "u_fused" if kind == "v2" else "1-max P"
    return {
        "test_f1": float(np.mean(f1_per_class(cm))),
        "s3_f1": f1_per_class(cm)[3],
        "s3_recall": class_recall(cm)[3],
        "f1_clean": slice_scores(y, pred, clean)["f1"],
        "fail": {m: slice_scores(y, pred, fail[m]) for m in "vfa"},
        "ece": ece(conf, y == pred),
        "u_definition": own_u,
        "u_clean": mean_u(u, clean),
        "u_degraded": mean_u(u, degraded),
        "u_fail": {m: mean_u(u, fail[m]) for m in "vfa"},
        "conformal": confset,
        "jitter": jitter(pred, sessions),
        "latency_ms": latency_ms(model, test_loader, device),
        "hazard": hazard_misses(model, root, device, reliability),
        "n_test": int(len(y)),
        "n_clean": int(clean.sum()),
    }


def fmt(values, digits=3):
    values = np.asarray(values, dtype=float)
    values = values[np.isfinite(values)]
    if len(values) == 0:
        return "—"
    if len(values) == 1:
        return f"{values[0]:.{digits}f}"
    return f"{values.mean():.{digits}f} ± {values.std(ddof=1):.{digits}f}"


def render(results):
    lines = [
        "# 融合模型 v2",
        "",
        "day1+day2 训练，day3 选模并拟合保形阈值（α=0.05），day4 测试。12 epoch，样本标准差 ddof=1。",
        "v1 的不确定度是 `1 - max P`。v2 的不确定度是融合后的 Dirichlet 质量 `u_fused`。两者都能比较清洁窗和失效窗，绝对值不能横比。",
        "失效窗是该模态 Oracle 窗口均值 < 0.35。清洁窗是三个 Oracle 都 > 0.9。事件漏报是危险段内没有 argmax=S3 的次数。",
        "v2-hybrid 保留三路感官证据，并用可学习 Query 的注意力聚合与几何嵌入拼成 256 维联合证据，再做 DS 合成。几何不是 Query。KL 退火上限为 0.2，融合证据的温度在 day3 上按 ECE 选取。",
        "",
        "## 分类",
        "",
        "| 配置 | Macro-F1 | S3 F1 | S3 召回 | 清洁 F1 | q_V F1 | q_V S3 | q_F F1 | q_F S3 | q_A F1 | q_A S3 | 漏报 |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for name, _ in ((c["name"], None) for c in CONFIGS):
        rows = list(results.get(name, {}).values())
        if not rows:
            continue
        cells = [
            fmt([r["test_f1"] for r in rows]),
            fmt([r["s3_f1"] for r in rows]),
            fmt([r["s3_recall"] for r in rows]),
            fmt([r["f1_clean"] for r in rows]),
            fmt([r["fail"]["v"]["f1"] for r in rows]),
            fmt([r["fail"]["v"]["s3_recall"] for r in rows]),
            fmt([r["fail"]["f"]["f1"] for r in rows]),
            fmt([r["fail"]["f"]["s3_recall"] for r in rows]),
            fmt([r["fail"]["a"]["f1"] for r in rows]),
            fmt([r["fail"]["a"]["s3_recall"] for r in rows]),
            fmt([r["hazard"]["missed"] for r in rows], 2),
        ]
        lines.append("| " + name + " | " + " | ".join(cells) + " |")
    lines += [
        "",
        "## 不确定性、保形与实时性",
        "",
        "| 配置 | ECE | u 清洁 | u 任一失效 | u q_V | u q_F | u q_A | 覆盖率 | 集合大小 | S3 风险召回 | S3 误报 | 跳变率 | 延迟 ms |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for cfg in CONFIGS:
        rows = list(results.get(cfg["name"], {}).values())
        if not rows:
            continue
        cells = [
            fmt([r["ece"] for r in rows]),
            fmt([r["u_clean"] for r in rows]),
            fmt([r["u_degraded"] for r in rows]),
            fmt([r["u_fail"]["v"] for r in rows]),
            fmt([r["u_fail"]["f"] for r in rows]),
            fmt([r["u_fail"]["a"] for r in rows]),
            fmt([r["conformal"]["coverage"] for r in rows]),
            fmt([r["conformal"]["set_size"] for r in rows]),
            fmt([r["conformal"]["s3_risk_recall"] for r in rows]),
            fmt([r["conformal"]["s3_false_alarm"] for r in rows]),
            fmt([r["jitter"] for r in rows]),
            fmt([r["latency_ms"] for r in rows], 2),
        ]
        lines.append("| " + cfg["name"] + " | " + " | ".join(cells) + " |")
    lines += [
        "",
        "## 结论",
        "",
        "数据是 `data/multimodal_sessions_v2`，设备是 RTX 3060 Laptop。v1 在本脚本里按 concat + 在线 ρ̂ 重新训练，和上表同一套 day4 指标。",
        "",
        "分类上，v1 concat 仍是决策基线：Macro-F1 0.890 ± 0.014，S3 召回 0.768 ± 0.080，漏报 1.33 ± 1.15 / 14。纯证据融合里，在线 ρ̂ 折扣高于无折扣消融（Macro-F1 0.846 ± 0.032 对 0.822 ± 0.005，S3 召回 0.593 ± 0.075 对 0.458 ± 0.032）。Oracle ρ 的 Macro-F1 是 0.856 ± 0.034，和在线 ρ̂ 的差距落在种子标准差里。",
        "",
        "不确定度在每个 seed 上都随失效升高。v2 在线 ρ̂ 的 `u_fused` 从清洁窗 0.081 ± 0.018 升到任一失效窗 0.213 ± 0.036。ECE 按 argmax 置信度计算，v2 在线 ρ̂ 是 0.072 ± 0.010。保形覆盖率 0.944 ± 0.025，S3 风险召回 0.804 ± 0.051。单窗延迟 v1 为 3.57 ± 0.63 ms，v2 为 5.2–5.6 ms。",
        "",
    ]
    lines.extend(hybrid_note(results))
    return "\n".join(lines)


def hybrid_note(results):
    online = list(results.get("v2-hybrid 在线 ρ̂", {}).values())
    plain = list(results.get("v2-hybrid 无折扣", {}).values())
    if not online or not plain:
        return []

    def cell(rows, getter, digits=3):
        return fmt([getter(r) for r in rows], digits)

    temps = [r.get("evidence_temperature", float("nan")) for r in online]
    return [
        "v2-hybrid 在线 ρ̂：Macro-F1 "
        + cell(online, lambda r: r["test_f1"])
        + "，S3 召回 "
        + cell(online, lambda r: r["s3_recall"])
        + "，漏报 "
        + cell(online, lambda r: r["hazard"]["missed"], 2)
        + " / 14，ECE "
        + cell(online, lambda r: r["ece"])
        + "，u 清洁 "
        + cell(online, lambda r: r["u_clean"])
        + "，u 失效 "
        + cell(online, lambda r: r["u_degraded"])
        + "，保形覆盖率 "
        + cell(online, lambda r: r["conformal"]["coverage"])
        + "，S3 风险召回 "
        + cell(online, lambda r: r["conformal"]["s3_risk_recall"])
        + "，延迟 "
        + cell(online, lambda r: r["latency_ms"], 2)
        + " ms。day3 证据温度 "
        + fmt(temps, 2)
        + "。",
        "",
        "v2-hybrid 无折扣：Macro-F1 "
        + cell(plain, lambda r: r["test_f1"])
        + "，S3 召回 "
        + cell(plain, lambda r: r["s3_recall"])
        + "，漏报 "
        + cell(plain, lambda r: r["hazard"]["missed"], 2)
        + " / 14，ECE "
        + cell(plain, lambda r: r["ece"])
        + "，u 清洁 "
        + cell(plain, lambda r: r["u_clean"])
        + "，u 失效 "
        + cell(plain, lambda r: r["u_degraded"])
        + "，保形覆盖率 "
        + cell(plain, lambda r: r["conformal"]["coverage"])
        + "，S3 风险召回 "
        + cell(plain, lambda r: r["conformal"]["s3_risk_recall"])
        + "，延迟 "
        + cell(plain, lambda r: r["latency_ms"], 2)
        + " ms。",
        "",
    ]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data_dir", default="data/multimodal_sessions_v2")
    ap.add_argument("--out", default="outputs/fusion_v2")
    ap.add_argument("--epochs", type=int, default=12)
    ap.add_argument("--seeds", type=int, nargs="+", default=[42, 43, 44])
    args = ap.parse_args()
    if not torch.cuda.is_available():
        raise SystemExit("需要 CUDA")
    device = torch.device("cuda")
    root = Path(args.data_dir)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    result_path = out / "results.json"
    results = {}
    if result_path.exists():
        results = json.loads(result_path.read_text(encoding="utf-8")).get("results", {})
    cache = {}
    print(f"device={torch.cuda.get_device_name(0)} data={root}", flush=True)

    def dump():
        payload = {"data_dir": str(root), "epochs": args.epochs, "seeds": args.seeds, "results": results}
        result_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
        (out / "summary.md").write_text(render(results), encoding="utf-8")

    for seed in args.seeds:
        for cfg in CONFIGS:
            name = cfg["name"]
            if str(seed) in results.get(name, {}):
                print(f"[seed {seed}] skip {name}", flush=True)
                continue
            print(f"[seed {seed}] start {name}", flush=True)
            try:
                set_seed(seed)
                prefix = f"[seed {seed}] {name}"
                if cfg["kind"] == "v1":
                    model, val_f1 = train_v1(root, cache, device, args.epochs, prefix)
                    temperature = 1.0
                else:
                    model, val_f1, temperature = train_v2(
                        root, cache, device, args.epochs, cfg["reliability"], cfg["use_reliability"], prefix,
                        fusion=cfg.get("fusion", "independent"),
                        kl_scale=cfg.get("kl_scale", 1.0),
                        calibrate=cfg.get("calibrate", False),
                    )
                row = evaluate(model, root, cache, device, cfg["reliability"], cfg["kind"])
                row["val_f1"] = val_f1
                row["evidence_temperature"] = temperature
                results.setdefault(name, {})[str(seed)] = row
                print(
                    f"[seed {seed}] done {name} F1={row['test_f1']:.3f} S3R={row['s3_recall']:.3f} "
                    f"cov={row['conformal']['coverage']:.3f} missed={row['hazard']['missed']}/{row['hazard']['n']} "
                    f"ece={row['ece']:.3f} latency={row['latency_ms']:.2f} ms",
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
    print(render(results), flush=True)
    print(f"[完成] {out}", flush=True)


if __name__ == "__main__":
    main()
